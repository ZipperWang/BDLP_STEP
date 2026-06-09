#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <algorithm>
#include <string>

#include <unistd.h>

#include "AospSensorHookResolver.h"
#include "KernelDriverSensorClient.h"
#include "SensorDataSimulator.h"

namespace {

const char* CurrentTime() {
    static char buffer[64];
    time_t now = time(nullptr);
    tm* tm_info = localtime(&now);
    if (!tm_info) {
        snprintf(buffer, sizeof(buffer), "unknown");
        return buffer;
    }
    strftime(buffer, sizeof(buffer), "%H:%M:%S", tm_info);
    return buffer;
}

#define LOGI(...) do { \
    printf("[%s I/%s] ", CurrentTime(), KernelDriverClientParams::kLogTag); \
    printf(__VA_ARGS__); \
    printf("\n"); \
    fflush(stdout); \
} while (0)

#define LOGE(...) do { \
    fprintf(stderr, "[%s E/%s] ", CurrentTime(), KernelDriverClientParams::kLogTag); \
    fprintf(stderr, __VA_ARGS__); \
    fprintf(stderr, "\n"); \
    fflush(stderr); \
} while (0)

void PrintUsage(const char* argv0) {
    printf("Usage: %s [-s duration_sec] [-f sample_rate_hz] [-c cadence_spm] [-d heading_deg] [-a amplitude_scale] [-k driver_auth_key]\n", argv0);
    printf("Default: duration_sec=%.0f, sample_rate_hz=%.1f, cadence_spm=%.1f, heading_deg=%.1f, amplitude_scale=%.1f, driver_auth_key=%s\n",
           SensorSimulationDefaults::kDefaultDurationSec,
           SensorSimulationDefaults::kDefaultSampleRateHz,
           SensorSimulationDefaults::kDefaultCadenceSpm,
           SensorSimulationDefaults::kDefaultHeadingDeg,
           SensorSimulationDefaults::kDefaultAmplitudeScale,
           KernelDriverClientParams::kDefaultAuthKey);
}

bool ParseDoubleArg(const char* text, const char* name, double* out) {
    if (!text || !out) {
        return false;
    }

    char* end = nullptr;
    errno = 0;
    double value = strtod(text, &end);
    if (errno != 0 || end == text || *end != '\0') {
        LOGE("invalid %s: %s", name, text);
        return false;
    }

    *out = value;
    return true;
}

void LogFrame(const char* prefix, const SensorFrame& frame) {
    LOGI("%s t=%.1fs, accel=(%.6f, %.6f, %.6f), azimuth=%.3f, pitch=%.3f, roll=%.3f, gyro=(%.6f, %.6f, %.6f), status=%u",
         prefix,
         frame.t_sec,
         frame.accel.x,
         frame.accel.y,
         frame.accel.z,
         frame.orientation.azimuth,
         frame.orientation.pitch,
         frame.orientation.roll,
         frame.gyro.x,
         frame.gyro.y,
         frame.gyro.z,
         frame.orientation.status);
}

}  // namespace

int main(int argc, char** argv) {
    SensorSimulationParams params;
    std::string auth_key = KernelDriverClientParams::kDefaultAuthKey;

    int opt = 0;
    while ((opt = getopt(argc, argv, "s:f:c:d:a:k:h")) != -1) {
        switch (opt) {
            case 's':
                if (!ParseDoubleArg(optarg, "duration_sec", &params.duration_sec) ||
                    params.duration_sec <= 0.0) {
                    LOGE("duration_sec must be > 0");
                    return 1;
                }
                break;
            case 'f':
                if (!ParseDoubleArg(optarg, "sample_rate_hz", &params.sample_rate_hz) ||
                    params.sample_rate_hz <= 0.0) {
                    LOGE("sample_rate_hz must be > 0");
                    return 1;
                }
                break;
            case 'c':
                if (!ParseDoubleArg(optarg, "cadence_spm", &params.cadence_spm) ||
                    params.cadence_spm <= 0.0) {
                    LOGE("cadence_spm must be > 0");
                    return 1;
                }
                break;
            case 'd':
                if (!ParseDoubleArg(optarg, "heading_deg", &params.heading_deg)) {
                    return 1;
                }
                break;
            case 'a':
                if (!ParseDoubleArg(optarg, "amplitude_scale", &params.amplitude_scale) ||
                    params.amplitude_scale <= 0.0) {
                    LOGE("amplitude_scale must be > 0");
                    return 1;
                }
                break;
            case 'k':
                auth_key = optarg;
                break;
            case 'h':
            default:
                PrintUsage(argv[0]);
                return 0;
        }
    }

    LOGI("resolving convertToSensorEvent in %s", AospSensorHookParams::kSensorServiceLibPath);
    AospSensorHookResolver resolver;
    if (!resolver.Resolve()) {
        LOGE("%s", resolver.last_error().c_str());
        return 1;
    }

    LOGI("system_server pid: %d", resolver.system_server_pid());
    LOGI("SensorService tid: %d", resolver.sensor_tid());
    LOGI("%s base: 0x%lx",
         AospSensorHookParams::kSensorServiceLibName,
         resolver.sensor_base());
    for (const AospConvertSymbol& symbol : resolver.symbols()) {
        LOGI("%s convertToSensorEvent vaddr=0x%lx, file_offset=0x%lx, bp_addr=0x%llx",
             symbol.tag,
             symbol.vaddr,
             symbol.file_offset,
             static_cast<unsigned long long>(symbol.bp_addr));
    }

    KernelDriverSensorClient driver;
    if (!driver.Connect(auth_key)) {
        LOGE("%s", driver.last_error().c_str());
        return 1;
    }

    RunningSensorSimulator simulator(params);
    SensorFrame initial_frame = simulator.InitialFrame();
    if (!driver.SendFrame(initial_frame)) {
        LOGE("%s", driver.last_error().c_str());
        return 1;
    }
    LogFrame("initial sensor", initial_frame);

    driver.PrintDriverCaps();
    if (!driver.InstallBreakpoints(resolver.sensor_tid(), &resolver.symbols())) {
        LOGE("%s", driver.last_error().c_str());
        return 1;
    }

    const double dt_sec = 1.0 / params.sample_rate_hz;
    const uint64_t total_samples = static_cast<uint64_t>(params.duration_sec * params.sample_rate_hz);
    const uint64_t log_interval = std::max<uint64_t>(1, static_cast<uint64_t>(params.sample_rate_hz));
    const useconds_t interval_us = static_cast<useconds_t>(std::max(1000.0, dt_sec * 1000000.0));
    bool send_ok = true;

    LOGI("running motion sensor simulation: duration=%.1fs, sample_rate=%.1fHz, cadence=%.1fspm, heading=%.1fdeg, amplitude_scale=%.1f",
         params.duration_sec,
         params.sample_rate_hz,
         params.cadence_spm,
         params.heading_deg,
         params.amplitude_scale);

    OrientationSample prev_orientation = initial_frame.orientation;
    for (uint64_t sample_index = 1; sample_index <= total_samples; ++sample_index) {
        double t_sec = static_cast<double>(sample_index) * dt_sec;
        SensorFrame frame = simulator.NextFrame(t_sec, prev_orientation, dt_sec);

        if (!driver.SendFrame(frame)) {
            LOGE("%s", driver.last_error().c_str());
            send_ok = false;
            break;
        }

        if (sample_index % log_interval == 0) {
            LogFrame("sensor", frame);
        }

        prev_orientation = frame.orientation;
        usleep(interval_us);
    }

    driver.SuspendReadAndUninstall(&resolver.symbols());
    return send_ok ? 0 : 1;
}
