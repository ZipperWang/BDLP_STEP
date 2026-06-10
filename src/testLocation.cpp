#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <string>

#include <unistd.h>

#include "AospLocationHookResolver.h"
#include "KernelDriverLocationClient.h"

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
    printf("[%s I/%s] ", CurrentTime(), KernelDriverLocationParams::kLogTag); \
    printf(__VA_ARGS__); \
    printf("\n"); \
    fflush(stdout); \
} while (0)

#define LOGE(...) do { \
    fprintf(stderr, "[%s E/%s] ", CurrentTime(), KernelDriverLocationParams::kLogTag); \
    fprintf(stderr, __VA_ARGS__); \
    fprintf(stderr, "\n"); \
    fflush(stderr); \
} while (0)

void PrintUsage(const char* argv0) {
    printf("Usage: %s [-s wait_sec] [-k driver_auth_key]\n", argv0);
    printf("Default: wait_sec=%u, driver_auth_key=%s\n",
           AospLocationHookParams::kDefaultWaitSec,
           KernelDriverLocationParams::kDefaultAuthKey);
    printf("Target: %s + 0x%llx, symbol=%s, dump=x%u/%u bytes\n",
           AospLocationHookParams::kGnssCoreLibPath,
           static_cast<unsigned long long>(AospLocationHookParams::kGnssLocationCbFileOffset),
           AospLocationHookParams::kGnssLocationCbSymbol,
           AospLocationHookParams::kLocationArgRegisterIndex,
           AospLocationHookParams::kLocationDumpBytes);
}

bool ParseUIntArg(const char* text, const char* name, unsigned int* out) {
    if (!text || !out) {
        return false;
    }

    char* end = nullptr;
    errno = 0;
    unsigned long value = strtoul(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' || value == 0) {
        LOGE("invalid %s: %s", name, text);
        return false;
    }

    *out = static_cast<unsigned int>(value);
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    unsigned int wait_sec = AospLocationHookParams::kDefaultWaitSec;
    std::string auth_key = KernelDriverLocationParams::kDefaultAuthKey;

    int opt = 0;
    while ((opt = getopt(argc, argv, "s:k:h")) != -1) {
        switch (opt) {
            case 's':
                if (!ParseUIntArg(optarg, "wait_sec", &wait_sec)) {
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

    LOGI("resolving %s in %s",
         AospLocationHookParams::kGnssLocationCbSymbol,
         AospLocationHookParams::kGnssCoreLibPath);

    AospLocationHookResolver resolver;
    if (!resolver.Resolve()) {
        LOGE("%s", resolver.last_error().c_str());
        return 1;
    }

    LOGI("system_server pid: %d", resolver.system_server_pid());
    LOGI("%s base: 0x%lx",
         AospLocationHookParams::kGnssCoreLibName,
         resolver.gnss_base());
    LOGI("breakpoint addr: 0x%llx = base + file_offset 0x%llx",
         static_cast<unsigned long long>(resolver.breakpoint_addr()),
         static_cast<unsigned long long>(AospLocationHookParams::kGnssLocationCbFileOffset));
    LOGI("Binder thread match prefix: %s%d_",
         AospLocationHookParams::kBinderThreadPrefix,
         resolver.system_server_pid());
    LOGI("Binder thread count: %zu", resolver.threads().size());

    KernelDriverLocationClient driver;
    if (!driver.Connect(auth_key)) {
        LOGE("%s", driver.last_error().c_str());
        return 1;
    }

    driver.PrintDriverCaps();
    gnss_location_args location_args = KernelDriverLocationClient::MakeDefaultLocationArgs();
    if (!driver.SendLocation(location_args)) {
        LOGE("%s", driver.last_error().c_str());
        return 1;
    }
    LOGI("GNSS override enabled: lat=%.6f lon=%.6f alt=%.2f speed=%.2f bearing=%.2f",
         KernelDriverLocationParams::kDefaultLatitudeDegrees,
         KernelDriverLocationParams::kDefaultLongitudeDegrees,
         KernelDriverLocationParams::kDefaultAltitudeMeters,
         KernelDriverLocationParams::kDefaultSpeedMetersPerSec,
         KernelDriverLocationParams::kDefaultBearingDegrees);

    if (!driver.InstallBreakpoints(resolver.breakpoint_addr(), &resolver.threads())) {
        LOGE("%s", driver.last_error().c_str());
        return 1;
    }

    LOGI("waiting %u seconds for GNSS callback hits; kernel log tag: GNSS_ARG_DUMP", wait_sec);
    for (unsigned int elapsed = 0; elapsed < wait_sec; ++elapsed) {
        sleep(1);
        if ((elapsed + 1) % 10 == 0 || elapsed + 1 == wait_sec) {
            LOGI("waited %u/%u seconds", elapsed + 1, wait_sec);
        }
    }

    driver.SuspendReadAndUninstall(&resolver.threads());
    return 0;
}
