#include "KernelDriverSensorClient.h"

#include <cstdarg>
#include <cstdio>
#include <ctime>

bool KernelDriverSensorClient::Connect(const std::string& auth_key) {
    int err = driver_.ConnectDriver(auth_key);
    if (err < 0) {
        SetError("ConnectDriver failed: %d", err);
        return false;
    }
    return true;
}

void KernelDriverSensorClient::PrintDriverCaps() {
    printf("GetNumBRPS=%d, GetNumWRPS=%d\n",
           driver_.GetNumBRPS(),
           driver_.GetNumWRPS());
    fflush(stdout);
}

bool KernelDriverSensorClient::SendFrame(const SensorFrame& frame) {
    if (!driver_.SendAccel(static_cast<float>(frame.accel.x),
                           static_cast<float>(frame.accel.y),
                           static_cast<float>(frame.accel.z),
                           frame.accel.status)) {
        SetError("SendAccel failed at t=%.3f", frame.t_sec);
        return false;
    }

    if (!driver_.SendOrientation(static_cast<float>(frame.orientation.pitch),
                                 static_cast<float>(frame.orientation.azimuth),
                                 static_cast<float>(frame.orientation.roll),
                                 frame.orientation.status)) {
        SetError("SendOrientation failed at t=%.3f", frame.t_sec);
        return false;
    }

    if (!driver_.SendGyro(static_cast<float>(frame.gyro.x),
                          static_cast<float>(frame.gyro.y),
                          static_cast<float>(frame.gyro.z),
                          frame.gyro.status)) {
        SetError("SendGyro failed at t=%.3f", frame.t_sec);
        return false;
    }

    return true;
}

bool KernelDriverSensorClient::InstallBreakpoints(
    pid_t sensor_tid,
    std::vector<AospConvertSymbol>* symbols) {
    if (!symbols) {
        SetError("InstallBreakpoints got null symbols");
        return false;
    }

    uint64_t h_process = driver_.OpenProcess(sensor_tid);
    printf("OpenProcess(tid=%d) return:%p\n",
           sensor_tid,
           reinterpret_cast<void*>(h_process));
    fflush(stdout);
    if (!h_process) {
        SetError("OpenProcess failed");
        return false;
    }

    for (AospConvertSymbol& symbol : *symbols) {
        if (symbol.bp_addr == 0) {
            continue;
        }

        symbol.hwbp = driver_.InstProcessHwBp(
            h_process,
            symbol.bp_addr,
            HW_BREAKPOINT_LEN_4,
            HW_BREAKPOINT_X);
        printf("InstProcessHwBp(%s, addr=%p) return:%p\n",
               symbol.tag,
               reinterpret_cast<void*>(symbol.bp_addr),
               reinterpret_cast<void*>(symbol.hwbp));
        fflush(stdout);
    }

    driver_.CloseHandle(h_process);
    printf("CloseHandle:%p\n", reinterpret_cast<void*>(h_process));
    fflush(stdout);

    if (!HasBreakpoint(*symbols)) {
        SetError("no hardware breakpoint installed");
        return false;
    }
    return true;
}

void KernelDriverSensorClient::SuspendReadAndUninstall(
    std::vector<AospConvertSymbol>* symbols) {
    if (!symbols) {
        return;
    }

    for (AospConvertSymbol& symbol : *symbols) {
        if (symbol.hwbp == 0) {
            continue;
        }

        BOOL suspended = driver_.SuspendProcessHwBp(symbol.hwbp);
        printf("SuspendProcessHwBp(%s, %p) return:%d\n",
               symbol.tag,
               reinterpret_cast<void*>(symbol.hwbp),
               suspended);

        uint64_t hit_total_count = 0;
        std::vector<HW_HIT_ITEM> hits;
        BOOL read = driver_.ReadHwBpInfo(symbol.hwbp, hit_total_count, hits);
        printf("ReadHwBpInfo(%s, %p) return:%d, hit_total_count:%llu, save_hit_item_count:%llu\n",
               symbol.tag,
               reinterpret_cast<void*>(symbol.hwbp),
               read,
               static_cast<unsigned long long>(hit_total_count),
               static_cast<unsigned long long>(hits.size()));
        PrintHwHitSummary(hits);
        fflush(stdout);
    }

    for (AospConvertSymbol& symbol : *symbols) {
        if (symbol.hwbp == 0) {
            continue;
        }

        driver_.UninstProcessHwBp(symbol.hwbp);
        printf("UninstProcessHwBp(%s, %p)\n",
               symbol.tag,
               reinterpret_cast<void*>(symbol.hwbp));
        fflush(stdout);
        symbol.hwbp = 0;
    }
}

bool KernelDriverSensorClient::HasBreakpoint(
    const std::vector<AospConvertSymbol>& symbols) {
    for (const AospConvertSymbol& symbol : symbols) {
        if (symbol.hwbp != 0) {
            return true;
        }
    }
    return false;
}

void KernelDriverSensorClient::SetError(const char* fmt, ...) {
    char buffer[512] = {};
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    last_error_ = buffer;
}

std::string KernelDriverSensorClient::TimestampToDatetime(uint64_t timestamp) {
    time_t t = static_cast<time_t>(timestamp);
    tm* tm_info = localtime(&t);
    if (!tm_info) {
        return "unknown";
    }

    char buffer[64] = {};
    strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", tm_info);
    return buffer;
}

void KernelDriverSensorClient::PrintHwHitSummary(const std::vector<HW_HIT_ITEM>& hits) {
    size_t count = hits.size();
    size_t print_count = count < KernelDriverClientParams::kMaxPrintHits
        ? count
        : KernelDriverClientParams::kMaxPrintHits;
    for (size_t i = 0; i < print_count; ++i) {
        const HW_HIT_ITEM& hit = hits[i];
        printf("  hit[%zu] time:%s, tid:%llu, hit_addr:%p, pc:%p, lr:%p\n",
               i,
               TimestampToDatetime(hit.hit_time).c_str(),
               static_cast<unsigned long long>(hit.task_id),
               reinterpret_cast<void*>(hit.hit_addr),
               reinterpret_cast<void*>(hit.regs_info.pc),
               reinterpret_cast<void*>(hit.regs_info.regs[30]));
    }

    if (count > print_count) {
        printf("  ... skip %zu more saved hit items\n", count - print_count);
    }
}
