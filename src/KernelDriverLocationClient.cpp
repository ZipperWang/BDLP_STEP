#include "KernelDriverLocationClient.h"

#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <ctime>
#include <string>
#include <vector>

namespace {

struct HitThreadSummary {
    pid_t tid = -1;
    std::string name;
    uint64_t hit_total_count = 0;
};

}  // namespace

bool KernelDriverLocationClient::Connect(const std::string& auth_key) {
    int err = driver_.ConnectDriver(auth_key);
    if (err < 0) {
        SetError("ConnectDriver failed: %d", err);
        return false;
    }
    return true;
}

void KernelDriverLocationClient::PrintDriverCaps() {
    printf("GetNumBRPS=%d, GetNumWRPS=%d\n",
           driver_.GetNumBRPS(),
           driver_.GetNumWRPS());
    fflush(stdout);
}

bool KernelDriverLocationClient::SendLocation(const gnss_location_args& location) {
    if (!driver_.SendGnssLocation(location)) {
        SetError("SendGnssLocation failed");
        return false;
    }

    printf("SendGnssLocation write_mask=0x%08x flags=0x%08x elapsed_flags=0x%08x timestamp_ms=%lld elapsed_ns=%lld\n",
           location.write_mask,
           location.gnss_location_flags,
           location.elapsed_realtime_flags,
           static_cast<long long>(location.timestamp_millis),
           static_cast<long long>(location.elapsed_realtime_timestamp_ns));
    fflush(stdout);
    return true;
}

gnss_location_args KernelDriverLocationClient::MakeDefaultLocationArgs() {
    using namespace std::chrono;

    gnss_location_args args = {};
    args.write_mask = KernelDriverLocationParams::kDefaultLocationWriteMask;
    args.gnss_location_flags = KernelDriverLocationParams::kDefaultGnssLocationFlags;
    args.latitude_degrees_raw = DoubleToRawBits(KernelDriverLocationParams::kDefaultLatitudeDegrees);
    args.longitude_degrees_raw = DoubleToRawBits(KernelDriverLocationParams::kDefaultLongitudeDegrees);
    args.altitude_meters_raw = DoubleToRawBits(KernelDriverLocationParams::kDefaultAltitudeMeters);
    args.speed_meters_per_sec_raw = DoubleToRawBits(KernelDriverLocationParams::kDefaultSpeedMetersPerSec);
    args.bearing_degrees_raw = DoubleToRawBits(KernelDriverLocationParams::kDefaultBearingDegrees);
    args.horizontal_accuracy_meters_raw = DoubleToRawBits(KernelDriverLocationParams::kDefaultHorizontalAccuracyMeters);
    args.vertical_accuracy_meters_raw = DoubleToRawBits(KernelDriverLocationParams::kDefaultVerticalAccuracyMeters);
    args.speed_accuracy_meters_per_second_raw =
        DoubleToRawBits(KernelDriverLocationParams::kDefaultSpeedAccuracyMetersPerSecond);
    args.bearing_accuracy_degrees_raw = DoubleToRawBits(KernelDriverLocationParams::kDefaultBearingAccuracyDegrees);
    args.timestamp_millis = duration_cast<milliseconds>(
        system_clock::now().time_since_epoch()).count();
    args.elapsed_realtime_flags = KernelDriverLocationParams::kDefaultElapsedRealtimeFlags;
    args.elapsed_realtime_timestamp_ns = duration_cast<nanoseconds>(
        steady_clock::now().time_since_epoch()).count();
    args.elapsed_realtime_time_uncertainty_ns_raw =
        DoubleToRawBits(KernelDriverLocationParams::kDefaultElapsedRealtimeUncertaintyNs);
    return args;
}

bool KernelDriverLocationClient::InstallBreakpoints(
    uint64_t breakpoint_addr,
    std::vector<AospLocationThreadTarget>* threads) {
    if (breakpoint_addr == 0 || !threads) {
        SetError("InstallBreakpoints got invalid argument");
        return false;
    }

    size_t installed = 0;
    for (AospLocationThreadTarget& thread : *threads) {
        if (thread.tid <= 0) {
            continue;
        }

        uint64_t h_process = driver_.OpenProcess(thread.tid);
        printf("OpenProcess(tid=%d, name=%s) return:%p\n",
               thread.tid,
               thread.name.c_str(),
               reinterpret_cast<void*>(h_process));
        fflush(stdout);
        if (!h_process) {
            continue;
        }

        thread.hwbp = driver_.InstProcessHwBpDumpUserArg(
            h_process,
            breakpoint_addr,
            AospLocationHookParams::kLocationArgRegisterIndex,
            AospLocationHookParams::kLocationDumpBytes);

        printf("InstProcessHwBpDumpUserArg(tid=%d, x%u, %u bytes, addr=%p) return:%p\n",
               thread.tid,
               AospLocationHookParams::kLocationArgRegisterIndex,
               AospLocationHookParams::kLocationDumpBytes,
               reinterpret_cast<void*>(breakpoint_addr),
               reinterpret_cast<void*>(thread.hwbp));
        fflush(stdout);

        driver_.CloseHandle(h_process);
        if (thread.hwbp != 0) {
            ++installed;
        }
    }

    if (installed == 0) {
        SetError("no GNSS breakpoint installed");
        return false;
    }

    printf("Installed %zu GNSS location breakpoints\n", installed);
    fflush(stdout);
    return true;
}

void KernelDriverLocationClient::SuspendReadAndUninstall(
    std::vector<AospLocationThreadTarget>* threads) {
    if (!threads) {
        return;
    }

    std::vector<HitThreadSummary> hit_threads;

    for (AospLocationThreadTarget& thread : *threads) {
        if (thread.hwbp == 0) {
            continue;
        }

        BOOL suspended = driver_.SuspendProcessHwBp(thread.hwbp);
        printf("SuspendProcessHwBp(tid=%d, %p) return:%d\n",
               thread.tid,
               reinterpret_cast<void*>(thread.hwbp),
               suspended);

        uint64_t hit_total_count = 0;
        std::vector<HW_HIT_ITEM> hits;
        BOOL read = driver_.ReadHwBpInfo(thread.hwbp, hit_total_count, hits);
        printf("ReadHwBpInfo(tid=%d, %p) return:%d, hit_total_count:%llu, save_hit_item_count:%llu\n",
               thread.tid,
               reinterpret_cast<void*>(thread.hwbp),
               read,
               static_cast<unsigned long long>(hit_total_count),
               static_cast<unsigned long long>(hits.size()));
        if (read && hit_total_count > 0) {
            hit_threads.push_back({thread.tid, thread.name, hit_total_count});
            printf("[HIT_THREAD] name=%s tid=%d hit_total_count=%llu\n",
                   thread.name.c_str(),
                   thread.tid,
                   static_cast<unsigned long long>(hit_total_count));
        }
        PrintHwHitSummary(hits);
        fflush(stdout);
    }

    printf("[HIT_THREAD_SUMMARY] count=%zu\n", hit_threads.size());
    for (const HitThreadSummary& item : hit_threads) {
        printf("[HIT_THREAD_SUMMARY] name=%s tid=%d hit_total_count=%llu\n",
               item.name.c_str(),
               item.tid,
               static_cast<unsigned long long>(item.hit_total_count));
    }
    if (hit_threads.empty()) {
        printf("[HIT_THREAD_SUMMARY] no thread hit the target during wait window\n");
    }
    fflush(stdout);

    for (AospLocationThreadTarget& thread : *threads) {
        if (thread.hwbp == 0) {
            continue;
        }

        driver_.UninstProcessHwBp(thread.hwbp);
        printf("UninstProcessHwBp(tid=%d, %p)\n",
               thread.tid,
               reinterpret_cast<void*>(thread.hwbp));
        fflush(stdout);
        thread.hwbp = 0;
    }
}

void KernelDriverLocationClient::SetError(const char* fmt, ...) {
    char buffer[512] = {};
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    last_error_ = buffer;
}

std::string KernelDriverLocationClient::TimestampToDatetime(uint64_t timestamp) {
    time_t t = static_cast<time_t>(timestamp);
    tm* tm_info = localtime(&t);
    if (!tm_info) {
        return "unknown";
    }

    char buffer[64] = {};
    strftime(buffer, sizeof(buffer), "%Y-%m-%d %H:%M:%S", tm_info);
    return buffer;
}

void KernelDriverLocationClient::PrintHwHitSummary(const std::vector<HW_HIT_ITEM>& hits) {
    size_t count = hits.size();
    size_t print_count = count < KernelDriverLocationParams::kMaxPrintHits
        ? count
        : KernelDriverLocationParams::kMaxPrintHits;
    for (size_t i = 0; i < print_count; ++i) {
        const HW_HIT_ITEM& hit = hits[i];
        printf("  hit[%zu] time:%s, tid:%llu, hit_addr:%p, pc:%p, lr:%p, x0:%p, x1:%p\n",
               i,
               TimestampToDatetime(hit.hit_time).c_str(),
               static_cast<unsigned long long>(hit.task_id),
               reinterpret_cast<void*>(hit.hit_addr),
               reinterpret_cast<void*>(hit.regs_info.pc),
               reinterpret_cast<void*>(hit.regs_info.regs[30]),
               reinterpret_cast<void*>(hit.regs_info.regs[0]),
               reinterpret_cast<void*>(hit.regs_info.regs[1]));
    }

    if (count > print_count) {
        printf("  ... skip %zu more saved hit items\n", count - print_count);
    }
}
