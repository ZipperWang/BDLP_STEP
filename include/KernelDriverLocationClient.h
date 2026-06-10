#ifndef KERNEL_DRIVER_LOCATION_CLIENT_H_
#define KERNEL_DRIVER_LOCATION_CLIENT_H_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "AospLocationHookResolver.h"
#include "HwBreakpointMgr4.h"

struct KernelDriverLocationParams {
    inline static constexpr const char* kLogTag = "testLocation";  // 用户态日志前缀，便于过滤当前测试输出。
    inline static constexpr const char* kDefaultAuthKey = "dce3771681d4c7a143d5d06b7d32548e";  // 内核 proc 隐蔽节点连接密钥。
    inline static constexpr size_t kMaxPrintHits = 5;  // 结束时每个断点最多打印的命中摘要数量。
    inline static constexpr uint32_t kDefaultLocationWriteMask = GNSS_LOCATION_WRITE_ALL_SAFE;  // 默认写全部非 vptr GNSS 字段，避免破坏虚表指针。
    inline static constexpr uint32_t kDefaultGnssLocationFlags = 0x000000ff;  // lat/lon、alt、speed、bearing 和各 accuracy 标志全部置位。
    inline static constexpr uint32_t kDefaultElapsedRealtimeFlags = 0x00000003;  // elapsedRealtime timestampNs 和 uncertaintyNs 标志置位。
    inline static constexpr double kDefaultLatitudeDegrees = 22.543096;  // 默认纬度，调试时按需改这里。
    inline static constexpr double kDefaultLongitudeDegrees = 114.514000;  // 默认经度，调试时按需改这里。
    inline static constexpr double kDefaultAltitudeMeters = 30.0;  // 默认海拔，单位 meter。
    inline static constexpr double kDefaultSpeedMetersPerSec = 1.2;  // 默认速度，单位 m/s。
    inline static constexpr double kDefaultBearingDegrees = 90.0;  // 默认航向角，单位 degree。
    inline static constexpr double kDefaultHorizontalAccuracyMeters = 3.0;  // 默认水平精度，单位 meter。
    inline static constexpr double kDefaultVerticalAccuracyMeters = 5.0;  // 默认垂直精度，单位 meter。
    inline static constexpr double kDefaultSpeedAccuracyMetersPerSecond = 0.2;  // 默认速度精度，单位 m/s。
    inline static constexpr double kDefaultBearingAccuracyDegrees = 1.0;  // 默认航向精度，单位 degree。
    inline static constexpr double kDefaultElapsedRealtimeUncertaintyNs = 1000.0;  // 默认 elapsedRealtime 不确定度，单位 ns。
};

class KernelDriverLocationClient {
public:
    bool Connect(const std::string& auth_key);
    void PrintDriverCaps();
    bool SendLocation(const gnss_location_args& location);
    static gnss_location_args MakeDefaultLocationArgs();
    bool InstallBreakpoints(uint64_t breakpoint_addr,
                            std::vector<AospLocationThreadTarget>* threads);
    void SuspendReadAndUninstall(std::vector<AospLocationThreadTarget>* threads);

    const std::string& last_error() const { return last_error_; }

private:
    void SetError(const char* fmt, ...);
    static std::string TimestampToDatetime(uint64_t timestamp);
    static void PrintHwHitSummary(const std::vector<HW_HIT_ITEM>& hits);

    CHwBreakpointMgr driver_;
    std::string last_error_;
};

#endif  // KERNEL_DRIVER_LOCATION_CLIENT_H_
