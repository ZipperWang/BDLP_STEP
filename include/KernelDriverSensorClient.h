#ifndef KERNEL_DRIVER_SENSOR_CLIENT_H_
#define KERNEL_DRIVER_SENSOR_CLIENT_H_

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include <sys/types.h>

#include "AospSensorHookResolver.h"
#include "HwBreakpointMgr4.h"
#include "SensorDataSimulator.h"

struct KernelDriverClientParams {
    inline static constexpr const char* kLogTag = "testStep";  // 用户态日志前缀，便于过滤当前工具输出。
    inline static constexpr const char* kDefaultAuthKey = "dce3771681d4c7a143d5d06b7d32548e";  // 内核 proc 隐蔽节点连接密钥。
    inline static constexpr size_t kMaxPrintHits = 5;  // 结束时最多打印的硬件断点命中明细数量。
};

class KernelDriverSensorClient {
public:
    bool Connect(const std::string& auth_key);
    void PrintDriverCaps();
    bool SendFrame(const SensorFrame& frame);
    bool InstallBreakpoints(pid_t sensor_tid, std::vector<AospConvertSymbol>* symbols);
    void SuspendReadAndUninstall(std::vector<AospConvertSymbol>* symbols);

    const std::string& last_error() const { return last_error_; }

private:
    static bool HasBreakpoint(const std::vector<AospConvertSymbol>& symbols);
    void SetError(const char* fmt, ...);
    static std::string TimestampToDatetime(uint64_t timestamp);
    static void PrintHwHitSummary(const std::vector<HW_HIT_ITEM>& hits);

    CHwBreakpointMgr driver_;
    std::string last_error_;
};

#endif  // KERNEL_DRIVER_SENSOR_CLIENT_H_
