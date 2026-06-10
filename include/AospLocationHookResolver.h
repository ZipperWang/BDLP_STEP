#ifndef AOSP_LOCATION_HOOK_RESOLVER_H_
#define AOSP_LOCATION_HOOK_RESOLVER_H_

#include <cstdint>
#include <string>
#include <vector>

#include <sys/types.h>

struct AospLocationHookParams {
    inline static constexpr const char* kSystemServerName = "system_server";  // GNSS service runs inside this process.
    inline static constexpr const char* kBinderThreadPrefix = "binder:";  // system_server Binder 线程名前缀，完整匹配为 binder:<pid>_。
    inline static constexpr const char* kGnssCoreLibName = "libservices.core-gnss.so";  // maps 中要查找的 GNSS so 名称。
    inline static constexpr const char* kGnssCoreLibPath = "/system/lib64/libservices.core-gnss.so";  // 设备上的 GNSS so 路径。
    inline static constexpr const char* kGnssLocationCbSymbol =
        "_ZN7android4gnss16GnssCallbackAidl14gnssLocationCbERKNS_8hardware4gnss12GnssLocationE";  // 目标 C++ 成员函数符号名。
    inline static constexpr uint64_t kGnssLocationCbFileOffset = 0x427d0;  // 目标符号在 so 内的文件偏移。
    inline static constexpr unsigned int kLocationArgRegisterIndex = 1;  // 成员函数 x0=this，x1 才是 GnssLocation const&。
    inline static constexpr unsigned int kLocationDumpBytes = 128;  // 命中时从 x1 指向的用户地址打印的字节数。
    inline static constexpr unsigned int kDefaultWaitSec = 120;  // testLocation 默认等待 GNSS 回调命中的秒数。
};

struct AospLocationThreadTarget {
    pid_t tid = -1;
    std::string name;
    uint64_t hwbp = 0;
};

class AospLocationHookResolver {
public:
    bool Resolve();

    pid_t system_server_pid() const { return system_server_pid_; }
    unsigned long gnss_base() const { return gnss_base_; }
    uint64_t breakpoint_addr() const { return breakpoint_addr_; }
    const std::string& last_error() const { return last_error_; }

    std::vector<AospLocationThreadTarget>& threads() { return threads_; }
    const std::vector<AospLocationThreadTarget>& threads() const { return threads_; }

private:
    void SetError(const char* fmt, ...);

    static bool IsNumberName(const char* name);
    pid_t FindSystemServerPid();
    bool GetModuleBase(pid_t pid, const char* module_name, unsigned long* base_addr);
    bool EnumerateThreads(pid_t pid);

    pid_t system_server_pid_ = -1;
    unsigned long gnss_base_ = 0;
    uint64_t breakpoint_addr_ = 0;
    std::vector<AospLocationThreadTarget> threads_;
    std::string last_error_;
};

#endif  // AOSP_LOCATION_HOOK_RESOLVER_H_
