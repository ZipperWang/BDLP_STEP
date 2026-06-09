#ifndef AOSP_SENSOR_HOOK_RESOLVER_H_
#define AOSP_SENSOR_HOOK_RESOLVER_H_

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

#include <sys/types.h>

struct AospSensorHookParams {
    inline static constexpr const char* kSystemServerName = "system_server";  // AOSP 传感器服务所在进程名。
    inline static constexpr const char* kSensorServiceThread = "SensorService";  // 需要安装硬件断点的目标线程名关键字。
    inline static constexpr const char* kSensorServiceLibName = "libsensorservice.so";  // system_server maps 中要查找的模块名。
    inline static constexpr const char* kSensorServiceLibPath = "/system/lib64/libsensorservice.so";  // 设备上用于解析符号的 so 路径。

    inline static constexpr const char* kConvertV1 =
        "_ZN7android8hardware7sensors4V1_014implementation20convertToSensorEventERKNS2_5EventEP15sensors_event_t";  // HIDL V1 convertToSensorEvent 符号。
    inline static constexpr const char* kConvertV2 =
        "_ZN7android8hardware7sensors14implementation20convertToSensorEventERKN4aidl7android8hardware7sensors5EventEP15sensors_event_t";  // AIDL V2 convertToSensorEvent 符号。
};

struct AospConvertSymbol {
    const char* tag = nullptr;
    const char* name = nullptr;
    unsigned long vaddr = 0;
    unsigned long file_offset = 0;
    uint64_t bp_addr = 0;
    uint64_t hwbp = 0;
};

class AospSensorHookResolver {
public:
    bool Resolve();

    pid_t system_server_pid() const { return system_server_pid_; }
    pid_t sensor_tid() const { return sensor_tid_; }
    unsigned long sensor_base() const { return sensor_base_; }
    const std::string& last_error() const { return last_error_; }

    std::vector<AospConvertSymbol>& symbols() { return symbols_; }
    const std::vector<AospConvertSymbol>& symbols() const { return symbols_; }

private:
    void SetError(const char* fmt, ...);

    static bool IsNumberName(const char* name);
    static unsigned long DjbHash(const char* name, size_t len);
    static unsigned int ElfHashVariant(const char* name, size_t len);

    pid_t FindSystemServerPid();
    pid_t FindThreadByName(pid_t pid, const char* thread_name);
    bool GetModuleBase(pid_t pid, const char* module_name, unsigned long* base_addr);
    bool ResolveConvertSymbols();
    unsigned long VaddrToFileOffset(const char* so_path, unsigned long vaddr);

    pid_t system_server_pid_ = -1;
    pid_t sensor_tid_ = -1;
    unsigned long sensor_base_ = 0;
    std::vector<AospConvertSymbol> symbols_;
    std::string last_error_;
};

#endif  // AOSP_SENSOR_HOOK_RESOLVER_H_
