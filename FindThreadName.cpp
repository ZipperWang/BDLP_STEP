//
// Created by zipperwang on 2026/2/23.
//

// FindName.cpp
// 列出指定进程 PID 的所有线程（TID、线程名、状态、是否为主线程）
// 适用于 Linux / Android（/proc 可用即可）
//
// 用法：
//   ./FindName 1234
//   ./FindName            // 不带参数：默认列出当前进程的线程
//
// 编译：
//   g++ -O2 -std=c++17 FindName.cpp -o FindName
// Android NDK(示例)：
//   $NDK/toolchains/llvm/prebuilt/linux-x86_64/bin/aarch64-linux-android29-clang++ -O2 -std=c++17 FindName.cpp -o FindName
//
// 说明：
// - TID == PID 的那条通常是主线程
// - 线程名来自 /proc/<pid>/task/<tid>/comm

#include <cerrno>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <algorithm>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <dirent.h>
#include <fcntl.h>
#include <sys/types.h>
#include <unistd.h>

#include <sys/uio.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <stdint.h>
#include <stdio.h>

#include "HwBreakpointMgr4.h"

ssize_t read_remote(pid_t pid, uintptr_t remote_addr, void* buf, size_t len) {
    struct iovec local[1];
    struct iovec remote[1];

    local[0].iov_base  = buf;
    local[0].iov_len   = len;

    remote[0].iov_base = (void*)remote_addr;
    remote[0].iov_len  = len;

    // flags 必须为 0
    return process_vm_readv(pid, local, 1, remote, 1, 0);
}

uintptr_t get_module_base(const char *Module_name, int pid) {
    long addr = 0;
    char filename[32];
    char line[1024];

    snprintf(filename, sizeof(filename), "/proc/%d/maps", pid);
    if (FILE *fp = fopen(filename, "r"); fp != nullptr) {
        while (fgets(line, sizeof(line), fp)) {
            if (strstr(line, Module_name)) {
                sscanf(line,"%lx-%*lx",&addr);
                break;
            }
        }
        fclose(fp);
    }
    return addr;
}


#define SYSTEM_SERVER_NAME "com.tencent.tmgp.pubgmhd"

static bool is_number_str(const char* s) {
    if (!s || !*s) return false;
    for (const char* p = s; *p; ++p) {
        if (!std::isdigit(static_cast<unsigned char>(*p))) return false;
    }
    return true;
}

static std::optional<std::string> read_first_line(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return std::nullopt;
    std::string line;
    std::getline(ifs, line);
    return line;
}

static std::optional<std::string> read_whole_file(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) return std::nullopt;
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

// 从 /proc/<pid>/task/<tid>/status 提取: Name, State, Tgid/Pid, ...
struct ThreadInfo {
    int pid = -1;   // 目标进程 PID
    int tid = -1;   // 线程 ID
    std::string name;
    std::string state;   // 例如 "R (running)" / "S (sleeping)"
};

static std::optional<ThreadInfo> read_thread_info(int pid, int tid) {
    ThreadInfo ti;
    ti.pid = pid;
    ti.tid = tid;

    const std::string base = "/proc/" + std::to_string(pid) + "/task/" + std::to_string(tid);

    // comm: 线程名（通常 <= 15 字符）
    if (auto comm = read_first_line(base + "/comm"); comm) {
        ti.name = *comm;
    } else {
        ti.name = "<unknown>";
    }

    // status: 线程状态等
    if (auto status = read_whole_file(base + "/status"); status) {
        // 找 "State:\tS (sleeping)" 这行
        std::istringstream iss(*status);
        std::string line;
        while (std::getline(iss, line)) {
            if (line.rfind("State:", 0) == 0) {
                // line 形如 "State:\tS (sleeping)"
                // 保留冒号后面的内容
                auto pos = line.find(':');
                if (pos != std::string::npos && pos + 1 < line.size()) {
                    std::string s = line.substr(pos + 1);
                    // trim
                    s.erase(s.begin(), std::find_if(s.begin(), s.end(),
                                                    [](unsigned char ch) { return !std::isspace(ch); }));
                    s.erase(std::find_if(s.rbegin(), s.rend(),
                                         [](unsigned char ch) { return !std::isspace(ch); }).base(),
                            s.end());
                    ti.state = s;
                }
                break;
            }
        }
        if (ti.state.empty()) ti.state = "<unknown>";
    } else {
        ti.state = "<unknown>";
    }

    return ti;
}

static std::vector<int> list_tids(int pid) {
    std::vector<int> tids;
    const std::string task_dir = "/proc/" + std::to_string(pid) + "/task";

    DIR* dir = opendir(task_dir.c_str());
    if (!dir) {
        std::cerr << "Failed to open " << task_dir << ": " << std::strerror(errno) << "\n";
        return tids;
    }

    while (dirent* ent = readdir(dir)) {
        if (ent->d_type != DT_DIR && ent->d_type != DT_LNK && ent->d_type != DT_UNKNOWN) continue;
        if (!is_number_str(ent->d_name)) continue;
        int tid = std::atoi(ent->d_name);
        if (tid > 0) tids.push_back(tid);
    }
    closedir(dir);

    std::sort(tids.begin(), tids.end());
    return tids;
}

static void print_threads(int pid) {
    auto tids = list_tids(pid);
    if (tids.empty()) {
        std::cerr << "No threads found (or cannot access) for pid=" << pid << "\n";
        return;
    }

    std::cout << "PID: " << pid << "\n";
    std::cout << "Threads: " << tids.size() << "\n\n";

    std::cout << "  TID        MAIN  STATE                 NAME\n";
    std::cout << "----------------------------------------------------------\n";

    for (int tid : tids) {
        auto info = read_thread_info(pid, tid);
        if (!info) continue;

        const bool is_main = (tid == pid);
        // 对齐输出
        std::cout << "  " << std::setw(10) << tid
                  << "  " << std::setw(4) << (is_main ? "YES" : "NO")
                  << "  " << std::setw(20) << info->state
                  << "  " << info->name
                  << "\n";
    }
}
int getPID(const char* PackageName)
{
    int pid = 0;
    char cmd[0x100] = "pidof ";
    strcat(cmd, PackageName);
    FILE *fp = popen(cmd, "r");
    fscanf(fp,"%d", &pid);
    pclose(fp);

    return pid;
}
int main(int argc, char** argv) {
    int pid = getPID(SYSTEM_SERVER_NAME);
    std::cout << "PID: " << pid << "\n";

    uintptr_t base = get_module_base("libUE4.so", pid);
    std::cout << std::hex << std::showbase;
    std::cout << "[DBG] libUE4.so base = " << base << "\n";

    uintptr_t uWorld = 0;
    ssize_t n1 = read_remote(pid, base + 0x14988578, &uWorld, sizeof(uWorld));
    std::cout << "[DBG] read uWorld @ " << (base + 0x14988578)
              << " -> " << uWorld << " (n=" << std::dec << n1 << ")\n";

    uintptr_t temp = 0;
    std::cout << std::hex;
    ssize_t n2 = read_remote(pid, uWorld + 0xB8, &temp, sizeof(temp));
    std::cout << "[DBG] read temp  @ " << (uWorld + 0xB8)
              << " -> " << temp << " (n=" << std::dec << n2 << ")\n";

    uintptr_t world = 0;
    std::cout << std::hex;
    ssize_t n3 = read_remote(pid, temp + 0x88, &world, sizeof(world));
    std::cout << "[DBG] read world @ " << (temp + 0x88)
              << " -> " << world << " (n=" << std::dec << n3 << ")\n";

    uintptr_t playerController = 0;
    std::cout << std::hex;
    ssize_t n4 = read_remote(pid, world + 0x30, &playerController, sizeof(playerController));
    std::cout << "[DBG] read PC    @ " << (world + 0x30)
              << " -> " << playerController << " (n=" << std::dec << n4 << ")\n";


    // 可选：顺手读一下虚表槽位 0x618（1560）
    uintptr_t selfAddr = 0;
    std::cout << std::hex;
    ssize_t n6 = read_remote(pid, playerController + 0x638, &selfAddr, sizeof(selfAddr));
    std::cout << "[DBG] vfunc[0x618] @ " << (pid + 0x638)
              << " -> " << selfAddr << " (n=" << std::dec << n6 << ")\n";

    int teamID = 0;
    read_remote(pid, selfAddr + 0xB68, &teamID, sizeof(teamID));

    std::cout << "[DBG] read team @ " << teamID;
    // 访问 /proc/<pid>/task 需要权限；Android 上跨进程通常需要 root 或同 UID
    //print_threads(pid);

    uintptr_t WeaponComponent;
    read_remote(pid, selfAddr + 0x1CF0, &WeaponComponent, sizeof(WeaponComponent));
    std::cout << "[DBG] read PC    @ " << (selfAddr + 0x1CF0)
          << " -> " << WeaponComponent << " (n=" << std::dec << n4 << ")\n";

    uintptr_t vtable;
    read_remote(pid, WeaponComponent, &vtable, sizeof(vtable));


    CHwBreakpointMgr driver;

    // 驱动默认隐蔽通信密匙
    std::string procNodeAuthKey = "dce3771681d4c7a143d5d06b7d32548e";

    // 连接驱动
    int err = driver.ConnectDriver(procNodeAuthKey.c_str());
    if (err < 0) {
        printf("Connect HWBP driver failed. error:%d\n", err);
        fflush(stdout);
        return 0;
    }

    // 获取 CPU 支持数量
    printf("Call GetNumBRPS() return:%d\n", driver.GetNumBRPS());
    printf("Call GetNumWRPS() return:%d\n", driver.GetNumWRPS());


    uint64_t hProcess = driver.OpenProcess(pid);
    printf("Call OpenProcess(worker_tid=%d) return:%p\n", pid, (void*)hProcess);
    if (!hProcess) {
        printf("[ERR] OpenProcess(worker_tid) failed\n");
        fflush(stdout);
        return 0;
    }

    uint64_t hwBpHandle;

    hwBpHandle = driver.InstProcessHwBp(
    hProcess,
    vtable,
    HW_BREAKPOINT_LEN_4,
    HW_BREAKPOINT_X
    );
    printf("Call InstProcessHwBp(tid=%d, execAddr=%p) return:%p\n",
           pid, (void*)(vtable), (void*)hwBpHandle);

    driver.CloseHandle(hProcess);
    printf("Call CloseHandle:%p\n", (void*)hProcess);
    fflush(stdout);

    if (!hwBpHandle) {
        printf("[ERR] InstProcessHwBp failed, handle=0\n");
        fflush(stdout);
        return 0;
    }

    for (int i = -25; i < 25; i++) {
        sleep(1);
    }

    BOOL bSuspend = driver.SuspendProcessHwBp(hwBpHandle);
    printf("Call SuspendProcessHwBp(%p) return:%d\n", (void*)hwBpHandle, bSuspend);

    // 读取命中信息
    uint64_t nHitTotalCount = 0;
    std::vector<HW_HIT_ITEM> vHit;
    BOOL bRead = driver.ReadHwBpInfo(hwBpHandle, nHitTotalCount, vHit);
    printf("==========================================================================\n");
    printf("Call ReadHwBpInfo(%p) return:%d, hit_total_count:%lu, save_hit_item_count:%lu\n",
           (void*)hwBpHandle, bRead, nHitTotalCount, vHit.size());

    // 删除断点
    driver.UninstProcessHwBp(hwBpHandle);
    printf("Call UninstProcessHwBp(%p)\n", (void*)hwBpHandle);

    return 0;
}