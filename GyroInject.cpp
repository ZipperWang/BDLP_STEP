/**
 * gyro_inject.cpp - 陀螺仪注入模块
 *
 * 使用 ELF 符号查找 + Hook 实现陀螺仪数据修改
 * 目标函数: convertToSensorEvent (V1/V2 两个版本)
 */

#include <thread>
#include <dlfcn.h>
#include <unistd.h>
#include <android/log.h>
#include <fcntl.h>
#include <elf.h>

#include "ELFTools.h"
#include "GyroInject.h"

#include <iostream>

#include "HwBreakpointMgr4.h"

// 获取当前时间字符串
static const char* get_current_time() {
    static char buffer[64];
    time_t now = time(nullptr);
    tm* tm_info = localtime(&now);
    strftime(buffer, sizeof(buffer), "%H:%M:%S", tm_info);
    return buffer;
}

static inline uint32_t f2u(float f) {
    return std::bit_cast<uint32_t>(f);
}


/**
 * 查找 SystemServer 进程中 SensorService 线程的 TID
 * @param systemServerPid SystemServer 的 PID（如 2547）
 * @return 找到的 SensorService 线程 TID，未找到返回 -1
 */
pid_t FindSensorServiceTid(pid_t systemServerPid) {
    char taskPath[256];
    char commPath[256];
    char threadName[64];
    DIR *dir;
    struct dirent *entry;

    snprintf(taskPath, sizeof(taskPath), "/proc/%d/task/", systemServerPid);

    dir = opendir(taskPath);
    if (dir == NULL) {
        return -1;
    }

    while ((entry = readdir(dir)) != NULL) {
        // 跳过 . 和 ..
        if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0)
            continue;

        // 验证目录名是否为数字（TID）
        int isDigit = 1;
        for (int i = 0; entry->d_name[i] != '\0'; i++) {
            if (!isdigit((unsigned char)entry->d_name[i])) {
                isDigit = 0;
                break;
            }
        }
        if (!isDigit) continue;

        // 读取 /proc/[pid]/task/[tid]/comm
        snprintf(commPath, sizeof(commPath), "%s%s/comm", taskPath, entry->d_name);

        FILE *fp = fopen(commPath, "r");
        if (fp == NULL) continue;

        if (fgets(threadName, sizeof(threadName), fp) != NULL) {
            // 去掉换行符
            size_t len = strlen(threadName);
            if (len > 0 && threadName[len - 1] == '\n') {
                threadName[len - 1] = '\0';
            }

            // 检查线程名是否包含 "SensorService"
            if (strstr(threadName, "SensorService") != NULL) {
                pid_t tid = atoi(entry->d_name);
                fclose(fp);
                closedir(dir);
                return tid;
            }
        }
        fclose(fp);
    }

    closedir(dir);
    return -1;  // 未找到
}


#define LOG_TAG "GyroInject"
#define LOGI(...) do { \
printf("[%s I/%s] ", get_current_time(), LOG_TAG); \
printf(__VA_ARGS__); \
printf("\n"); \
fflush(stdout); \
} while(0)

#define LOGE(...) do { \
fprintf(stderr, "[%s E/%s] ", get_current_time(), LOG_TAG); \
fprintf(stderr, __VA_ARGS__); \
fprintf(stderr, "\n"); \
fflush(stderr); \
} while(0)

#define LOGD(...) do { \
printf("[%s D/%s] ", get_current_time(), LOG_TAG); \
printf(__VA_ARGS__); \
printf("\n"); \
fflush(stdout); \
} while(0)

#define LOGW(...) do { \
fprintf(stderr, "[%s W/%s] ", get_current_time(), LOG_TAG); \
fprintf(stderr, __VA_ARGS__); \
fprintf(stderr, "\n"); \
fflush(stderr); \
} while(0)

// Hook 相关
static unsigned long g_target_func_addr_v1 = 0;
static unsigned long g_target_func_addr_v2 = 0;

// ============================================================
// 将 ELF 虚拟地址转换为文件偏移
// uprobe_register 需要的是文件内偏移，而非 ELF 虚拟地址
// file_offset = vaddr - phdr.p_vaddr + phdr.p_offset
// ============================================================
static unsigned long vaddr_to_file_offset(const char* so_path, unsigned long vaddr) {
    int fd = open(so_path, O_RDONLY);
    if (fd < 0) {
        LOGE("[-] Failed to open %s for offset conversion", so_path);
        return 0;
    }

    Elf64_Ehdr ehdr;
    if (read(fd, &ehdr, sizeof(ehdr)) != sizeof(ehdr)) {
        LOGE("[-] Failed to read ELF header");
        close(fd);
        return 0;
    }

    // 验证 ELF magic
    if (memcmp(ehdr.e_ident, ELFMAG, SELFMAG) != 0) {
        LOGE("[-] Not a valid ELF file");
        close(fd);
        return 0;
    }

    lseek(fd, ehdr.e_phoff, SEEK_SET);
    for (int i = 0; i < ehdr.e_phnum; i++) {
        Elf64_Phdr phdr;
        if (read(fd, &phdr, sizeof(phdr)) != sizeof(phdr)) {
            LOGE("[-] Failed to read program header %d", i);
            break;
        }

        // 找到包含该虚拟地址的 PT_LOAD 段
        if (phdr.p_type == PT_LOAD &&
            vaddr >= phdr.p_vaddr &&
            vaddr < phdr.p_vaddr + phdr.p_memsz) {
            unsigned long file_offset = vaddr - phdr.p_vaddr + phdr.p_offset;
            LOGI("[+] vaddr 0x%lx -> file_offset 0x%lx (segment: p_vaddr=0x%lx, p_offset=0x%lx)",
                 vaddr, file_offset, (unsigned long)phdr.p_vaddr, (unsigned long)phdr.p_offset);
            close(fd);
            return file_offset;
        }
    }

    LOGE("[-] No PT_LOAD segment found for vaddr 0x%lx", vaddr);
    close(fd);
    return 0;
}

// ============================================================
// 主线程 - Hook 安装
// ============================================================
bool GyroInject::initHook() {
    LOGI("[+] Initializing sensor hook system");

    ElfModuleInfo module_info = {};

    // 加载 libsensorservice.so
    if (load_elf_library(&module_info, "/system/lib64/libsensorservice.so",
                         strlen("/system/lib64/libsensorservice.so")) != 0) {
        LOGE("[-] Failed to load libsensorservice.so");
        return false;
    }
    LOGI("[+] Module size: 0x%zx bytes", module_info.module_size);

    // V1 函数符号 (Android 9-13, HAL)
    const char* func_name_v1 = "_ZN7android8hardware7sensors4V1_014implementation20convertToSensorEventERKNS2_5EventEP15sensors_event_t";

    // V2 函数符号 (Android 14+, AIDL)
    const char* func_name_v2 = "_ZN7android8hardware7sensors14implementation20convertToSensorEventERKN4aidl7android8hardware7sensors5EventEP15sensors_event_t";

    size_t func_len_v1 = strlen(func_name_v1);
    size_t func_len_v2 = strlen(func_name_v2);

    // 计算 V1 哈希值
    unsigned long hash1_v1 = 5381;
    for (size_t i = 0; i < func_len_v1; i++) {
        hash1_v1 = ((hash1_v1 << 5) + hash1_v1) + func_name_v1[i];
    }
    unsigned int hash2_v1 = 0;
    for (size_t i = 0; i < func_len_v1; i++) {
        hash2_v1 = ((unsigned int)(func_name_v1[i] + 16 * hash2_v1) >> 24) & 0xF0 ^
                   (func_name_v1[i] + 16 * hash2_v1) & 0xFFFFFFF;
    }

    LOGI("[+] V1 hashes: hash1=0x%lx, hash2=0x%x", hash1_v1, hash2_v1);

    // 查找 V1 函数
    g_target_func_addr_v1 = find_library_symbol(&module_info, func_name_v1, func_len_v1, hash1_v1, hash2_v1);
    if (g_target_func_addr_v1 != 0) {
        LOGI("[+] V1 function offset: 0x%lx", g_target_func_addr_v1);
    }

    // 计算 V2 哈希值
    unsigned long hash1_v2 = 5381;
    for (size_t i = 0; i < func_len_v2; i++) {
        hash1_v2 = ((hash1_v2 << 5) + hash1_v2) + func_name_v2[i];
    }
    unsigned int hash2_v2 = 0;
    for (size_t i = 0; i < func_len_v2; i++) {
        hash2_v2 = ((unsigned int)(func_name_v2[i] + 16 * hash2_v2) >> 24) & 0xF0 ^
                   (func_name_v2[i] + 16 * hash2_v2) & 0xFFFFFFF;
    }

    LOGI("[+] V2 hashes: hash1=0x%lx, hash2=0x%x", hash1_v2, hash2_v2);

    // 查找 V2 函数
    g_target_func_addr_v2 = find_library_symbol(&module_info, func_name_v2, func_len_v2, hash1_v2, hash2_v2);
    if (g_target_func_addr_v2 != 0) {
        LOGI("[+] V2 function offset: 0x%lx", g_target_func_addr_v2);
    }

    // 释放 ELF 模块资源
    free_elf_module(&module_info);

    // 检查是否找到至少一个函数
    if (g_target_func_addr_v1 == 0 && g_target_func_addr_v2 == 0) {
        LOGE("[-] Failed to find any target function!");
        return false;
    }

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
    int system_server_pid = get_system_server_pid();
    int worker_tid = FindSensorServiceTid(system_server_pid);
    uint64_t baseAddr;
    get_sensorservice_base(&baseAddr);

    uint64_t hProcess = driver.OpenProcess(worker_tid);
    printf("Call OpenProcess(worker_tid=%d) return:%p\n", worker_tid, (void*)hProcess);
    if (!hProcess) {
        printf("[ERR] OpenProcess(worker_tid) failed\n");
        fflush(stdout);
        return 0;
    }

    uint64_t hwBpHandle;


    LOGI("[+] Final addresses - V1: 0x%lx, V2: 0x%lx", g_target_func_addr_v1, g_target_func_addr_v2);

    if (g_target_func_addr_v1 != 0) {
        unsigned long file_offset_v1 = vaddr_to_file_offset("/system/lib64/libsensorservice.so", g_target_func_addr_v1);
        if (file_offset_v1 == 0) {
            LOGE("[-] Failed to convert V1 vaddr 0x%lx to file offset", g_target_func_addr_v1);
        } else {
            LOGI("[+] Setting hook for V1 function: vaddr=0x%lx -> file_offset=0x%lx", g_target_func_addr_v1, file_offset_v1);
            // KernelHack::gyro_memory_args gyroArgs = {
            //     .gyro_func_addr = file_offset_v1,
            //     .type_offset = 12,
            //     .gyro_x_offset = 16,
            //     .gyro_y_offset = 20,
            //     .event_size = get_event_size()
            // };
            // int hook_result = KernelHack::driver->init_gyro(gyroArgs);
            // if (hook_result != 0) {
            //     LOGE("[-] Failed to hook V1 function: %d", hook_result);
            // } else {
            //     LOGI("[+] Successfully hooked V1 function");
            // }

            hwBpHandle = driver.InstProcessHwBp(
                hProcess,
                baseAddr + file_offset_v1,
                HW_BREAKPOINT_LEN_4,
                HW_BREAKPOINT_X
                );
            printf("Call InstProcessHwBp(tid=%d, execAddr=%p) return:%p\n",
                   worker_tid, (void*)(baseAddr + file_offset_v1), (void*)hwBpHandle);
        }
    }

    if (g_target_func_addr_v2 != 0) {
        unsigned long file_offset_v2 = vaddr_to_file_offset("/system/lib64/libsensorservice.so", g_target_func_addr_v2);
        if (file_offset_v2 == 0) {
            LOGE("[-] Failed to convert V2 vaddr 0x%lx to file offset", g_target_func_addr_v2);
        } else {
            LOGI("[+] Setting hook for V2 function: vaddr=0x%lx -> file_offset=0x%lx", g_target_func_addr_v2, file_offset_v2);
            // KernelHack::gyro_memory_args gyroArgs = {
            //     .gyro_func_addr = file_offset_v2,
            //     .type_offset = 12,
            //     .gyro_x_offset = 24,
            //     .gyro_y_offset = 28,
            //     .event_size = get_event_size()
            // };
            // int hook_result = KernelHack::driver->init_gyro(gyroArgs);
            // if (hook_result != 0) {
            //     LOGE("[-] Failed to hook V2 function: %d", hook_result);
            //     return false;
            // }
            hwBpHandle = driver.InstProcessHwBp(
                hProcess,
                baseAddr + file_offset_v2,
                HW_BREAKPOINT_LEN_4,
                HW_BREAKPOINT_X
                );
            printf("Call InstProcessHwBp(tid=%d, execAddr=%p) return:%p\n",
                   worker_tid, (void*)(baseAddr + file_offset_v2), (void*)hwBpHandle);
            LOGI("[+] Successfully hooked V2 function");
        }
    }


    driver.CloseHandle(hProcess);
    printf("Call CloseHandle:%p\n", (void*)hProcess);
    fflush(stdout);

    if (!hwBpHandle) {
        printf("[ERR] InstProcessHwBp failed, handle=0\n");
        fflush(stdout);
        return 0;
    }

    // 等待命中积累
    printf("==========================================================================\n");
    for (int i = -25; i < 25; i++) {
        float x = 0.1f * i;        // 让 x 随 i 线性变化
        float y = 10.0f + 0.2f*i*(-1);  // y 也变化（随你改）
        driver.SendGyro(x, y, 0.0f);
        sleep(1);
    }

    // 暂停断点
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

    
    return true;
}

/**
 * 获取SystemServer进程PID
 * 遍历/proc目录，匹配进程名
 *
 * 返回: >0 成功, 0 未找到
 */
pid_t get_system_server_pid(void)
{
    DIR *dir;
    struct dirent *entry;
    pid_t pid = 0;

    dir = opendir("/proc");
    if (!dir) {
        perror("opendir /proc");
        return 0;
    }

    while ((entry = readdir(dir)) != NULL) {
        // 检查是否是数字目录（进程目录）
        if (!isdigit(entry->d_name[0]))
            continue;

        pid_t current_pid = atoi(entry->d_name);
        char cmdline_path[256];
        char cmdline[256] = {0};
        int fd;

        // 读取/proc/[pid]/cmdline
        snprintf(cmdline_path, sizeof(cmdline_path), "/proc/%d/cmdline", current_pid);
        fd = open(cmdline_path, O_RDONLY);
        if (fd < 0)
            continue;

        int len = read(fd, cmdline, sizeof(cmdline) - 1);
        close(fd);

        if (len > 0) {
            // cmdline可能包含参数，只取进程名部分
            char *process_name = strrchr(cmdline, '/');
            if (process_name) {
                process_name++;
            } else {
                process_name = cmdline;
            }

            // 匹配system_server
            if (strstr(process_name, SYSTEM_SERVER_NAME) != NULL) {
                // 进一步确认：检查/proc/[pid]/comm
                char comm_path[256];
                char comm[256] = {0};
                snprintf(comm_path, sizeof(comm_path), "/proc/%d/comm", current_pid);

                fd = open(comm_path, O_RDONLY);
                if (fd >= 0) {
                    len = read(fd, comm, sizeof(comm) - 1);
                    close(fd);
                    if (len > 0) {
                        comm[len-1] = '\0'; // 去掉换行符
                        if (strcmp(comm, SYSTEM_SERVER_NAME) == 0) {
                            pid = current_pid;
                            break;
                        }
                    }
                }
            }
        }
    }

    closedir(dir);
    return pid;
}

/**
 * 获取指定PID进程的模块基地址
 * 解析/proc/[pid]/maps文件
 *
 * @param pid: 目标进程PID
 * @param module_name: 模块名(如"libsensorservice.so")
 * @param base_addr: 输出参数，基地址
 *
 * 返回: 0 成功, -1 错误
 */
int get_module_base_addr(pid_t pid, const char *module_name, unsigned long *base_addr)
{
    char maps_path[256];
    char line[512];
    FILE *fp;
    int found = 0;

    if (!module_name || !base_addr)
        return -1;

    *base_addr = 0;

    // 构造maps文件路径
    snprintf(maps_path, sizeof(maps_path), "/proc/%d/maps", pid);

    fp = fopen(maps_path, "r");
    if (!fp) {
        perror("fopen maps");
        return -1;
    }

    while (fgets(line, sizeof(line), fp)) {
        unsigned long start_addr;
        char perms[5];
        unsigned long offset;
        char dev[12];
        unsigned long inode;
        char pathname[256] = {0};

        // 解析maps行: start-end perms offset dev inode pathname
        int n = sscanf(line, "%lx-%*s %4s %lx %11s %lu %255s",
                       &start_addr, perms, &offset, dev, &inode, pathname);

        if (n >= 6) {
            // 检查是否匹配目标模块且为可执行代码段(r-xp)
            if (strstr(pathname, module_name) &&
                (strcmp(perms, "r-xp") == 0 || strcmp(perms, "r--p") == 0)) {

                // 确保是基地址（offset为0）
                if (offset == 0) {
                    *base_addr = start_addr;
                    found = 1;
                    break;
                }
            }
        }
    }

    fclose(fp);
    return found ? 0 : -1;
}

/**
 * 便捷函数：直接获取SystemServer的libsensorservice.so基地址
 *
 * @param base_addr: 输出参数
 * 返回: 0 成功, -1 错误
 */
int get_sensorservice_base(unsigned long *base_addr)
{
    pid_t pid = get_system_server_pid();

    if (pid <= 0) {
        fprintf(stderr, "未找到SystemServer进程\n");
        return -1;
    }

    printf("找到SystemServer PID: %d\n", pid);

    return get_module_base_addr(pid, SENSOR_SERVICE_LIB, base_addr);
}

