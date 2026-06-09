// target_execbp.cpp
#include <cstdio>
#include <cstdint>
#include <unistd.h>
#include <sys/syscall.h>
#include <inttypes.h>
#include "GyroInject.h"
#include "HwBreakpointMgr4.h"

static volatile uint64_t g_sink = 0;

__attribute__((noinline, used))
static void ExecTarget(uint64_t x) {
    bp_land:
        asm volatile("nop" ::: "memory");   // ✅ 断点就下在这一条 nop 的地址上
    g_sink += x;

    // 防止编译器太聪明（可选）
    asm volatile("" ::: "memory");
}

static void PrintRxpMapForAddr(uintptr_t addr) {
    FILE* fp = fopen("/proc/self/maps", "r");
    if (!fp) return;
    char line[512];
    while (fgets(line, sizeof(line), fp)) {
        unsigned long s=0,e=0; char perms[5]={0};
        if (sscanf(line, "%lx-%lx %4s", &s, &e, perms) == 3) {
            if (addr >= (uintptr_t)s && addr < (uintptr_t)e) {
                printf("[maps] %s", line);
                break;
            }
        }
    }
    fclose(fp);
}

int main() {
    GyroInject::initHook();
    return 0;
}