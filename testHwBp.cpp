#include <cstdio>
#include <string.h> 
#include <stdlib.h>
#include <unistd.h>
#include <stdint.h>
#include <memory>
#include <dirent.h>
#include <thread>
#include <sstream>
#include <cinttypes>
#include "HwBreakpointMgr4.h"

#include <sys/syscall.h>
#include <sys/types.h>
#include <atomic>

static pid_t gettid_() { return (pid_t)syscall(SYS_gettid); }

// 子线程 TID 通知给 main
static std::atomic<int> g_worker_tid{-1};

int g_value = 0;

__attribute__((noinline))
void ExecTarget() {
	asm volatile("nop");   // 给你一个干净的“落点”
	g_value += 1;
}

BOOL GetProcessTask(int pid, std::vector<int> & vOutput) {
	DIR *dir = NULL;
	struct dirent *ptr = NULL;
	char szTaskPath[256] = { 0 };
	sprintf(szTaskPath, "/proc/%d/task", pid);

	dir = opendir(szTaskPath);
	if (NULL != dir) {
		while ((ptr = readdir(dir)) != NULL) {
			if ((strcmp(ptr->d_name, ".") == 0) || (strcmp(ptr->d_name, "..") == 0)) {
				continue;
			} else if (ptr->d_type != DT_DIR) {
				continue;
			} else if (strspn(ptr->d_name, "1234567890") != strlen(ptr->d_name)) {
				continue;
			}

			int task = atoi(ptr->d_name);
			vOutput.push_back(task);
		}
		closedir(dir);
		return TRUE;
	}
	return FALSE;
}

void AddValueThread() {
	int tid = (int)gettid_();
	g_worker_tid.store(tid, std::memory_order_release);

	printf("[AddValueThread] pid=%d tid=%d ExecTarget=%p g_value=%p\n",
		   getpid(), tid, (void*)ExecTarget, (void*)&g_value);
	fflush(stdout);

	while (1) {
		ExecTarget();
		printf("pid:%d tid:%d, g_value addr:%p, g_value: %d\n",
			   getpid(), tid, (void*)&g_value, g_value);
		fflush(stdout);
		sleep(1);
	}
}

std::string TimestampToDatetime(uint64_t timestamp) {
    time_t t = (time_t)timestamp;
    struct tm *tm_info = localtime(&t);
    char buffer[256] = {0};
    strftime(buffer, 26, "%Y-%m-%d %H:%M:%S", tm_info);
    return buffer;
}

void PrintHwHitItem(const std::vector<HW_HIT_ITEM> &vHit) {
	for (const HW_HIT_ITEM &hitItem : vHit) {
		printf("==========================================================================\n");
		printf("时间:%s, 线程ID:%zu, 硬断命中地址:%p\n", TimestampToDatetime(hitItem.hit_time).c_str(), hitItem.task_id, (void*)hitItem.hit_addr);
		for (int r = 0; r < 30; r += 5) {
			printf("\tX%-2d=%-20p, X%-2d=%-20p, X%-2d=%-20p, X%-2d=%-20p, X%-2d=%-20p\n",
				r, (void*)hitItem.regs_info.regs[r],
				r + 1, (void*)hitItem.regs_info.regs[r + 1],
				r + 2, (void*)hitItem.regs_info.regs[r + 2],
				r + 3, (void*)hitItem.regs_info.regs[r + 3],
				r + 4, (void*)hitItem.regs_info.regs[r + 4]);
		}
		printf("\tLR=%-20p, SP=%-20p, PC=%-20p\n",
			(void*)hitItem.regs_info.regs[30],
			(void*)hitItem.regs_info.sp,
			(void*)hitItem.regs_info.pc);

		printf("\tprocess status:%p, orig_x0:%p, syscallno:%p\n",
			(void*)hitItem.regs_info.pstate,
			(void*)hitItem.regs_info.orig_x0,
			(void*)hitItem.regs_info.syscallno);
	}
}

int main(int argc, char *argv[]) {
    printf(
        "======================================================\n"
        "本驱动名称: Linux ARM64 硬件断点进程调试驱动4\n"
        "本驱动接口列表：\n"
        "\t1.  驱动_打开进程: OpenProcess\n"
        "\t2.  驱动_关闭进程: CloseHandle\n"
        "\t3.  驱动_获取CPU硬件执行断点支持数量: GetNumBRPS\n"
        "\t4.  驱动_获取CPU硬件访问断点支持数量: GetNumWRPS\n"
        "\t5.  驱动_安装进程硬件断点: InstProcessHwBp\n"
        "\t6.  驱动_卸载进程硬件断点: UninstProcessHwBp\n"
        "\t7.  驱动_暂停硬件断点: SuspendProcessHwBp\n"
        "\t8.  驱动_恢复硬件断点: ResumeProcessHwBp\n"
        "\t9.  驱动_读取硬件断点命中信息: ReadHwBpInfo\n"
        "\t10. 驱动_设置无条件Hook跳转: SetHookPC\n"
        "\t11. 驱动_隐藏驱动: HideKernelModule\n"
        "======================================================\n"
    );

    int pid = getpid();

    // 启动数值增加线程
    std::thread tdValue(AddValueThread);
    tdValue.detach();

    // 等待子线程把 tid 写出来（最多等 3 秒）
    int worker_tid = -1;
    for (int i = 0; i < 300; i++) {
        worker_tid = g_worker_tid.load(std::memory_order_acquire);
        if (worker_tid > 0) break;
        usleep(10 * 1000);
    }
    if (worker_tid <= 0) {
        printf("[ERR] worker tid not ready\n");
        fflush(stdout);
        return 0;
    }
    printf("[MAIN] pid=%d worker_tid=%d\n", pid, worker_tid);

    CHwBreakpointMgr driver;

    // 驱动默认隐蔽通信密匙
    std::string procNodeAuthKey = "dce3771681d4c7a143d5d06b7d32548e";
    if (argc > 1) {
        procNodeAuthKey = argv[1];
    }
    printf("Connecting HWBP auth key:%s\n", procNodeAuthKey.c_str());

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

    // 枚举当前进程 task（用于验证）
    std::vector<int> vTask;
    GetProcessTask(pid, vTask);
    printf("GetProcessTask, task count:%lu\n", vTask.size());
    printf("Tasks: ");
    for (int t : vTask) printf("%d ", t);
    printf("\n");
    printf("ExecTarget addr=%p\n", (void*)ExecTarget);
    fflush(stdout);

	uint64_t execAddr = (uint64_t)(uintptr_t)&ExecTarget;

	// ✅ 关键：如果是 32-bit Thumb，函数指针 bit0=1 表示 Thumb 状态，不是实际地址
	execAddr &= ~1ULL;

	// （可选）如果你确定是 AArch64 指令对齐，也可以再做 4 字节对齐：execAddr &= ~3ULL;

	printf("ExecTarget raw=%p, bp_addr=%p\n", (void*)&ExecTarget, (void*)execAddr);

    uint64_t hProcess = driver.OpenProcess(worker_tid);
    printf("Call OpenProcess(worker_tid=%d) return:%p\n", worker_tid, (void*)hProcess);
    if (!hProcess) {
        printf("[ERR] OpenProcess(worker_tid) failed\n");
        fflush(stdout);
        return 0;
    }

    uint64_t hwBpHandle = driver.InstProcessHwBp(
        hProcess,
        execAddr,
        HW_BREAKPOINT_LEN_4,
        HW_BREAKPOINT_X
    );
    printf("Call InstProcessHwBp(tid=%d, execAddr=%p) return:%p\n",
           worker_tid, (void*)execAddr, (void*)hwBpHandle);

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
    for (int i = 0; i < 5; i++) sleep(1);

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
    PrintHwHitItem(vHit);

    // 删除断点
    driver.UninstProcessHwBp(hwBpHandle);
    printf("Call UninstProcessHwBp(%p)\n", (void*)hwBpHandle);

    return 0;
}