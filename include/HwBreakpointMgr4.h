#ifndef HW_BREAKPOINT_MANAGER_H_
#define HW_BREAKPOINT_MANAGER_H_

#include <stdio.h>
#include <stdint.h>
#include <cstring>
#include <vector>
#ifdef __linux__
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <errno.h>
#include <malloc.h>
#include <random>
#include <algorithm>
#include <filesystem>
#include "IoctlBufferPool.h"
#include <linux/perf_event.h>

typedef int BOOL;
#define TRUE 1
#define FALSE 0

#endif

struct gyro_event_args {
	uint32_t gyro_x_raw;
	uint32_t gyro_y_raw;
	uint32_t gyro_z_raw;
	uint8_t status;
	uint8_t reserved[3];
};

struct accel_event_args {
	uint32_t accel_x_raw;
	uint32_t accel_y_raw;
	uint32_t accel_z_raw;
	uint8_t status;
	uint8_t reserved[3];
};

struct orientation_event_args {
	uint32_t pitch_raw;
	uint32_t yaw_raw;
	uint32_t roll_raw;
	uint8_t status;
	uint8_t reserved[3];
};

enum {
	GNSS_LOCATION_WRITE_VPTR = 1u << 0,
	GNSS_LOCATION_WRITE_FLAGS = 1u << 1,
	GNSS_LOCATION_WRITE_LATITUDE = 1u << 2,
	GNSS_LOCATION_WRITE_LONGITUDE = 1u << 3,
	GNSS_LOCATION_WRITE_ALTITUDE = 1u << 4,
	GNSS_LOCATION_WRITE_SPEED = 1u << 5,
	GNSS_LOCATION_WRITE_BEARING = 1u << 6,
	GNSS_LOCATION_WRITE_HORIZONTAL_ACCURACY = 1u << 7,
	GNSS_LOCATION_WRITE_VERTICAL_ACCURACY = 1u << 8,
	GNSS_LOCATION_WRITE_SPEED_ACCURACY = 1u << 9,
	GNSS_LOCATION_WRITE_BEARING_ACCURACY = 1u << 10,
	GNSS_LOCATION_WRITE_TIMESTAMP = 1u << 11,
	GNSS_LOCATION_WRITE_ELAPSED_REALTIME_VPTR = 1u << 12,
	GNSS_LOCATION_WRITE_ELAPSED_REALTIME_FLAGS = 1u << 13,
	GNSS_LOCATION_WRITE_ELAPSED_REALTIME_TIMESTAMP = 1u << 14,
	GNSS_LOCATION_WRITE_ELAPSED_REALTIME_UNCERTAINTY = 1u << 15,
};

static constexpr uint32_t GNSS_LOCATION_WRITE_ALL_SAFE =
	GNSS_LOCATION_WRITE_FLAGS |
	GNSS_LOCATION_WRITE_LATITUDE |
	GNSS_LOCATION_WRITE_LONGITUDE |
	GNSS_LOCATION_WRITE_ALTITUDE |
	GNSS_LOCATION_WRITE_SPEED |
	GNSS_LOCATION_WRITE_BEARING |
	GNSS_LOCATION_WRITE_HORIZONTAL_ACCURACY |
	GNSS_LOCATION_WRITE_VERTICAL_ACCURACY |
	GNSS_LOCATION_WRITE_SPEED_ACCURACY |
	GNSS_LOCATION_WRITE_BEARING_ACCURACY |
	GNSS_LOCATION_WRITE_TIMESTAMP |
	GNSS_LOCATION_WRITE_ELAPSED_REALTIME_FLAGS |
	GNSS_LOCATION_WRITE_ELAPSED_REALTIME_TIMESTAMP |
	GNSS_LOCATION_WRITE_ELAPSED_REALTIME_UNCERTAINTY;

struct gnss_location_args {
	uint32_t write_mask;
	uint32_t gnss_location_flags;
	uint64_t gnss_location_vptr;
	uint64_t latitude_degrees_raw;
	uint64_t longitude_degrees_raw;
	uint64_t altitude_meters_raw;
	uint64_t speed_meters_per_sec_raw;
	uint64_t bearing_degrees_raw;
	uint64_t horizontal_accuracy_meters_raw;
	uint64_t vertical_accuracy_meters_raw;
	uint64_t speed_accuracy_meters_per_second_raw;
	uint64_t bearing_accuracy_degrees_raw;
	int64_t timestamp_millis;
	uint64_t elapsed_realtime_vptr;
	uint32_t elapsed_realtime_flags;
	uint32_t reserved;
	int64_t elapsed_realtime_timestamp_ns;
	uint64_t elapsed_realtime_time_uncertainty_ns_raw;
};

static inline uint32_t FloatToRawBits(float value) {
	uint32_t raw = 0;
	std::memcpy(&raw, &value, sizeof(raw));
	return raw;
}

static inline uint64_t DoubleToRawBits(double value) {
	uint64_t raw = 0;
	std::memcpy(&raw, &value, sizeof(raw));
	return raw;
}

enum {
	HW_BREAKPOINT_LEN_1 = 1,
	HW_BREAKPOINT_LEN_2 = 2,
	HW_BREAKPOINT_LEN_4 = 4,
	HW_BREAKPOINT_LEN_8 = 8,
};

enum {
	HW_BREAKPOINT_EMPTY = 0,
	HW_BREAKPOINT_R = 1,
	HW_BREAKPOINT_W = 2,
	HW_BREAKPOINT_RW = HW_BREAKPOINT_R | HW_BREAKPOINT_W,
	HW_BREAKPOINT_X = 4,
	HW_BREAKPOINT_INVALID = HW_BREAKPOINT_RW | HW_BREAKPOINT_X,
};

enum {
	HWBP_HIT_MODE_SENSOR_EVENT = 0,
	HWBP_HIT_MODE_DUMP_USER_ARG = 1,
};

static constexpr unsigned int HWBP_ARG_DUMP_MAX_SIZE = 128;

#pragma pack(1)
struct my_user_pt_regs {
	uint64_t regs[31];
	uint64_t sp;
	uint64_t pc;
	uint64_t pstate;
	uint64_t orig_x0;
	uint64_t syscallno;
};

struct HW_HIT_ITEM {
	uint64_t task_id;
	uint64_t hit_addr;
	uint64_t hit_time;
	struct my_user_pt_regs regs_info;
};
#pragma pack()

#ifdef __linux__
class CHwBreakpointMgr {
public:

	CHwBreakpointMgr() {}
	~CHwBreakpointMgr() { DisconnectDriver(); }

	// 发送陀螺仪参数/配置到驱动（payload = gyro_event_args）
	// 返回值：true 成功，false 失败
	bool SendGyro(const gyro_event_args& args) {
		return _InternalSendGyro(&args);
	}

	bool SendGnssLocation(const gnss_location_args& args) {
		return _InternalSendGnssLocation(&args);
	}

	bool SendGyro(float x, float y, float z, uint8_t status = 3) {
		gyro_event_args args = {
			FloatToRawBits(x),
			FloatToRawBits(y),
			FloatToRawBits(z),
			status,
			{0, 0, 0},
		};
		return _InternalSendGyro(&args);
	}

	bool SendAccel(float x, float y, float z, uint8_t status = 3) {
		accel_event_args args = {
			FloatToRawBits(x),
			FloatToRawBits(y),
			FloatToRawBits(z),
			status,
			{0, 0, 0},
		};
		return _InternalSendAccel(&args);
	}

	bool SendOrientation(float pitch, float yaw, float roll, uint8_t status = 3) {
		orientation_event_args args = {
			FloatToRawBits(pitch),
			FloatToRawBits(yaw),
			FloatToRawBits(roll),
			status,
			{0, 0, 0},
		};
		return _InternalSendOrientation(&args);
	}


	// 连接驱动
	// 参数 procNodeAuthKey：隐蔽节点连接密钥
	// 返回值：>=0成功，<0错误码
	int ConnectDriver(const std::string& procNodeAuthKey) {
		return _InternalConnectDriver(procNodeAuthKey);
	}

	// 断开驱动
	// 返回值：TRUE成功，FALSE失败
	BOOL DisconnectDriver() {
		return _InternalDisconnectDriver();
	}

	// 检查驱动连接状态
	// 返回值：TRUE已连接，FALSE未连接
	BOOL IsDriverConnected() {
		return _InternalIsDriverConnected();
	}

	// 驱动_打开进程
	// 参数 pid：目标进程PID
	// 返回值：成功返回进程句柄，失败返回0
	uint64_t OpenProcess(uint64_t pid) {
		return _InternalOpenProcess(pid);
	}

	// 驱动_关闭进程句柄
	// 参数 hProcess：进程句柄
	// 返回值：TRUE成功，FALSE失败
	BOOL CloseHandle(uint64_t hProcess) {
		return _InternalCloseHandle(hProcess);
	}

	// 驱动_获取CPU硬件执行断点支持数量
	// 返回值：数量
	int GetNumBRPS() {
		return _InternalGetNumBRPS();
	}

	// 驱动_获取CPU硬件访问断点支持数量
	// 返回值：数量
	int GetNumWRPS() {
		return _InternalGetNumWRPS();
	}

	
	// 驱动_安装进程硬件断点
	// 参数 hProcess：进程句柄
	// 参数 lpBaseAddress：进程内存地址
	// 参数 hwbpLen：硬件断点长度
	// 参数 hwbpType：硬件断点类型
	// 返回值：成功返回硬件断点句柄，失败返回0
	uint64_t InstProcessHwBp(
		uint64_t hProcess,
		uint64_t lpBaseAddress,
		unsigned int hwbpLen,
		unsigned int hwbpType
	) {
		return _InternalInstProcessHwBp(hProcess, lpBaseAddress, hwbpLen, hwbpType);
	}

	uint64_t InstProcessHwBpDumpUserArg(
		uint64_t hProcess,
		uint64_t lpBaseAddress,
		unsigned int argIndex,
		unsigned int dumpSize = HWBP_ARG_DUMP_MAX_SIZE
	) {
		return _InternalInstProcessHwBpEx(
			hProcess,
			lpBaseAddress,
			HW_BREAKPOINT_LEN_4,
			HW_BREAKPOINT_X,
			HWBP_HIT_MODE_DUMP_USER_ARG,
			argIndex,
			dumpSize
		);
	}


	// 驱动_卸载进程硬件断点
	// 参数 hHwbp：硬件断点句柄
	// 返回值：TRUE成功，FALSE失败
	BOOL UninstProcessHwBp(uint64_t hHwbp) {
		return _InternalUninstProcessHwBp(hHwbp);
	}

	// 驱动_暂停进程硬件断点
	// 参数 hHwbp：硬件断点句柄
	// 返回值：TRUE成功，FALSE失败
	BOOL SuspendProcessHwBp(uint64_t hHwbp) {
		return _InternalSuspendProcessHwBp(hHwbp);
	}
	
	// 驱动_恢复进程硬件断点
	// 参数 hHwbp：硬件断点句柄
	// 返回值：TRUE成功，FALSE失败
	BOOL ResumeProcessHwBp(uint64_t hHwbp) {
		return _InternalResumeProcessHwBp(hHwbp);
	}

	// 驱动_读取硬件断点命中记录信息
	// 参数 hHwbp：硬件断点句柄
	// 参数 nHitTotalCount：输出命中总数
	// 参数 vOutput：输出命中信息
	// 返回值：TRUE成功，FALSE失败
	BOOL ReadHwBpInfo(uint64_t hHwbp, uint64_t & nHitTotalCount, std::vector<HW_HIT_ITEM> & vOutput) {
		return _InternalReadHwBpInfo(hHwbp, nHitTotalCount, vOutput);
	}

	// 驱动_设置无条件Hook跳转
	// 参数 pc：硬件执行断点触发后，要跳转到的进程内存地址
	// 返回值：TRUE成功，FALSE失败
	BOOL SetHookPC(uint64_t pc) {
		return _hwbpProcDriver_SetHookPC(m_nFd, pc);
	}
	
	// 驱动_隐藏内核模块
	// 返回值：TRUE成功，FALSE失败
	BOOL HideKernelModule() {
		return _InternalHideKernelModule();
	}

private:
	int _InternalConnectDriver(const std::string& procNodeAuthKey) {
		if (m_nFd >= 0) { return TRUE; }
		m_nFd = _hwbpProcDriver_Connect(procNodeAuthKey);
		if (m_nFd < 0) {
			return m_nFd;
		}
		return 0;
	}

	BOOL _InternalSendGyro(const struct gyro_event_args* pArgs) {
		if (m_nFd >= 0) {
			return _hwbpProcDriver_SendGyro(m_nFd, pArgs);
		}
		return FALSE;
	}

	BOOL _InternalSendAccel(const struct accel_event_args* pArgs) {
		if (m_nFd >= 0) {
			return _hwbpProcDriver_SendAccel(m_nFd, pArgs);
		}
		return FALSE;
	}

	BOOL _InternalSendOrientation(const struct orientation_event_args* pArgs) {
		if (m_nFd >= 0) {
			return _hwbpProcDriver_SendOrientation(m_nFd, pArgs);
		}
		return FALSE;
	}

	BOOL _InternalSendGnssLocation(const struct gnss_location_args* pArgs) {
		if (m_nFd >= 0) {
			return _hwbpProcDriver_SendGnssLocation(m_nFd, pArgs);
		}
		return FALSE;
	}

	BOOL _InternalDisconnectDriver() {
		if (m_nFd >= 0) {
			_hwbpProcDriver_Disconnect(m_nFd);
			m_nFd = -1;
			return TRUE;
		}
		return FALSE;
	}

	BOOL _InternalIsDriverConnected() {
		return m_nFd >= 0 ? TRUE : FALSE;
	}

	BOOL _InternalHideKernelModule() {
		return _hwbpProcDriver_HideKernelModule(m_nFd);
	}

	uint64_t _InternalOpenProcess(uint64_t pid) {
		return _hwbpProcDriver_OpenProcess(m_nFd, pid);
	}

	BOOL _InternalCloseHandle(uint64_t hProcess) {
		return _hwbpProcDriver_CloseHandle(m_nFd, hProcess);
	}

	int _InternalGetNumBRPS() {
		return _hwbpProcDriver_GetNumBRPS(m_nFd);
	}

	int _InternalGetNumWRPS() {
		return _hwbpProcDriver_GetNumWRPS(m_nFd);
	}

	uint64_t _InternalInstProcessHwBp(uint64_t hProcess, uint64_t lpBaseAddress, unsigned int hwbpLen, unsigned int hwbpType) {
		return _InternalInstProcessHwBpEx(
			hProcess,
			lpBaseAddress,
			hwbpLen,
			hwbpType,
			HWBP_HIT_MODE_SENSOR_EVENT,
			0,
			0
		);
	}

	uint64_t _InternalInstProcessHwBpEx(
		uint64_t hProcess,
		uint64_t lpBaseAddress,
		unsigned int hwbpLen,
		unsigned int hwbpType,
		unsigned int hitMode,
		unsigned int dumpArgIndex,
		unsigned int dumpSize
	) {
		return _hwbpProcDriver_InstProcessHwBpEx(
			m_nFd,
			hProcess,
			lpBaseAddress,
			hwbpLen,
			hwbpType,
			hitMode,
			dumpArgIndex,
			dumpSize
		);
	}

	BOOL _InternalUninstProcessHwBp(uint64_t hHwbp) {
		return _hwbpProcDriver_UninstProcessHwBp(m_nFd, hHwbp);
	}

	BOOL _InternalSuspendProcessHwBp(uint64_t hHwbp) {
		return _hwbpProcDriver_SuspendProcessHwBp(m_nFd, hHwbp);
	}

	BOOL _InternalResumeProcessHwBp(uint64_t hHwbp) {
		return _hwbpProcDriver_ResumeProcessHwBp(m_nFd, hHwbp);
	}

	BOOL _InternalReadHwBpInfo(uint64_t hHwbp, uint64_t & nHitTotalCount, std::vector<HW_HIT_ITEM> & vOutput) {
		return _hwbpProcDriver_ReadHwBpInfo(m_nFd, hHwbp, nHitTotalCount, vOutput);
	}

	enum {
		CMD_OPEN_PROCESS, 				// 打开进程
		CMD_CLOSE_PROCESS, 				// 关闭进程
		CMD_GET_NUM_BRPS, 				// 获取CPU硬件执行断点支持数量
		CMD_GET_NUM_WRPS, 				// 获取CPU硬件访问断点支持数量
		CMD_INST_PROCESS_HWBP,			// 安装进程硬件断点
		CMD_UNINST_PROCESS_HWBP,		// 卸载进程硬件断点
		CMD_SUSPEND_PROCESS_HWBP,		// 暂停进程硬件断点
		CMD_RESUME_PROCESS_HWBP,		// 恢复进程硬件断点
		CMD_GET_HWBP_HIT_COUNT,			// 获取硬件断点命中地址数量
		CMD_GET_HWBP_HIT_DETAIL,		// 获取硬件断点命中详细信息
		CMD_SET_HOOK_PC,				// 设置无条件Hook跳转
		CMD_HIDE_KERNEL_MODULE,			// 隐藏驱动
		CMD_SEND_GYRO,
		CMD_SET_ORIENTATION,
		CMD_SET_ACCELEROMETER,
		CMD_SET_GNSS_LOCATION,
	};

	#pragma pack(push,1)
	struct IoctlRequest {
		char     cmd = 0;        // 操作命令
		uint64_t param1 = 0;     // 参数1
		uint64_t param2 = 0;     // 参数2
		uint64_t param3 = 0;     // 参数3
		uint64_t bufSize = 0;    // 紧随其后的动态数据长度
	};
	#pragma pack(pop)
	inline ssize_t _hwbpProcDriver_MyIoctl(
		int      fd,
		char     cmd,
		uint64_t param1,
		uint64_t param2,
		uint64_t param3,
		char* buf,
		uint64_t   bufSize)
	{
		constexpr size_t headerSize = sizeof(IoctlRequest);
		size_t totalSize = headerSize + bufSize;

		static thread_local IoctlBufferPool pool;
		char* pBuf = pool.getBuffer(totalSize);
		if (!pBuf) return -ENOMEM;  

		IoctlRequest* req = reinterpret_cast<IoctlRequest*>(pBuf);
		req->cmd     = cmd;
		req->param1  = param1;
		req->param2  = param2;
		req->param3  = param3;
		req->bufSize = bufSize;
		if (bufSize > 0) {
			std::memcpy(pBuf + headerSize, buf, bufSize);
		}
		auto outRead = ::read(fd, pBuf, totalSize);
		std::memcpy(buf, pBuf + headerSize, bufSize);
		return outRead;
	}

	BOOL _hwbpProcDriver_SendGyro(
		int nFd,
		const struct gyro_event_args* pArgs) {
		if (nFd < 0 || !pArgs) { return FALSE; }
		// CMD_SEND_GYRO 不需要 handle，就把 hHwbp 传 0
		ssize_t res = _hwbpProcDriver_MyIoctl(
			nFd,
			CMD_SEND_GYRO,
			0, 0, 0,
			static_cast<char *>((void*)pArgs),
			sizeof(*pArgs)
		);

		if (res != 0) {
			printf("SendGyro _hwbpProcDriver_MyIoctl():%s\n", strerror(errno));
			return FALSE;
		}
		return TRUE;
	}

	BOOL _hwbpProcDriver_SendOrientation(
		int nFd,
		const struct orientation_event_args* pArgs) {
		if (nFd < 0 || !pArgs) { return FALSE; }
		ssize_t res = _hwbpProcDriver_MyIoctl(
			nFd,
			CMD_SET_ORIENTATION,
			0, 0, 0,
			static_cast<char *>((void*)pArgs),
			sizeof(*pArgs)
		);

		if (res != 0) {
			printf("SendOrientation _hwbpProcDriver_MyIoctl():%s\n", strerror(errno));
			return FALSE;
		}
		return TRUE;
	}

	BOOL _hwbpProcDriver_SendAccel(
		int nFd,
		const struct accel_event_args* pArgs) {
		if (nFd < 0 || !pArgs) { return FALSE; }
		ssize_t res = _hwbpProcDriver_MyIoctl(
			nFd,
			CMD_SET_ACCELEROMETER,
			0, 0, 0,
			static_cast<char *>((void*)pArgs),
			sizeof(*pArgs)
		);

		if (res != 0) {
			printf("SendAccel _hwbpProcDriver_MyIoctl():%s\n", strerror(errno));
			return FALSE;
		}
		return TRUE;
	}

	BOOL _hwbpProcDriver_SendGnssLocation(
		int nFd,
		const struct gnss_location_args* pArgs) {
		if (nFd < 0 || !pArgs) { return FALSE; }
		ssize_t res = _hwbpProcDriver_MyIoctl(
			nFd,
			CMD_SET_GNSS_LOCATION,
			0, 0, 0,
			static_cast<char *>((void*)pArgs),
			sizeof(*pArgs)
		);

		if (res != 0) {
			printf("SendGnssLocation _hwbpProcDriver_MyIoctl():%s\n", strerror(errno));
			return FALSE;
		}
		return TRUE;
	}

	int _hwbpProcDriver_Connect(const std::string& procNodeAuthKey) {
	    namespace fs = std::filesystem;
		fs::path nodePath = fs::path("/proc") / procNodeAuthKey / procNodeAuthKey;
		const char* pathCStr = nodePath.c_str();
		if (chmod(pathCStr, S_IRUSR | S_IWUSR | S_IRGRP | S_IWGRP | S_IROTH | S_IWOTH) != 0) {
			int err = errno;
			return -err;
		}
		int fd = open(pathCStr, O_RDWR);
		if (fd < 0) {
			int err = errno;
			return -err;
		}
		return fd;
	}

	BOOL _hwbpProcDriver_Disconnect(int nFd) {
		if (nFd < 0) { return FALSE; }
		close(nFd);
		return TRUE;
	}

	BOOL _hwbpProcDriver_HideKernelModule(int nFd) {
		if (nFd < 0) { return FALSE; }
		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_HIDE_KERNEL_MODULE, 0, 0, 0, NULL, 0);
		if (res != 0) {
			return FALSE;
		}
		return TRUE;
	}

	uint64_t _hwbpProcDriver_OpenProcess(int nFd, uint64_t pid) {
		if (nFd < 0 || pid == 0) { return 0; }
		uint64_t handle = 0;
		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_OPEN_PROCESS, pid, 0, 0, (char*)&handle, sizeof(handle));
		if (res != 0) {
			return 0;
		}
		return handle;
	}

	BOOL _hwbpProcDriver_CloseHandle(int nFd, uint64_t hProcess) {
		if (nFd < 0 || !hProcess) { return FALSE; }
		if (_hwbpProcDriver_MyIoctl(nFd, CMD_CLOSE_PROCESS, hProcess, 0, 0, NULL, 0) != 0) {
			return FALSE;
		}
		return TRUE;
	}

	int _hwbpProcDriver_GetNumBRPS(int nFd) {
		if (nFd < 0) { return 0; }
		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_GET_NUM_BRPS, 0, 0, 0, NULL, 0);
		return res;
	}

	int _hwbpProcDriver_GetNumWRPS(int nFd) {
		if (nFd < 0) { return 0; }
		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_GET_NUM_WRPS, 0, 0, 0, NULL, 0);
		return res;
	}

	uint64_t _hwbpProcDriver_InstProcessHwBpEx(
		int nFd,
		uint64_t hProcess,
		uint64_t lpBaseAddress,
		unsigned int hwbpLen,
		unsigned int hwbpType,
		unsigned int hitMode,
		unsigned int dumpArgIndex,
		unsigned int dumpSize
	) {
		if (nFd < 0 || !hProcess || !lpBaseAddress) { return 0; }
		if (dumpSize > HWBP_ARG_DUMP_MAX_SIZE) {
			dumpSize = HWBP_ARG_DUMP_MAX_SIZE;
		}
		uint64_t param3 =
			(static_cast<uint64_t>(hwbpLen) & 0xffULL) |
			((static_cast<uint64_t>(hwbpType) & 0xffULL) << 8) |
			((static_cast<uint64_t>(hitMode) & 0xffULL) << 16) |
			((static_cast<uint64_t>(dumpArgIndex) & 0xffULL) << 24) |
			((static_cast<uint64_t>(dumpSize) & 0xffffULL) << 32);
		
		uint64_t hHwbp;
		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_INST_PROCESS_HWBP, hProcess, lpBaseAddress, param3, (char*)&hHwbp, sizeof(hHwbp));
		if (res != 0) {
			//printf("InstProcessHwBp _hwbpProcDriver_MyIoctl():%s\n", strerror(errno));
			return 0;
		}
		return hHwbp;
	}


	BOOL _hwbpProcDriver_UninstProcessHwBp(
		int nFd,
		uint64_t hHwbp) {
		if (nFd < 0 || !hHwbp) { return FALSE; }
		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_UNINST_PROCESS_HWBP, hHwbp, 0, 0, NULL, 0);
		if (res != 0) {
			//printf("UninstProcessHwBp _hwbpProcDriver_MyIoctl():%s\n", strerror(errno));
			return FALSE;
		}
		return TRUE;
	}

	BOOL _hwbpProcDriver_SuspendProcessHwBp(
		int nFd,
		uint64_t hHwbp) {
		if (nFd < 0 || !hHwbp) { return FALSE; }

		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_SUSPEND_PROCESS_HWBP, hHwbp, 0, 0, NULL, 0);
		if (res != 0) {
			//printf("SuspendProcessHwBp _hwbpProcDriver_MyIoctl():%s\n", strerror(errno));
			return FALSE;
		}
		return TRUE;
	}

	BOOL _hwbpProcDriver_ResumeProcessHwBp(
		int nFd,
		uint64_t hHwbp) {
		if (nFd < 0 || !hHwbp) { return FALSE; }

		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_RESUME_PROCESS_HWBP, hHwbp, 0, 0, NULL, 0);
		if (res != 0) {
			//printf("ResumeProcessHwBp _hwbpProcDriver_MyIoctl():%s\n", strerror(errno));
			return FALSE;
		}
		return TRUE;
	}

	BOOL _hwbpProcDriver_ReadHwBpInfo(
		int nFd,
		uint64_t hHwbp,
		uint64_t & nHitTotalCount,
		std::vector<HW_HIT_ITEM> &vOutput
	) {
		if (nFd < 0 || !hHwbp) { return FALSE; }
		#pragma pack(1)
		struct {
			uint64_t nHitTotalCount;
			uint64_t nHitItemArrCount;
		} userData = {0};
		#pragma pack()
		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_GET_HWBP_HIT_COUNT, hHwbp, 0, 0, (char*)&userData, sizeof(userData));
		//printf("ioctl res %d\n", res);
		if (res != 0) {
			//printf("ioctl():%s\n", strerror(errno));
			return FALSE;
		}
		nHitTotalCount = userData.nHitTotalCount;
		//printf("nHitTotalCount:%lu, nHitItemArrCount:%lu\n", userData.nHitTotalCount, userData.nHitItemArrCount);
		if(userData.nHitItemArrCount > 0) {
			std::vector<char> big_buf;
			big_buf.resize(sizeof(struct HW_HIT_ITEM) * userData.nHitItemArrCount);
			
			res = _hwbpProcDriver_MyIoctl(nFd, CMD_GET_HWBP_HIT_DETAIL, hHwbp, 0, 0, (char*)big_buf.data(), big_buf.size());
			//printf("ioctl res %d\n", res);
			if (res == 0) {
				//printf("ioctl():%s\n", strerror(errno));
				return FALSE;
			}
			auto* items = reinterpret_cast<const HW_HIT_ITEM*>(big_buf.data());
			size_t count = userData.nHitItemArrCount;
			vOutput.insert(vOutput.end(), items, items + count);
		}
		return TRUE;
	}

	
	BOOL _hwbpProcDriver_SetHookPC(
		int nFd,
		uint64_t pc
	) {
		if (nFd < 0) { return 0; }
		ssize_t res = _hwbpProcDriver_MyIoctl(nFd, CMD_SET_HOOK_PC, pc, 0, 0, NULL, 0);
		if (res != 0) {
			//printf("ioctl():%s\n", strerror(errno));
			return FALSE;
		}
		return TRUE;
	}
	
private:
	int m_nFd = -1;
};
#endif
#endif /* HW_BREAKPOINT_MANAGER_H_ */
