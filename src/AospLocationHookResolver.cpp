#include "AospLocationHookResolver.h"

#include <cctype>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <dirent.h>

bool AospLocationHookResolver::Resolve() {
    last_error_.clear();
    threads_.clear();
    gnss_base_ = 0;
    breakpoint_addr_ = 0;

    system_server_pid_ = FindSystemServerPid();
    if (system_server_pid_ <= 0) {
        SetError("system_server not found");
        return false;
    }

    if (!GetModuleBase(system_server_pid_,
                       AospLocationHookParams::kGnssCoreLibName,
                       &gnss_base_)) {
        SetError("%s base not found in pid %d",
                 AospLocationHookParams::kGnssCoreLibName,
                 system_server_pid_);
        return false;
    }

    breakpoint_addr_ = gnss_base_ + AospLocationHookParams::kGnssLocationCbFileOffset;

    if (!EnumerateThreads(system_server_pid_)) {
        return false;
    }

    last_error_.clear();
    return true;
}

void AospLocationHookResolver::SetError(const char* fmt, ...) {
    char buffer[512] = {};
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    last_error_ = buffer;
}

bool AospLocationHookResolver::IsNumberName(const char* name) {
    if (!name || !*name) {
        return false;
    }
    for (const char* p = name; *p; ++p) {
        if (!isdigit(static_cast<unsigned char>(*p))) {
            return false;
        }
    }
    return true;
}

pid_t AospLocationHookResolver::FindSystemServerPid() {
    DIR* dir = opendir("/proc");
    if (!dir) {
        SetError("opendir /proc failed: %s", strerror(errno));
        return -1;
    }

    pid_t result = -1;
    dirent* entry = nullptr;
    while ((entry = readdir(dir)) != nullptr) {
        if (!IsNumberName(entry->d_name)) {
            continue;
        }

        pid_t pid = static_cast<pid_t>(atoi(entry->d_name));
        char comm_path[256] = {};
        snprintf(comm_path, sizeof(comm_path), "/proc/%d/comm", pid);

        FILE* fp = fopen(comm_path, "r");
        if (!fp) {
            continue;
        }

        char comm[256] = {};
        if (fgets(comm, sizeof(comm), fp)) {
            size_t len = strlen(comm);
            if (len > 0 && comm[len - 1] == '\n') {
                comm[len - 1] = '\0';
            }
            if (strcmp(comm, AospLocationHookParams::kSystemServerName) == 0) {
                result = pid;
                fclose(fp);
                break;
            }
        }
        fclose(fp);
    }

    closedir(dir);
    return result;
}

bool AospLocationHookResolver::GetModuleBase(pid_t pid,
                                             const char* module_name,
                                             unsigned long* base_addr) {
    if (!module_name || !base_addr) {
        SetError("invalid GetModuleBase argument");
        return false;
    }

    *base_addr = 0;

    char maps_path[256] = {};
    snprintf(maps_path, sizeof(maps_path), "/proc/%d/maps", pid);

    FILE* fp = fopen(maps_path, "r");
    if (!fp) {
        SetError("fopen %s failed: %s", maps_path, strerror(errno));
        return false;
    }

    char line[512] = {};
    while (fgets(line, sizeof(line), fp)) {
        unsigned long start = 0;
        unsigned long offset = 0;
        char perms[5] = {};
        char dev[16] = {};
        unsigned long inode = 0;
        char path[256] = {};

        int n = sscanf(line, "%lx-%*lx %4s %lx %15s %lu %255s",
                       &start, perms, &offset, dev, &inode, path);
        if (n >= 6 &&
            strstr(path, module_name) != nullptr &&
            offset == 0 &&
            (strcmp(perms, "r-xp") == 0 || strcmp(perms, "r--p") == 0)) {
            *base_addr = start;
            fclose(fp);
            return true;
        }
    }

    fclose(fp);
    return false;
}

bool AospLocationHookResolver::EnumerateThreads(pid_t pid) {
    char task_path[256] = {};
    snprintf(task_path, sizeof(task_path), "/proc/%d/task", pid);
    char binder_prefix[64] = {};
    snprintf(binder_prefix,
             sizeof(binder_prefix),
             "%s%d_",
             AospLocationHookParams::kBinderThreadPrefix,
             pid);

    DIR* dir = opendir(task_path);
    if (!dir) {
        SetError("opendir %s failed: %s", task_path, strerror(errno));
        return false;
    }

    dirent* entry = nullptr;
    while ((entry = readdir(dir)) != nullptr) {
        if (!IsNumberName(entry->d_name)) {
            continue;
        }

        AospLocationThreadTarget target;
        target.tid = static_cast<pid_t>(atoi(entry->d_name));

        char comm_path[256] = {};
        snprintf(comm_path, sizeof(comm_path), "%s/%s/comm", task_path, entry->d_name);
        FILE* fp = fopen(comm_path, "r");
        if (fp) {
            char comm[256] = {};
            if (fgets(comm, sizeof(comm), fp)) {
                size_t len = strlen(comm);
                if (len > 0 && comm[len - 1] == '\n') {
                    comm[len - 1] = '\0';
                }
                target.name = comm;
            }
            fclose(fp);
        }
        if (target.name.empty()) {
            target.name = entry->d_name;
        }

        if (target.name.rfind(binder_prefix, 0) != 0) {
            continue;
        }

        threads_.push_back(target);
    }

    closedir(dir);

    if (threads_.empty()) {
        SetError("no Binder thread matched %s in system_server pid %d",
                 binder_prefix,
                 pid);
        return false;
    }
    return true;
}
