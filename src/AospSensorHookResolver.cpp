#include "AospSensorHookResolver.h"

#include <cctype>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <dirent.h>
#include <elf.h>
#include <fcntl.h>
#include <unistd.h>

#include "ELFTools.h"

bool AospSensorHookResolver::Resolve() {
    last_error_.clear();
    symbols_.clear();

    if (!ResolveConvertSymbols()) {
        return false;
    }

    system_server_pid_ = FindSystemServerPid();
    if (system_server_pid_ <= 0) {
        SetError("system_server not found");
        return false;
    }

    sensor_tid_ = FindThreadByName(system_server_pid_, AospSensorHookParams::kSensorServiceThread);
    if (sensor_tid_ <= 0) {
        SetError("SensorService thread not found in system_server");
        return false;
    }

    sensor_base_ = 0;
    if (!GetModuleBase(system_server_pid_,
                       AospSensorHookParams::kSensorServiceLibName,
                       &sensor_base_)) {
        SetError("%s base not found in pid %d",
                 AospSensorHookParams::kSensorServiceLibName,
                 system_server_pid_);
        return false;
    }

    bool has_breakpoint_addr = false;
    for (AospConvertSymbol& symbol : symbols_) {
        symbol.file_offset = VaddrToFileOffset(AospSensorHookParams::kSensorServiceLibPath,
                                               symbol.vaddr);
        if (symbol.file_offset == 0) {
            continue;
        }
        symbol.bp_addr = sensor_base_ + symbol.file_offset;
        has_breakpoint_addr = true;
    }

    if (!has_breakpoint_addr) {
        SetError("no convertToSensorEvent breakpoint address resolved");
        return false;
    }

    last_error_.clear();
    return true;
}

void AospSensorHookResolver::SetError(const char* fmt, ...) {
    char buffer[512] = {};
    va_list args;
    va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);
    last_error_ = buffer;
}

bool AospSensorHookResolver::IsNumberName(const char* name) {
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

pid_t AospSensorHookResolver::FindSystemServerPid() {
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
            if (strcmp(comm, AospSensorHookParams::kSystemServerName) == 0) {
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

pid_t AospSensorHookResolver::FindThreadByName(pid_t pid, const char* thread_name) {
    char task_path[256] = {};
    snprintf(task_path, sizeof(task_path), "/proc/%d/task", pid);

    DIR* dir = opendir(task_path);
    if (!dir) {
        SetError("opendir %s failed: %s", task_path, strerror(errno));
        return -1;
    }

    pid_t result = -1;
    dirent* entry = nullptr;
    while ((entry = readdir(dir)) != nullptr) {
        if (!IsNumberName(entry->d_name)) {
            continue;
        }

        char comm_path[256] = {};
        snprintf(comm_path, sizeof(comm_path), "%s/%s/comm", task_path, entry->d_name);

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
            if (strstr(comm, thread_name) != nullptr) {
                result = static_cast<pid_t>(atoi(entry->d_name));
                fclose(fp);
                break;
            }
        }
        fclose(fp);
    }

    closedir(dir);
    return result;
}

bool AospSensorHookResolver::GetModuleBase(pid_t pid,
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

unsigned long AospSensorHookResolver::DjbHash(const char* name, size_t len) {
    unsigned long hash = 5381;
    for (size_t i = 0; i < len; ++i) {
        hash = ((hash << 5) + hash) + static_cast<unsigned char>(name[i]);
    }
    return hash;
}

unsigned int AospSensorHookResolver::ElfHashVariant(const char* name, size_t len) {
    unsigned int hash = 0;
    for (size_t i = 0; i < len; ++i) {
        unsigned int x = static_cast<unsigned char>(name[i]) + 16 * hash;
        hash = ((x >> 24) & 0xF0) ^ (x & 0x0FFFFFFF);
    }
    return hash;
}

bool AospSensorHookResolver::ResolveConvertSymbols() {
    ElfModuleInfo module_info = {};
    int err = load_elf_library(&module_info,
                               AospSensorHookParams::kSensorServiceLibPath,
                               strlen(AospSensorHookParams::kSensorServiceLibPath));
    if (err != 0) {
        SetError("load_elf_library(%s) failed: %d",
                 AospSensorHookParams::kSensorServiceLibPath,
                 err);
        return false;
    }

    AospConvertSymbol targets[] = {
        {"V1", AospSensorHookParams::kConvertV1},
        {"V2", AospSensorHookParams::kConvertV2},
    };

    for (AospConvertSymbol& target : targets) {
        size_t len = strlen(target.name);
        unsigned long hash1 = DjbHash(target.name, len);
        unsigned int hash2 = ElfHashVariant(target.name, len);

        target.vaddr = find_library_symbol(&module_info, target.name, len, hash1, hash2);
        if (target.vaddr != 0) {
            symbols_.push_back(target);
        }
    }

    free_elf_module(&module_info);
    if (symbols_.empty()) {
        SetError("no convertToSensorEvent symbol found");
        return false;
    }
    return true;
}

unsigned long AospSensorHookResolver::VaddrToFileOffset(const char* so_path,
                                                        unsigned long vaddr) {
    int fd = open(so_path, O_RDONLY);
    if (fd < 0) {
        SetError("open %s failed: %s", so_path, strerror(errno));
        return 0;
    }

    Elf64_Ehdr ehdr = {};
    if (read(fd, &ehdr, sizeof(ehdr)) != static_cast<ssize_t>(sizeof(ehdr))) {
        SetError("read ELF header failed");
        close(fd);
        return 0;
    }

    if (memcmp(ehdr.e_ident, ELFMAG, SELFMAG) != 0) {
        SetError("%s is not an ELF file", so_path);
        close(fd);
        return 0;
    }

    if (lseek(fd, ehdr.e_phoff, SEEK_SET) < 0) {
        SetError("lseek program header failed: %s", strerror(errno));
        close(fd);
        return 0;
    }

    for (int i = 0; i < ehdr.e_phnum; ++i) {
        Elf64_Phdr phdr = {};
        if (read(fd, &phdr, sizeof(phdr)) != static_cast<ssize_t>(sizeof(phdr))) {
            SetError("read program header %d failed", i);
            break;
        }

        if (phdr.p_type == PT_LOAD &&
            vaddr >= phdr.p_vaddr &&
            vaddr < phdr.p_vaddr + phdr.p_memsz) {
            unsigned long file_offset =
                vaddr - static_cast<unsigned long>(phdr.p_vaddr) +
                static_cast<unsigned long>(phdr.p_offset);
            close(fd);
            return file_offset;
        }
    }

    SetError("no PT_LOAD segment contains vaddr 0x%lx", vaddr);
    close(fd);
    return 0;
}
