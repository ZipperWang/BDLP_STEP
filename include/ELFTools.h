// GyroscopeTools.h
// 陀螺仪传感器服务工具 - 头文件

#ifndef GYROSCOPE_TOOLS_H
#define GYROSCOPE_TOOLS_H

#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <android/log.h>
#include <arm_neon.h>

// 定义ELF文件解析结构体
// 哈希表相关信息结构体
typedef struct {
    unsigned int nbucket;        // 桶数量
    unsigned int nchain;         // 链数量
    unsigned int unused;         // 未使用字段
    unsigned int maskwords;      // 掩码词数量
    void* buckets;               // 桶表指针
    void* chain_table;           // 链表表指针
    void* chain_offset;          // 链表偏移
    
    // GNU哈希表相关字段
    unsigned int gnu_bucket_count; // GNU哈希表桶数量
    unsigned int gnu_chain_count;  // GNU哈希表链数量
    unsigned int gnu_shift;        // GNU哈希表移位计数
    unsigned int gnu_min_chain;    // GNU哈希表最小链索引
    
    // GNU哈希表指针
    void* gnu_bloom_filter;  // GNU布隆过滤器指针
    void* gnu_buckets;       // GNU桶数组指针
    void* gnu_chain;         // GNU链数组指针
} HashTableInfo;

// ELF模块信息结构体
typedef struct {
    unsigned char flags;          // 标志位
    size_t file_name_length;      // 文件名长度
    void* file_name;              // 文件名指针
    void* module_base;            // 模块基地址
    size_t module_size;           // 模块大小
    unsigned int section_count;   // 节数量
    unsigned int* section_headers;// 节头表指针
    void* dynsym_section;         // 动态符号表
    void* dynstr_section;         // 动态字符串表
    void* symtab_section;         // 符号表
    void* strtab_section;         // 字符串表
    
    // 安全存储额外信息的字段
    long long special_value;      // 特殊标记值
    void* mapped_memory;          // 映射的内存地址
    size_t sym_count;             // 符号数量
    size_t strtab_offset;         // 字符串表偏移
    int dynsym_count;             // 动态符号数量
    void* dynsym_end;             // 动态符号表结束地址
    
    // 节信息指针
    void* sh_strtab_section;      // 节头字符串表
    void* sh_strtab;              // 节头字符串表数据
    void* gnu_hash_section;       // GNU哈希表节
    void* gnu_hash;               // GNU哈希表数据
    
    // 哈希表信息
    HashTableInfo hash_info;      // 哈希表详细信息
    
    // 保留的填充区域（安全使用）
    char padding[64];
} ElfModuleInfo;


extern void* g_module_base;

// 函数声明
uintptr_t GetSelfBase();
void* get_module_base_by_dl_iterate(const char* module_name);
void free_elf_module(ElfModuleInfo* module_info);
unsigned long find_library_symbol(ElfModuleInfo* module_info, const char* symbol_name, size_t name_length, unsigned long hash1, unsigned int hash2);
int load_elf_library(ElfModuleInfo* module_info, const char* library_path, size_t library_path_len);
size_t get_event_size();

#endif // GYROSCOPE_TOOLS_H