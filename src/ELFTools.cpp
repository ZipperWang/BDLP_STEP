// GyroscopeTools.cpp
// 陀螺仪传感器服务工具 - 源文件
#include <android/api-level.h>
#include <android/log.h>
#include "ELFTools.h"
#include <elf.h>
#include <link.h>
#include <malloc.h>
#include <cerrno>
#include <cstring>

#define LOG_TAG "ELFTools"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

#ifndef SHT_GNU_HASH
#define SHT_GNU_HASH 0x6ffffff6
#endif


// 静态变量：仅存储当前获取的基地址（单线程调用无需互斥锁）
void* g_module_base = NULL;

/**
 * 获取自身模块起始地址
 * @return 自身模块起始地址
 */
uintptr_t GetSelfBase() {
    Dl_info info;
    if (dladdr((void*)GetSelfBase, &info)) {
        return (uintptr_t)info.dli_fbase;
    }
    return 0;
}

// 回调函数：遍历模块时匹配目标
static int dl_iterate_callback(struct dl_phdr_info* info, size_t size, void* data) {
    // 边界检查：避免空指针崩溃
    if (info == NULL || data == NULL || info->dlpi_name == NULL) {
        return 0;
    }

    const char* target_module = (const char*)data;  // 目标模块名
    const char* current_path = info->dlpi_name;     // 当前模块完整路径

    // 匹配目标模块（包含匹配，支持短名/完整路径）
    if (strstr(current_path, target_module) != NULL) {
        g_module_base = (void*)info->dlpi_addr;  // 记录基地址
        return 1;  // 找到后停止遍历
    }

    return 0;  // 未找到，继续遍历
}

/**
* 获取指定模块起始地址
* @param target_module 模块名字
* @return 成功返回模块地址
*/
void* get_module_base_by_dl_iterate(const char* target_module) {
    sleep(3);//延时3s确保所有模块都加载
    g_module_base = nullptr;  // 每次调用前清空旧值，避免残留

    // 入参检查：防止空模块名
    if (target_module == nullptr || strlen(target_module) == 0) {
        LOGE("ERROR：The target module name cannot be empty.");
        return nullptr;
    }

    // 遍历所有模块，匹配目标
    dl_iterate_phdr(dl_iterate_callback, (void*)target_module);

    // 直接返回结果（找到则为基地址，未找到则为NULL）
    if (g_module_base == nullptr) {
        LOGE("Module not found: %s (may not be loaded or name is incorrect)", target_module);
    }
    return g_module_base;
}

/**
 * 释放ELF模块资源
 * @param module_info 模块信息结构体指针
 */
void free_elf_module(ElfModuleInfo* module_info) {
    // 解除内存映射
    void* mapped_addr = module_info->module_base;
    if (mapped_addr) {
        munmap(mapped_addr, module_info->module_size);
        LOGI("[+] Successfully unmapped memory for module");
    }
    
    // 释放动态分配的文件名内存（如果有）
    if ((module_info->flags & 1) != 0) {
        delete[] static_cast<char*>(module_info->file_name);
        LOGI("[+] Successfully freed filename memory for module");
    }
    
    LOGI("[+] Successfully freed ELF module resources");
}

/**
 * 二叉搜索符号表中的符号
 * @param root_node 搜索树的根节点
 * @param symbol_name 要查找的符号名
 * @param name_length 符号名长度
 * @param search_result 用于存储查找结果的指针
 * @return 查找状态，0表示未找到，1表示找到
 */
int binary_search_symbol(void* root_node, const char* symbol_name, size_t name_length, unsigned long* search_result) {
    // 检查参数有效性
    if (!root_node || !symbol_name || !search_result) {
        return 0;
    }

    // 初始化返回值
    *search_result = 0;
    
    // 获取节点字段
    unsigned char* node_ptr = static_cast<unsigned char*>(root_node);
    const char* node_name = static_cast<const char*>(*reinterpret_cast<void**>(node_ptr + 8));
    unsigned long node_address = *reinterpret_cast<unsigned long*>(node_ptr + 16);
    void* left_child = *reinterpret_cast<void**>(node_ptr + 24);
    void* right_child = *reinterpret_cast<void**>(node_ptr + 32);
    
    // 比较节点名称
    if (name_length == 0) {
        name_length = strlen(symbol_name);
    }
    
    size_t node_name_length = strlen(node_name);
    int compare_result = 0;
    
    if (name_length < node_name_length) {
        compare_result = -1;
    } else if (name_length > node_name_length) {
        compare_result = 1;
    } else if (name_length > 0) {
        compare_result = memcmp(symbol_name, node_name, name_length);
    }
    
    // 根据比较结果决定查找方向
    if (compare_result == 0) {
        // 符号名匹配，返回地址
        *search_result = node_address;
        return 1;
    } else if (compare_result < 0 && left_child) {
        // 符号名小于当前节点，在左子树中查找
        return binary_search_symbol(left_child, symbol_name, name_length, search_result);
    } else if (compare_result > 0 && right_child) {
        // 符号名大于当前节点，在右子树中查找
        return binary_search_symbol(right_child, symbol_name, name_length, search_result);
    }
    
    // 未找到符号
    return 0;
}

/**
 * 更新平衡树结构（红黑树）
 * @param root_node 树的根节点指针的指针
 * @param node_to_update 要更新的节点
 * @return 更新后的根节点
 */
void* update_balanced_tree(void** root_node, void* node_to_update) {
    if (!root_node || !node_to_update) {
        return nullptr;
    }

    void* parent_node = nullptr;
    void* grandparent_node = nullptr;
    void* uncle_node = nullptr;
    void* current_node = node_to_update;
    
    // 获取节点的父节点
    parent_node = *reinterpret_cast<void**>(reinterpret_cast<char*>(current_node) + 40);
    
    // 检查父节点是否为nullptr或根节点
    if (!parent_node || parent_node == *root_node) {
        // 如果是根节点或父节点是根节点，则将节点设为黑色
        unsigned char* node_color = reinterpret_cast<unsigned char*>(reinterpret_cast<char*>(current_node) + 48);
        *node_color = 0; // 0表示黑色，1表示红色
        return *root_node;
    }
    
    // 检查父节点颜色是否为黑色
    unsigned char* parent_color = reinterpret_cast<unsigned char*>(reinterpret_cast<char*>(parent_node) + 48);
    if (*parent_color == 0) {
        // 父节点是黑色，无需平衡
        return *root_node;
    }
    
    // 获取祖父节点
    grandparent_node = *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 40);
    
    // 确定叔叔节点
    if (parent_node == *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 24)) {
        // 父节点是祖父节点的左子节点
        uncle_node = *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 32);
    } else {
        // 父节点是祖父节点的右子节点
        uncle_node = *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 24);
    }
    
    // 检查叔叔节点颜色
    unsigned char uncle_color = 0;
    if (uncle_node) {
        uncle_color = *reinterpret_cast<unsigned char*>(reinterpret_cast<char*>(uncle_node) + 48);
    }
    
    // 情况1：叔叔节点是红色
    if (uncle_node && uncle_color == 1) {
        // 将父节点和叔叔节点设为黑色
        *parent_color = 0;
        *reinterpret_cast<unsigned char*>(reinterpret_cast<char*>(uncle_node) + 48) = 0;
        
        // 将祖父节点设为红色
        *reinterpret_cast<unsigned char*>(reinterpret_cast<char*>(grandparent_node) + 48) = 1;
        
        // 递归更新祖父节点
        return update_balanced_tree(root_node, grandparent_node);
    }
    
    // 情况2和3：叔叔节点是黑色，需要旋转
    // 这里实现了简化的旋转逻辑，具体旋转方向根据节点位置确定
    
    // 检查当前节点是否是父节点的右子节点且父节点是祖父节点的左子节点
    if (current_node == *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 32) && 
        parent_node == *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 24)) {
        // 左旋转父节点
        *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 24) = current_node;
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 32) = 
            *reinterpret_cast<void**>(reinterpret_cast<char*>(current_node) + 24);
        *reinterpret_cast<void**>(reinterpret_cast<char*>(current_node) + 24) = parent_node;
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 40) = current_node;
        if (*reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 32)) {
            *reinterpret_cast<void**>(reinterpret_cast<char*>(*reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 32)) + 40) = parent_node;
        }
        *reinterpret_cast<void**>(reinterpret_cast<char*>(current_node) + 40) = grandparent_node;
        
        // 交换父节点和当前节点
        void* temp = parent_node;
        parent_node = current_node;
        current_node = temp;
    }
    // 检查当前节点是否是父节点的左子节点且父节点是祖父节点的右子节点
    else if (current_node == *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 24) && 
             parent_node == *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 32)) {
        // 右旋转父节点
        *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 32) = current_node;
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 24) = 
            *reinterpret_cast<void**>(reinterpret_cast<char*>(current_node) + 32);
        *reinterpret_cast<void**>(reinterpret_cast<char*>(current_node) + 32) = parent_node;
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 40) = current_node;
        if (*reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 24)) {
            *reinterpret_cast<void**>(reinterpret_cast<char*>(*reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 24)) + 40) = parent_node;
        }
        *reinterpret_cast<void**>(reinterpret_cast<char*>(current_node) + 40) = grandparent_node;
        
        // 交换父节点和当前节点
        void* temp = parent_node;
        parent_node = current_node;
        current_node = temp;
    }
    
    // 现在执行第二次旋转
    
    // 检查父节点是否是祖父节点的左子节点
    if (parent_node == *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 24)) {
        // 右旋转祖父节点
        if (grandparent_node == *root_node) {
            *root_node = parent_node;
        } else {
            void* great_grandparent = *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 40);
            if (great_grandparent) {
                if (*reinterpret_cast<void**>(reinterpret_cast<char*>(great_grandparent) + 24) == grandparent_node) {
                    *reinterpret_cast<void**>(reinterpret_cast<char*>(great_grandparent) + 24) = parent_node;
                } else {
                    *reinterpret_cast<void**>(reinterpret_cast<char*>(great_grandparent) + 32) = parent_node;
                }
            }
        }
        
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 40) = 
            *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 40);
        *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 24) = 
            *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 32);
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 32) = grandparent_node;
        *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 40) = parent_node;
        
        if (*reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 24)) {
            *reinterpret_cast<void**>(reinterpret_cast<char*>(*reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 24)) + 40) = grandparent_node;
        }
    }
    // 父节点是祖父节点的右子节点
    else {
        // 左旋转祖父节点
        if (grandparent_node == *root_node) {
            *root_node = parent_node;
        } else {
            void* great_grandparent = *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 40);
            if (great_grandparent) {
                if (*reinterpret_cast<void**>(reinterpret_cast<char*>(great_grandparent) + 24) == grandparent_node) {
                    *reinterpret_cast<void**>(reinterpret_cast<char*>(great_grandparent) + 24) = parent_node;
                } else {
                    *reinterpret_cast<void**>(reinterpret_cast<char*>(great_grandparent) + 32) = parent_node;
                }
            }
        }
        
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 40) = 
            *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 40);
        *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 32) = 
            *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 24);
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent_node) + 24) = grandparent_node;
        *reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 40) = parent_node;
        
        if (*reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 32)) {
            *reinterpret_cast<void**>(reinterpret_cast<char*>(*reinterpret_cast<void**>(reinterpret_cast<char*>(grandparent_node) + 32)) + 40) = grandparent_node;
        }
    }
    
    // 调整颜色
    *parent_color = 0; // 父节点设为黑色
    *reinterpret_cast<unsigned char*>(reinterpret_cast<char*>(grandparent_node) + 48) = 1; // 祖父节点设为红色
    
    return *root_node;
}

/**
 * 将符号添加到符号表（平衡树结构）
 * @param root_node 符号表根节点指针的指针
 * @param symbol_name 符号名称
 * @param symbol_address 符号地址
 * @param symbol_name_length 符号名称长度
 * @return 添加后的根节点
 */
void* add_symbol_to_table(void** root_node, const char* symbol_name, unsigned long symbol_address, size_t symbol_name_length) {
    if (!root_node || !symbol_name) {
        return nullptr;
    }

    // 为新节点分配内存（假设节点大小为64字节）
    void* new_node = malloc(64);
    if (!new_node) {
        return nullptr;
    }

    // 初始化节点字段
    memset(new_node, 0, 64);
    
    // 存储节点ID（简单自增）
    static unsigned long node_id_counter = 0;
    *reinterpret_cast<unsigned long*>(new_node) = ++node_id_counter;
    
    // 存储符号名称指针和地址
    *reinterpret_cast<void**>(reinterpret_cast<char*>(new_node) + 8) = const_cast<char*>(symbol_name);
    *reinterpret_cast<unsigned long*>(reinterpret_cast<char*>(new_node) + 16) = symbol_address;
    
    // 初始颜色设为红色
    *reinterpret_cast<unsigned char*>(reinterpret_cast<char*>(new_node) + 48) = 1;

    // 如果树为空，新节点成为根节点
    if (!*root_node) {
        *root_node = new_node;
        // 根节点必须是黑色
        *reinterpret_cast<unsigned char*>(reinterpret_cast<char*>(new_node) + 48) = 0;
        return *root_node;
    }

    // 在树中找到合适的位置插入新节点
    void* current = *root_node;
    void* parent = nullptr;
    int compare_result = 0;
    
    while (current) {
        parent = current;
        
        // 比较符号名
        const char* current_name = *reinterpret_cast<const char**>(reinterpret_cast<char*>(current) + 8);
        size_t current_name_length = strlen(current_name);
        
        if (symbol_name_length < current_name_length) {
            compare_result = -1;
        } else if (symbol_name_length > current_name_length) {
            compare_result = 1;
        } else {
            compare_result = memcmp(symbol_name, current_name, symbol_name_length);
        }
        
        if (compare_result < 0) {
            current = *reinterpret_cast<void**>(reinterpret_cast<char*>(current) + 24); // 左子节点
        } else if (compare_result > 0) {
            current = *reinterpret_cast<void**>(reinterpret_cast<char*>(current) + 32); // 右子节点
        } else {
            // 符号已存在，释放新节点并返回原根节点
            free(new_node);
            return *root_node;
        }
    }
    
    // 设置新节点的父节点
    *reinterpret_cast<void**>(reinterpret_cast<char*>(new_node) + 40) = parent;
    
    // 将新节点连接到父节点
    if (compare_result < 0) {
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent) + 24) = new_node; // 作为左子节点
    } else {
        *reinterpret_cast<void**>(reinterpret_cast<char*>(parent) + 32) = new_node; // 作为右子节点
    }
    
    // 更新树的平衡性
    return update_balanced_tree(root_node, new_node);
}

/**
 * 在线性表中查找符号
 * @param module_info 模块信息结构体指针
 * @param symbol_name 要查找的符号名
 * @param name_length 符号名长度
 * @return 符号地址，如果未找到返回0
 */
unsigned long find_symbol_linear(ElfModuleInfo* module_info, const char* symbol_name, size_t name_length) {
    LOGI("[+] Searching symbol %s in linear tables", symbol_name);
    
    // 预计算名称长度，避免重复计算
    size_t calculated_length = (name_length == 0) ? strlen(symbol_name) : name_length;
    
    // 优先检查动态符号表
    if (module_info->dynsym_section != nullptr && module_info->dynstr_section != nullptr) {
        LOGI("[+] Checking dynamic symbol table");
        
        // 遍历动态符号表中的所有符号
        size_t symbol_count = module_info->dynsym_count;
        // 如果动态符号表计数为0，尝试使用安全的动态计算方式
        if (symbol_count == 0 && module_info->dynsym_end && module_info->dynsym_section) {
            symbol_count = (reinterpret_cast<char*>(module_info->dynsym_end) - 
                           reinterpret_cast<char*>(module_info->dynsym_section)) / 24;
            if (symbol_count > 10000) { // 合理性检查，避免过大的计数
                symbol_count = 10000;
            }
        }
        
        if (symbol_count > 0) {
            for (size_t i = 0; i < symbol_count; ++i) {
                // 计算当前符号在符号表中的偏移
                size_t symbol_offset = i * 24; // 假设每个符号条目占24字节
                
                // 检查符号类型（获取符号类型字段的最后4位）
                unsigned char symbol_type = (*reinterpret_cast<unsigned char*>(
                    reinterpret_cast<char*>(module_info->dynsym_section) + symbol_offset + 4)) & 0xF;
                
                // 计算符号名在字符串表中的偏移
                unsigned int name_offset = *reinterpret_cast<unsigned int*>(
                    reinterpret_cast<char*>(module_info->dynsym_section) + symbol_offset);
                
                // 获取符号名
                const char* current_name = reinterpret_cast<const char*>(
                    module_info->dynstr_section) + name_offset;
                
                // 检查符号类型是否为函数或对象，并且符号名不为空
                if ((symbol_type <= 2) && current_name[0] != '\0') {
                    // 如果名称长度匹配且内容相同，则找到目标符号
                    if (strlen(current_name) == calculated_length && 
                        !memcmp(symbol_name, current_name, calculated_length)) {
                        // 获取符号值（地址）
                        unsigned long addr = *reinterpret_cast<unsigned long*>(
                            reinterpret_cast<char*>(module_info->dynsym_section) + symbol_offset + 8);
                        LOGI("[+] Found symbol %s at address 0x%lx in dynsym section", symbol_name, addr);
                        return addr;
                    }
                }
            }
        }
    }
    
    // 如果动态符号表中未找到，尝试使用静态符号表
    if (module_info->symtab_section != nullptr && module_info->strtab_section != nullptr) {
        LOGI("[+] Checking static symbol table");
        
        // 使用安全的符号计数字段
        size_t symbol_count = module_info->sym_count;
        
        if (symbol_count > 0) {
            for (size_t i = 0; i < symbol_count; ++i) {
                // 计算当前符号在符号表中的偏移
                size_t symbol_offset = i * 24; // 假设每个符号条目占24字节
                
                // 检查符号类型（获取符号类型字段的最后4位）
                unsigned char symbol_type = (*reinterpret_cast<unsigned char*>(
                    reinterpret_cast<char*>(module_info->symtab_section) + symbol_offset + 4)) & 0xF;
                
                // 计算符号名在字符串表中的偏移
                unsigned int name_offset = *reinterpret_cast<unsigned int*>(
                    reinterpret_cast<char*>(module_info->symtab_section) + symbol_offset);
                
                // 获取符号名
                const char* current_name = reinterpret_cast<const char*>(
                    module_info->strtab_section) + name_offset;
                
                // 检查符号类型是否为函数或对象，并且符号名不为空
                if ((symbol_type <= 2) && current_name[0] != '\0') {
                    // 如果名称长度匹配且内容相同，则找到目标符号
                    if (strlen(current_name) == calculated_length && 
                        !memcmp(symbol_name, current_name, calculated_length)) {
                        // 获取符号值（地址）
                        unsigned long addr = *reinterpret_cast<unsigned long*>(
                            reinterpret_cast<char*>(module_info->symtab_section) + symbol_offset + 8);
                        LOGI("Found symbol %s at address 0x%lx in symtab section", symbol_name, addr);
                        return addr;
                    }
                }
            }
        } else {
            LOGE("[-] Symbol count is zero for static symbol table");
        }
    } else if (module_info->symtab_section == nullptr || module_info->strtab_section == nullptr) {
        LOGE("[-] Invalid symbol table or string table in module");
    }
    
    // 如果未找到匹配的符号，返回0
    LOGE("[-] Symbol %s not found in any symbol table", symbol_name);
    return 0;
}

/**
 * 在动态库中查找指定的函数符号
 * @param module_info 模块信息结构体指针
 * @param symbol_name 要查找的符号名
 * @param name_length 符号名长度
 * @param hash1 第一种哈希值
 * @param hash2 第二种哈希值
 * @return 符号地址，如果未找到返回0
 */
unsigned long find_library_symbol(ElfModuleInfo* module_info, const char* symbol_name, size_t name_length,unsigned long hash1, unsigned int hash2) {
    LOGI("[+] Searching library symbol %s with hash1=0x%lx, hash2=0x%x", symbol_name, hash1, hash2);
    
    // 尝试通过GNU哈希表查找符号
    unsigned long symbol_addr = 0;
    
    // 检查是否有额外的哈希表查找方法（GNU哈希表）
    if (module_info->gnu_hash_section != nullptr && module_info->special_value != -4396LL) {
        // 尝试通过GNU哈希表查找符号
        unsigned int gnu_bucket_count = module_info->hash_info.gnu_bucket_count;
        
        if (gnu_bucket_count > 0) {
            unsigned int gnu_chain_count = module_info->hash_info.gnu_chain_count;
            
            if (gnu_chain_count > 0) {
                // 获取GNU哈希表的控制信息
                unsigned int shift_count = module_info->hash_info.gnu_shift;
                
                // 检查哈希值是否在布隆过滤器中
                void* bloom_filter = module_info->hash_info.gnu_bloom_filter;
                
                if (bloom_filter != nullptr) {
                    unsigned long long bloom_mask = ((1ULL << ((hash1 >> shift_count) & 0x3F)) | 
                                                     (1ULL << (hash1 & 0x3F)));
                    
                    unsigned long long bucket_bloom = *reinterpret_cast<unsigned long long*>(
                        reinterpret_cast<char*>(bloom_filter) + 8 * ((hash1 >> 6) % gnu_chain_count));
                    
                    // 如果布隆过滤器中没有匹配，跳过GNU哈希表查找
                    if ((bloom_mask & ~bucket_bloom) != 0) {
                        // 符号不在布隆过滤器中，跳过GNU哈希表查找
                    } else {
                        // 获取GNU哈希表的桶数组
                        void* gnu_buckets = module_info->hash_info.gnu_buckets;
                        
                        if (gnu_buckets != nullptr) {
                            // 计算桶索引
                            unsigned int bucket_index = hash1 % gnu_bucket_count;
                            
                            // 获取链索引
                            unsigned int chain_index = *reinterpret_cast<unsigned int*>(
                                reinterpret_cast<char*>(gnu_buckets) + 4 * bucket_index);
                            
                            // 获取链数组
                            void* gnu_chain = module_info->hash_info.gnu_chain;
                            
                            unsigned int min_chain = module_info->hash_info.gnu_min_chain;
                            
                            if (chain_index >= min_chain && gnu_chain != nullptr) {
                                // 遍历GNU哈希表链
                                while (1) {
                                    // 获取当前链项的哈希值
                                    unsigned int current_hash = *reinterpret_cast<unsigned int*>(
                                        reinterpret_cast<char*>(gnu_chain) + 4 * chain_index);
                                    
                                    // 检查哈希值是否匹配（允许有1位差异）
                                    if ((current_hash ^ static_cast<unsigned int>(hash1)) <= 1) {
                                        // 计算符号在符号表中的偏移
                                        size_t symbol_offset = 24 * chain_index; // 每个符号条目占24字节
                                        
                                        // 获取符号名在字符串表中的偏移
                                        unsigned int name_offset = *reinterpret_cast<unsigned int*>(
                                            reinterpret_cast<char*>(module_info->dynsym_section) + symbol_offset);
                                        
                                        // 获取符号名
                                        const char* current_name = reinterpret_cast<const char*>(
                                            module_info->dynstr_section) + name_offset;
                                        
                                        // 比较符号名
                                        if (name_length == strlen(current_name) && 
                                            (!name_length || !memcmp(symbol_name, current_name, name_length))) {
                                            // 找到匹配的符号，获取地址
                                            symbol_addr = *reinterpret_cast<unsigned long*>(
                                                reinterpret_cast<char*>(module_info->dynsym_section) + 
                                                symbol_offset + 8);
                                            
                                            // 记录日志
                                            if (symbol_addr != 0) {
                                                LOGI("[+] Found JNI method %s at offset %p in %s at dynsym section by gnu hash",
                                                     symbol_name, reinterpret_cast<void*>(symbol_addr), 
                                                     reinterpret_cast<const char*>(module_info->file_name));
                                            }
                                            break;
                                        }
                                    }
                                    
                                    // 继续查找下一个符号
                                    chain_index++;
                                    
                                    // 检查是否到达链末尾（最低位为1表示链结束）
                                    if ((current_hash & 1) != 0) {
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    
    // 如果GNU哈希查找失败，尝试通过ELF哈希表查找
    if (symbol_addr == 0) {
        unsigned int bucket_count = module_info->hash_info.nbucket;
        
        if (bucket_count > 0) {
            // 计算桶索引
            unsigned int bucket_index = hash2 % bucket_count;
            
            // 获取哈希表中的链索引
            if (module_info->hash_info.buckets != nullptr) {
                unsigned int chain_index = *reinterpret_cast<unsigned int*>(
                    reinterpret_cast<char*>(module_info->hash_info.buckets) + 4 * bucket_index);
                
                if (chain_index > 0) {
                    // 获取动态符号表和动态字符串表
                    void* dynsym = module_info->dynsym_section;
                    void* dynstr = module_info->dynstr_section;
                    void* hash_chain = module_info->hash_info.chain_table;
                    
                    // 保存当前链索引用于循环
                    unsigned int current_chain_index = chain_index;
                    
                    while (1) {
                        // 计算符号在符号表中的偏移
                        size_t symbol_offset = 24 * current_chain_index; // 每个符号条目占24字节
                        
                        // 获取符号名在字符串表中的偏移
                        unsigned int name_offset = *reinterpret_cast<unsigned int*>(
                            reinterpret_cast<char*>(dynsym) + symbol_offset);
                        
                        // 获取符号名
                        const char* current_name = reinterpret_cast<const char*>(
                            dynstr) + name_offset;
                        
                        // 比较符号名
                        if (name_length == strlen(current_name) && 
                            (!name_length || !memcmp(symbol_name, current_name, name_length))) {
                            // 找到匹配的符号，获取地址
                            symbol_addr = *reinterpret_cast<unsigned long*>(
                                reinterpret_cast<char*>(dynsym) + symbol_offset + 8);
                            
                            // 记录日志
                            if (symbol_addr != 0) {
                                LOGI("[+] Found JNI method %s at offset %p in %s at dynsym section by elf hash",
                                     symbol_name, reinterpret_cast<void*>(symbol_addr), 
                                     reinterpret_cast<const char*>(module_info->file_name));
                            }
                            break;
                        }
                        
                        // 获取下一个链索引
                        if (hash_chain != nullptr) {
                            current_chain_index = *reinterpret_cast<unsigned int*>(
                                reinterpret_cast<char*>(hash_chain) + 4 * current_chain_index);
                        }
                        
                        if (current_chain_index == 0) {
                            break; // 到达链表末尾
                        }
                    }
                }
            }
        }
    }
    
    // 如果哈希表查找失败，尝试在线性表中查找
    if (symbol_addr == 0) {
        symbol_addr = find_symbol_linear(module_info, symbol_name, name_length);
        
        // 记录日志
        if (symbol_addr != 0) {
            LOGI("[+] Found JNI method %s at offset %p in %s at symtab section by linear lookup",
                 symbol_name, reinterpret_cast<void*>(symbol_addr), 
                 reinterpret_cast<const char*>(module_info->file_name));
        }
    }
    
    // 添加关于返回地址性质的详细信息
    if (symbol_addr != 0) {
        LOGI("[+] Returning symbol %s address: 0x%lx (NOTE: This is an offset within the module, not absolute address)", symbol_name, symbol_addr);
    } else {
        LOGE("[-] Failed to find symbol %s in library", symbol_name);
    }
    
    return symbol_addr;
}

// 加载并解析ELF库文件
// @param module_info 存储ELF模块信息的结构体指针
// @param library_path 库文件路径
// @param flags 额外标志（目前未使用）
// @return 成功返回0，失败返回-1
int load_elf_library(ElfModuleInfo* module_info, const char* library_path, size_t library_path_len) {
    // 检查路径长度是否超出范围
    if (library_path_len >= 0xFFFFFFFFFFFFFFF0LL) {
        LOGI("[-] File path length exceeds limit");
    }
    
    // 根据路径长度决定文件名存储方式
    char* file_name_ptr;
    size_t file_name_buffer_size;
    
    if (library_path_len >= 0x17) {
        // 路径较长，动态分配内存
        file_name_buffer_size = (library_path_len + 16) & 0xFFFFFFFFFFFFFFF0LL;
        file_name_ptr = new char[file_name_buffer_size];
        module_info->file_name_length = library_path_len;
        module_info->file_name = file_name_ptr;
        module_info->flags = file_name_buffer_size | 1;
    } else {
        // 路径较短，直接存储在结构体中
        module_info->flags = 2 * library_path_len;
        file_name_ptr = reinterpret_cast<char*>(module_info) + 1;
    }
    
    // 复制文件名
    if (library_path_len > 0) {
        memcpy(file_name_ptr, library_path, library_path_len);
    }
    
    // 确保文件名以null结尾
    file_name_ptr[library_path_len] = '\0';
    
    // 初始化结构体字段
    module_info->module_base = nullptr;
    module_info->module_size = 0;
    memset(&module_info->padding[0], 0, sizeof(module_info->padding));
    
    // 初始化扩展字段
    module_info->special_value = -4396LL;
    module_info->mapped_memory = nullptr;
    module_info->sym_count = 0;
    module_info->strtab_offset = 0;
    module_info->dynsym_count = 0;
    module_info->dynsym_end = nullptr;
    module_info->sh_strtab_section = nullptr;
    module_info->sh_strtab = nullptr;
    module_info->gnu_hash_section = nullptr;
    module_info->gnu_hash = nullptr;
    memset(&module_info->hash_info, 0, sizeof(module_info->hash_info));
    
    // 初始化解析相关字段
    module_info->section_count = 0;
    module_info->section_headers = nullptr;
    module_info->dynsym_section = nullptr;
    module_info->dynstr_section = nullptr;
    module_info->symtab_section = nullptr;
    module_info->strtab_section = nullptr;
    
    LOGI("[+] Loading ELF library: %s", file_name_ptr);
    
    // 确定文件路径指针
    const char* file_path_to_open = (module_info->flags & 1) ? 
                                    reinterpret_cast<const char*>(module_info->file_name) : 
                                    reinterpret_cast<const char*>(module_info) + 1;
    
    // 打开文件
    int file_descriptor = open(file_path_to_open, 0);
    if (file_descriptor < 0) {
        LOGE("[-] Failed to open %s", file_path_to_open);
        return -1;
    }
    
    // 获取文件大小
    off_t file_size = lseek(file_descriptor, 0, SEEK_END);
    module_info->module_size = file_size;
    
    if (file_size <= 0) {
        LOGE("[-] lseek() failed");
        return -1;
    }
    
    // 映射文件到内存
    void* mapped_memory = mmap(nullptr, file_size, PROT_READ, MAP_SHARED, file_descriptor, 0);
    close(file_descriptor);
    
    // 存储映射地址
    module_info->mapped_memory = mapped_memory;
    
    // 设置模块基地址
    module_info->module_base = mapped_memory;
    
    // 检查模块基地址是否有效
    if (!module_info->module_base) {
        LOGE("[-] initModuleBase InValid");
        return -1;
    }
    
    // 获取ELF头部信息
    Elf64_Ehdr* elf_header = reinterpret_cast<Elf64_Ehdr*>(mapped_memory);
    Elf64_Shdr* section_headers = reinterpret_cast<Elf64_Shdr*>(
        reinterpret_cast<char*>(mapped_memory) + elf_header->e_shoff);
    
    // 存储节头表指针
    module_info->section_headers = reinterpret_cast<unsigned int*>(section_headers);
    
    // 遍历所有节头
    if (elf_header->e_shnum > 0) {
        unsigned int section_index = 0;
        const char* section_names_strtab = reinterpret_cast<const char*>(
            reinterpret_cast<char*>(mapped_memory) + 
            section_headers[elf_header->e_shstrndx].sh_offset);
        
        do {
            Elf64_Shdr* current_section = &section_headers[section_index];
            const char* section_name = section_names_strtab + current_section->sh_name;
            
            // 根据节类型进行处理
            switch (current_section->sh_type) {
                case SHT_PROGBITS:
                    // 处理程序段，检查是否需要更新特殊标记值
                    if (module_info->dynsym_section && 
                        module_info->dynstr_section && 
                        module_info->special_value == -4396LL) {
                        module_info->special_value = current_section->sh_addr - current_section->sh_offset;
                    }
                    break;
                    
                case SHT_SYMTAB:
                    // 处理符号表
                    if (strcmp(section_name, ".symtab") == 0) {
                        module_info->sym_count = current_section->sh_size / current_section->sh_entsize;
                        module_info->symtab_section = reinterpret_cast<char*>(mapped_memory) + current_section->sh_offset;
                    }
                    break;
                    
                case SHT_STRTAB:
                    // 处理字符串表
                    if (module_info->special_value == -4396LL) {
                        module_info->sh_strtab_section = current_section;
                        module_info->sh_strtab = reinterpret_cast<char*>(mapped_memory) + current_section->sh_offset;
                    }
                    if (strcmp(section_name, ".strtab") == 0) {
                        module_info->strtab_offset = current_section->sh_offset;
                    }
                    break;
                    
                case SHT_DYNSYM:
                    // 处理动态符号表 - 修复内存越界问题
                    // 使用结构体已有字段代替越界访问
                    module_info->dynsym_section = reinterpret_cast<char*>(mapped_memory) + current_section->sh_offset;
                    // 计算并保存动态符号表结束地址在安全区域
                    module_info->dynsym_end = reinterpret_cast<char*>(mapped_memory) + current_section->sh_offset + current_section->sh_size;
                    // 计算动态符号数量并存储在安全区域
                    module_info->dynsym_count = (current_section->sh_size / current_section->sh_entsize);
                    LOGI("[+] Dynamic symbol table start: 0x%p, end: 0x%p, size: 0x%llx bytes, count: %d",
                         module_info->dynsym_section,
                         module_info->dynsym_end,
                         static_cast<unsigned long long>(current_section->sh_size),
                         module_info->dynsym_count);
                    break;
                    
                case SHT_GNU_HASH:
                    // 处理GNU哈希表
                    if (module_info->special_value == -4396LL) {
                        module_info->gnu_hash_section = current_section;
                        module_info->gnu_hash = reinterpret_cast<char*>(mapped_memory) + current_section->sh_offset;
                        
                        // 初始化GNU哈希表相关字段
                        if (module_info->gnu_hash) {
                            unsigned int* gnu_hash_header = reinterpret_cast<unsigned int*>(module_info->gnu_hash);
                            module_info->hash_info.gnu_bucket_count = gnu_hash_header[0];
                            module_info->hash_info.gnu_chain_count = gnu_hash_header[1];
                            module_info->hash_info.gnu_shift = gnu_hash_header[2];
                            module_info->hash_info.gnu_min_chain = 2;
                            
                            // 计算布隆过滤器和桶的位置
                            unsigned int bloom_size = gnu_hash_header[2] == 0 ? 0 : 
                                ((gnu_hash_header[1] + 15) / 16) * 4;
                            
                            module_info->hash_info.gnu_bloom_filter = 
                                gnu_hash_header + 3; // 布隆过滤器开始于头部之后
                            module_info->hash_info.gnu_buckets = 
                                reinterpret_cast<char*>(module_info->hash_info.gnu_bloom_filter) + bloom_size;
                            module_info->hash_info.gnu_chain = 
                                reinterpret_cast<char*>(module_info->hash_info.gnu_buckets) + 
                                module_info->hash_info.gnu_bucket_count * 4;
                            
                            LOGI("[+] GNU Hash initialized: bucket_count=%u, chain_count=%u, shift=%u",
                                 module_info->hash_info.gnu_bucket_count,
                                 module_info->hash_info.gnu_chain_count,
                                 module_info->hash_info.gnu_shift);
                        }
                    }
                    break;
                    
                case SHT_HASH:
                    // 处理传统哈希表 - 使用安全的结构体字段存储
                    if (current_section->sh_type == 1879048182) {
                        unsigned int* hash_table = reinterpret_cast<unsigned int*>(
                            reinterpret_cast<char*>(mapped_memory) + current_section->sh_offset);
                        unsigned int* buckets = hash_table + 4;
                        
                        // 存储哈希表参数到安全字段
                        module_info->hash_info.nbucket = hash_table[0];
                        module_info->hash_info.nchain = hash_table[1];
                        module_info->hash_info.unused = hash_table[2];
                        
                        unsigned int* chain_table = &hash_table[2 * hash_table[2] + 4];
                        module_info->hash_info.maskwords = hash_table[3];
                        
                        module_info->hash_info.buckets = buckets;
                        module_info->hash_info.chain_table = chain_table;
                        module_info->hash_info.chain_offset = 
                            reinterpret_cast<char*>(chain_table) + 4 * hash_table[0] - 4 * hash_table[1];
                    }
                    break;
                    
                // 其他节类型忽略
                default:
                    break;
            }
            
            section_index++;
        } while (section_index < elf_header->e_shnum);
        
        // 设置节数量
        module_info->section_count = elf_header->e_shnum;
    }
    
    // 查找.dynstr节（动态字符串表）
    if (elf_header->e_shnum > 0 && elf_header->e_shstrndx != SHN_UNDEF) {
        Elf64_Shdr* section_headers = reinterpret_cast<Elf64_Shdr*>(module_info->section_headers);
        const char* section_names_strtab = nullptr;
        
        // 使用安全的mapped_memory字段
        if (module_info->mapped_memory) {
            section_names_strtab = reinterpret_cast<const char*>(
                reinterpret_cast<char*>(module_info->mapped_memory) + 
                section_headers[elf_header->e_shstrndx].sh_offset);
        }
        
        if (section_names_strtab) {
            for (unsigned int i = 0; i < elf_header->e_shnum; i++) {
                const char* section_name = section_names_strtab + section_headers[i].sh_name;
                if (strcmp(section_name, ".dynstr") == 0) {
                    module_info->dynstr_section = 
                        reinterpret_cast<char*>(module_info->mapped_memory) + 
                        section_headers[i].sh_offset;
                    LOGI("[+] Found .dynstr section at offset 0x%llx",
                         static_cast<unsigned long long>(section_headers[i].sh_offset));
                    break;
                }
            }
        }
    }
    
    LOGI("[+] Successfully parsed ELF library structure");
    return 0;
}


// 获取当前系统的版本配置
size_t get_event_size()
{
    int api = android_get_device_api_level();
    LOGI("API level: %d", api);

    if (api == 28) { // Android 9（HAL V1.0）
        return 32;
    } else if (api == 29) { // Android 10（HAL V2.0）
        return 48;
    } else if (api >= 30 && api <= 33) { // Android 11-13（AIDL早期）
        return 80;
    } else { // Android 14-16（API 34-36，AIDL稳定版）
        return 96;
    }
}
