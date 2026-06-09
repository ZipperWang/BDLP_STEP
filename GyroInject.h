// Created by s2049 on 26-1-20.
//

#ifndef GYROINJECT_H
#define GYROINJECT_H

namespace GyroInject {
    bool initHook();
}

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <fcntl.h>
#include <unistd.h>
#include <ctype.h>

#define SYSTEM_SERVER_NAME "system_server"
#define SENSOR_SERVICE_LIB "libsensorservice.so"

int get_system_server_pid();
int get_module_base_addr(int pid, const char* module_name, unsigned long* base);
int get_sensorservice_base(unsigned long* base);

#endif //GYROINJECT_H