#pragma once
#include <string>

// 本程序只连接现场实机，不包含仿真或远程桥接。
// 夹爪与机械臂一一对应：1 = 机械臂 1 法兰 DO4，2 = 机械臂 2 控制器箱 DO2。
// 现场两个电磁阀均为 ON=打开。更换夹爪或电气极性改变时只修改这里。
inline bool gripper_level(int index, bool open, bool& level, std::string& message) {
    if (index != 1 && index != 2) {
        message = "未知夹爪编号：" + std::to_string(index);
        return false;
    }
    level = open;
    return true;
}
