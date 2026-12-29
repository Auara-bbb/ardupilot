#pragma once

/// @file   DroneShowRGBStatusStream.h
/// @brief  RGB 灯光状态流抽象接口（对应缺陷 D-07）
///
/// 设计意图：把"把灯光颜色发给外部进程可视化"这类平台相关 I/O 从飞行库
/// 核心中剥离。AC_DroneShowManager 只依赖本抽象接口；具体后端（如 SITL
/// 的 UDP socket）由 create() 在编译期选择，真机目标返回 nullptr，
/// 库核心因此不再出现任何 SITL 条件编译。

#include <stdint.h>

class DroneShowRGBStatusStream {
public:
    virtual ~DroneShowRGBStatusStream() {}

    // 把当前颜色发给状态流。实现必须非阻塞，失败按尽力而为处理
    // （静默忽略，不影响飞行逻辑）。
    virtual void send(uint8_t sysid, uint8_t red, uint8_t green, uint8_t blue) = 0;

    // 编译期选择当前目标的后端；无状态流能力的目标返回 nullptr。
    static DroneShowRGBStatusStream* create();
};
