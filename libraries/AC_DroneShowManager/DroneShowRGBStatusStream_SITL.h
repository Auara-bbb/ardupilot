#pragma once

/// @file   DroneShowRGBStatusStream_SITL.h
/// @brief  RGB 状态流的 SITL 后端：经 UDP socket 转发灯光颜色
///
/// socket 与平台头文件只出现在本文件中；飞行库核心不再包含任何
/// SITL 条件编译（缺陷 D-07 的整改方式）。

#include "DroneShowRGBStatusStream.h"

#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#  include <AP_HAL/utility/Socket_native.h>

class DroneShowRGBStatusStream_SITL : public DroneShowRGBStatusStream {
public:
    DroneShowRGBStatusStream_SITL() :
        _sock(true),
        _open(false)
    {
        open();
    }

    void send(uint8_t sysid, uint8_t red, uint8_t green, uint8_t blue) override;

private:
    bool open();

    SocketAPM_native _sock;
    bool _open;
};
#endif
