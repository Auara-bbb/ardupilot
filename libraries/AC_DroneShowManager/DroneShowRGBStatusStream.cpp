/// @file   DroneShowRGBStatusStream.cpp
/// @brief  RGB 状态流后端的编译期选择（唯一的 HAL_BOARD 分支点）

#include <new>

#include <AP_HAL/AP_HAL.h>

#include "DroneShowRGBStatusStream.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
#  include "DroneShowRGBStatusStream_SITL.h"
#endif

DroneShowRGBStatusStream* DroneShowRGBStatusStream::create()
{
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // SITL：创建 UDP socket 后端用于可视化
    return new (std::nothrow) DroneShowRGBStatusStream_SITL();
#else
    // 真机：无状态流
    return nullptr;
#endif
}
