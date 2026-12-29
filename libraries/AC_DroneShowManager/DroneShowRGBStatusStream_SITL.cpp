/// @file   DroneShowRGBStatusStream_SITL.cpp
/// @brief  RGB 状态流的 SITL 后端实现（UDP socket）

#include "DroneShowRGBStatusStream_SITL.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL

#include "DroneShow_Constants.h"

bool DroneShowRGBStatusStream_SITL::open()
{
#if defined(RGB_SOCKET_PORT)
    if (_open) {
        return true;
    }

    if (!_sock.connect("127.0.0.1", RGB_SOCKET_PORT)) {
        return false;
    }

    _sock.set_blocking(false);
    _open = true;
#endif

    return true;
}

void DroneShowRGBStatusStream_SITL::send(uint8_t sysid, uint8_t red, uint8_t green, uint8_t blue)
{
    if (!_open) {
        return;
    }

    const uint8_t data[4] = { sysid, red, green, blue };
    _sock.send(data, sizeof(data));
}

#endif // CONFIG_HAL_BOARD == HAL_BOARD_SITL
