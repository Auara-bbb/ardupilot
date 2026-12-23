#include "AC_DroneShowManager.h" // 引入无人机表演管理器头文件
#include "DroneShow_Constants.h" // 引入无人机表演相关常量定义

//判断表演结束后执行什么动作
PostAction AC_DroneShowManager::get_action_at_end_of_show() const // 获取表演结束后需要执行的动作
{
    // 如果已经触发集体返航，集体返航轨迹已经将无人机带到预定降落位置
    // 此时直接原地降落，避免再次返回Home点
    if (is_collective_rth_triggered()) { // 判断是否触发了集体返航
        return PostAction_Land; // 返回原地降落动作
    }

    // 如果表演轨迹已经将无人机带到接近地面的位置
    // 此时选择返航或悬停可能导致无人机重新升空
    // 因为跟踪轨迹到达地面时，ArduCopter的着陆检测器可能尚未触发
    if (_is_close_to_ground_at_end_of_show()) { // 判断表演结束时无人机是否接近地面
        return PostAction_Land; // 返回原地降落动作
    }

    switch (_params.post_action) { // 根据用户配置的表演结束动作进行选择

        case PostAction_Land: // 配置为原地降落
            return PostAction_Land; // 返回原地降落动作

        case PostAction_Loiter: // 配置为悬停
            return PostAction_Loiter; // 返回定点悬停动作

        case PostAction_RTL: // 配置为自动返航
            return PostAction_RTL; // 返回自动返航动作

        case PostAction_RTLOrLand: // 配置为自动判断返航还是降落
            return (
                _is_at_takeoff_position_xy(2 * DEFAULT_START_END_XY_DISTANCE_THRESHOLD_METERS) && // 判断当前水平位置是否在起飞点允许距离的两倍范围内
                _trajectory_is_circular // 判断轨迹是否为闭合轨迹
            ) ? PostAction_RTL : PostAction_Land; // 两个条件均满足则返航，否则原地降落

        default: // 未匹配到有效的动作配置
            // 兼容以前没有表演结束动作参数的旧版本
            return PostAction_Land; // 默认原地降落
    }
}

//判断表演结束时是否接近地面
bool AC_DroneShowManager::_is_close_to_ground_at_end_of_show() const // 判断表演结束时无人机是否接近地面
{
    Location loc; // 定义位置对象，用于保存无人机当前位置

    int32_t altitude_above_home_cm; // 定义相对于Home点的高度，单位cm

    float threshold_cm = MAX_ALTITUDE_FOR_LANDING_IN_PLACE_AT_END_OF_SHOW_METERS * 100.0f;
    // 获取允许原地降落的最大高度阈值，并将单位从m转换为cm

    int32_t takeoff_altitude_cm = get_takeoff_altitude_cm(); // 获取起飞高度，单位cm

    if (takeoff_altitude_cm > 0) { // 判断起飞高度是否大于0

        threshold_cm = MIN(threshold_cm, takeoff_altitude_cm * 0.5f);
        // 在默认高度阈值和起飞高度的一半之间取较小值，作为最终判断阈值
    }

    if (
        !get_current_location(loc) || // 如果获取无人机当前位置失败
        !loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, altitude_above_home_cm) // 或者获取相对于Home点的高度失败
    ) {
        // 当前高度未知，交给表演结束动作参数决定后续行为
        return false; // 无法确认无人机接近地面
    }

    return altitude_above_home_cm < threshold_cm;
    // 当前相对高度小于阈值，返回true，表示接近地面
    // 否则返回false
}

//获取无人机降落速度
float AC_DroneShowManager::get_landing_speed_m_sec() const { // 获取降落速度，单位m/s

    float value = 0.0f; // 定义浮点型变量，用于保存读取到的降落速度

    if (AP_Param::get("LAND_SPD_MS", value)) { // 从飞控参数系统读取LAND_SPD_MS降落速度参数

        if (value >= 0.0f && isfinite(value)) { // 判断速度是否大于等于0，并且是有效有限数值

            return value; // 返回读取到的降落速度
        }
    }

    return DEFAULT_LANDING_SPEED_METERS_PER_SEC; // 如果参数读取失败或数值无效，则返回默认降落速度
}
