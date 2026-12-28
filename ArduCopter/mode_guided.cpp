#include "Copter.h"

#if MODE_GUIDED_ENABLED

/*
 * Guided 飞行模式的初始化和周期执行逻辑。
 *
 * Guided 模式由多个子模式组成：
 * - TakeOff：自动起飞；
 * - WP：航点导航；
 * - Pos：位置控制；
 * - Accel：加速度控制；
 * - VelAccel：速度/加速度控制；
 * - PosVelAccel：位置/速度/加速度控制；
 * - Angle：姿态/角速度控制。
 *
 * 外部模块（GCS、脚本、无人机表演模式等）通过 set_pos/set_vel/set_accel/
 * set_angle 等接口设置目标；run() 每个控制周期根据 guided_mode 调用对应控制器。
 */

// 位置目标，单位 NED 米；只在位置/速度/加速度控制中使用
static Vector3p guided_pos_target_ned_m;

// 为 true 时，guided_pos_target_ned_m.z 按相对地形高度解释
static bool guided_is_terrain_alt;

// 速度目标，单位 NED 米每秒
static Vector3f guided_vel_target_ned_ms;

// 加速度目标，单位 NED 米每二次方秒
static Vector3f guided_accel_target_ned_mss;

// 上一次目标更新的系统时间，单位毫秒
static uint32_t update_time_ms;

// 姿态控制子模式的目标状态
struct {
    uint32_t update_time_ms;    // 上一次目标更新的时间
    Quaternion attitude_quat;   // 姿态四元数目标
    Vector3f ang_vel_body;      // 机体坐标系角速度目标
    float climb_rate_ms;        // 爬升率，单位 m/s；use_thrust 为 false 时使用
    float thrust_norm;          // 归一化推力；use_thrust 为 true 时使用
    bool use_thrust;            // true 表示使用推力控制，false 表示使用爬升率控制
} static guided_angle_state;

// Guided 限制参数
struct Guided_Limit {
    uint32_t timeout_ms;        // 超时时间，单位毫秒
    float alt_min_m;            // 最低高度限制，相对 Home，单位 m；0 表示不限制
    float alt_max_m;            // 最高高度限制，相对 Home，单位 m；0 表示不限制
    float horiz_max_m;          // 水平距离限制，相对 Guided 启动位置，单位 m；0 表示不限制
    uint32_t start_time_ms;     // 控制权交给外部时的系统时间
    Vector3p start_pos_ned_m;   // 启动位置，相对 Home 的 NED 偏移，单位 m
} static guided_limit;

// 起飞是否已经完成，用于触发收起起落架等动作
bool ModeGuided::takeoff_complete;

/// @brief 初始化 Guided 控制器
bool ModeGuided::init(bool ignore_checks)
{
    // 默认进入速度/加速度控制子模式
    velaccel_control_start();
    guided_vel_target_ned_ms.zero();
    guided_accel_target_ned_mss.zero();
    send_notification = false;

    // 进入 Guided 模式时清除暂停状态
    _paused = false;

    return true;
}

/// @brief 让飞行器减速并保持当前位置
/// @details 使用速度/加速度控制，将速度和加速度目标都置零。
void ModeGuided::hold_position()
{
    // 确保当前处于速度/加速度控制子模式
    if (guided_mode != SubMode::VelAccel) {
        velaccel_control_start();
    }
    guided_vel_target_ned_ms.zero();
    guided_accel_target_ned_mss.zero();
}

/// @brief Guided 模式的主循环函数
/// @details 该函数按 100Hz 或更高频率调用。
void ModeGuided::run()
{
    // 如果处于暂停状态，只执行暂停控制
    if (_paused) {
        pause_control_run();
        return;
    }

    // 根据当前子模式调用对应的控制器
    switch (guided_mode) {

    case SubMode::TakeOff:
        // 运行自动起飞控制器
        takeoff_run();
        break;

    case SubMode::WP:
        // 运行航点控制器
        wp_control_run();
        // 到达航点后通知地面站
        if (send_notification && wp_nav->reached_wp_destination()) {
            send_notification = false;
            gcs().send_mission_item_reached_message(0);
        }
        break;

    case SubMode::Pos:
        // 运行位置控制器
        pos_control_run();
        break;

    case SubMode::Accel:
        // 运行加速度控制器
        accel_control_run();
        break;

    case SubMode::VelAccel:
        // 运行速度/加速度控制器
        velaccel_control_run();
        break;

    case SubMode::PosVelAccel:
        // 运行位置/速度/加速度控制器
        posvelaccel_control_run();
        break;

    case SubMode::Angle:
        // 运行姿态控制器
        angle_control_run();
        break;
    }
 }

/// @brief 判断 GUID_OPTIONS 参数中的某个选项是否启用
bool ModeGuided::option_is_enabled(Option option) const
{
    return (copter.g2.guided_options.get() & (uint32_t)option) != 0;
}

/// @brief 判断当前解锁方式是否允许进入 Guided 模式并解锁
bool ModeGuided::allows_arming(AP_Arming::Method method) const
{
    // 始终允许地面站或脚本发起的解锁
    if (AP_Arming::method_is_GCS(method) || method == AP_Arming::Method::SCRIPTING) {
        return true;
    }

    // 是否允许通过遥控器解锁由 GUID_OPTIONS 决定
    return option_is_enabled(Option::AllowArmingFromTX);
};

#if WEATHERVANE_ENABLED
/// @brief 判断 Guided 模式是否允许迎风转向
bool ModeGuided::allows_weathervaning() const
{
    return option_is_enabled(Option::AllowWeatherVaning);
}
#endif

/// @brief 根据 Guided 子模式决定 EKF 重置时的处理方式
/// @return true 表示平滑移动位置目标，false 表示重置位置目标
bool ModeGuided::move_vehicle_on_ekf_reset() const
{
    switch (guided_mode) {
    case SubMode::TakeOff:
    case SubMode::Accel:
    case SubMode::VelAccel:
    case SubMode::Angle:
        // 这些子模式没有绝对位置目标，因此重置位置目标
        return false;
    case SubMode::WP:
    case SubMode::Pos:
    case SubMode::PosVelAccel:
        // 这些子模式有绝对位置目标，EKF 重置时平滑移动目标
        return true;
    }

    // 理论上不会到达这里；默认返回 true
    return true;
}

/// @brief 处理飞手发起的起飞命令
/// @param takeoff_alt_m 目标高度；按相对 Home 或相对地形解释
/// @return true 表示起飞命令已接受
bool ModeGuided::do_user_takeoff_start_m(float takeoff_alt_m)
{
    // 计算目标高度及其高度参考
    float alt_target_m;
    bool alt_target_terrain = false;
#if AP_RANGEFINDER_ENABLED
    if (wp_nav->rangefinder_used_and_healthy() &&
        wp_nav->get_terrain_source() == AC_WPNav::TerrainSource::TERRAIN_FROM_RANGEFINDER &&
        takeoff_alt_m < copter.rangefinder.max_distance_orient(ROTATION_PITCH_270)) {
        // 不允许向下起飞
        if (takeoff_alt_m <= copter.rangefinder_state.alt_m) {
            return false;
        }
        // 使用相对地形高度
        alt_target_m = takeoff_alt_m;
        alt_target_terrain = true;
    } else
#endif
    {
        // 将高度按相对 Home 高度解释
        Location target_loc = copter.current_loc;
        target_loc.set_alt_m(takeoff_alt_m, Location::AltFrame::ABOVE_HOME);

        // 转换为相对 EKF 原点的高度
        if (!target_loc.get_alt_m(Location::AltFrame::ABOVE_ORIGIN, alt_target_m)) {
            // 理论上不会失败，但失败时拒绝命令
            return false;
        }
    }

    // 切换到起飞子模式
    guided_mode = SubMode::TakeOff;

    // 初始化偏航控制
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

    // 起飞时清除高度控制器积分
    pos_control->D_init_controller();

    // 初始化自动起飞控制器的高度目标
    auto_takeoff.start_m(alt_target_m, alt_target_terrain);

    // 标记本次起飞尚未完成
    takeoff_complete = false;

    return true;
}

/// @brief 初始化 Guided 模式的航点导航控制器
void ModeGuided::wp_control_start()
{
    // 切换到航点控制子模式
    guided_mode = SubMode::WP;

    // 初始化航点和样条控制器
    wp_nav->wp_and_spline_init_m();

    // 用当前位置的停止点初始化 WPNAV
    Vector3p stopping_point_ned_m;
    wp_nav->get_wp_stopping_point_NED_m(stopping_point_ned_m);
    if (!wp_nav->set_wp_destination_NED_m(stopping_point_ned_m, false)) {
        // 这里不使用地形数据，理论上不会失败
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
    }

    // 初始化偏航控制
    auto_yaw.set_mode_to_default(false);
}

/// @brief 运行 Guided 模式的航点导航控制器
void ModeGuided::wp_control_run()
{
    // 未解锁或已经落地时，将油门置零并立即返回
    if (is_disarmed_or_landed()) {
        // 传统直升机在地面且电机联锁启用时，不要停转旋翼
        make_safe_ground_handling(copter.is_tradheli() && motors->get_interlock());
        return;
    }

    // 电机进入无限油门状态
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // 运行航点控制器并更新地形失效保护状态
    copter.failsafe_terrain_set_status(wp_nav->update_wpnav());

    // 运行垂直位置控制器，WPNAV 已经更新高度目标
    pos_control->D_update_controller();

    // 根据推力向量和自动偏航目标驱动姿态控制器
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

/// @brief 初始化位置/速度/加速度控制器的公共部分
void ModeGuided::pva_control_start()
{
    // 初始化水平速度和加速度限制
    pos_control->NE_set_max_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());

    // 初始化垂直速度和加速度限制
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());

    // 初始化垂直和水平位置控制器
    pos_control->D_init_controller();
    pos_control->NE_init_controller();

    // 初始化偏航控制
    auto_yaw.set_mode_to_default(false);

    // 默认不使用相对地形高度
    guided_is_terrain_alt = false;
}

/// @brief 初始化 Guided 模式的位置控制器
void ModeGuided::pos_control_start()
{
    // 切换到位置控制子模式
    guided_mode = SubMode::Pos;

    // 初始化位置控制器
    pva_control_start();
}

/// @brief 初始化 Guided 模式的加速度控制器
void ModeGuided::accel_control_start()
{
    // 切换到加速度控制子模式
    guided_mode = SubMode::Accel;

    // 初始化位置控制器
    pva_control_start();
}

/// @brief 初始化 Guided 模式的速度/加速度控制器
void ModeGuided::velaccel_control_start()
{
    // 切换到速度/加速度控制子模式
    guided_mode = SubMode::VelAccel;

    // 初始化位置控制器
    pva_control_start();
}

/// @brief 初始化 Guided 模式的位置/速度/加速度控制器
void ModeGuided::posvelaccel_control_start()
{
    // 切换到位置/速度/加速度控制子模式
    guided_mode = SubMode::PosVelAccel;

    // 初始化位置控制器
    pva_control_start();
}

/// @brief 判断 Guided 模式是否正在起飞
bool ModeGuided::is_taking_off() const
{
    return guided_mode == SubMode::TakeOff && !takeoff_complete;
}

/// @brief 设置水平最大速度
bool ModeGuided::set_speed_NE_ms(float speed_ne_ms)
{
    // 初始化水平速度和加速度限制
    pos_control->NE_set_max_speed_accel_m(speed_ne_ms, wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(speed_ne_ms, wp_nav->get_wp_acceleration_mss());
    return true;
}

/// @brief 设置最大上升速度
bool ModeGuided::set_speed_up_ms(float speed_up_ms)
{
    // 初始化垂直速度和加速度限制
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), speed_up_ms, wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), speed_up_ms, wp_nav->get_accel_D_mss());
    return true;
}

/// @brief 设置最大下降速度
bool ModeGuided::set_speed_down_ms(float speed_down_ms)
{
    // 初始化垂直速度和加速度限制
    pos_control->D_set_max_speed_accel_m(speed_down_ms, wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(speed_down_ms, wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    return true;
}

/// @brief 初始化 Guided 模式的姿态控制器
void ModeGuided::angle_control_start()
{
    // 切换到姿态控制子模式
    guided_mode = SubMode::Angle;

    // 设置垂直速度和加速度限制
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());

    // 初始化垂直位置控制器
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    // 初始化姿态和角速度目标
    guided_angle_state.update_time_ms = millis();
    guided_angle_state.attitude_quat.from_euler(Vector3f{0.0, 0.0, attitude_control->get_att_target_euler_rad().z});
    guided_angle_state.ang_vel_body.zero();
    guided_angle_state.climb_rate_ms = 0.0f;
}

/// @brief 设置 Guided 模式的位置目标
/// @param pos_ned_m 目标位置，NED 坐标系，单位 m
/// @param use_yaw 是否使用偏航角目标
/// @param yaw_rad 偏航角目标，单位 rad
/// @param use_yaw_rate 是否使用偏航角速度目标
/// @param yaw_rate_rads 偏航角速度目标，单位 rad/s
/// @param relative_yaw 偏航角是否相对当前值
/// @param is_terrain_alt 高度是否相对地形
/// @return true 表示目标设置成功
bool ModeGuided::set_pos_NED_m(const Vector3p& pos_ned_m, bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_yaw, bool is_terrain_alt)
{
#if AP_FENCE_ENABLED
    // 目标位置超出围栏时拒绝
    const Location dest_loc = Location::from_ekf_offset_NED_m(pos_ned_m, is_terrain_alt ? Location::AltFrame::ABOVE_TERRAIN : Location::AltFrame::ABOVE_ORIGIN);
    if (!copter.fence.check_destination_within_fence(dest_loc)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        // 失败会通过 NAK 返回给地面站
        return false;
    }
#endif

    // 如果使用 WPNAV 进行位置控制
    if (use_wpnav_for_position_control()) {
        // 确保进入航点控制子模式
        if (guided_mode != SubMode::WP) {
            wp_control_start();
        }

        // 设置偏航状态
        set_yaw_state_rad(use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw);

        // 由于不使用地形数据，这里不需要检查返回值
        wp_nav->set_wp_destination_NED_m(pos_ned_m, is_terrain_alt);

#if HAL_LOGGING_ENABLED
        // 记录目标位置
        copter.Log_Write_Guided_Position_Target(guided_mode, pos_ned_m, is_terrain_alt, Vector3f(), Vector3f());
#endif
        send_notification = true;
        return true;
    }

    // 使用位置控制器时，确保进入位置控制子模式
    if (guided_mode != SubMode::Pos) {
        pos_control_start();
    }

    // 需要时初始化地形跟随
    if (is_terrain_alt) {
        // 获取当前相对地形的高度
        float terrain_d_m;
        if (!wp_nav->get_terrain_D_m(terrain_d_m)) {
            // 没有地形高度数据时，先停止
            hold_position();
            return false;
        }
        // 目标变为相对地形高度时，转换高度参考
        if (!guided_is_terrain_alt) {
            pos_control->init_pos_terrain_D_m(terrain_d_m);
        }
    } else {
        pos_control->init_pos_terrain_D_m(0.0);
    }

    // 设置偏航状态
    set_yaw_state_rad(use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw);

    // 设置位置目标，同时清零速度和加速度目标
    guided_pos_target_ned_m = pos_ned_m;
    guided_is_terrain_alt = is_terrain_alt;
    guided_vel_target_ned_ms.zero();
    guided_accel_target_ned_mss.zero();
    update_time_ms = millis();

#if HAL_LOGGING_ENABLED
    // 记录目标位置
    copter.Log_Write_Guided_Position_Target(guided_mode, guided_pos_target_ned_m, guided_is_terrain_alt, guided_vel_target_ned_ms, guided_accel_target_ned_mss);
#endif

    send_notification = true;

    return true;
}

/// @brief 返回 Guided 模式的航点目标
/// @param destination 输出目标位置
/// @return true 表示有有效的航点目标
bool ModeGuided::get_wp(Location& destination) const
{
    switch (guided_mode) {
    case SubMode::WP:
        // 航点子模式直接读取 WPNAV 目标
        return wp_nav->get_oa_wp_destination(destination);
    case SubMode::Pos:
        // 位置子模式使用内部保存的位置目标
        destination = Location::from_ekf_offset_NED_m(guided_pos_target_ned_m, guided_is_terrain_alt ? Location::AltFrame::ABOVE_TERRAIN : Location::AltFrame::ABOVE_ORIGIN);
        return true;
    case SubMode::Angle:
    case SubMode::TakeOff:
    case SubMode::Accel:
    case SubMode::VelAccel:
    case SubMode::PosVelAccel:
        // 这些子模式没有可报告的位置目标
        break;
    }

    return false;
}

/// @brief 使用 Location 对象设置 Guided 模式的目标
/// @return 设置失败（例如地形数据缺失或目标在围栏外）时返回 false
bool ModeGuided::set_destination(const Location& dest_loc, bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_yaw)
{
#if AP_FENCE_ENABLED
    // 如果目标在围栏外则拒绝
    // 注意：以地形高度给出的目标，如果无法转换到相对 Home 高度，可能无法检查
    if (!copter.fence.check_destination_within_fence(dest_loc)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        return false;
    }
#endif

    // 使用 WPNAV 进行位置控制
    if (use_wpnav_for_position_control()) {
        if (guided_mode != SubMode::WP) {
            wp_control_start();
        }

        if (!wp_nav->set_wp_destination_loc(dest_loc)) {
            // 设置目标失败通常是因为缺少地形数据
            LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_SET_DESTINATION);
            return false;
        }

        // 设置偏航状态
        set_yaw_state_rad(use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw);

#if HAL_LOGGING_ENABLED
        // 记录目标位置
        copter.Log_Write_Guided_Position_Target(guided_mode, Vector3p(dest_loc.lat, dest_loc.lng, dest_loc.alt), (dest_loc.get_alt_frame() == Location::AltFrame::ABOVE_TERRAIN), Vector3f(), Vector3f());
#endif

        send_notification = true;
        return true;
    }

    // 将 Location 转换为 NED 位置目标
    Vector3p pos_target_ned_m;
    bool is_terrain_alt;
    if (!wp_nav->get_vector_NED_m(dest_loc, pos_target_ned_m, is_terrain_alt)) {
        return false;
    }

    // 使用位置控制器时，确保进入位置控制子模式
    if (guided_mode != SubMode::Pos) {
        pos_control_start();
    }

    // 设置偏航状态
    set_yaw_state_rad(use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw);

    // 需要时初始化地形跟随
    if (is_terrain_alt) {
        // 获取当前相对地形的高度
        float terrain_d_m;
        if (!wp_nav->get_terrain_D_m(terrain_d_m)) {
            // 没有地形高度数据时，先停止
            hold_position();
            return false;
        }
        // 目标变为相对地形高度时，转换高度参考
        if (!guided_is_terrain_alt) {
            pos_control->init_pos_terrain_D_m(terrain_d_m);
        }
    } else {
        pos_control->init_pos_terrain_D_m(0.0);
    }

    guided_pos_target_ned_m = pos_target_ned_m;
    guided_is_terrain_alt = is_terrain_alt;
    guided_vel_target_ned_ms.zero();
    guided_accel_target_ned_mss.zero();
    update_time_ms = millis();

    // 记录目标位置
#if HAL_LOGGING_ENABLED
    copter.Log_Write_Guided_Position_Target(guided_mode, Vector3p(dest_loc.lat, dest_loc.lng, dest_loc.alt), guided_is_terrain_alt, guided_vel_target_ned_ms, guided_accel_target_ned_mss);
#endif

    send_notification = true;

    return true;
}

/// @brief 设置 Guided 模式的加速度目标
void ModeGuided::set_accel_NED_mss(const Vector3f& accel_ned_mss, bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_yaw, bool log_request)
{
    // 确保进入加速度控制子模式
    if (guided_mode != SubMode::Accel) {
        accel_control_start();
    }

    // 设置偏航状态
    set_yaw_state_rad(use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw);

    // 设置加速度目标，同时清零位置和速度目标
    guided_pos_target_ned_m.zero();
    guided_is_terrain_alt = false;
    guided_vel_target_ned_ms.zero();
    guided_accel_target_ned_mss = accel_ned_mss;
    update_time_ms = millis();

#if HAL_LOGGING_ENABLED
    // 按请求记录目标
    if (log_request) {
        copter.Log_Write_Guided_Position_Target(guided_mode, guided_pos_target_ned_m, guided_is_terrain_alt, guided_vel_target_ned_ms, guided_accel_target_ned_mss);
    }
#endif
}

/// @brief 设置 Guided 模式的速度目标
void ModeGuided::set_vel_NED_ms(const Vector3f& vel_ned_ms, bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_yaw, bool log_request)
{
    set_vel_accel_NED_m(vel_ned_ms, Vector3f(), use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw, log_request);
}

/// @brief 设置 Guided 模式的速度和加速度目标
void ModeGuided::set_vel_accel_NED_m(const Vector3f& vel_ned_ms, const Vector3f& accel_ned_mss, bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_yaw, bool log_request)
{
    // 确保进入速度/加速度控制子模式
    if (guided_mode != SubMode::VelAccel) {
        velaccel_control_start();
    }

    // 设置偏航状态
    set_yaw_state_rad(use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw);

    // 设置速度和加速度目标，同时清零位置目标
    guided_pos_target_ned_m.zero();
    guided_is_terrain_alt = false;
    guided_vel_target_ned_ms = vel_ned_ms;
    guided_accel_target_ned_mss = accel_ned_mss;
    update_time_ms = millis();

#if HAL_LOGGING_ENABLED
    // 按请求记录目标
    if (log_request) {
        copter.Log_Write_Guided_Position_Target(guided_mode, guided_pos_target_ned_m, guided_is_terrain_alt, guided_vel_target_ned_ms, guided_accel_target_ned_mss);
    }
#endif
}

/// @brief 设置 Guided 模式的位置和速度目标
bool ModeGuided::set_pos_vel_NED_m(const Vector3p& pos_ned_m, const Vector3f& vel_ned_ms, bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_yaw)
{
    return set_pos_vel_accel_NED_m(pos_ned_m, vel_ned_ms, Vector3f(), use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw);
}

/// @brief 设置 Guided 模式的位置、速度和加速度目标
bool ModeGuided::set_pos_vel_accel_NED_m(const Vector3p& pos_ned_m, const Vector3f& vel_ned_ms, const Vector3f& accel_ned_mss, bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_yaw)
{
#if AP_FENCE_ENABLED
    // 目标位置超出围栏时拒绝
    const Location dest_loc = Location::from_ekf_offset_NED_m(pos_ned_m, Location::AltFrame::ABOVE_ORIGIN);
    if (!copter.fence.check_destination_within_fence(dest_loc)) {
        LOGGER_WRITE_ERROR(LogErrorSubsystem::NAVIGATION, LogErrorCode::DEST_OUTSIDE_FENCE);
        return false;
    }
#endif

    // 确保进入位置/速度/加速度控制子模式
    if (guided_mode != SubMode::PosVelAccel) {
        posvelaccel_control_start();
    }

    // 设置偏航状态
    set_yaw_state_rad(use_yaw, yaw_rad, use_yaw_rate, yaw_rate_rads, relative_yaw);

    update_time_ms = millis();
    guided_pos_target_ned_m = pos_ned_m;
    guided_is_terrain_alt = false;
    guided_vel_target_ned_ms = vel_ned_ms;
    guided_accel_target_ned_mss = accel_ned_mss;

#if HAL_LOGGING_ENABLED
    // 记录目标
    copter.Log_Write_Guided_Position_Target(guided_mode, guided_pos_target_ned_m, guided_is_terrain_alt, guided_vel_target_ned_ms, guided_accel_target_ned_mss);
#endif
    return true;
}

/// @brief 判断 SET_ATTITUDE_TARGET 的 thrust 字段是否按推力解释
bool ModeGuided::set_attitude_target_provides_thrust() const
{
    return option_is_enabled(Option::SetAttitudeTarget_ThrustAsThrust);
}

/// @brief 判断速度/加速度控制时是否同时稳定水平位置
bool ModeGuided::stabilizing_pos_NE() const
{
    return !option_is_enabled(Option::DoNotStabilizePositionXY);
}

/// @brief 判断加速度控制时是否同时稳定水平速度
bool ModeGuided::stabilizing_vel_NE() const
{
    return !option_is_enabled(Option::DoNotStabilizeVelocityXY);
}

/// @brief 判断是否使用 WPNAV 进行位置控制
bool ModeGuided::use_wpnav_for_position_control() const
{
    return option_is_enabled(Option::WPNavUsedForPosControl);
}

/// @brief 设置 Guided 模式的姿态目标
/// @param attitude_quat 姿态四元数；为零时仅使用角速度目标
/// @param ang_vel_body 机体坐标系角速度，单位 rad/s
/// @param climb_rate_ms_or_thrust 爬升率（m/s）或归一化推力
/// @param use_thrust true 表示按推力解释，false 表示按爬升率解释
void ModeGuided::set_angle(const Quaternion &attitude_quat, const Vector3f &ang_vel_body, float climb_rate_ms_or_thrust, bool use_thrust)
{
    // 确保进入姿态控制子模式
    if (guided_mode != SubMode::Angle) {
        angle_control_start();
    } else if (!use_thrust && guided_angle_state.use_thrust) {
        // 已经处于姿态控制，但从推力模式切换到爬升率模式
        pos_control->D_init_controller();
    }

    guided_angle_state.attitude_quat = attitude_quat;
    guided_angle_state.ang_vel_body = ang_vel_body;

    guided_angle_state.use_thrust = use_thrust;
    if (use_thrust) {
        guided_angle_state.thrust_norm = climb_rate_ms_or_thrust;
        guided_angle_state.climb_rate_ms = 0.0f;
    } else {
        guided_angle_state.thrust_norm = 0.0f;
        guided_angle_state.climb_rate_ms = climb_rate_ms_or_thrust;
    }

    guided_angle_state.update_time_ms = millis();

    // 将四元数转换为欧拉角，用于日志记录
    float roll_rad, pitch_rad, yaw_rad;
    attitude_quat.to_euler(roll_rad, pitch_rad, yaw_rad);

#if HAL_LOGGING_ENABLED
    // 记录姿态目标
    copter.Log_Write_Guided_Attitude_Target(guided_mode, roll_rad, pitch_rad, yaw_rad, ang_vel_body, guided_angle_state.thrust_norm, guided_angle_state.climb_rate_ms);
#endif
}

/// @brief 运行 Guided 模式的自动起飞控制器
void ModeGuided::takeoff_run()
{
    auto_takeoff.run();
    // 起飞完成时记录状态并执行后续动作
    if (auto_takeoff.complete && !takeoff_complete) {
        takeoff_complete = true;
#if AP_FENCE_ENABLED
        // 起飞后自动启用围栏
        copter.fence.auto_enable_fence_after_takeoff();
#endif
#if AP_LANDINGGEAR_ENABLED
        // 起飞后收起起落架
        copter.landinggear.retract_after_takeoff();
#endif
    }
}

/// @brief 运行 Guided 模式的位置控制器
void ModeGuided::pos_control_run()
{
    // 未解锁或已经落地时，将油门置零并立即返回
    if (is_disarmed_or_landed()) {
        // 传统直升机在地面且电机联锁启用时，不要停转旋翼
        make_safe_ground_handling(copter.is_tradheli() && motors->get_interlock());
        return;
    }

    // 计算地形高度调整
    float terrain_d_m = 0.0f;
    if (guided_is_terrain_alt && !wp_nav->get_terrain_D_m(terrain_d_m)) {
        // 缺少地形数据时触发地形失效保护
        copter.failsafe_terrain_on_event();
        return;
    }

    // 电机进入无限油门状态
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // 位置模式下速度和加速度目标保持为零
    guided_accel_target_ned_mss.zero();
    guided_vel_target_ned_ms.zero();

    // 如果超过超时时间没有收到目标更新，停止偏航旋转
    if (millis() - update_time_ms > get_timeout_ms()) {
        if ((auto_yaw.mode() == AutoYaw::Mode::RATE) || (auto_yaw.mode() == AutoYaw::Mode::ANGLE_RATE)) {
            auto_yaw.set_mode(AutoYaw::Mode::HOLD);
        }
    }

    // 相对地形高度时，限制地形安全余量
    float terrain_margin_m = 0.0f;
    if (guided_is_terrain_alt) {
        terrain_margin_m = MIN(copter.wp_nav->get_terrain_margin_m(), 0.5 * fabsF(guided_pos_target_ned_m.z));
    }
    pos_control->input_pos_NED_m(guided_pos_target_ned_m, terrain_d_m, terrain_margin_m);

    // 运行水平/垂直位置控制器
    pos_control->NE_update_controller();
    pos_control->D_update_controller();

    // 根据推力向量和自动偏航目标驱动姿态控制器
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

/// @brief 运行 Guided 模式的加速度控制器
void ModeGuided::accel_control_run()
{
    // 未解锁或已经落地时，将油门置零并立即返回
    if (is_disarmed_or_landed()) {
        // 传统直升机在地面且电机联锁启用时，不要停转旋翼
        make_safe_ground_handling(copter.is_tradheli() && motors->get_interlock());
        return;
    }

    // 电机进入无限油门状态
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // 如果超过超时时间没有收到目标更新，清零速度和加速度目标
    uint32_t tnow = millis();
    if (tnow - update_time_ms > get_timeout_ms()) {
        guided_vel_target_ned_ms.zero();
        guided_accel_target_ned_mss.zero();
        if ((auto_yaw.mode() == AutoYaw::Mode::RATE) || (auto_yaw.mode() == AutoYaw::Mode::ANGLE_RATE)) {
            auto_yaw.set_mode(AutoYaw::Mode::HOLD);
        }
        pos_control->input_vel_accel_NE_m(guided_vel_target_ned_ms.xy(), guided_accel_target_ned_mss.xy(), false);
        pos_control->input_vel_accel_D_m(guided_vel_target_ned_ms.z, guided_accel_target_ned_mss.z, false);
    } else {
        // 用新的加速度目标更新位置控制器
        pos_control->input_accel_NE_m(guided_accel_target_ned_mss.xy());
        if (!stabilizing_vel_NE()) {
            // 不稳定速度时，清除水平和垂直速度误差
            pos_control->NE_stop_vel_stabilisation();
        } else if (!stabilizing_pos_NE()) {
            // 不处理位置误差时，清除水平位置误差
            pos_control->NE_stop_pos_stabilisation();
        }
        pos_control->input_accel_D_m(guided_accel_target_ned_mss.z);
    }

    // 运行速度控制器（包含垂直轴控制）
    pos_control->NE_update_controller();
    pos_control->D_update_controller();

    // 根据推力向量和自动偏航目标驱动姿态控制器
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

/// @brief 运行 Guided 模式的速度/加速度控制器
void ModeGuided::velaccel_control_run()
{
    // 未解锁或已经落地时，将油门置零并立即返回
    if (is_disarmed_or_landed()) {
        // 传统直升机在地面且电机联锁启用时，不要停转旋翼
        make_safe_ground_handling(copter.is_tradheli() && motors->get_interlock());
        return;
    }

    // 电机进入无限油门状态
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // 如果超过超时时间没有收到目标更新，清零速度和加速度目标
    uint32_t tnow = millis();
    if (tnow - update_time_ms > get_timeout_ms()) {
        guided_vel_target_ned_ms.zero();
        guided_accel_target_ned_mss.zero();
        if ((auto_yaw.mode() == AutoYaw::Mode::RATE) || (auto_yaw.mode() == AutoYaw::Mode::ANGLE_RATE)) {
            auto_yaw.set_mode(AutoYaw::Mode::HOLD);
        }
    }

    bool do_avoid = false;
#if AP_AVOIDANCE_ENABLED
    // 根据避障和围栏限制速度
    copter.avoid.adjust_velocity_NED_m(guided_vel_target_ned_ms, pos_control->NE_get_pos_p().kP(), pos_control->NE_get_max_accel_mss(), pos_control->D_get_pos_p().kP(), pos_control->D_get_max_accel_mss(), G_Dt);
    do_avoid = copter.avoid.limits_active();
#endif

    // 用新的目标更新位置控制器

    if (!stabilizing_vel_NE() && !do_avoid) {
        // 不进行速度稳定时，将当前指令速度作为目标
        guided_vel_target_ned_ms.xy() = pos_control->get_vel_desired_NED_ms().xy();
    }
    pos_control->input_vel_accel_NE_m(guided_vel_target_ned_ms.xy(), guided_accel_target_ned_mss.xy(), false);
    if (!stabilizing_vel_NE() && !do_avoid) {
        // 清除速度稳定误差
        pos_control->NE_stop_vel_stabilisation();
    } else if (!stabilizing_pos_NE() && !do_avoid) {
        // 清除位置稳定误差
        pos_control->NE_stop_pos_stabilisation();
    }
    pos_control->input_vel_accel_D_m(guided_vel_target_ned_ms.z, guided_accel_target_ned_mss.z, false);

    // 运行速度控制器（包含垂直轴控制）
    pos_control->NE_update_controller();
    pos_control->D_update_controller();

    // 根据推力向量和自动偏航目标驱动姿态控制器
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

/// @brief 运行 Guided 模式的暂停控制器
void ModeGuided::pause_control_run()
{
    // 未解锁或已经落地时，将油门置零并立即返回
    if (is_disarmed_or_landed()) {
        // 传统直升机在地面且电机联锁启用时，不要停转旋翼
        make_safe_ground_handling(copter.is_tradheli() && motors->get_interlock());
        return;
    }

    // 电机进入无限油门状态
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // 水平速度和加速度目标置零
    Vector2f vel_xy_zero, accel_xy_zero;
    pos_control->input_vel_accel_NE_m(vel_xy_zero, accel_xy_zero, false);

    // 垂直速度和加速度目标置零
    float vel_d_zero = 0.0;
    pos_control->input_vel_accel_D_m(vel_d_zero, 0.0, false);

    // 运行速度控制器（包含垂直轴控制）
    pos_control->NE_update_controller();
    pos_control->D_update_controller();

    // 保持推力向量并让偏航角速度为零
    attitude_control->input_thrust_vector_rate_heading_rads(pos_control->get_thrust_vector(), 0.0);
}

/// @brief 运行 Guided 模式的位置/速度/加速度控制器
void ModeGuided::posvelaccel_control_run()
{
    // 未解锁或已经落地时，将油门置零并立即返回
    if (is_disarmed_or_landed()) {
        // 传统直升机在地面且电机联锁启用时，不要停转旋翼
        make_safe_ground_handling(copter.is_tradheli() && motors->get_interlock());
        return;
    }

    // 电机进入无限油门状态
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // 如果超过超时时间没有收到目标更新，清零速度和加速度目标
    uint32_t tnow = millis();
    if (tnow - update_time_ms > get_timeout_ms()) {
        guided_vel_target_ned_ms.zero();
        guided_accel_target_ned_mss.zero();
        if ((auto_yaw.mode() == AutoYaw::Mode::RATE) || (auto_yaw.mode() == AutoYaw::Mode::ANGLE_RATE)) {
            auto_yaw.set_mode(AutoYaw::Mode::HOLD);
        }
    }

    // 将位置和速度目标交给位置控制器
    if (!stabilizing_vel_NE()) {
        // 不进行速度稳定时，保留当前指令位置和目标速度
        guided_pos_target_ned_m.xy() = pos_control->get_pos_desired_NED_m().xy();
        guided_vel_target_ned_ms.xy() = pos_control->get_vel_desired_NED_ms().xy();
    } else if (!stabilizing_pos_NE()) {
        // 不进行位置稳定时，保留当前指令位置
        guided_pos_target_ned_m.xy() = pos_control->get_pos_desired_NED_m().xy();
    }
    pos_control->input_pos_vel_accel_NE_m(guided_pos_target_ned_m.xy(), guided_vel_target_ned_ms.xy(), guided_accel_target_ned_mss.xy(), false);
    if (!stabilizing_vel_NE()) {
        // 清除速度稳定误差
        pos_control->NE_stop_vel_stabilisation();
    } else if (!stabilizing_pos_NE()) {
        // 清除位置稳定误差
        pos_control->NE_stop_pos_stabilisation();
    }

    // 该子模式的高度目标不应使用相对地形高度
    if (guided_is_terrain_alt) {
        INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
    }

    float pz = guided_pos_target_ned_m.z;
    pos_control->input_pos_vel_accel_D_m(pz, guided_vel_target_ned_ms.z, guided_accel_target_ned_mss.z, false);
    guided_pos_target_ned_m.z = pz;

    // 运行水平/垂直位置控制器
    pos_control->NE_update_controller();
    pos_control->D_update_controller();

    // 根据推力向量和自动偏航目标驱动姿态控制器
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

/// @brief 运行 Guided 模式的姿态控制器
void ModeGuided::angle_control_run()
{
    float climb_rate_ms = 0.0f;
    if (!guided_angle_state.use_thrust) {
        // 限制爬升率
        climb_rate_ms = constrain_float(guided_angle_state.climb_rate_ms, -wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms());

        // 根据避障系统调整爬升率
        climb_rate_ms = get_avoidance_adjusted_climbrate_ms(climb_rate_ms);
    }

    // 如果超过超时时间没有收到目标更新，清零姿态、角速度和爬升率
    uint32_t tnow = millis();
    if (tnow - guided_angle_state.update_time_ms > get_timeout_ms()) {
        guided_angle_state.attitude_quat.from_euler(Vector3f{0.0, 0.0, attitude_control->get_att_target_euler_rad().z});
        guided_angle_state.ang_vel_body.zero();
        climb_rate_ms = 0.0f;
        if (guided_angle_state.use_thrust) {
            // 切换回爬升率控制时，重新初始化垂直控制器
            pos_control->D_init_controller();
            guided_angle_state.use_thrust = false;
        }
    }

    // 正爬升率或正推力视为起飞请求
    const bool positive_thrust_or_climbrate = is_positive(guided_angle_state.use_thrust ? guided_angle_state.thrust_norm : climb_rate_ms);
    if (motors->armed() && positive_thrust_or_climbrate) {
        copter.set_auto_armed(true);
    }

    // 未解锁、未自动解锁，或已落地但没有正推力/爬升率时，进入安全地面处理
    if (!motors->armed() || !copter.ap.auto_armed || (copter.ap.land_complete && !positive_thrust_or_climbrate)) {
        // 传统直升机在地面且电机联锁启用时，不要停转旋翼
        make_safe_ground_handling(copter.is_tradheli() && motors->get_interlock());
        return;
    }

    // TODO: 使用 get_alt_hold_state_D_ms
    // 已落地且有正推力或爬升率时，进入起飞流程
    if (copter.ap.land_complete && positive_thrust_or_climbrate) {
        zero_throttle_and_relax_ac();
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
        if (motors->get_spool_state() == AP_Motors::SpoolState::THROTTLE_UNLIMITED) {
            set_land_complete(false);
            pos_control->D_init_controller();
        }
        return;
    }

    // 电机进入无限油门状态
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // 调用姿态控制器
    if (guided_angle_state.attitude_quat.is_zero()) {
        // 四元数为零时只使用角速度目标
        attitude_control->input_rate_bf_roll_pitch_yaw_rads(guided_angle_state.ang_vel_body.x, guided_angle_state.ang_vel_body.y, guided_angle_state.ang_vel_body.z);
    } else {
        // 同时使用姿态四元数和机体角速度目标
        attitude_control->input_quaternion(guided_angle_state.attitude_quat, guided_angle_state.ang_vel_body);
    }

    // 调用位置/垂直控制器
    if (guided_angle_state.use_thrust) {
        // 直接输出归一化推力
        attitude_control->set_throttle_out(guided_angle_state.thrust_norm, true, copter.g.throttle_filt);
    } else {
        // 使用爬升率目标驱动垂直位置控制器
        pos_control->D_set_pos_target_from_climb_rate_ms(climb_rate_ms);
        pos_control->D_update_controller();
    }
}

/// @brief 设置 Guided 模式的偏航状态
/// @param use_yaw 是否使用偏航角
/// @param yaw_rad 偏航角目标，单位 rad
/// @param use_yaw_rate 是否使用偏航角速度
/// @param yaw_rate_rads 偏航角速度目标，单位 rad/s
/// @param relative_angle 偏航角是否相对当前值
void ModeGuided::set_yaw_state_rad(bool use_yaw, float yaw_rad, bool use_yaw_rate, float yaw_rate_rads, bool relative_angle)
{
    if (use_yaw && relative_angle) {
        auto_yaw.set_fixed_yaw_rad(yaw_rad, 0.0f, 0, relative_angle);
    } else if (use_yaw && use_yaw_rate) {
        auto_yaw.set_yaw_angle_and_rate_rad(yaw_rad, yaw_rate_rads);
    } else if (use_yaw && !use_yaw_rate) {
        auto_yaw.set_yaw_angle_and_rate_rad(yaw_rad, 0.0f);
    } else if (use_yaw_rate) {
        auto_yaw.set_rate_rad(yaw_rate_rads);
    } else {
#if COLLMOT_EXTENSIONS_ENABLED
        if (copter.collmot.enabled(AC_CollMotFlockCtrl::Option::KEEP_GUIDED_YAW)) {
            return;
        }
#endif
        auto_yaw.set_mode_to_default(false);
    }
}

/// @brief 判断是否使用飞手的偏航输入
bool ModeGuided::use_pilot_yaw(void) const
{
    return !option_is_enabled(Option::IgnorePilotYaw);
}

// Guided 限制功能相关代码

/// @brief 清除 Guided 限制
void ModeGuided::limit_clear()
{
    guided_limit.timeout_ms = 0;
    guided_limit.alt_min_m = 0.0f;
    guided_limit.alt_max_m = 0.0f;
    guided_limit.horiz_max_m = 0.0f;
}

/// @brief 设置 Guided 超时和移动范围限制
void ModeGuided::limit_set(uint32_t timeout_ms, float alt_min_m, float alt_max_m, float horiz_max_m)
{
    guided_limit.timeout_ms = timeout_ms;
    guided_limit.alt_min_m = alt_min_m;
    guided_limit.alt_max_m = alt_max_m;
    guided_limit.horiz_max_m = horiz_max_m;
}

/// @brief 初始化 Guided 限制判断所用的起始时间和位置
/// @details 仅由 AUTO 模式的 auto_nav_guided_start() 调用。
void ModeGuided::limit_init_time_and_pos()
{
    // 记录限制开始时间
    guided_limit.start_time_ms = AP_HAL::millis();

    // 用当前位置初始化限制起点
    guided_limit.start_pos_ned_m = pos_control->get_pos_estimate_NED_m();
}

/// @brief 检查 Guided 是否超时或超出高度/水平范围限制
/// @return true 表示已经违反限制
bool ModeGuided::limit_check()
{
    // 检查是否超时
    if ((guided_limit.timeout_ms > 0) && (millis() - guided_limit.start_time_ms >= guided_limit.timeout_ms)) {
        return true;
    }

    // 获取当前位置
    const Vector3p& curr_pos_ned_m = pos_control->get_pos_estimate_NED_m();

    // 检查是否低于最低高度
    if (!is_zero(guided_limit.alt_min_m) && (-curr_pos_ned_m.z < guided_limit.alt_min_m)) {
        return true;
    }

    // 检查是否高于最高高度
    if (!is_zero(guided_limit.alt_max_m) && (-curr_pos_ned_m.z > guided_limit.alt_max_m)) {
        return true;
    }

    // 检查是否超出水平范围
    if (guided_limit.horiz_max_m > 0.0f) {
        const float horiz_offset_m = get_horizontal_distance(guided_limit.start_pos_ned_m.xy(), curr_pos_ned_m.xy());
        if (horiz_offset_m > guided_limit.horiz_max_m) {
            return true;
        }
    }

    // 所有限制都在范围内
    return false;
}

/// @brief 返回当前位置目标
const Vector3p &ModeGuided::get_target_pos_NED_m() const
{
    return guided_pos_target_ned_m;
}

/// @brief 返回当前速度目标
const Vector3f& ModeGuided::get_target_vel_NED_ms() const
{
    return guided_vel_target_ned_ms;
}

/// @brief 返回当前加速度目标
const Vector3f& ModeGuided::get_target_accel_NED_mss() const
{
    return guided_accel_target_ned_mss;
}

/// @brief 返回当前位置目标距离
float ModeGuided::wp_distance_m() const
{
    switch(guided_mode) {
    case SubMode::WP:
        return wp_nav->get_wp_distance_to_destination_m();
    case SubMode::Pos:
        return get_horizontal_distance(pos_control->get_pos_estimate_NED_m().xy().tofloat(), guided_pos_target_ned_m.xy().tofloat());
    case SubMode::PosVelAccel:
        return pos_control->get_pos_error_NE_m();
    default:
        return 0.0f;
    }
}

/// @brief 返回当前位置目标方位角，单位度
float ModeGuided::wp_bearing_deg() const
{
    switch(guided_mode) {
    case SubMode::WP:
        return degrees(wp_nav->get_wp_bearing_to_destination_rad());
    case SubMode::Pos:
        return degrees(get_bearing_rad(pos_control->get_pos_estimate_NED_m().xy().tofloat(), guided_pos_target_ned_m.xy().tofloat()));
    case SubMode::PosVelAccel:
        return degrees(pos_control->get_bearing_to_target_rad());
    case SubMode::TakeOff:
    case SubMode::Accel:
    case SubMode::VelAccel:
    case SubMode::Angle:
        // 这些子模式没有方位角
        return 0;
    }
    // 编译器保证不会到达这里
    return 0.0;
}

/// @brief 返回当前航迹横向偏差
float ModeGuided::crosstrack_error_m() const
{
    switch (guided_mode) {
    case SubMode::WP:
        return wp_nav->crosstrack_error_m();
    case SubMode::Pos:
    case SubMode::TakeOff:
    case SubMode::Accel:
    case SubMode::VelAccel:
    case SubMode::PosVelAccel:
        return pos_control->crosstrack_error_m();
    case SubMode::Angle:
        // 姿态控制没有航迹横向偏差
        return 0;
    }
    // 编译器保证不会到达这里
    return 0;
}

/// @brief 返回 Guided 目标超时时间，单位毫秒
/// @details 只用于速度、加速度、姿态和角速度控制子模式。
uint32_t ModeGuided::get_timeout_ms() const
{
    return MAX(copter.g2.guided_timeout, 0.1) * 1000;
}

/// @brief 暂停 Guided 控制
bool ModeGuided::pause()
{
    _paused = true;
    return true;
}

/// @brief 恢复 Guided 控制
bool ModeGuided::resume()
{
    _paused = false;
    return true;
}

#endif