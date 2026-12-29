#include "Copter.h"

#if MODE_DRONE_SHOW_ENABLED
#include "AC_DroneShowManager/AC_DroneShowManager.h"
#include <skybrush/colors.h>

/*
 * Implementation of drone show flight mode - mode framework layer
 * SHOW 表演飞行模式 —— 模式框架层
 *
 * 本文件只保留模式框架：构造/进入/退出、run() 状态机分发、
 * 与通用模式框架的虚接口实现、以及授权/开始时间通知。
 * 各舞台控制器拆分在：
 *   mode_drone_show_takeoff.cpp     —— 初始化 / 等待开始时间 / 起飞舞台
 *   mode_drone_show_performing.cpp  —— 表演舞台（组合 ModeGuided）
 *   mode_drone_show_landing.cpp     —— 降落 / RTL / 悬停 / 已降落 / 错误 / 灯光测试
 *
 * RTK 降落目标判定已下沉到库层独立编译单元
 * AC_DroneShowManager_LandingMonitor（缺陷 D-05/D-06 整改）；
 * 模式层只通过 manager 的 get_landing_target() 单接口读取。
 */

bool AC_DroneShowManager_Copter::get_current_location(Location& loc) const
{
    return copter.ahrs.get_location(loc);
}

bool AC_DroneShowManager_Copter::get_current_relative_position_NED_origin(Vector3f& vec) const
{
    return copter.ahrs.get_relative_position_NED_origin_float(vec);
}

void AC_DroneShowManager_Copter::_request_switch_to_show_mode()
{
    // Drone show manager requested the copter to switch to show mode. We do this
    // only if the motors are not armed.
    if (!copter.motors->armed()) {
        copter.set_mode(Mode::Number::DRONE_SHOW, ModeReason::SCRIPTING);
    }
};

bool AC_DroneShowManager_Copter::get_landing_vehicle_state(
    AC_DroneShowManager_LandingMonitor::VehicleState& state) const
{
    state.armed = copter.motors->armed();
    state.land_complete = copter.ap.land_complete;
    state.land_complete_maybe = copter.ap.land_complete_maybe;
    state.land_repo_active = copter.ap.land_repo_active;
#if AC_PRECLAND_ENABLED
    state.precland_enabled = copter.precland.enabled();
#else
    state.precland_enabled = false;
#endif
    state.position_ok = copter.position_ok();
    state.rtl_is_landing = copter.mode_rtl.is_landing();
    state.pos_estimate_NED_m = copter.pos_control->get_pos_estimate_NED_m();
    state.pos_offset_NED_m = copter.pos_control->get_pos_offset_NED_m();
    return true;
}

// Constructor.
ModeDroneShow::ModeDroneShow(void) : Mode(),
    _stage(DroneShow_Off),
    _last_home_position_reset_attempt_at(0),
    _last_stage_change_at(0)
{
}

bool ModeDroneShow::init(bool ignore_checks)
{
    initialization_start();
    return true;
}

void ModeDroneShow::exit()
{
    // Clear the timestamp when we last attempted to arm the drone
    _prevent_arming_until_msec = 0;

    // Clear all the status information that depends on the start time
    notify_start_time_changed();

    // Set the stage to "off"
    _set_stage(DroneShow_Off);

    // Notify the drone show manager that the drone show mode exited
    copter.g2.drone_show_manager.notify_drone_show_mode_exited();
}

bool ModeDroneShow::allows_arming(AP_Arming::Method method) const
{
    return (
        // Always allow arming from GCS in case the operator wants to test
        // the motors before takeoff. When the command does not come from the
        // GCS, arm only if we have loaded the show, the takeoff time is
        // valid and we have a show origin and orientation explicitly set up
        // by the user
        method == AP_Arming::Method::MAVLINK || (
            copter.g2.drone_show_manager.loaded_show_data_successfully() &&              //舞步已加载
            copter.g2.drone_show_manager.is_trajectory_plausible() &&                    //轨迹时间合理
            copter.g2.drone_show_manager.has_explicit_show_origin_set_by_user() &&       //表演原点已配置
            copter.g2.drone_show_manager.has_explicit_show_orientation_set_by_user()     //表演朝向已配置
        )
    );
}

float ModeDroneShow::get_default_yaw_rad() const
{
    return copter.initial_armed_bearing_rad;
}

int32_t ModeDroneShow::get_elapsed_time_since_last_home_position_reset_attempt_msec() const
{
    return AP_HAL::millis() - _last_home_position_reset_attempt_at;
}

int32_t ModeDroneShow::get_elapsed_time_since_last_stage_change_msec() const
{
    return AP_HAL::millis() - _last_stage_change_at;
}

// ModeDroneShow::run - runs the main drone show controller
// should be called at 25hz or more. This function is actually running at
// 400 Hz
void ModeDroneShow::run()
{
    //这个是检查参数变化的函数，主要是检查授权和起飞时间的变化，并在变化时通知相关模块。
    check_changes_in_parameters();

    // call the correct auto controller
    //这个是根据当前阶段执行相应的操作的函数。
    //用switch语句，根据当前阶段(_stage)调用不同的函数来处理初始化、
    //起飞时间、起飞、表演、降落、返回家位置、悬停、已降落、错误和灯光测试等阶段的逻辑。
    switch (_stage) {

    case DroneShow_Init:
    //这个是初始化阶段，主要是进行一些初始化操作，比如设置下一阶段、清除时间戳、初始化导航和限制等。
        // mode has just been initialized
        initialization_run();
        break;

    case DroneShow_WaitForStartTime:
    //这个是等待起飞时间阶段，主要是处理起飞前的准备工作，比如校准气压计、设置家位置、启动或停止电机等。
        // waiting for start time
        wait_for_start_time_run();
        break;

    case DroneShow_Takeoff:
    //这个是起飞阶段，主要是处理起飞过程中的各种操作。
        // taking off
        takeoff_run();
        break;

    case DroneShow_Performing:
    //这个是表演阶段，主要是处理无人机在表演过程中的各种操作。
        // performing show
        performing_run();
        break;

    case DroneShow_Landing:
    //这个是降落阶段，主要是处理无人机在降落过程中的各种操作。
        // landing at the end of the show (normal termination)
        landing_run();
        break;

    case DroneShow_RTL:
        // returning to home position
        // - either due to abnormal termination
        // - or because the show is over and the post-show action is RTL or "RTL or land"
    //这个是返回家位置阶段，主要是处理无人机在返回家位置过程中的各种操作。
        rtl_run();
        break;

    case DroneShow_Loiter:
        // holding position
        // - either because joined the show while airborne
        // - or because the show is over and the post-show action is "loiter"
    //这个是悬停阶段，主要是处理无人机在悬停过程中的各种操作。
        loiter_run();
        break;

    case DroneShow_Landed:
    //这个是已降落阶段，主要是处理无人机在表演结束后成功降落的操作。
        // landed successfully after a show
        landed_run();
        break;

    case DroneShow_Error:
        // failed to start a show
    //这个是错误阶段，主要是处理无人机在表演过程中出现错误的操作。
        error_run();
        break;

    case DroneShow_TestingLights:
        // testing light program without starting motors
    //这个是灯光测试阶段，主要是处理无人机在表演前进行灯光测试的操作。
        light_testing_run();
        break;

    default:
        break;
    }
}

/// @brief 检查表演相关参数是否发生变化，并在变化时触发通知
///
/// 该函数会被周期调用。它通过静态变量保存上一次观察到的授权状态和
/// 开始时间，并与当前读取的值比较来判断是否发生变化。
void ModeDroneShow::check_changes_in_parameters()
{
    // 上一次观察到的授权状态；首次调用时为 0（Revoked）
    static DroneShowAuthorization last_seen_authorization;
    // 上一次观察到的开始时间；首次调用时为 0
    static uint64_t last_seen_start_time;
    // 本次读取的授权状态
    DroneShowAuthorization current_authorization;
    // 本次读取的开始时间
    uint64_t current_start_time;

    // 读取当前开始时间；其时间基准由时间同步模式决定，仅用于检测变化
    current_start_time = copter.g2.drone_show_manager.get_start_time_epoch_undefined();
    // 读取当前开演授权范围
    current_authorization = copter.g2.drone_show_manager.get_authorization_scope();

    // 如果开始时间发生变化
    if (current_start_time != last_seen_start_time) {
        // 记录本次值，供下一次比较
        last_seen_start_time = current_start_time;
        // 通知开始时间已变化
        notify_start_time_changed();
    }

    // 如果授权状态发生变化
    if (last_seen_authorization != current_authorization) {
        // 记录本次值，供下一次比较
        last_seen_authorization = current_authorization;
        // 通知授权状态已变化
        notify_authorization_changed();
    }
}

bool ModeDroneShow::get_wp(Location& destination) const
{
    switch (_stage) {
    case DroneShow_Performing:
        return copter.mode_guided.get_wp(destination);
    case DroneShow_Loiter:
        return copter.mode_loiter.get_wp(destination);
    case DroneShow_Landing:
        return copter.mode_land.get_wp(destination);
    case DroneShow_RTL:
        return copter.mode_rtl.get_wp(destination);
    default:
        return false;
    }
}

float ModeDroneShow::wp_bearing_deg() const
{
    switch (_stage) {
    case DroneShow_Performing:
        return copter.mode_guided.wp_bearing_deg();
    case DroneShow_Landing:
        return copter.mode_land.wp_bearing_deg();
    case DroneShow_RTL:
        return copter.mode_rtl.wp_bearing_deg();
    default:
        return false;
    }
}

float ModeDroneShow::wp_distance_m() const
{
    switch (_stage) {
    case DroneShow_Performing:
        return copter.mode_guided.wp_distance_m();
    case DroneShow_Landing:
        return copter.mode_land.wp_distance_m();
    case DroneShow_RTL:
        return copter.mode_rtl.wp_distance_m();
    default:
        return false;
    }
}

float ModeDroneShow::crosstrack_error_m() const
{
    switch (_stage) {
    case DroneShow_Performing:
        return copter.mode_guided.crosstrack_error_m();
    case DroneShow_Loiter:
        return copter.mode_loiter.crosstrack_error_m();
    case DroneShow_Landing:
        return copter.mode_land.crosstrack_error_m();
    case DroneShow_RTL:
        return copter.mode_rtl.crosstrack_error_m();
    default:
        return false;
    }
}

bool ModeDroneShow::is_landing() const
{
    switch (_stage) {
        case DroneShow_Landing:
            return true;
        case DroneShow_RTL:
            return copter.mode_rtl.is_landing();
        default:
            return false;
    }
    return false;
}

bool ModeDroneShow::is_taking_off() const
{
    // Like ModeAuto, report the controller running the climb. WPNav may
    // still report a completed waypoint from a previous flight.
    return _stage == DroneShow_Takeoff && !auto_takeoff.complete;
}

bool ModeDroneShow::get_landing_target_override(Vector2p &target_ne_m)
{
    // The mode layer only sees this single interface; the decision itself is
    // made by the manager's independent landing monitor.
    return copter.g2.drone_show_manager.get_landing_target(target_ne_m);
}

// returns true if pilot's yaw input should be used to adjust vehicle's heading
bool ModeDroneShow::use_pilot_yaw(void) const
{
    // We allow using the pilot's yaw input if guided mode is configured in this
    // way. This is because we are essentially calling copter.mode_guided later
    // in the "performing" stage periodically, and in that function it's the
    // return value of copter.mode_guided.use_pilot_yaw() that decides whether
    // yaw input is accepted anyway. This function just makes it consistent that
    // when we are doing our own takeoff, then we also do the same (because
    // takeoff is implemented with auto_takeoff_run(), which asks _us_ how the
    // pilot input should be handled).
    return copter.mode_guided.use_pilot_yaw();
}

// 当无人机表演管理器中的授权状态发生变化时，调用此函数
void ModeDroneShow::notify_authorization_changed()// 表演授权状态变化通知函数
{
    if (
        _stage == DroneShow_WaitForStartTime && // 条件1：当前处于等待表演开始时间阶段
        copter.g2.drone_show_manager.has_authorization() // 条件2：当前已经获得表演授权
    ) {
        // 当无人机处于等待表演开始阶段，并且已经获得授权时
        // 更新Home点，并将AGL（相对地面高度）重置为0
        try_to_update_home_position(); // 尝试更新无人机的Home点

    }
}

// Handler function that is called when the start time of the show has changed in the
// drone show manager
//1.退出 SHOW 模式时
//2.初始化 SHOW 模式时
//3.
void ModeDroneShow::notify_start_time_changed()
{
    // Clear whether the preflight calibration was performed
    _preflight_calibration_done = false;

    // Clear whether the home position was set before takeoff
    _home_position_set = false;
}

// Sets the stage of the drone show module and synchronizes it with the DroneShowManager
void ModeDroneShow::_set_stage(DroneShowModeStage value)
{
    _stage = value;
    _last_stage_change_at = AP_HAL::millis();

    _altitude_locked_above_takeoff_altitude = (_stage == DroneShowModeStage::DroneShow_Performing);

    copter.g2.drone_show_manager.notify_drone_show_mode_entered_stage(_stage);
}

#endif // MODE_DRONE_SHOW_ENABLED
