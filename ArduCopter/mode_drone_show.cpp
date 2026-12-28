#include "Copter.h"

#if MODE_DRONE_SHOW_ENABLED
#include "AC_DroneShowManager/AC_DroneShowManager.h"
#include <skybrush/colors.h>

/*
 * Implementation of drone show flight mode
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
    _landing_phase = LandingPhase::Idle;
    _rtk_takeoff_valid = false;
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

// Handles the takeoff command when sent from the GCS. This can be used for
// testing the takeoff before the show.
//
// We need to override the default implementation of Mode::do_user_takeoff_start()
// because that one would require the pilot to use the throttle to take off.
// Here we simply send the drone to the "takeoff" state.
bool ModeDroneShow::do_user_takeoff_start_m(float takeoff_alt_m)
{
    // takeoff_alt_m is ignored. This is deliberate; I do not want to complicate
    // the logic in takeoff_start(). The takeoff altitude can be configured in
    // a parameter (SHOW_TAKEOFF_ALT)
    if (try_to_start_motors_if_prepared_to_take_off()) {
        takeoff_start();
    }

    // takeoff_start() may not succeed if the user has not configured a show
    // origin so we check whether we have entered the takeoff stage and return
    // false if we have not.
    if (_stage == DroneShow_Takeoff) {
        // Remember to start loitering after takeoff, and indicate successs
        _next_stage_after_takeoff = DroneShow_Loiter;
        return true;
    } else {
        // Return failure to the GCS
        return false;
    }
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

// starts the initialization phase of the drone
void ModeDroneShow::initialization_start() // Show模式初始化阶段的入口函数
{
    // 设置当前表演阶段
    _set_stage(DroneShow_Init); // 切换到初始化阶段，并同步通知表演管理器

    // 假设正常执行表演任务，起飞完成后进入表演阶段
    _next_stage_after_takeoff = DroneShow_Performing; // 设置起飞完成后的默认下一阶段为表演阶段

    // 清除上一次尝试解锁无人机时设置的时间限制
    _prevent_arming_until_msec = 0; // 清除禁止解锁的截止时间，单位毫秒

    // 以下部分代码复用了ModeAuto::init()中的初始化逻辑

    // 初始化航点导航和样条曲线控制器
    wp_nav->wp_and_spline_init_m(); // 初始化航点导航及平滑曲线轨迹控制器，为后续飞行做准备

    // 清除Guided模式的限制，因为Show模式内部会使用Guided模式控制无人机
    copter.mode_guided.limit_clear(); // 清除Guided模式内部设置的引导限制

    // 将自动偏航模式设置为HOLD
    // 避免无人机自动转向下一个航点，此时也没有指定固定的目标航向
    auto_yaw.set_mode(AutoYaw::Mode::HOLD); // 设置偏航控制为航向保持模式

    // 复用ModeAuto::init()的代码到此结束

    // 清除所有依赖表演开始时间的状态信息
    notify_start_time_changed(); // 调用开始时间变化处理函数，重新处理与开始时间相关的状态

    // 通知无人机表演管理器，Show模式正在完成初始化
    if (!copter.g2.drone_show_manager.notify_drone_show_mode_initialized()) {
        // 如果表演管理器初始化处理失败

        error_start(); // 进入表演错误处理阶段
    }
}

// initializes the drone show mode after it has been activated the first time
void ModeDroneShow::initialization_run()
{
    // First we need to decide whether we are in the air or not
    //检查是否已经解锁或降落，如果是，则进入等待起飞时间的阶段；
    //否则进入悬停模式，因为我们不知道表演时钟的位置。
    if (is_disarmed_or_landed()) {
        // Great, let's move to the state where we wait for the start time
        //我们还没有起飞，所以进入等待起飞时间的阶段
        wait_for_start_time_start();
    } else {
        // We are already in the air. We enter position hold mode as we don't
        // know where the show clock is
        //我们已经在空中了，所以我们进入位置保持模式，因为我们不知道表演时钟的位置
        loiter_start();
    }
}

// starts the phase where we are waiting for the start time of the show
//开始等待起飞时间阶段
//主要是做了三件事：模式切换到等待起飞时间阶段、标记电机没有启动、尝试更新家位置为当前无人机的位置。
void ModeDroneShow::wait_for_start_time_start()
{
    _rtk_window = {};
    _rtk_takeoff_valid = false;
    _landing_phase = LandingPhase::Idle;
    //设置当前阶段为等待起飞时间
    _set_stage(DroneShow_WaitForStartTime);//切换模式为等待起飞时间阶段，并同步通知表演管理器

    // Remember that we have not attempted to start the motors yet
    //_motors_started 记录本模式是否已经尝试启动过电机，注意它不代表电机当前真的在转。
    //false:现在还没有为本模式的起飞尝试过启动电机，后面到时间时应该去启动。
    _motors_started = false;

    // Reset home position to current location
    //尝试更新家位置为当前无人机的位置，如果失败则进入错误状态
    try_to_update_home_position();
}

// waits for the start time of the show
void ModeDroneShow::wait_for_start_time_run()
{
    if (copter.g2.drone_show_manager.use_rtk_landing()) {
        sample_rtk_takeoff(nullptr);
    }
    // 1. 只计算时间
    AC_DroneShowManager_Copter& show_manager = copter.g2.drone_show_manager;//得到 show_manager对象
    //计划起飞”是“演出开始时刻 + 轨迹中起飞偏移
    //两个变量互为相反数，只是用哪一侧更符合判断语义就用哪个
    float time_until_takeoff_sec = show_manager.get_time_until_takeoff_sec();//还剩多少秒到计划起飞，正数表示还没到，负数表示已经过了；
    float time_since_takeoff_sec = -time_until_takeoff_sec;//相对计划起飞已经过去多少秒，负数表示还没到。
    const float latest_takeoff_attempt_after_scheduled_takeoff_time_in_seconds = 5.0f;//起飞之后超时允许之后的5秒内尝试起飞


    // 2. 最高优先级：集体返航，不再继续起飞，立即转入降落
    if (show_manager.is_collective_rth_triggered()) {//如果集体返航被触发
        // if collective RTH was triggered, we should not continue with the
        // takeoff but rather land immediately
        landing_start();//开始降落
        return;
    }


    //在等待起飞时间期间，让姿态控制器和位置控制器保持干净的中性状态，并合理设置电机状态。它每个控制周期都会执行一次
    // Drone is in standby so keep all I terms in controllers at zero
    attitude_control->reset_yaw_target_and_rate();//重置偏航目标和速率
    attitude_control->reset_rate_controller_I_terms();//重置速率控制器的积分项
    pos_control->NED_standby_reset();//重置NED位置控制器的积分项

    // Force attitude controller to zero target angles and yaw rate in case it
    // received something else from somewhere before we switched to this mode
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_cd(0.0f, 0.0f, 0.0f);//输入欧拉角滚转俯仰偏航速率为0

    // This is copied from ModeStabilize::run() -- it is needed to allow the
    // user to turn on the motors and spin them up while idling on the ground.
    // The part that allows unlimited throttle is removed; we allow unlimited
    // throttle only if we somehow ended up in the air for some strange reason
    if (!motors->armed()) {//如果电机没有启动
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);//设置电机状态为关闭
    } else if (!copter.ap.land_complete) {//如果无人机没有降落
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);//设置电机状态为无限油门
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);//设置电机状态为地面空闲
    }



    //超时之后的处理逻辑：优先处理超时比较危险的逻辑
    if (time_since_takeoff_sec > latest_takeoff_attempt_after_scheduled_takeoff_time_in_seconds + 1) {//如果距离起飞时间超过5秒+1秒
        // We are late to the party, just move to the landed or poshold state.
        // The +1 second is needed to ensure that we show a "giving up"
        // failure message below
        if (is_disarmed_or_landed()) {//如果无人机没有解锁或已经降落
            landed_start();//开始降落
        } else {//如果无人机上锁或者已经起飞
            // In theory, this branch should not happen because we don't move to
            // the "wait for start time" phase if we are flying
            loiter_start();//开始悬停
        }
    } else {//如果距离起飞时间没有超过5秒+1秒
        if (time_until_takeoff_sec <= 10) {//如果距离起飞时间小于等于10秒
            //在同一个等待起飞阶段中，它只执行一次是有意为之；下次进入模式或起飞时间推迟后，标志会被重置，届时会重新执行
            if (!_preflight_calibration_done) {//如果预飞行校准没有完成
                // We calibrate the barometer 10 seconds before our takeoff time.
                //
                // Preflight calibration does not hurt anyone so we don't need the
                // takeoff authorization for this

                // This is copied from GCS_MAVLINK::_handle_command_preflight_calibration_baro()
                AP::baro().update_calibration();//更新气压计校准

                _preflight_calibration_done = true;//标记预飞行校准已经完成(上锁后)
            }

            if (!_home_position_set) {//如果家位置没有设置
                // Update our home to the current location so we have zero AGL
                if (!try_to_update_home_position()) {//尝试更新家位置，如果失败
                    gcs().send_text(MAV_SEVERITY_CRITICAL, "Could not set home position, giving up");//发送消息到地面站，严重错误，无法设置家位置，放弃
                    AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);//记录错误，导航子系统，初始化失败
                    error_start();//进入错误状态
                    return;
                } else {
                    _home_position_set = true;//标记家位置已经设置(上锁后)
                }
            }
        } else {
            // We still have plenty of time until takeoff so note that we haven't
            // done the preflight calibration and haven't set the home position.
            _preflight_calibration_done = false;//标记预飞行校准没有完成
            _home_position_set = false;//标记家位置没有设置
        }

        //是否启动电机、何时启动、何时停止
        // Handle starting or stopping the motors depending on the authorization

        if (show_manager.has_authorization_to_start_motors()) {//如果有授权启动电机
             //_motors_started：SHOW 模式之前已经成功解锁过电机；
            //!motors->armed()：现在电机已经上锁；
            //last_disarm_method() == DISARMDELAY：这次上锁是由 ArduCopter 因地面闲置超时自动上锁造成的。
            if (
                _motors_started && !motors->armed() &&
                AP::arming().last_disarm_method() == AP_Arming::Method::DISARMDELAY

            ) {
                // ArduCopter disarmed the motors because the drone was idling
                // on the ground for too long, typically because the takeoff was
                // postponed. Start them again in the usual way, before the
                // takeoff
                _motors_started = false;//标记电机没有启动
            }

            if (_motors_started && time_until_takeoff_sec > get_auto_disarm_delay_sec()) {//如果电机已经启动，并且距离起飞时间大于自动解锁延迟时间
                // The takeoff was postponed (e.g., the show was suspended) so
                // much that ArduCopter would disarm the motors anyway before
                // the takeoff. Stop them now; they are started again before
                // the new takeoff time
                stop_motors_if_started();//停止电机
            }

            if (time_until_takeoff_sec <= get_motor_start_lead_time_sec() && !_motors_started) {//如果距离起飞时间小于等于电机启动提前时间，并且电机没有启动
                // We attempt to start the motors 8 seconds before our takeoff time
                // (or earlier with a short auto-disarm delay), and we keep on doing
                // so until 5 seconds after the takeoff time, when we give up.
                //
                // No need to set the home position once again; arming the motors
                // will reset AGL to zero.
                if (time_since_takeoff_sec < latest_takeoff_attempt_after_scheduled_takeoff_time_in_seconds) {//如果距离起飞时间小于5秒
                    if (try_to_start_motors_if_prepared_to_take_off()) {//尝试启动电机，如果成功
                        // Great, motors started
                        _motors_started = true;//标记电机已经启动
                    }
                } else {//如果距离起飞时间大于等于5秒
                    gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to start motors, giving up");//发送消息到地面站，严重错误，无法启动电机，放弃
                    AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);//记录错误，导航子系统，初始化失败
                    error_start();//进入错误状态
                }
            }

            if (time_until_takeoff_sec <= 0 && _motors_started && _home_position_set) {//如果距离起飞时间小于等于0，并且电机已经启动，并且家位置已经设置
                // Time to take off!
                takeoff_start();//开始起飞
            }
        } else {//如果没有授权启动电机
            // No authorization; stop the motors if we have started them. Note
            // that we don't do anything if _motors_started is false. The motors
            // may still be running in this case, but in this case they were
            // started by the operator with a MAVLink command for testing
            // purposes.
            stop_motors_if_started();//停止电机

            // If we are authorized to test the lights, check whether it is
            // time to start the test
            if (show_manager.get_authorization_scope() == DroneShowAuthorization_Granted_Lights_Only) {//如果授权范围是仅限灯光
                float to_wait = show_manager.get_time_until_start_sec();//得到距离开始时间的时间
                if (to_wait <= 0) {//如果距离开始时间小于等于0
                    light_testing_start();//开始灯光测试
                }
            }
        }
    }
}

bool ModeDroneShow::rtk_position_ok() const
{
    // 允许的最大 RTK 水平定位精度：5cm。
    // hacc 超过这个值说明定位虽然可能是 RTK，但精度不足以用于起飞点锁定或末端修正。
    constexpr float MAX_HACC_M = 0.05f;

    const auto &gps = AP::gps();
    float hacc;

    return
        // 条件 1：主 GPS 必须处于 RTK FIXED 状态。
        // 注意这里要求的是整数固定解（RTK_FIXED），
        // 普通的 3D Fix、DGPS、RTK FLOAT 都不满足。
        gps.status() == AP_GPS::GPS_OK_FIX_3D_RTK_FIXED &&

        // 条件 2：定位结果必须是新鲜的。
        // RTKWindow::MAX_AGE_MS 是 500ms；
        // 用当前时间减去最后一次有效定位时间，超过 500ms 就认为数据已过期。
        // 这是无符号减法，时间计数溢出回绕时也能正确表示“相距多久”。
        AP_HAL::millis() - gps.last_fix_time_ms() <= RTKWindow::MAX_AGE_MS &&

        // 条件 3：GPS 必须能提供水平精度，并且精度值有效且不超过 5cm。
        // horizontal_accuracy(hacc) 返回是否有该字段；
        // is_positive(hacc) 排除 0 或负数（0 可能表示“未知/不可用”，不能当成完美精度）；
        // hacc <= MAX_HACC_M 保证精度足够高。
        gps.horizontal_accuracy(hacc) && is_positive(hacc) && hacc <= MAX_HACC_M &&

        // 条件 4：飞控内部的位置估计也必须可用。
        // 该函数会排除 EKF failsafe 状态，并确认 EKF 至少有绝对或相对位置估计。
        // 也就是说，即使 GPS 本身是 RTK FIXED，如果 EKF 没准备好位置，仍然返回 false。
        copter.position_ok();
}

bool ModeDroneShow::sample_rtk_takeoff(Location *target)
{
    // 本函数使用两类内部状态：
    // - _rtk_window：最近 5 个（RTKWindow::SIZE = 5）RTK 起飞点样本；
    // - window.last_fix_ms / window.receiver：样本对应的时间戳和 GPS 实例。
    auto &window = _rtk_window;

    // 只有在“飞机已落地”状态下才允许采样。
    // 如果飞机已经离地或处于未落地状态，之前的样本全部作废。
    if (!copter.ap.land_complete) {
        window.count = 0;
        return false;
    }

    // 采样时对稳定性的要求：
    // - 水平地面速度不能超过 0.10 m/s；
    // - 任意样本相对当前定位的水平偏差不能超过 0.05 m（5cm）。
    constexpr float MAX_SPEED_MS = 0.10f;
    constexpr float MAX_SPREAD_M = 0.05f;

    const auto &gps = AP::gps();
    const uint32_t fix_ms = gps.last_fix_time_ms();

    // 采样前必须通过 RTK 位置检查，并且飞机几乎静止：
    // - rtk_position_ok() 要求 RTK FIXED、数据新鲜、水平精度 <= 5cm、
    //   EKF 位置可用；
    // - 地面速度 <= 0.10 m/s，避免在移动中记录“起飞点”。
    // 任何一项不满足都会清空已有窗口，防止不稳定的样本被保留。
    if (!rtk_position_ok() || !(copter.ahrs.groundspeed_vector().length() <= MAX_SPEED_MS)) {
        window.count = 0;
        return false;
    }

    // 如果主 GPS 换了一个实例，或者距离上一个样本已经超过 500ms，
    // 说明样本来源变了或数据断档，旧窗口不能继续使用，整体清零。
    // reset 后重新记录当前的 GPS 实例，避免混用两个接收机的数据。
    if (window.receiver != gps.primary_sensor() || fix_ms - window.last_fix_ms > RTKWindow::MAX_AGE_MS) {
        window = {};
        window.receiver = gps.primary_sensor();
    }

    // 这个函数可能以 50Hz 被调用，但 GPS fix 只有 5Hz 左右；
    // 只有出现新的 GPS fix 时，才真正保存一个样本。
    // 通过 last_fix_ms 判断，避免同一个 fix 被重复加入窗口。
    if (window.count == 0 || window.last_fix_ms != fix_ms) {
        Location loc;
        if (!copter.ahrs.get_location(loc)) {
            window = {};
            return false;
        }

        // 注意：这里保存的是 AHRS/EKF 的融合位置，而不是直接的 GPS 原始经纬度。
        // 但在进入这里之前已经用 rtk_position_ok() 检查了 RTK 状态。
        window.samples[window.next] = loc;

        // 环形缓冲区：next 指向下一个要写入的位置，
        // count 用来记录窗口里当前已有多少个有效样本（最多 SIZE=5 个）。
        window.next = (window.next + 1) % window.SIZE;
        if (window.count < window.SIZE) {
            window.count++;
        }
        window.last_fix_ms = fix_ms;
    }


    // 以下情况本次不能返回最终结果：
    // - target == nullptr：调用者只要求继续积累样本；
    // - 窗口还没满 5 个样本；
    // - 当前 AHRS 位置读取失败。
    //
    // sample_rtl_pad() 就是通过传 nullptr 来“只喂样本”，
    // 此时函数直接返回 false，这是预期行为。
    if (target == nullptr || window.count < window.SIZE || !copter.ahrs.get_location(*target)) {
        return false;
    }

    // Round once in native coordinate units. Keep the current altitude.
    int64_t lat_sum = 0;
    int64_t lng_delta_sum = 0;
    for (const auto &sample : window.samples) {
        if (target->get_distance(sample) > MAX_SPREAD_M) {
            return false;
        }
        lat_sum += sample.lat;
        lng_delta_sum += Location::diff_longitude(sample.lng, target->lng);
    }
    const auto rounded_mean = [](int64_t sum) {
        constexpr int32_t size = RTKWindow::SIZE;
        return (sum + (sum < 0 ? -size / 2 : size / 2)) / size;
    };
    target->lat = rounded_mean(lat_sum);
    target->lng = Location::wrap_longitude(target->lng + rounded_mean(lng_delta_sum));
    return true;
}

//开始起飞阶段
void ModeDroneShow::takeoff_start()
{
    AC_DroneShowManager_Copter& show_manager = copter.g2.drone_show_manager;//获取表演管理器的引用作为局部变量
    Location current_loc(copter.current_loc);//获取当前无人机的位置
    int32_t current_alt, target_alt;//定义当前高度和目标高度变量

    //检查当前无人机的位置是否已经初始化，如果没有，则进入错误状态
    if (!copter.current_loc.initialised())
    {
        // This should not happen, but nevertheless let's move to the
        // error state if we don't know where we are
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to take off, no known location");
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);//记录错误，导航子系统，初始化失败
        error_start();//进入错误状态
        return;
    }

    // notify the drone show manager that we are about to take off. The drone
    // show manager _may_ cancel the takeoff if it deems that the drone is not
    // prepared for takeoff (e.g., the show origin or orientation was not
    // configured)
    //如果无人机表演管理器认为无人机没有准备好起飞（例如，表演原点或方向未配置），则可能会取消起飞
    if (!show_manager.notify_takeoff_attempt())
    {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Takeoff cancelled by show manager");
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);
        error_start();
        return;
    }

    // get current altitude above EKF origin because auto_takeoff_start() works
    // with altitude above EKF origin
    //这个是获取当前无人机的高度，单位是厘米，参考点是EKF原点，因为自动起飞函数需要使用这个高度作为参考
    if (!current_loc.get_alt_cm(Location::AltFrame::ABOVE_ORIGIN, current_alt)) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to get current altitude above home");
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_SET_DESTINATION);
        error_start();
        return;
    }

    // now that we are past the basic checks, we can commit ourselves to entering
    // takeoff mode
    //切换模式为起飞阶段，并同步通知表演管理器
    _rtk_takeoff_valid = show_manager.use_rtk_landing() && sample_rtk_takeoff(&_rtk_takeoff);
    show_manager.notify_takeoff_started(_rtk_takeoff_valid ? &_rtk_takeoff : nullptr);
    _set_stage(DroneShow_Takeoff);

    // early exit if the motor output is prevented
    if (show_manager.is_motor_output_disabled()) {
        return;
    }

    // set the target altitude of the takeoff
    target_alt = current_alt + show_manager.get_takeoff_altitude_cm();

    // the body of this function from here on is mostly adapted from
    // ModeAuto::takeoff_start()

    // clear I term when we're taking off
    pos_control->D_init_controller();

    // initialise alt for WP_NAVALT_MIN and set completion altitude.
    auto_takeoff.start_m(target_alt * 0.01f, /* terrain_alt = */ false);

    // part adapted from ModeAuto::takeoff_start() ends here

    // make sure that the yaw target is our current heading and there are no I terms
    // in the attitude control rate controller
    attitude_control->reset_yaw_target_and_rate();
    attitude_control->reset_rate_controller_I_terms();

    // set yaw target to initial bearing where we were armed. Note that the yaw
    // input of the pilot will override this in auto_takeoff.run() if an RC is
    // connected and pilot yaw input in guided mode is allowed.
    //
    // Note the order of function calls here due to how AutoYaw::set_fixed_yaw()
    // is structured as of ArduCopter 4.5. If we use absolute angles, the routine
    // will start from the current yaw angle in the AutoYaw instance (which could
    // be zero if it was never used) and slowly slew to the desired angle. We
    // force the current yaw angle to be initialized by also calling
    // set_yaw_angle_rate(), which seems to set the internal yaw angle immediately
    auto_yaw.set_yaw_angle_and_rate_rad(get_default_yaw_rad(), 0);
    auto_yaw.set_fixed_yaw_rad(
        get_default_yaw_rad(),
        /* turn_rate_rads = */ 0, /* direction = */ 0, /* relative_angle = */ 0
    );

    // pretend that we were armed by the user by raising the throttle; the auto
    // takeoff routine won't work without this.
    copter.set_auto_armed(true);

	// 同时重置着陆检测器状态
	copter.set_land_complete(false);
}

// performs the takeoff stage
//表演阶段的起飞逻辑
void ModeDroneShow::takeoff_run()
{
    //这个是起飞阶段的主要逻辑函数，主要是处理起飞过程中的各种操作，
    //包括检查是否触发了集体返航、是否禁止电机输出、执行自动起飞、检查电机是否解锁、检查起飞是否完成等。
    AC_DroneShowManager_Copter& show_manager = copter.g2.drone_show_manager;//获取表演管理器的引用作为局部变量
    bool completed = false;//表示起飞阶段是否完成的标志，初始值为false

    //检查是否触发了集体返航，如果是，则立即进入降落阶段，
    //并在本次迭代中运行降落控制器，否则继续执行起飞逻辑
    if (show_manager.is_collective_rth_triggered()) {
        // if collective RTH was triggered, we should not continue with the
        // takeoff but rather land immediately. The landing controller must
        // run in this iteration as well, otherwise the position controller
        // times out and raises a flow_of_control internal error
        landing_start();//进入降落阶段
        landing_run();//运行降落控制器，运行 ArduCopter 内置的 LAND（降落）飞行模式
        return;
    }

    //检查是否禁止电机输出，如果是，则尽快进入表演阶段，否则继续执行起飞逻辑
    //它对应 SHOW_OPTIONS 参数中的一个选项，注释明确写了是 for testing purposes only。
    //这个模式下，代码会刻意让整个起飞、表演流程变成一次“不驱动电机的空跑测试”。
    if (show_manager.is_motor_output_disabled()) {
        // if the motor output is prevented, move on to the performing stage as soon as
        // possible
        // 测试选项：禁止电机输出时，跳过真实起飞，
        // 直接认为本次起飞阶段可以结束
        completed = true;//标记起飞阶段完成
    } else {

        auto_takeoff.run();// 执行一个控制周期的自动起飞逻辑

        if (!motors->armed()) {
            // if the motors are not armed any more, something is wrong so move to the
            // error stage. This typically happens if we crash during takeoff.
             // 起飞过程中电机意外上锁，通常是碰撞或异常
            gcs().send_text(MAV_SEVERITY_CRITICAL, "Motors disarmed during takeoff");
            error_start();
        } else if (takeoff_completed()) {
            // if the takeoff has finished, move to the next stage
            // 起飞完成条件满足，可以进入下一阶段
            completed = true;
        }
    }

    //起飞完成后决定进入哪个阶段
    if (completed) {
        // Choose what the next stage should be. The default stage is "performing",
        // except if we are specifically instructed to start loitering or
        // landing instead (for testing purposes)
        //在初始化阶段的时候已经设置为 DroneShow_Performing
        //GCS测试起飞时，do_user_takeoff_start_m() 会将其设置为 DroneShow_Loiter
        switch (_next_stage_after_takeoff) {//根据_next_stage_after_takeoff的值决定进入哪个阶段
            case DroneShow_Loiter:
                loiter_start();//进入悬停阶段
                break;

            case DroneShow_Landing:
            case DroneShow_Landed:
                landing_start();//进入降落阶段
                break;

            case DroneShow_TestingLights:
                // light testing is done when landed so this is an erroneous
                // configuration -- just land
                //灯光测试本来是在地面做的，所以如果起飞后要求进入 TestingLights，这个配置就是错误的。
                landing_start();//进入降落阶段
                break;

            default:
                performing_start();
        }

        // Reset the "next stage after takeoff" marker to its default
        //switch 已经执行完了，下一阶段也已经确定。这里把变量恢复为默认值，防止影响下一次起飞。
        //下一次run()循环中，如果再次进入起飞阶段，_next_stage_after_takeoff 仍然是 DroneShow_Performing
        _next_stage_after_takeoff = DroneShow_Performing;
    }
}

// returns whether the takeoff operation has finished successfully. Must be called
// from the takeoff stage only.
bool ModeDroneShow::takeoff_completed() const // 判断无人机是否满足起飞完成条件
{
    if (_stage == DroneShow_Takeoff) { // 判断当前是否处于起飞阶段

        if (_next_stage_after_takeoff == DroneShow_Performing) { // 判断起飞后的下一阶段是否为正式表演阶段

            // 正常表演时，进入表演阶段需要同时满足两个条件：
            // 1. 当前实际高度达到设定起飞高度的70%
            // 2. 当前时刻编舞轨迹的目标高度大于等于无人机实际高度

            Location loc; // 定义位置对象，用于保存当前实际位置或轨迹目标位置

            int32_t altitude_above_home_cm; // 无人机当前相对于Home点的实际高度，单位cm

            int32_t desired_altitude_above_home_cm; // 编舞轨迹中相对于Home点的目标高度，单位cm

            AC_DroneShowManager* show_manager = &copter.g2.drone_show_manager;
            // 获取表演管理器对象的地址，方便后续调用其成员函数

            if (
                show_manager->get_current_location(loc) && // 获取无人机当前实际位置
                loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, altitude_above_home_cm)
                // 获取无人机相对于Home点的实际高度，保存到altitude_above_home_cm中
            )
            {
                if (altitude_above_home_cm >= 0.7 * show_manager->get_takeoff_altitude_cm())
                // 判断当前实际高度是否达到设定起飞高度的70%
                {
                    // 当前实际高度已经足够，接下来判断编舞轨迹的目标高度是否已经追上无人机

                    float elapsed = show_manager->get_elapsed_time_since_start_sec();
                    // 获取从表演开始时间到当前时刻所经过的时间，单位秒

                    if (!show_manager->get_desired_global_position_at_seconds(elapsed, loc))
                    // 根据表演已经过的时间，获取编舞轨迹中对应时刻的目标位置
                    // 此时loc由原来的实际位置更新为轨迹目标位置
                    {
                        // 获取编舞轨迹目标位置失败
                        return false; // 不允许结束起飞阶段
                    }

                    else if (loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, desired_altitude_above_home_cm))
                    // 获取当前时刻编舞轨迹对应的目标高度，单位cm
                    {
                        // 如果轨迹目标高度大于等于无人机当前实际高度，则允许进入表演阶段
                        // 否则继续等待编舞轨迹的目标高度追上无人机

                        return desired_altitude_above_home_cm >= altitude_above_home_cm;
                        // 目标高度 >= 实际高度，返回true
                        // 目标高度 < 实际高度，返回false
                    }

                    else
                    {
                        // 无法将轨迹目标高度转换为相对于Home点的高度
                        return false; // 不允许结束起飞阶段
                    }
                }

                else
                {
                    // 当前实际高度尚未达到设定起飞高度的70%
                    return false; // 继续执行起飞爬升过程
                }
            }

            else
            {
                // 获取当前位置或相对高度失败，可能是EKF原点尚未建立
                return false; // 保持起飞阶段，防止在位置信息异常时进入表演阶段
            }

        } else {
            // 起飞后的下一阶段不是正式表演阶段
            // 例如起飞后进入悬停阶段或者立即进入降落阶段

            // 由于无人机进入WPNAV_RADIUS允许误差范围内时
            // reached_wp_destination()就可能返回true
            // 此时无人机可能尚未达到预定起飞高度
            // 如果立即切换到悬停阶段，可能导致悬停高度低于预期
            // 因此额外增加起飞时间判断，根据原注释至少需要10秒

            return wp_nav->reached_wp_destination() && takeoff_timed_out();
            // 条件1：无人机已经到达目标航点的允许误差范围
            // 条件2：起飞计时已达到规定时间
            // 两个条件同时满足才认为起飞完成
        }

    } else if (
        (_stage >= DroneShow_Performing && _stage <= DroneShow_Landed) ||
        // 当前阶段枚举值位于表演阶段到已降落阶段之间，包含两端

        _stage == DroneShow_TestingLights // 或者当前处于灯光测试阶段
    ) {
        return true; // 在这些阶段中，起飞完成判断直接返回true

    } else {
        return false; // 其他阶段均认为尚未完成起飞
    }
}

// returns whether the current takeoff attempt is taking too long time
bool ModeDroneShow::takeoff_timed_out() const
{
    if (_stage == DroneShow_Takeoff) {
        return get_elapsed_time_since_last_stage_change_msec() > 10000;
    } else {
        return false;
    }
}

// starts the phase where we are actually performing the show
void ModeDroneShow::performing_start()
{
    _set_stage(DroneShow_Performing);
    // 每次进入表演阶段时重新初始化指令更新时间
    _last_guided_command_attempted_at_ms = 0;
#if AP_LANDINGGEAR_ENABLED
    // optionally retract landing gear
    copter.landinggear.retract_after_takeoff();
#endif

    // call regular guided flight mode initialisation
    copter.mode_guided.init(true);

    // initialise guided start time and position as reference for limit checking
    copter.mode_guided.limit_init_time_and_pos();
}

// executes the show performance
void ModeDroneShow::performing_run()
{
    //标记是否应该退出表演模式，初始值为false
    bool should_exit_mode = 0;
    //获取当前时间戳，单位为毫秒
    uint32_t now = AP_HAL::millis();
    //获取表演管理器的引用
    AC_DroneShowManager* show_manager = &copter.g2.drone_show_manager;
    //获取控制器更新的时间间隔，单位为毫秒
    uint32_t target_dt = show_manager->get_controller_update_delta_msec();

    //检查是否已经超过了上一次尝试发送引导模式命令的时间间隔，如果是，则尝试发送引导模式命令
    if (now - _last_guided_command_attempted_at_ms >= target_dt) {
        //尝试发送引导模式命令，如果失败，则记录错误信息，并设置标记为应该退出表演模式
        if (!send_guided_mode_command_during_performance()) {
            // Failed to send guided mode command. The function has set up a neutral
            // position hold target, so we will log the failure, execute the target and
            // then switch to position hold mode. (We can't switch now to avoid an
            // ArduCopter flow_of_control internal error).
            gcs().send_text(MAV_SEVERITY_ERROR, "Failed to send guided mode command");
            should_exit_mode = 1;//标记为应该退出表演模式
        }

        //记录本次尝试发送引导模式命令的时间戳
        _last_guided_command_attempted_at_ms = now;
    }

    // call regular guided flight mode run function
    //执行引导模式的运行逻辑，
    //主要是处理无人机在表演过程中的各种操作，包括位置控制、姿态控制、速度控制等。
    copter.mode_guided.run();

    //检查电机是否上锁，如果没有上锁，则说明出现了问题，进入错误阶段
    if (!show_manager->is_motor_output_disabled() && !motors->armed()) {
        // if the motors are not armed any more, something is wrong so move to the
        // error stage. This typically happens if we crash during a show.
        //发送警告信息，表示电机在表演过程中上锁，并进入错误阶段
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Motors disarmed during show");
        error_start();
    } else if (should_exit_mode) {
        // switch to position hold mode because the last attempt to send a guided mode
        // command failed
        loiter_start();//进入悬停阶段
    } else if (performing_completed()) {
        // if we have finished the show, check the configured post-show action
        // and switch to RTL, position hold or land
        //如果表演完成，检查配置的表演后动作，并切换到 RTL、位置保持或降落
        switch (copter.g2.drone_show_manager.get_action_at_end_of_show()) {
            case PostAction_RTL://如果配置为 RTL，则进入 RTL 阶段
                rtl_start();
                break;
            case PostAction_Loiter://如果配置为 Loiter，则进入悬停阶段
                loiter_start();
                break;
            case PostAction_Land://如果配置为 Land，则进入降落阶段
                landing_start(_rtk_takeoff_valid && show_manager->landing_returns_to_takeoff());
                break;
            default:
                // This should not happen but let's be defensive. Safest is to
                // land in place, and it is consistent with legacy behaviour
                //发送警告信息，表示配置了无效的表演后动作，并进入降落阶段
                gcs().send_text(MAV_SEVERITY_WARNING, "Invalid post-show action, landing in place");
                landing_start();
                break;
        }
    }
}

bool ModeDroneShow::performing_completed() const
{
    return copter.g2.drone_show_manager.is_performance_completed();
}

// 表演结束后，初始化 LAND 控制器，判断是否进入精准降落修正阶段
void ModeDroneShow::landing_start(bool track_takeoff)
{
    _tracking_rtl = false;
    _landing_phase = track_takeoff ? LandingPhase::Align : LandingPhase::Idle;
    _set_stage(DroneShow_Landing);

    // call regular land flight mode initialisation and ask it to ignore checks
    copter.mode_land.init(/* ignore_checks = */ true);
    Vector2p target_ne_m;
    if (get_rtk_landing_target(target_ne_m)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Show: RTK landing target accepted");
    }
}

void ModeDroneShow::sample_rtl_pad()
{
    // 只有 SHOW_OPTIONS 中打开了 RTKHomeRTL（bit 5）选项时，
    // 才需要为本架次采集 RTK 起飞点。
    // 该选项用于“返回 Home 时用 RTK 起飞点修正 RTL 目标”。
    if (copter.g2.drone_show_manager.use_rtk_home_rtl()) {
        // 调用 RTK 起飞点采样函数。
        //
        // 传入 nullptr 表示：这次只需要把当前定位结果加入内部采样窗口，
        // 不要求立即返回采样后的起飞点。
        //
        // 真正的结果获取放在解锁时：
        // lock_rtl_pad() 会调用 sample_rtk_takeoff(&_rtl_pad)，
        // 用已经积累好的窗口计算并锁定起飞点。
        //
        // sample_rtk_takeoff() 内部还会检查：
        // - 飞机是否处于 land_complete 状态；
        // - RTK 定位是否满足精度要求；
        // - 地面速度是否足够低；
        // - 连续样本的空间偏差是否足够小；
        // 任何一项不满足都会清空采样窗口。
        sample_rtk_takeoff(nullptr);
    }
}

void ModeDroneShow::lock_rtl_pad()
{
    // 在解锁阶段（电机真正上锁之前）尝试锁定本架次的 RTK 起飞点。
    //
    // 只有满足下面三个条件时，_rtl_pad_valid 才为 true：
    // 1. SHOW_OPTIONS 中开启了 RTKHomeRTL（bit 5）；
    // 2. AHRS 的 Home 没有被显式“锁定”（例如地面站用命令固定了 Home）；
    // 3. sample_rtk_takeoff(&_rtl_pad) 成功，即已经积累到足够且稳定的
    //    5 个 RTK 样本，并算出了平均起飞点。
    //
    // 这里用 && 短路：
    // - 如果选项没开，或者 Home 已锁定，就不会调用 sample_rtk_takeoff()；
    // - 只有前两个条件满足时，才会尝试取样本并写入 _rtl_pad。
    _rtl_pad_valid = copter.g2.drone_show_manager.use_rtk_home_rtl() &&
                     !copter.ahrs.home_is_locked() && sample_rtk_takeoff(&_rtl_pad);

    // 记录本次样本来源的 GPS 接收机编号。
    // 后续使用 RTK RTL 目标时，会检查当前主 GPS 是否还是这个 receiver，
    // 防止采样时的 GPS 和降落时的 GPS 不是同一个。
    // 即使 _rtl_pad_valid 为 false，这里也会保存当前值，但后续不会使用它。
    _rtl_receiver = _rtk_window.receiver;

    // 更新降落阶段状态：
    // - Locked：RTK 起飞点已成功锁定，但尚未开始 RTL 降落；
    //   后续若进入 RTL 且目的地是未锁定的 Home，才可以转入 Align 并跟踪；
    // - Idle：没有有效的 RTK 起飞点，不启用 RTK RTL 修正。
    _landing_phase = _rtl_pad_valid ? LandingPhase::Locked : LandingPhase::Idle;

    // 只有成功锁定时才给地面站发送提示。
    // 这条消息只表示“RTK 起飞点已锁定”，并不表示飞机已经进入 RTL，
    // 也不表示后续一定会执行 RTK 修正。
    if (_rtl_pad_valid) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: RTK pad locked");
    }
}

void ModeDroneShow::start_rtl_landing(const Location &destination)
{
    // Keep the selected RTL route. Trim only a return to this flight's unlocked Home.
    if (!_rtl_pad_valid || !copter.g2.drone_show_manager.use_rtk_home_rtl() ||
        copter.ahrs.home_is_locked() || !destination.same_latlon_as(copter.ahrs.get_home()) ||
        destination.get_distance(_rtl_pad) > MAX_CORRECTION_M) {
        _landing_phase = LandingPhase::Idle;
        return;
    }
    _tracking_rtl = true;
    _landing_phase = LandingPhase::Align;
}

void ModeDroneShow::cancel_rtl_landing()
{
    // The pad is still available if RTL is requested again in this flight.
    _landing_phase = _rtl_pad_valid ? LandingPhase::Locked : LandingPhase::Idle;
    _tracking_rtl = false;
}

bool ModeDroneShow::get_rtk_landing_target(Vector2p &target_ne_m)
{
    if (_landing_phase != LandingPhase::Align && _landing_phase != LandingPhase::Descend) {
        return false;
    }
    if (copter.ap.land_complete_maybe || copter.ap.land_complete) {
        _landing_phase = LandingPhase::Final;
        return false;
    }

    const auto &manager = copter.g2.drone_show_manager;
    const Location &pad = _tracking_rtl ? _rtl_pad : _rtk_takeoff;
    const uint8_t receiver = _tracking_rtl ? _rtl_receiver : _rtk_window.receiver;
    const bool eligible = _tracking_rtl ?
        (_rtl_pad_valid && copter.mode_rtl.is_landing() && manager.use_rtk_home_rtl() &&
         !copter.ahrs.home_is_locked() && copter.ahrs.get_home().get_distance(pad) <= MAX_CORRECTION_M) :
        (_stage == DroneShow_Landing && manager.landing_returns_to_takeoff());

    if (!eligible || copter.ap.land_repo_active ||
#if AC_PRECLAND_ENABLED
        copter.precland.enabled() ||
#endif
        !pos_control->get_pos_offset_NED_m().xy().is_zero() ||
        !rtk_position_ok() || AP::gps().primary_sensor() != receiver ||
        !pad.get_vector_xy_from_origin_NE_m(target_ne_m) ||
        !((target_ne_m - pos_control->get_pos_estimate_NED_m().xy()).tofloat().length() <= MAX_CORRECTION_M)) {
        _landing_phase = LandingPhase::Degraded;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTK trim off: standard landing");
        return false;
    }
    if (_landing_phase == LandingPhase::Align && _tracking_rtl) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: RTK landing target accepted");
    }
    _landing_phase = LandingPhase::Descend;
    return true;
}

void ModeDroneShow::finish_rtk_landing()
{
    const bool report = _landing_phase == LandingPhase::Final || _landing_phase == LandingPhase::Descend;
    _landing_phase = LandingPhase::Idle;
    _rtl_pad_valid = false;
    _rtk_window.count = 0;
    if (!report) {
        return;
    }
    Location location;
    const uint8_t receiver = _tracking_rtl ? _rtl_receiver : _rtk_window.receiver;
    if (rtk_position_ok() && AP::gps().primary_sensor() == receiver && copter.ahrs.get_location(location)) {
        const Location &pad = _tracking_rtl ? _rtl_pad : _rtk_takeoff;
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTK landing estimated offset %.2f m", (double)pad.get_distance(location));
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTK landing offset unavailable");
    }
}

// performs the landing stage
void ModeDroneShow::landing_run()
{
    // call regular land flight mode run function
    copter.mode_land.run();

    // if we have finished landing, move to the "landed" state
    if (landing_completed()) {
        landed_start();
    }
}

// returns whether the landing operation has finished successfully. Must be called
// from the landing stage only.
bool ModeDroneShow::landing_completed() const
{
    if (_stage == DroneShow_Landing) {
        return (
            copter.ap.land_complete && (
                motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE ||
                motors->get_spool_state() == AP_Motors::SpoolState::SHUT_DOWN
            )
        );
    } else {
        return false;
    }
}

// starts the phase where we are returning to our home position, used during
// aborted shows or when the show trajectory has ended and the post-show action
// is set up to "RTL" or "RTL or land"
void ModeDroneShow::rtl_start()
{
    _set_stage(DroneShow_RTL);

    // call regular RTL flight mode initialisation and ask it to ignore checks
    copter.mode_rtl.init(/* ignore_checks = */ true);
}

// performs the return to landing position stage
void ModeDroneShow::rtl_run()
{
    // call regular rtl flight mode run function
    copter.mode_rtl.run(/* disarm_on_land = */ false);

    // if we have finished landing, move to the "landed" state
    if (rtl_completed()) {
        landed_start();
    }
}

// returns whether the RTL operation has finished successfully. Must be called
// from the RTL stage only.
bool ModeDroneShow::rtl_completed() const
{
    if (_stage == DroneShow_RTL) {
        return (
            copter.mode_rtl.state_complete() &&
            (copter.mode_rtl.state() == ModeRTL::SubMode::FINAL_DESCENT || copter.mode_rtl.state() == ModeRTL::SubMode::LAND) &&
            (motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE)
        );
    } else {
        return false;
    }
}

// starts the phase where we are holding our position indefinitely; this happens
// when we exited show mode and then entered it again while in the air
void ModeDroneShow::loiter_start()
{
    _set_stage(DroneShow_Loiter);

    // call regular position hold flight mode initialisation
    //位置保持模式的初始化函数，参数为 true 表示启用位置保持模式
    copter.mode_loiter.init(true);
}

// 执行定点悬停阶段，无限期保持无人机当前位置
// 当无人机在空中退出Show模式，随后又重新进入Show模式时，会进入此阶段
void ModeDroneShow::loiter_run() // Show模式下的定点悬停执行函数
{
    // 调用ArduCopter原有的Loiter模式运行函数
    copter.mode_loiter.run(); // 复用Loiter模式的位置保持和姿态控制逻辑
}

// starts the phase where we have landed after a show and we do nothing any more
void ModeDroneShow::landed_start()
{
    _set_stage(DroneShow_Landed);
}

// 执行无人机已经降落后的阶段，保持电机上锁，等待下一次表演任务

void ModeDroneShow::landed_run() // Show模式下已降落阶段的周期执行函数
{
    bool has_start_time = copter.g2.drone_show_manager.has_scheduled_start_time();
    // 判断是否已经设置表演开始时间，返回true或false

    // 确保无人机保持上锁状态，即使有人远程尝试解锁
    if (AP::arming().is_armed()) { // 判断无人机当前是否处于解锁状态
        AP::arming().disarm(AP_Arming::Method::SCRIPTING); // 请求上锁，并将上锁方式标记为SCRIPTING
    }

    // 如果表演开始时间被重新设置到未来，则重新启动初始化流程
    if (has_start_time) { // 如果已经设置了表演开始时间

        float time_until_start_sec = copter.g2.drone_show_manager.get_time_until_start_sec();
        // 获取当前时间距离表演开始时间还剩多少秒

        // 如果地面站在降落后再次发送上一场表演的开始时间
        // 由于该时间已经过去，因此无人机继续保持已降落状态
        // 设置43200秒（12小时）的上限，防止异常时间导致重新进入等待表演阶段

        if (time_until_start_sec > 10.0f && time_until_start_sec <= 43200.f) {
            // 判断距离表演开始时间是否满足：10秒 < 剩余时间 ≤ 12小时

            initialization_start(); // 重新开始Show模式初始化流程，为下一场表演做准备
        }
    }
}

// starts the error phase where we have failed to start a show and we do nothing any more
void ModeDroneShow::error_start()
{
    _set_stage(DroneShow_Error);
}

// performs the error stage where we do nothing any more
void ModeDroneShow::error_run()
{
    // Ensure that we stay disarmed even if someone tries to arm us remotely
    //出现错误时，确保无人机保持解锁状态，即使有人尝试远程上锁
    if (AP::arming().is_armed()) {
        //这是一个安全措施，确保无人机在出现错误时不会意外上锁，从而避免潜在的危险情况。
        AP::arming().disarm(AP_Arming::Method::SCRIPTING);
    }
}

// starts the light testing phase on the ground
void ModeDroneShow::light_testing_start()
{
    _set_stage(DroneShow_TestingLights);
}

// 灯光测试阶段：飞机保持在地面，只等待灯光程序播放结束
void ModeDroneShow::light_testing_run()
{
    // 安全措施：灯光测试期间不允许飞机解锁起飞。
    // 如果外部请求把飞机解锁，这里会立即把它重新上锁。
    if (AP::arming().is_armed()) {
        AP::arming().disarm(AP_Arming::Method::SCRIPTING);
    }

    // 如果灯光授权被撤销，说明当前不应该继续测试，
    // 回到 Show 模式的初始化流程。
    if (!copter.g2.drone_show_manager.has_authorization()) {
        initialization_start();
    }

    // 如果授权仍然有效，并且灯光测试已完成，
    // 就进入“已降落”阶段，作为测试结束后的地面状态。
    else if (light_testing_completed()) {
        landed_start();
    }

    // 其他情况：授权仍然有效，但测试还没完成，
    // 什么都不用做，等下一个控制周期继续检查。
}

// 返回灯光测试阶段是否已经结束
bool ModeDroneShow::light_testing_completed() const
{
    // 这里直接复用无人机表演管理器的“表演是否完成”判断。
    //
    // 注意：当前 is_performance_completed() 只处理以下阶段：
    //   - Performing：演出控制器已经到达末尾；
    //   - Landing / Landed / Loiter / RTL / Error：直接视为已完成。
    //
    // 但这个函数是在 TestingLights（灯光测试）阶段被调用的，
    // TestingLights 不在上述分支里，会进入 default 并返回 false。
    // 所以即使灯光程序已经播放完毕，只要授权仍然有效，
    // light_testing_completed() 仍会一直返回 false，
    // 无法自然进入 landed_start()。
    return copter.g2.drone_show_manager.is_performance_completed();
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

// Sends a guided mode command during the show performance, calculated from the
// trajectory that the drone should follow
bool ModeDroneShow::send_guided_mode_command_during_performance()
// 在表演阶段向Guided控制器发送轨迹控制指令
{
    AC_DroneShowManager::GuidedModeCommand command;
    // 定义Guided控制指令结构体，用于保存位置、速度、加速度、偏航角等信息

    AC_DroneShowManager* show_manager = &copter.g2.drone_show_manager;
    // 获取无人机表演管理器对象的地址

    Vector3f pos, zero;
    // 定义两个三维浮点向量，pos用于保存当前位置，zero用于保存零向量

    if (show_manager->get_current_guided_mode_command_to_send(
        command, // 输出参数，保存计算得到的当前轨迹控制指令
        get_default_yaw_rad(), // 获取默认偏航角，单位为弧度
        _altitude_locked_above_takeoff_altitude // 当前是否启用了起飞高度下限锁定
    )) {
        // 成功获取当前时刻需要执行的编舞轨迹控制指令

        if (command.reached_end) { // 判断是否已经到达编舞轨迹终点

            // 已经到达轨迹终点，不再发送新的轨迹控制指令
            // 等待后续逻辑切换到下一个表演阶段

        } else {
            // 尚未到达轨迹终点，继续发送轨迹控制指令
            // 如果表演管理器禁止电机输出，则模拟指令发送成功

            if (!show_manager->is_motor_output_disabled()) {
                // 判断是否允许电机输出，允许时才向Guided控制器发送指令

                const Vector3p pos_ned_m{ // 定义NED坐标系下的目标位置，单位m
                    command.pos.x * 0.01f,  // 北向位置，cm转换为m
                    command.pos.y * 0.01f,  // 东向位置，cm转换为m
                    -command.pos.z * 0.01f  // 垂直位置，cm转换为m，Z轴由向上为正转换为向下为正
                };

                const Vector3f vel_ned_ms{ // 定义NED坐标系下的目标速度，单位m/s
                    command.vel.x * 0.01f,  // 北向速度，cm/s转换为m/s
                    command.vel.y * 0.01f,  // 东向速度，cm/s转换为m/s
                    -command.vel.z * 0.01f  // 垂直速度，单位转换并反转Z轴方向
                };

                const Vector3f acc_ned_mss{ // 定义NED坐标系下的目标加速度，单位m/s²
                    command.acc.x * 0.01f,  // 北向加速度，cm/s²转换为m/s²
                    command.acc.y * 0.01f,  // 东向加速度，cm/s²转换为m/s²
                    -command.acc.z * 0.01f  // 垂直加速度，单位转换并反转Z轴方向
                };

                // 保存Guided控制器是否接受当前目标指令
                const bool accepted =
                    copter.mode_guided.set_pos_vel_accel_NED_m(
                    // 调用Guided控制器接口，同时设置目标位置、速度、加速度和偏航信息

                    pos_ned_m, // 目标位置，单位m
                    vel_ned_ms, // 目标速度，单位m/s
                    acc_ned_mss, // 目标加速度，单位m/s²

                    /* use_yaw = */ true, // 启用目标偏航角控制

                    radians(command.yaw_cd * 0.01f),
                    // 将目标偏航角从百分之一度转换为度，再转换为弧度

                    /* use_yaw_rate = */ true, // 启用目标偏航角速度控制

                    radians(command.yaw_rate_cds * 0.01f)
                    // 将偏航角速度从百分之一度每秒转换为弧度每秒
                );

                if (!accepted) { // 判断Guided控制器是否拒绝了当前目标指令
                    return false; // 指令未被接受，返回失败
                }
            }

            show_manager->notify_guided_mode_command_sent(command);
            // 通知表演管理器当前轨迹指令已经处理完成
            // 即使禁止电机输出，也会执行该通知
        }

        if (command.unlock_altitude) { // 判断当前指令是否要求解除高度锁定

            _altitude_locked_above_takeoff_altitude = false;
            // 解除起飞高度下限锁定
        }

        return true; // 当前轨迹指令处理成功

    } else {
        // 获取当前轨迹控制指令失败
        // 尝试发送当前位置、零速度、零加速度的保持指令
        // 避免在后续切换到悬停阶段之前出现内部控制流程错误

        if (show_manager->get_current_relative_position_NED_origin(pos)) {
            // 获取无人机相对于导航原点的当前位置，使用NED坐标系

            zero.zero(); // 将三维向量的X、Y、Z分量全部设置为0

            if (!copter.mode_guided.set_pos_vel_accel_NED_m(pos.topostype(), zero, zero)) {
                // 将当前位置作为目标位置，目标速度和目标加速度均设置为0
                // pos.topostype()将位置向量转换为接口所需的位置数据类型

                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: Hold target rejected");
                // 如果保持位置指令被拒绝，则向地面站发送警告信息
            }
        }

        return false; // 获取编舞轨迹指令失败，即使保持指令成功也返回false
    }
}

// Starts the motors before the show if they are not running already, irrespectively
// of whether the drone is ready to perform the show or not.
bool ModeDroneShow::start_motors_if_not_running() // 如果电机尚未解锁，则尝试解锁，返回是否成功
{
    bool success = false; // 定义解锁结果变量，默认失败

    if (copter.g2.drone_show_manager.is_motor_output_disabled()) {
        // 判断表演管理器是否禁止电机输出

        // 如果禁止电机输出，则模拟电机启动成功
        success = true; // 直接返回成功状态，不实际执行解锁操作

    } else if (AP::arming().is_armed()) { // 判断飞控是否已经解锁

        // 已经解锁，无需重复解锁
        success = true; // 设置成功标志

    } else if (_prevent_arming_until_msec > AP_HAL::millis()) {
        // 判断当前系统运行时间是否还未到达允许再次解锁的时间

        // 由于最近已经尝试过解锁，暂时禁止再次尝试
        // 此处不执行任何操作，success保持false

    } else if (AP::arming().arm(AP_Arming::Method::SCRIPTING, /* do_arming_checks = */ true)) {
        // 调用飞控解锁函数，尝试解锁电机
        // AP_Arming::Method::SCRIPTING：将解锁方式标记为脚本调用
        // true：执行解锁前的安全检查

        success = true; // 解锁成功

    } else {
        // 解锁失败，限制下一次解锁尝试的时间
        _prevent_arming_until_msec = AP_HAL::millis() + 1000;
        // 获取当前系统运行时间，加上1000毫秒，即1秒后才允许再次尝试解锁
    }

    return success; // 返回执行结果，true表示成功，false表示失败或暂时禁止重试
}

// Returns the auto-disarm delay of ArduCopter (DISARM_DELAY) in seconds, or
// infinity if auto-disarming is disabled. This is also the time until the
// takeoff above which the motors started before the takeoff are stopped
// because the takeoff was postponed, as ArduCopter would disarm them anyway
// while waiting that long.
float ModeDroneShow::get_auto_disarm_delay_sec() const
{
    const int16_t disarm_delay_sec = constrain_int16(copter.g.disarm_delay, 0, 127);
    return disarm_delay_sec > 0 ? disarm_delay_sec : INFINITY;
}

// Returns how many seconds before the takeoff the motors are started. This is
// 8 seconds, which is 80% of the recommended minimum auto-disarm delay of
// 10 seconds. With a shorter auto-disarm delay, it is 80% of the delay so the
// motors are not disarmed by ArduCopter while waiting for the takeoff.
float ModeDroneShow::get_motor_start_lead_time_sec() const
{
    const float disarm_delay_sec = get_auto_disarm_delay_sec();
    return disarm_delay_sec > 0 && disarm_delay_sec < 10 ? 0.8f * disarm_delay_sec : 8.0f;
}

// Stops the motors if they were started by this mode before the takeoff. Does
// nothing if they were started by the operator, e.g., for testing purposes.
void ModeDroneShow::stop_motors_if_started()
{
    if (_motors_started) {
        if (AP::arming().is_armed()) {
            AP::arming().disarm(AP_Arming::Method::SCRIPTING);
        }

        _motors_started = false;
    }
}

// Starts the motors before the show if they are not running already, after
// checking whether the drone is prepared to take off (according to the
// show manager)
//表演文件损坏”和“GPS 时间不通过”是间接阻止起飞
bool ModeDroneShow::try_to_start_motors_if_prepared_to_take_off()
{
    return copter.g2.drone_show_manager.is_prepared_to_take_off() && start_motors_if_not_running();
}

// Tries to update the home position of the drone to its current location
// 在确认无人机仍在地面时，尝试把 home（返航点/家）更新为当前 EKF 位置。
bool ModeDroneShow::try_to_update_home_position()
{
    //记录本次尝试的时间
    _last_home_position_reset_attempt_at = AP_HAL::millis();

    //认为正在飞时不允许更新
    if (!is_disarmed_or_landed()) {
        // Don't update home position if we might be flying
        // 可能正在飞行，不允许更新 home 位置
        return false;
    }

    // 真正设置 home，不锁定
    return copter.set_home_to_current_location(/* lock = */ false);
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
