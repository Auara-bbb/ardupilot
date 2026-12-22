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
    _rtk_tracking = false;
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
            copter.g2.drone_show_manager.loaded_show_data_successfully() &&
            copter.g2.drone_show_manager.is_trajectory_plausible() &&
            copter.g2.drone_show_manager.has_explicit_show_origin_set_by_user() &&
            copter.g2.drone_show_manager.has_explicit_show_orientation_set_by_user()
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

// Checks changes in relevant parameter values and reports them to the console
void ModeDroneShow::check_changes_in_parameters()
{
    static DroneShowAuthorization last_seen_authorization;
    static uint64_t last_seen_start_time;
    DroneShowAuthorization current_authorization;
    uint64_t current_start_time;

    current_start_time = copter.g2.drone_show_manager.get_start_time_epoch_undefined();
    current_authorization = copter.g2.drone_show_manager.get_authorization_scope();

    if (current_start_time != last_seen_start_time) {
        last_seen_start_time = current_start_time;
        notify_start_time_changed();
    }

    if (last_seen_authorization != current_authorization) {
        last_seen_authorization = current_authorization;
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
void ModeDroneShow::initialization_start()
{
    // Set the appropriate stage
    _set_stage(DroneShow_Init);//切换模式为初始化阶段，并同步通知表演管理器

    // Assume normal operation: we will start performing after the takeoff
    _next_stage_after_takeoff = DroneShow_Performing;//初始化默认起飞完成之后进入表演阶段

    // Clear the timestamp when we last attempted to arm the drone
    _prevent_arming_until_msec = 0;

    // This is copied from ModeAuto::init()

    // initialise waypoint and spline controller
    wp_nav->wp_and_spline_init_m();

    // Clear the limits of the guided mode; we will use guided mode internally
    // to control the show
    copter.mode_guided.limit_clear();

    // Set auto-yaw mode to HOLD -- we don't want the drone to start turning
    // towards waypoints, but we don't have a fixed heading at this point where
    // we could force the drone to.
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

    // Part from ModeAuto::init() ends here

    // Clear all the status information that depends on the start time
    notify_start_time_changed();

    // Notify the drone show manager that the drone show mode was initialized
    if (!copter.g2.drone_show_manager.notify_drone_show_mode_initialized()) {
        // Something went wrong during initialization; move to error state
        error_start();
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
void ModeDroneShow::wait_for_start_time_start()
{
    _rtk_window = {};
    _rtk_takeoff_valid = false;
    _rtk_tracking = false;
    //设置当前阶段为等待起飞时间
    _set_stage(DroneShow_WaitForStartTime);//切换模式为等待起飞时间阶段，并同步通知表演管理器

    // Remember that we have not attempted to start the motors yet
    //_motors_started 记录本模式是否已经尝试启动过电机，注意它不代表电机当前真的在转。
    //false:现在还没有为本模式的起飞尝试过启动电机，后面到时间时应该去启动。
    _motors_started = false;

    // Reset home position to current location
    try_to_update_home_position();
}

// waits for the start time of the show
void ModeDroneShow::wait_for_start_time_run()
{
    sample_rtk_takeoff(nullptr);
    AC_DroneShowManager_Copter& show_manager = copter.g2.drone_show_manager;//得到 show_manager对象
    float time_until_takeoff_sec = show_manager.get_time_until_takeoff_sec();//得到距离起飞的时间
    float time_since_takeoff_sec = -time_until_takeoff_sec;//得到距离起飞的时间
    const float latest_takeoff_attempt_after_scheduled_takeoff_time_in_seconds = 5.0f;//起飞之后超时允许之后的5秒内尝试起飞

    if (show_manager.is_collective_rth_triggered()) {//如果集体返航被触发
        // if collective RTH was triggered, we should not continue with the
        // takeoff but rather land immediately
        landing_start();//开始降落
        return;
    }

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

    //超时之后的处理逻辑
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
            if (!_preflight_calibration_done) {//如果预飞行校准没有完成
                // We calibrate the barometer 10 seconds before our takeoff time.
                //
                // Preflight calibration does not hurt anyone so we don't need the
                // takeoff authorization for this

                // This is copied from GCS_MAVLINK::_handle_command_preflight_calibration_baro()
                AP::baro().update_calibration();//更新气压计校准

                _preflight_calibration_done = true;//标记预飞行校准已经完成
            }

            if (!_home_position_set) {//如果家位置没有设置
                // Update our home to the current location so we have zero AGL
                if (!try_to_update_home_position()) {//尝试更新家位置，如果失败
                    gcs().send_text(MAV_SEVERITY_CRITICAL, "Could not set home position, giving up");//发送消息到地面站，严重错误，无法设置家位置，放弃
                    AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);//记录错误，导航子系统，初始化失败
                    error_start();//进入错误状态
                } else {
                    _home_position_set = true;//标记家位置已经设置
                }
            }
        } else {
            // We still have plenty of time until takeoff so note that we haven't
            // done the preflight calibration and haven't set the home position.
            _preflight_calibration_done = false;//标记预飞行校准没有完成
            _home_position_set = false;//标记家位置没有设置
        }

        // Handle starting or stopping the motors depending on the authorization
        if (show_manager.has_authorization_to_start_motors()) {//如果有授权启动电机
            if (
                _motors_started && !motors->armed() &&
                AP::arming().last_disarm_method() == AP_Arming::Method::DISARMDELAY//如果电机已经启动，但是没有解锁，并且上次解锁方法是延迟解锁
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
    constexpr float MAX_HACC_M = 0.05f;
    const auto &gps = AP::gps();
    float hacc;
    return gps.status() == AP_GPS::GPS_OK_FIX_3D_RTK_FIXED &&
           AP_HAL::millis() - gps.last_fix_time_ms() <= RTKWindow::MAX_AGE_MS &&
           gps.horizontal_accuracy(hacc) && is_positive(hacc) && hacc <= MAX_HACC_M &&
           copter.position_ok();
}

bool ModeDroneShow::sample_rtk_takeoff(Location *target)
{
    auto &window = _rtk_window;
    if (!copter.g2.drone_show_manager.use_rtk_landing() || !copter.ap.land_complete) {
        window.count = 0;
        return false;
    }

    constexpr float MAX_SPEED_MS = 0.10f;
    constexpr float MAX_SPREAD_M = 0.05f;
    const auto &gps = AP::gps();
    const uint32_t fix_ms = gps.last_fix_time_ms();
    if (!rtk_position_ok() || !(copter.ahrs.groundspeed_vector().length() <= MAX_SPEED_MS)) {
        window.count = 0;
        return false;
    }

    if (window.receiver != gps.primary_sensor() || fix_ms - window.last_fix_ms > RTKWindow::MAX_AGE_MS) {
        window = {};
        window.receiver = gps.primary_sensor();
    }
    if (window.count == 0 || window.last_fix_ms != fix_ms) {
        Location loc;
        if (!copter.ahrs.get_location(loc)) {
            window = {};
            return false;
        }
        window.samples[window.next] = loc;
        window.next = (window.next + 1) % window.SIZE;
        if (window.count < window.SIZE) {
            window.count++;
        }
        window.last_fix_ms = fix_ms;
    }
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

// starts the phase where we are taking off at the start of the show
void ModeDroneShow::takeoff_start()
{
    AC_DroneShowManager_Copter& show_manager = copter.g2.drone_show_manager;
    Location current_loc(copter.current_loc);
    int32_t current_alt, target_alt;

    // check whether the drone knows its own position
    if (!copter.current_loc.initialised())
    {
        // This should not happen, but nevertheless let's move to the
        // error state if we don't know where we are
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to take off, no known location");
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);
        error_start();
        return;
    }

    // notify the drone show manager that we are about to take off. The drone
    // show manager _may_ cancel the takeoff if it deems that the drone is not
    // prepared for takeoff (e.g., the show origin or orientation was not
    // configured)
    if (!show_manager.notify_takeoff_attempt())
    {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Takeoff cancelled by show manager");
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);
        error_start();
        return;
    }

    // get current altitude above EKF origin because auto_takeoff_start() works
    // with altitude above EKF origin
    if (!current_loc.get_alt_cm(Location::AltFrame::ABOVE_ORIGIN, current_alt)) {
        gcs().send_text(MAV_SEVERITY_CRITICAL, "Failed to get current altitude above home");
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_SET_DESTINATION);
        error_start();
        return;
    }

    // now that we are past the basic checks, we can commit ourselves to entering
    // takeoff mode
    _rtk_takeoff_valid = sample_rtk_takeoff(&_rtk_takeoff);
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

	// also reset the landing detector state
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
bool ModeDroneShow::takeoff_completed() const
{
    if (_stage == DroneShow_Takeoff) {
        if (_next_stage_after_takeoff == DroneShow_Performing) {
            /* Next step will start following the show trajectory. We can safely
             * enter that stage if we have reached 70% of our takeoff altitude
             * _and_ the desired altitude of the show trajectory at that time
             * is above the takeoff altitude to prevent temporarily stopping the
             * drone at the takeoff altitude */
            Location loc;
            int32_t altitude_above_home_cm;
            int32_t desired_altitude_above_home_cm;
            AC_DroneShowManager* show_manager = &copter.g2.drone_show_manager;

            if (
                show_manager->get_current_location(loc) &&
                loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, altitude_above_home_cm)
            )
            {
                if (altitude_above_home_cm >= 0.7 * show_manager->get_takeoff_altitude_cm())
                {
                    // Altitude above home seems high enough, but is the trajectory
                    // already ahead of us?
                    float elapsed = show_manager->get_elapsed_time_since_start_sec();
                    if (!show_manager->get_desired_global_position_at_seconds(elapsed, loc))
                    {
                        // Unable to get desired position, this should not happen
                        return false;
                    }
                    else if (loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, desired_altitude_above_home_cm))
                    {
                        // If the desired target is above our current altitude,
                        // we can go to the next stage, otherwise we wait until
                        // it catches up.
                        return desired_altitude_above_home_cm >= altitude_above_home_cm;
                    }
                    else
                    {
                        // This should not happen, especially because we've already been
                        // through a successful call to loc.get_alt_cm() if we managed to get
                        // here.
                        return false;
                    }
                }
                else
                {
                    // We are not above 70% of the takeoff altitude, so we continue
                    // the takeoff procedure to rise higher.
                    return false;
                }
            }
            else
            {
                // This should not happen; it usually means that we do not have an
                // EKF origin yet. The safest is to return false so we do not
                // proceed to the "performing" phase with this error.
                return false;
            }
        } else {
            /* This branch belongs to the case when we will either start
             * loitering after takeoff, or we will land immediately. In both
             * cases, ensure that we spend at least ten seconds with taking off.
             * This is needed because wp_nav->reached_wp_destination() will
             * trigger as soon as we are within WPNAV_RADIUS of the target
             * altitude, and switching to loitering immediately will mean that
             * we start loitering at an altitude below the desired one.
             * Yes, this is an ugly hack, but there is no way to start the
             * loiter mode while also specifying a target altitude to loiter at
             */
            return wp_nav->reached_wp_destination() && takeoff_timed_out();
        }
    } else if (
        (_stage >= DroneShow_Performing && _stage <= DroneShow_Landed) ||
        _stage == DroneShow_TestingLights
    ) {
        return true;
    } else {
        return false;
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

// starts the phase where we are landing at the place where we are, used at
// the end of a show
void ModeDroneShow::landing_start(bool track_takeoff)
{
    _rtk_tracking = track_takeoff;
    _set_stage(DroneShow_Landing);

    // call regular land flight mode initialisation and ask it to ignore checks
    copter.mode_land.init(/* ignore_checks = */ true);
    Vector2p target_ne_m;
    if (get_rtk_landing_target(target_ne_m)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Show: RTK landing target accepted");
    }
}

bool ModeDroneShow::get_rtk_landing_target(Vector2p &target_ne_m)
{
    if (!_rtk_tracking || _stage != DroneShow_Landing) {
        return false;
    }

    // Only trim residual error. Do not restart after an override or loss of position.
    constexpr float MAX_CORRECTION_M = 0.25f;
    if (copter.ap.land_repo_active || copter.ap.land_complete_maybe || copter.ap.land_complete ||
#if AC_PRECLAND_ENABLED
        copter.precland.enabled() ||
#endif
        !pos_control->get_pos_offset_NED_m().xy().is_zero() ||
        !copter.g2.drone_show_manager.landing_returns_to_takeoff() ||
        !rtk_position_ok() || AP::gps().primary_sensor() != _rtk_window.receiver ||
        !_rtk_takeoff.get_vector_xy_from_origin_NE_m(target_ne_m) ||
        !((target_ne_m - pos_control->get_pos_estimate_NED_m().xy()).tofloat().length() <= MAX_CORRECTION_M)) {
        _rtk_tracking = false;
        return false;
    }
    return true;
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
    copter.mode_loiter.init(true);
}

// performs the phase where we are holding our position indefinitely; this happens
// when we exited show mode and then entered it again while in the air
void ModeDroneShow::loiter_run()
{
    // call regular position hold flight mode run function
    copter.mode_loiter.run();
}

// starts the phase where we have landed after a show and we do nothing any more
void ModeDroneShow::landed_start()
{
    _set_stage(DroneShow_Landed);
}

// performs the landed stage where we do nothing any more
void ModeDroneShow::landed_run()
{
    bool has_start_time = copter.g2.drone_show_manager.has_scheduled_start_time();

    // Ensure that we stay disarmed even if someone tries to arm us remotely
    if (AP::arming().is_armed()) {
        AP::arming().disarm(AP_Arming::Method::SCRIPTING);
    }

    // If the start time of the show is moved to the future, start the
    // initialization process again
    if (has_start_time) {
        float time_until_start_sec = copter.g2.drone_show_manager.get_time_until_start_sec();

        // If the GCS sends us the _original_ start time of the show again
        // (after landing), it is interpreted in the past so we stay here. The
        // upper limit (43200 sec = 12 hours) is an extra safeguard against
        // start times that end up far in the future for some reason; we don't
        // want to go back to the "waiting for start time" state in this case.
        if (time_until_start_sec > 10.0f && time_until_start_sec <= 43200.f) {
            initialization_start();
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
    if (AP::arming().is_armed()) {
        AP::arming().disarm(AP_Arming::Method::SCRIPTING);
    }
}

// starts the light testing phase on the ground
void ModeDroneShow::light_testing_start()
{
    _set_stage(DroneShow_TestingLights);
}

// performs the light testing stage where we do nothing any more except waiting
// for the light program to finish
void ModeDroneShow::light_testing_run()
{
    // Ensure that we stay disarmed even if someone tries to arm us remotely
    if (AP::arming().is_armed()) {
        AP::arming().disarm(AP_Arming::Method::SCRIPTING);
    }

    if (!copter.g2.drone_show_manager.has_authorization()) {
        initialization_start();
    } else if (light_testing_completed()) {
        landed_start();
    }
}

// returns whether we should exit the light testing mode
bool ModeDroneShow::light_testing_completed() const
{
    return copter.g2.drone_show_manager.is_performance_completed();
}

// Handler function that is called when the authorization state of the show has
// changed in the drone show manager
void ModeDroneShow::notify_authorization_changed()
{
    if (
        _stage == DroneShow_WaitForStartTime &&
        copter.g2.drone_show_manager.has_authorization()
    ) {
        // Update home position and reset AGL to zero when the show is
        // authorized and we are in the "waiting for start time" phase
        try_to_update_home_position();
    }
}

// Handler function that is called when the start time of the show has changed in the
// drone show manager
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
{
    AC_DroneShowManager::GuidedModeCommand command;
    AC_DroneShowManager* show_manager = &copter.g2.drone_show_manager;
    Vector3f pos, zero;

    if (show_manager->get_current_guided_mode_command_to_send(
        command, get_default_yaw_rad(),
        _altitude_locked_above_takeoff_altitude
    )) {
        if (command.reached_end) {
            // Nothing to do, we have reached the end and we will switch to the
            // next stage soon
        } else {
            // Send the generated command -- unless the motor output is prevented in
            // the show manager, in which case we just _pretend_ that the command was
            // sent but we don' actually do anything
            if (!show_manager->is_motor_output_disabled()) {
                const Vector3p pos_ned_m{
                    command.pos.x * 0.01f,
                    command.pos.y * 0.01f,
                    -command.pos.z * 0.01f
                };
                const Vector3f vel_ned_ms{
                    command.vel.x * 0.01f,
                    command.vel.y * 0.01f,
                    -command.vel.z * 0.01f
                };
                const Vector3f acc_ned_mss{
                    command.acc.x * 0.01f,
                    command.acc.y * 0.01f,
                    -command.acc.z * 0.01f
                };
                // 保存Guided控制器是否接受当前目标指令
                const bool accepted = copter.mode_guided.set_pos_vel_accel_NED_m(
                    pos_ned_m, vel_ned_ms, acc_ned_mss,
                    /* use_yaw = */ true,
                    radians(command.yaw_cd * 0.01f),
                    /* use_yaw_rate = */ true,
                    radians(command.yaw_rate_cds * 0.01f)
                );
                if (!accepted) {
                    // 被拒绝的目标不能记为已发送，也不能解除高度限制
                    return false;
                }
            }
            show_manager->notify_guided_mode_command_sent(command);
        }

        if (command.unlock_altitude) {
            _altitude_locked_above_takeoff_altitude = false;
        }

        return true;
    } else {
        // Send a zero-velocity command to stop the drone -- this is really just
        // to prevent an internal "flow of control" error before we actually
        // switch to loiter mode
        if (show_manager->get_current_relative_position_NED_origin(pos)) {
            zero.zero();
            if (!copter.mode_guided.set_pos_vel_accel_NED_m(pos.topostype(), zero, zero)) {
                GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "SHOW: Hold target rejected");
            }
        }

        return false;
    }
}

// Starts the motors before the show if they are not running already, irrespectively
// of whether the drone is ready to perform the show or not.
bool ModeDroneShow::start_motors_if_not_running()
{
    bool success = false;

    if (copter.g2.drone_show_manager.is_motor_output_disabled()) {
        // Motor output is disabled by the show manager; pretend that we have started
        // the motors successfully
        success = true;
    } else if (AP::arming().is_armed()) {
        // Already armed
        success = true;
    } else if (_prevent_arming_until_msec > AP_HAL::millis()) {
        // Arming prevented because we have tried it recently
    } else if (AP::arming().arm(AP_Arming::Method::SCRIPTING, /* do_arming_checks = */ true)) {
        // Started motors successfully
        success = true;
    } else {
        // Prearm checks failed; prevent another attempt for the next second
        _prevent_arming_until_msec = AP_HAL::millis() + 1000;
    }

    return success;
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
