#include "Copter.h"

#if MODE_DRONE_SHOW_ENABLED
#include "AC_DroneShowManager/AC_DroneShowManager.h"

/*
 * Implementation of drone show flight mode - takeoff stage
 * SHOW 表演飞行模式 —— 起飞舞台
 *
 * 覆盖初始化（Init）、等待开始时间（WaitForStartTime）与起飞（Takeoff）
 * 三个舞台，以及它们用到的电机启动/停止与 Home 更新辅助函数。
 */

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

        gcs().send_text(MAV_SEVERITY_CRITICAL, "Show init failed in show manager");
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);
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
    Location rtk_pad;
    const bool rtk_pad_valid = show_manager.capture_rtk_takeoff_pad(rtk_pad);
    show_manager.notify_takeoff_started(rtk_pad_valid ? &rtk_pad : nullptr);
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
            AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);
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

#endif // MODE_DRONE_SHOW_ENABLED
