#include "Copter.h"

#if MODE_DRONE_SHOW_ENABLED
#include "AC_DroneShowManager/AC_DroneShowManager.h"

/*
 * Implementation of drone show flight mode - landing stage
 * SHOW 表演飞行模式 —— 降落舞台
 *
 * 覆盖降落（Landing）、返航（RTL）、悬停（Loiter）、已降落（Landed）、
 * 错误（Error）与灯光测试（TestingLights）六个地面/收尾阶段。
 * 所有 RTK 降落目标判定都在库层独立编译单元
 * AC_DroneShowManager_LandingMonitor 中；本文件只通过 manager 的
 * get_landing_target() 单接口读取目标。
 */

// 表演结束后，初始化 LAND 控制器，判断是否进入精准降落修正阶段
void ModeDroneShow::landing_start(bool track_takeoff)
{
    AC_DroneShowManager_Copter& show_manager = copter.g2.drone_show_manager;

    // All RTK landing decisions live in the manager's landing monitor; the
    // mode only notifies it about the stage transition and asks for the
    // target through the single get_landing_target() interface.
    show_manager.start_show_landing(track_takeoff);
    _set_stage(DroneShow_Landing);

    // call regular land flight mode initialisation and ask it to ignore checks
    copter.mode_land.init(/* ignore_checks = */ true);
    Vector2p target_ne_m;
    if (show_manager.get_landing_target(target_ne_m)) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Show: RTK landing target accepted");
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

#endif // MODE_DRONE_SHOW_ENABLED
