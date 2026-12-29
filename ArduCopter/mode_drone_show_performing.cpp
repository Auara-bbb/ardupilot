#include "Copter.h"

#if MODE_DRONE_SHOW_ENABLED
#include "AC_DroneShowManager/AC_DroneShowManager.h"

/*
 * Implementation of drone show flight mode - performing stage
 * SHOW 表演飞行模式 —— 表演舞台
 *
 * 表演舞台通过 ModeGuided 的公开接口组合复用官方引导模式：
 * show 控制器算出轨迹目标后，调用 mode_guided.set_pos_vel_accel_NED_m()
 * 下发目标，并调用 mode_guided.run() 复用其控制循环；
 * Guided 内部再进入标准导航栈（AC_WPNav / AC_PosControl）。
 * 没有绕过飞行模式抽象的旁路，也没有修改 Copter.cpp 的 guided wrapper。
 */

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
        AP::logger().Write_Error(LogErrorSubsystem::NAVIGATION, LogErrorCode::FAILED_TO_INITIALISE);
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
                landing_start(show_manager->rtk_takeoff_pad_valid() &&
                              show_manager->landing_returns_to_takeoff());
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

#endif // MODE_DRONE_SHOW_ENABLED
