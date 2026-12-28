#include "Copter.h"

/*
 * Copter 飞行模式的公共逻辑：
 * - 构造 Mode 基类，保存各子模块的引用；
 * - 根据模式编号找到对应的模式对象；
 * - 飞行模式切换检查、进入、退出和通知；
 * - 各模式共用的输入处理、降落控制等辅助函数。
 *
 * 各个飞行模式的具体控制逻辑在 control_acro.cpp、control_stabilize.cpp 等文件中。
 */

/*
 * Mode 对象构造函数。
 * 这里保存的是 Copter 中各模块的引用，后续所有飞行模式都通过它们访问飞控状态。
 */
Mode::Mode(void) :
    g(copter.g),                        // 全局参数
    g2(copter.g2),                      // 第二组参数和对象
    wp_nav(copter.wp_nav),              // 航点导航
    loiter_nav(copter.loiter_nav),      // Loiter 悬停导航
    pos_control(copter.pos_control),    // 位置控制器
    ahrs(copter.ahrs),                  // 姿态/位置估计
    attitude_control(copter.attitude_control), // 姿态控制器
    motors(copter.motors),              // 电机输出
    channel_roll(copter.channel_roll),  // 横滚输入通道
    channel_pitch(copter.channel_pitch), // 俯仰输入通道
    channel_throttle(copter.channel_throttle), // 油门输入通道
    channel_yaw(copter.channel_yaw),    // 偏航输入通道
    G_Dt(copter.G_Dt)                   // 控制周期
{ };

#if AC_PAYLOAD_PLACE_ENABLED
// 载荷放置功能共享的静态对象
PayloadPlace Mode::payload_place;
#endif

/// @brief 根据模式编号返回对应的模式对象
/// @param mode 飞行模式编号
/// @return 对应模式对象指针；模式未编译进来或编号未知时返回 nullptr
Mode *Copter::mode_from_mode_num(const Mode::Number mode)
{
    // 遍历当前固件支持的模式，返回 Copter 中预设的模式对象
    switch (mode) {
#if MODE_ACRO_ENABLED
        case Mode::Number::ACRO:
            return &mode_acro;
#endif

        case Mode::Number::STABILIZE:
            return &mode_stabilize;

        case Mode::Number::ALT_HOLD:
            return &mode_althold;

#if MODE_AUTO_ENABLED
        case Mode::Number::AUTO:
            return &mode_auto;
#endif

#if MODE_CIRCLE_ENABLED
        case Mode::Number::CIRCLE:
            return &mode_circle;
#endif

#if MODE_LOITER_ENABLED
        case Mode::Number::LOITER:
            return &mode_loiter;
#endif

#if MODE_GUIDED_ENABLED
        case Mode::Number::GUIDED:
            return &mode_guided;
#endif

        case Mode::Number::LAND:
            return &mode_land;

#if MODE_RTL_ENABLED
        case Mode::Number::RTL:
            return &mode_rtl;
#endif

#if MODE_DRIFT_ENABLED
        case Mode::Number::DRIFT:
            return &mode_drift;
#endif

#if MODE_SPORT_ENABLED
        case Mode::Number::SPORT:
            return &mode_sport;
#endif

#if MODE_FLIP_ENABLED
        case Mode::Number::FLIP:
            return &mode_flip;
#endif

#if AUTOTUNE_ENABLED
        case Mode::Number::AUTOTUNE:
            return &mode_autotune;
#endif

#if MODE_POSHOLD_ENABLED
        case Mode::Number::POSHOLD:
            return &mode_poshold;
#endif

#if MODE_BRAKE_ENABLED
        case Mode::Number::BRAKE:
            return &mode_brake;
#endif

#if MODE_THROW_ENABLED
        case Mode::Number::THROW:
            return &mode_throw;
#endif

#if AP_ADSB_AVOIDANCE_ENABLED
        case Mode::Number::AVOID_ADSB:
            return &mode_avoid_adsb;
#endif

#if MODE_GUIDED_NOGPS_ENABLED
        case Mode::Number::GUIDED_NOGPS:
            return &mode_guided_nogps;
#endif

#if MODE_SMARTRTL_ENABLED
        case Mode::Number::SMART_RTL:
            return &mode_smartrtl;
#endif

#if MODE_FLOWHOLD_ENABLED
        case Mode::Number::FLOWHOLD:
            return (Mode *)g2.mode_flowhold_ptr;
#endif

#if MODE_FOLLOW_ENABLED
        case Mode::Number::FOLLOW:
            return &mode_follow;
#endif

#if MODE_ZIGZAG_ENABLED
        case Mode::Number::ZIGZAG:
            return &mode_zigzag;
#endif

#if MODE_SYSTEMID_ENABLED
        case Mode::Number::SYSTEMID:
            return (Mode *)g2.mode_systemid_ptr;
#endif

#if MODE_AUTOROTATE_ENABLED
        case Mode::Number::AUTOROTATE:
            return &mode_autorotate;
#endif

#if MODE_TURTLE_ENABLED
        case Mode::Number::TURTLE:
            return &mode_turtle;
#endif

#if MODE_DRONE_SHOW_ENABLED
        case Mode::Number::DRONE_SHOW:
            // 无人机表演模式对象通过 g2 中的指针访问
            return (Mode *)g2.mode_drone_show_ptr;
#endif

        default:
            break;
    }

#if MODE_GUIDED_ENABLED && AP_SCRIPTING_ENABLED
    // 检查通过脚本注册的自定义 Guided 模式
    for (uint8_t i = 0; i < ARRAY_SIZE(mode_guided_custom); i++) {
        if ((mode_guided_custom[i] != nullptr) && (mode_guided_custom[i]->mode_number() == mode)) {
            return mode_guided_custom[i];
        }
    }
#endif

    // 没有找到对应模式
    return nullptr;
}

/// @brief 模式切换失败时的统一处理
/// @param mode 目标模式对象
/// @param reason 失败原因
void Copter::mode_change_failed(const Mode *mode, const char *reason)
{
    // 向地面站发送切换失败原因
    gcs().send_text(MAV_SEVERITY_WARNING, "Mode change to %s failed: %s", mode->name(), reason);
    // 记录错误日志
    LOGGER_WRITE_ERROR(LogErrorSubsystem::FLIGHT_MODE, LogErrorCode(mode->mode_number()));
    // 发出模式切换失败提示
    if (copter.ap.initialised) {
        AP_Notify::events.user_mode_change_failed = 1;
    }
}

/// @brief 判断指定模式是否允许由地面站切换
/// @param mode_num 模式编号
/// @return true 表示 GCS 可以切换到该模式
bool Copter::gcs_mode_enabled(const Mode::Number mode_num)
{
    // 可通过 FLTMODE_GCSBLOCK 屏蔽的模式列表
    // 数组下标对应参数位图中的位
    static const uint8_t mode_list [] {
        (uint8_t)Mode::Number::STABILIZE,
        (uint8_t)Mode::Number::ACRO,
        (uint8_t)Mode::Number::ALT_HOLD,
        (uint8_t)Mode::Number::AUTO,
        (uint8_t)Mode::Number::GUIDED,
        (uint8_t)Mode::Number::LOITER,
        (uint8_t)Mode::Number::CIRCLE,
        (uint8_t)Mode::Number::DRIFT,
        (uint8_t)Mode::Number::SPORT,
        (uint8_t)Mode::Number::FLIP,
        (uint8_t)Mode::Number::AUTOTUNE,
        (uint8_t)Mode::Number::POSHOLD,
        (uint8_t)Mode::Number::BRAKE,
        (uint8_t)Mode::Number::THROW,
        (uint8_t)Mode::Number::AVOID_ADSB,
        (uint8_t)Mode::Number::GUIDED_NOGPS,
        (uint8_t)Mode::Number::SMART_RTL,
        (uint8_t)Mode::Number::FLOWHOLD,
        (uint8_t)Mode::Number::FOLLOW,
        (uint8_t)Mode::Number::ZIGZAG,
        (uint8_t)Mode::Number::SYSTEMID,
        (uint8_t)Mode::Number::AUTOROTATE,
        (uint8_t)Mode::Number::AUTO_RTL,
        (uint8_t)Mode::Number::TURTLE
    };

    // 如果指定模式不在屏蔽列表中，则允许 GCS 切换
    return !block_GCS_mode_change((uint8_t)mode_num, mode_list, ARRAY_SIZE(mode_list));
}

/// @brief 返回当前用户可选择的模式位图
/// @return 位图，每一位对应一个可选择的模式
uint32_t Copter::get_available_mode_enabled_mask() const
{
    // 所有编译进固件的模式对象；数组顺序只用于生成位图
    const Mode* modes[] {
#if MODE_AUTO_ENABLED
        &copter.mode_auto,
#endif
#if MODE_ACRO_ENABLED
        &copter.mode_acro,
#endif
        &copter.mode_stabilize,
        &copter.mode_althold,
#if MODE_CIRCLE_ENABLED
        &copter.mode_circle,
#endif
#if MODE_LOITER_ENABLED
        &copter.mode_loiter,
#endif
#if MODE_GUIDED_ENABLED
        &copter.mode_guided,
#endif
        &copter.mode_land,
#if MODE_RTL_ENABLED
        &copter.mode_rtl,
#endif
#if MODE_DRIFT_ENABLED
        &copter.mode_drift,
#endif
#if MODE_SPORT_ENABLED
        &copter.mode_sport,
#endif
#if MODE_FLIP_ENABLED
        &copter.mode_flip,
#endif
#if AUTOTUNE_ENABLED
        &copter.mode_autotune,
#endif
#if MODE_POSHOLD_ENABLED
        &copter.mode_poshold,
#endif
#if MODE_BRAKE_ENABLED
        &copter.mode_brake,
#endif
#if MODE_THROW_ENABLED
        &copter.mode_throw,
#endif
#if AP_ADSB_AVOIDANCE_ENABLED
        &copter.mode_avoid_adsb,
#endif
#if MODE_GUIDED_NOGPS_ENABLED
        &copter.mode_guided_nogps,
#endif
#if MODE_SMARTRTL_ENABLED
        &copter.mode_smartrtl,
#endif
#if MODE_FLOWHOLD_ENABLED
        (Mode*)copter.g2.mode_flowhold_ptr,
#endif
#if MODE_FOLLOW_ENABLED
        &copter.mode_follow,
#endif
#if MODE_ZIGZAG_ENABLED
        &copter.mode_zigzag,
#endif
#if MODE_SYSTEMID_ENABLED
        (Mode *)copter.g2.mode_systemid_ptr,
#endif
#if MODE_AUTOROTATE_ENABLED
        &copter.mode_autorotate,
#endif
#if MODE_TURTLE_ENABLED
        &copter.mode_turtle,
#endif
    };

    // 模式数量必须能放进 32 位位图
    static_assert(ARRAY_SIZE(modes) <= 32, "Flight modes must fit in 32 bit bitmask");

    uint32_t mask = 0;
    for (uint8_t i = 0; i < ARRAY_SIZE(modes); i++) {
        const Mode* mode = modes[i];

        // 这里的判断必须和 send_available_mode() 中的判断保持一致
        const bool user_selectable = mode->enabled() && copter.gcs_mode_enabled(mode->mode_number());

        if (user_selectable) {
            // 该模式可被用户选择，将对应位置 1
            mask |= 1U << i;
        }
    }

    return mask;
}

/// @brief 切换飞行模式并执行必要的初始化
/// @param mode 目标模式编号
/// @param reason 切换原因
/// @return true 表示切换成功，false 表示切换失败
///
/// 注意：新模式 init() 会在旧模式 exit() 之前执行；这保证模式对象已经准备好后，
/// 才能把控制权从旧模式移交给新模式。
bool Copter::set_mode(Mode::Number mode, ModeReason reason)
{
    // 记录本次切换原因
    const ModeReason last_reason = _last_reason;
    _last_reason = reason;

    // 如果已经处于目标模式，直接返回，不重新初始化
    if (mode == flightmode->mode_number()) {
        control_mode_reason = reason;
        // 启动阶段初始化到 STABILIZE 时，设置偏航速率时间常数
        if (reason == ModeReason::INITIALISED && mode == Mode::Number::STABILIZE) {
            attitude_control->set_yaw_rate_tc(g2.command_model_pilot_y.get_rate_tc());
        }
        // 如果模式未变化但原因变化，发出模式切换提示
        if (copter.ap.initialised && (reason != last_reason)) {
            AP_Notify::events.user_mode_change = 1;
        }
        return true;
    }

    // 检查 GCS 模式切换是否被参数禁止
    if ((reason == ModeReason::GCS_COMMAND) && !gcs_mode_enabled(mode)) {
        const Mode *new_flightmode = mode_from_mode_num(mode);
        if (new_flightmode == nullptr) {
            notify_no_such_mode((uint8_t)mode);
        } else {
            mode_change_failed(new_flightmode, "GCS entry disabled (FLTMODE_GCSBLOCK)");
        }
        return false;
    }

#if MODE_AUTO_ENABLED
    if (mode == Mode::Number::AUTO_RTL) {
        // AUTO_RTL 不是独立模式，而是借用 AUTO 模式执行返航或降落逻辑
        return mode_auto.return_path_or_jump_to_landing_sequence_auto_RTL(reason);
    }
#endif

    // 查找目标模式对象
    Mode *new_flightmode = mode_from_mode_num(mode);
    if (new_flightmode == nullptr) {
        notify_no_such_mode((uint8_t)mode);
        return false;
    }

    // 未解锁时允许切换到任意模式；真正的安全限制由解锁检查负责
    bool ignore_checks = !motors->armed();

#if FRAME_CONFIG == HELI_FRAME
    // 直升机旋翼尚未完成加速时，禁止进入非手动油门模式
    if (!ignore_checks && !new_flightmode->has_manual_throttle() && !motors->rotor_runup_complete()) {
        mode_change_failed(new_flightmode, "runup not complete");
        return false;
    }
#endif

#if FRAME_CONFIG != HELI_FRAME
    // 避免在地面从自动油门模式切入手动油门模式时突然增大油门
    bool user_throttle = new_flightmode->has_manual_throttle();
#if MODE_DRIFT_ENABLED
    if (new_flightmode == &mode_drift) {
        user_throttle = true;
    }
#endif
    if (!ignore_checks &&
        ap.land_complete &&
        user_throttle &&
        !copter.flightmode->has_manual_throttle() &&
        new_flightmode->get_pilot_desired_throttle() > copter.get_non_takeoff_throttle()) {
        mode_change_failed(new_flightmode, "throttle too high");
        return false;
    }
#endif

    // 新模式要求位置估计，但当前位置不可用
    if (!ignore_checks &&
        new_flightmode->requires_position() &&
        !copter.position_ok()) {
        mode_change_failed(new_flightmode, "requires position");
        return false;
    }

    // 旧模式不需要高度，新模式需要高度，但高度估计无效
    // 只在可能使情况变糟时阻止切换
    if (!ignore_checks &&
        !copter.ekf_alt_ok() &&
        flightmode->has_manual_throttle() &&
        !new_flightmode->has_manual_throttle()) {
        mode_change_failed(new_flightmode, "need alt estimate");
        return false;
    }

#if AP_FENCE_ENABLED
    // 处于围栏恢复状态时，可能禁止切换模式
    if (!ignore_checks &&
        fence.enabled() &&
        fence.option_enabled(AC_Fence::OPTIONS::DISABLE_MODE_CHANGE) &&
        fence.get_breaches() &&
        motors->armed() &&
        get_control_mode_reason() == ModeReason::FENCE_BREACHED &&
        !ap.land_complete) {
        mode_change_failed(new_flightmode, "in fence recovery");
        return false;
    }
#endif

    // RC 失效保护期间，检查目标模式是否允许进入
    if (rc().in_rc_failsafe() && !new_flightmode->allows_entry_in_rc_failsafe()) {
        mode_change_failed(new_flightmode, "in RC failsafe");
        return false;
    }

    // 调用目标模式的入口初始化函数
    // 对于 DRONE_SHOW，这里会调用 ModeDroneShow::init()
    if (!new_flightmode->init(ignore_checks)) {
        mode_change_failed(new_flightmode, "init failed");
        return false;
    }

    // 执行旧模式退出时的清理工作
    exit_mode(flightmode, new_flightmode);

    // 正式把当前模式切换到新模式
    flightmode = new_flightmode;
    control_mode_reason = reason;
#if HAL_LOGGING_ENABLED
    logger.Write_Mode((uint8_t)flightmode->mode_number(), reason);
#endif
    gcs().send_message(MSG_HEARTBEAT);

#if HAL_ADSB_ENABLED
    adsb.set_is_auto_mode((mode == Mode::Number::AUTO) || (mode == Mode::Number::RTL) || (mode == Mode::Number::GUIDED));
#endif

#if AP_FENCE_ENABLED
    // 飞手在围栏越界时主动切换模式，说明正在进行人工恢复
    if (fence.get_action() != AC_Fence::Action::REPORT_ONLY) {
        fence.manual_recovery_start();
    }
#endif

#if AP_CAMERA_ENABLED
    camera.set_is_auto_mode(flightmode->mode_number() == Mode::Number::AUTO);
#endif

    // 设置姿态速率整形时间常数
#if MODE_ACRO_ENABLED || MODE_SPORT_ENABLED
    attitude_control->set_roll_pitch_rate_tc(g2.command_model_acro_rp.get_rate_tc());
#endif
    attitude_control->set_yaw_rate_tc(g2.command_model_pilot_y.get_rate_tc());
#if MODE_ACRO_ENABLED || MODE_DRIFT_ENABLED
    if (mode == Mode::Number::ACRO || mode == Mode::Number::DRIFT) {
        attitude_control->set_yaw_rate_tc(g2.command_model_acro_y.get_rate_tc());
    }
#endif

    // 更新通知模块中的飞行模式状态
    notify_flight_mode();

    // 发出模式切换提示
    if (copter.ap.initialised) {
        AP_Notify::events.user_mode_change = 1;
    }

    return true;
}

/// @brief 使用 8 位模式编号切换飞行模式
bool Copter::set_mode(const uint8_t new_mode, const ModeReason reason)
{
    static_assert(sizeof(Mode::Number) == sizeof(new_mode), "The new mode can't be mapped to the vehicles mode number");
#ifdef DISALLOW_GCS_MODE_CHANGE_DURING_RC_FAILSAFE
    // 某些配置下，RC 失效保护期间禁止 GCS 切换模式
    if (reason == ModeReason::GCS_COMMAND && copter.failsafe.radio) {
        return false;
    }
#endif
    return copter.set_mode(static_cast<Mode::Number>(new_mode), reason);
}

/// @brief 主循环调用当前模式的 run() 函数
/// @details 注释说明该函数按 100Hz 或更高频率调用。
void Copter::update_flight_mode()
{
#if AP_RANGEFINDER_ENABLED
    surface_tracking.invalidate_for_logging();  // 使地面跟踪数据失效，后续由模式重新设置
#endif
    attitude_control->landed_gain_reduction(copter.ap.land_complete); // 落地时降低姿态增益，抑制地面振荡

    // 根据模式是否允许在 EKF 重置时移动飞机，设置位置控制器的处理方式
    pos_control->set_reset_handling_method(flightmode->move_vehicle_on_ekf_reset() ? AC_PosControl::EKFResetMethod::MoveVehicle : AC_PosControl::EKFResetMethod::MoveTarget);

    // 执行当前飞行模式的主循环函数
    // 对 DRONE_SHOW 来说，这里调用的是 ModeDroneShow::run()
    flightmode->run();
}

/// @brief 退出旧飞行模式并组织清理工作
void Copter::exit_mode(Mode *&old_flightmode,
                       Mode *&new_flightmode)
{
    // 从手动油门模式切到自动油门模式时，平滑油门过渡
    if (old_flightmode->has_manual_throttle() && !new_flightmode->has_manual_throttle() && motors->armed() && !ap.land_complete) {
        set_accel_throttle_I_from_pilot_throttle();
    }

    // 取消旧模式中正在进行的起飞流程
    old_flightmode->takeoff_stop();

    // 执行旧模式自己的清理函数
    // 对于 DRONE_SHOW，这里会调用 ModeDroneShow::exit()
    old_flightmode->exit();

#if FRAME_CONFIG == HELI_FRAME
    // 退出 ACRO 模式时关闭固定桨距直通和尾桨 ACRO 控制
    if (old_flightmode == &mode_acro) {
        attitude_control->use_flybar_passthrough(false, false);
        motors->set_acro_tail(false);
    }

    // 记录最后一次总距输出
    input_manager.set_last_coll_output(motors->get_throttle());

    // 如果新模式使用手动油门，启动总距渐变
    if (new_flightmode->has_manual_throttle()) {
        input_manager.set_collective_ramp(1.0);
    }

    // 新模式不支持倒飞时，关闭倒飞状态
    if (!new_flightmode->allows_inverted()) {
        attitude_control->set_inverted_flight(false);
    }
#endif //HELI_FRAME
}

/// @brief 更新通知模块中的当前飞行模式信息
void Copter::notify_flight_mode() {
    AP_Notify::flags.autopilot_mode = flightmode->is_autopilot();
    AP_Notify::flags.flight_mode = (uint8_t)flightmode->mode_number();
    notify.set_flight_mode_str(flightmode->name4());
}

/// @brief 将飞手滚转/俯仰输入转换为期望倾角
/// @param roll_out_rad 输出的期望横滚角，单位弧度
/// @param pitch_out_rad 输出的期望俯仰角，单位弧度
/// @param angle_max_rad 允许的最大倾角
/// @param angle_limit_rad 实际使用的倾角限制
void Mode::get_pilot_desired_lean_angles_rad(float &roll_out_rad, float &pitch_out_rad, float angle_max_rad, float angle_limit_rad) const
{
    // RC 输入无效时，输出保持为零
    if (!rc().has_valid_input()) {
        roll_out_rad = 0.0;
        pitch_out_rad = 0.0;
        return;
    }

    // 读取横滚和俯仰的归一化输入
    float roll_in_norm = channel_roll->norm_input_dz();
    float pitch_in_norm = channel_pitch->norm_input_dz();

    // 应用 SIMPLE / SUPER_SIMPLE 模式的坐标旋转
    apply_simple_mode(roll_in_norm, pitch_in_norm);

    // 将归一化输入转换为期望横滚/俯仰角度
    rc_input_to_roll_pitch_rad(roll_in_norm, pitch_in_norm, angle_max_rad, angle_limit_rad, roll_out_rad, pitch_out_rad);
}

/// @brief 将飞手滚转/俯仰输入转换为期望水平速度
/// @param vel_max 允许的最大速度
/// @return 东北向期望速度，单位 m/s
Vector2f Mode::get_pilot_desired_velocity(float vel_max) const
{
    Vector2f vel_ne_ms;

    // RC 输入无效时返回零速度
    if (!rc().has_valid_input()) {
        return vel_ne_ms;
    }

    // 读取横滚/俯仰输入
    float roll_out_norm = channel_roll->norm_input_dz();
    float pitch_out_norm = channel_pitch->norm_input_dz();

    // 应用 SIMPLE / SUPER_SIMPLE 模式的坐标旋转
    apply_simple_mode(roll_out_norm, pitch_out_norm);

    // 将摇杆输入转换为东北向速度
    vel_ne_ms = Vector2f(-pitch_out_norm, roll_out_norm);
    if (vel_ne_ms.is_zero()) {
        return vel_ne_ms;
    }
    vel_ne_ms = copter.ahrs.body_to_earth2D(vel_ne_ms);

    // 将方形输入范围映射为圆形输出
    // vel_scalar 是当前输入方向上方形边界的向量
    Vector2f vel_scalar = vel_ne_ms / MAX(fabsf(vel_ne_ms.x), fabsf(vel_ne_ms.y));
    // 按“方形到单位圆的距离”缩放，再乘以最大速度
    vel_ne_ms *= vel_max / vel_scalar.length();
    return vel_ne_ms;
}

/// @brief 判断是否应该触发起飞
/// @param target_climb_rate_ms 期望爬升率，单位 m/s
bool Mode::_TakeOff::triggered_ms(const float target_climb_rate_ms) const
{
    // 已经离地时不能再次触发起飞
    if (!copter.ap.land_complete) {
        return false;
    }
    // 目标爬升率不是正数时不能起飞
    if (target_climb_rate_ms <= 0.0f) {
        return false;
    }

    // 电机尚未进入无限油门状态时，继续把飞机保持在地面
    if (copter.motors->get_spool_state() != AP_Motors::SpoolState::THROTTLE_UNLIMITED) {
        return false;
    }

    return true;
}

/// @brief 判断飞行器是否未解锁、未自动解锁或已经落地
/// @return true 表示可以视为“尚未起飞或已经落地”
bool Mode::is_disarmed_or_landed() const
{
    // 未解锁、尚未自动解锁或已经落地，三种情况都返回 true
    if (!motors->armed() || !copter.ap.auto_armed || copter.ap.land_complete) {
        return true;
    }
    return false;
}

/// @brief 将油门置零并放松姿态控制
/// @param spool_up true 表示保持电机旋转，false 表示回到地面怠速
void Mode::zero_throttle_and_relax_ac(bool spool_up)
{
    if (spool_up) {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    } else {
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    }
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(0.0f, 0.0f, 0.0f);
    attitude_control->set_throttle_out(0.0f, false, copter.g.throttle_filt);
}

/// @brief 将姿态控制输入置零并保持当前姿态
void Mode::zero_throttle_and_hold_attitude()
{
    // 运行姿态控制器
    attitude_control->input_rate_bf_roll_pitch_yaw_rads(0.0f, 0.0f, 0.0f);
    attitude_control->set_throttle_out(0.0f, false, copter.g.throttle_filt);
}

/// @brief 在地面等待起飞时执行安全处理
/// @param force_throttle_unlimited 是否强制保持电机旋转
///
/// 传统直升机在 Guided/Auto 模式下需要保持主旋翼转动，
/// 因此该参数用于决定是进入正常怠速还是保持无限油门。
void Mode::make_safe_ground_handling(bool force_throttle_unlimited)
{
    if (force_throttle_unlimited) {
        // 保持旋翼转动
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    } else {
        // 降到地面怠速
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
    }

    // 飞机在地面时，无论电机状态如何，都要清除姿态速率积分
    attitude_control->reset_rate_controller_I_terms_smoothly();

    switch (motors->get_spool_state()) {
    case AP_Motors::SpoolState::SHUT_DOWN:
    case AP_Motors::SpoolState::GROUND_IDLE:
        // 怠速或停转状态下重置偏航目标和速率
        attitude_control->reset_yaw_target_and_rate();
        break;
    case AP_Motors::SpoolState::SPOOLING_UP:
    case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
    case AP_Motors::SpoolState::SPOOLING_DOWN:
        // 处于过渡或运行状态时正常执行
        break;
    }

    // 放松水平速度控制器并更新控制器
    pos_control->NE_relax_velocity_controller();
    pos_control->NE_update_controller();
    // 放松垂直控制器，让油门输出逐渐降到零
    pos_control->D_relax_controller(0.0f);
    pos_control->D_update_controller();
    // 姿态控制输入回到中立
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(0.0f, 0.0f, 0.0f);
}

/// @brief 获取相对地面的高度估计，单位 m
float Mode::get_alt_above_ground_m(void) const
{
    float alt_above_ground_m;
    // 优先使用测距仪高度
    if (copter.get_rangefinder_height_interpolated_m(alt_above_ground_m)) {
        return alt_above_ground_m;
    }
    // 启动阶段当前位置尚未初始化时返回 0
    if (!copter.current_loc.initialised()) {
        return 0;
    }
    // 尝试使用地形高度
    if (copter.current_loc.get_alt_m(Location::AltFrame::ABOVE_TERRAIN, alt_above_ground_m)) {
        return alt_above_ground_m;
    }

    // 没有测距仪和地形数据时，按平地假设使用当前海拔高度
    return copter.current_loc.alt * 0.01;
}

/// @brief 降落过程中的垂直控制
/// @param pause_descent true 表示暂停下降，只保持高度
void Mode::land_run_vertical_control(bool pause_descent)
{
    float climb_rate_ms = 0;
    bool ignore_descent_limit = false;
    if (!pause_descent) {

        // 在下降到足够低或可能已经落地之前，不忽略下降限制
        const float land_alt_low_m = copter.mode_land.get_land_alt_low_m();
        ignore_descent_limit = (MAX(land_alt_low_m, 1) > get_alt_above_ground_m()) || copter.ap.land_complete_maybe;

        float max_land_descent_speed_ms;
        const float land_speed_high_ms = copter.mode_land.get_land_speed_high_ms();
        if (land_speed_high_ms > 0) {
            max_land_descent_speed_ms = land_speed_high_ms;
        } else {
            max_land_descent_speed_ms = pos_control->get_max_speed_down_ms();
        }

        // 降落时不要加速
        const float land_speed_ms = copter.mode_land.get_land_speed_ms();
        max_land_descent_speed_ms = MAX(max_land_descent_speed_ms, fabsf(land_speed_ms));

        // 计算下降到 land_alt_low 所需的垂直速度
        climb_rate_ms = sqrt_controller(MAX(land_alt_low_m, 1) - get_alt_above_ground_m(), pos_control->D_get_pos_p().kP(), pos_control->D_get_max_accel_mss(), G_Dt);

        // 限制垂直速度，保证下降速度在配置范围内
        climb_rate_ms = constrain_float(climb_rate_ms, -max_land_descent_speed_ms, -fabsf(land_speed_ms));

#if AC_PRECLAND_ENABLED
        const bool navigating = pos_control->NE_is_active();
        bool doing_precision_landing = !copter.ap.land_repo_active && copter.precland.target_acquired() && navigating;

        if (doing_precision_landing) {
            // 精确降落已启用
            Vector2p target_pos_ne_m;
            float target_error_m = 0.0f;
            if (copter.precland.get_target_position_m(target_pos_ne_m)) {
                const Vector2p current_pos_ne_m = pos_control->get_pos_estimate_NED_m().xy();
                // 计算飞行器与降落目标的水平距离
                target_error_m = (target_pos_ne_m - current_pos_ne_m).tofloat().length();
            }
            // 判断是否可以开始下降
            const float max_horiz_pos_error_m = copter.precland.get_max_xy_error_before_descending_m();
            Vector3f target_pos_meas_ned_m;
            copter.precland.get_target_position_measurement_NED_m(target_pos_meas_ned_m);
            if (target_error_m > max_horiz_pos_error_m && !is_zero(max_horiz_pos_error_m)) {
                // 离目标太远，先停止下降
                climb_rate_ms = 0.0f;
            } else if (target_pos_meas_ned_m.z > 0.35 && target_pos_meas_ned_m.z < 2.0 && !copter.precland.do_fast_descend()) {
                // 接近地面时降低下降速度，确保落在目标上
                const float precland_acceptable_error_m = 0.15;
                const float precland_min_descent_speed_ms = 0.1;
                const float max_descent_speed_ms = fabsf(land_speed_ms) * 0.5;
                const float land_slowdown_ms = MAX(0.0f, target_error_m * (max_descent_speed_ms / precland_acceptable_error_m));
                climb_rate_ms = MIN(-precland_min_descent_speed_ms, -max_descent_speed_ms + land_slowdown_ms);
            }
        }
#endif
    }

    // 设置高度目标并运行垂直位置控制器
    pos_control->D_set_pos_target_from_climb_rate_ms(climb_rate_ms, ignore_descent_limit);
    pos_control->D_update_controller();
}

/// @brief 降落过程中的水平控制
void Mode::land_run_horizontal_control()
{
    Vector2f vel_correction_ms;

    // 可能已经落地时，让位置控制器变软，避免地面振荡
    if (copter.ap.land_complete_maybe) {
        pos_control->NE_soften_for_landing();
    }

    // 处理飞手输入
    if (rc().has_valid_input()) {
        // 高油门时取消降落并切换到 Loiter/ALTHOLD
        if ((g.throttle_behavior & THR_BEHAVE_HIGH_THROTTLE_CANCELS_LAND) != 0 && copter.rc_throttle_control_in_filter.get() > LAND_CANCEL_TRIGGER_THR){
            LOGGER_WRITE_EVENT(LogEvent::LAND_CANCELLED_BY_PILOT);
            // 退出降落
            if (!set_mode(Mode::Number::LOITER, ModeReason::THROTTLE_LAND_ESCAPE)) {
                set_mode(Mode::Number::ALT_HOLD, ModeReason::THROTTLE_LAND_ESCAPE);
            }
        }

        if (g.land_repositioning) {
            // 将飞手输入转换为水平修正速度
            // 使用最大加速度的一半作为最大速度，保证一秒内可以停住
            const float max_pilot_vel_ms = wp_nav->get_wp_acceleration_mss() * 0.5;
            vel_correction_ms = get_pilot_desired_velocity(max_pilot_vel_ms);

            // 记录飞手是否干预了水平位置
            if (!vel_correction_ms.is_zero()) {
                if (!copter.ap.land_repo_active) {
                    LOGGER_WRITE_EVENT(LogEvent::LAND_REPO_ACTIVE);
                }
                copter.ap.land_repo_active = true;
#if AC_PRECLAND_ENABLED
            } else {
                // 当前没有干预，检查是否允许恢复精确降落
                if (copter.precland.allow_precland_after_reposition()) {
                    copter.ap.land_repo_active = false;
                }
#endif
            }
        }
    }

    // 只有目标可见且飞手没有接管水平控制时，才认为精确降落激活
    copter.ap.prec_land_active = false;
#if AC_PRECLAND_ENABLED
    copter.ap.prec_land_active = !copter.ap.land_repo_active && copter.precland.target_acquired();
    // 运行精确降落
    if (copter.ap.prec_land_active) {
        Vector2p target_pos_ne_m;
        Vector2f target_vel_ne_ms;
        if (!copter.precland.get_target_position_m(target_pos_ne_m)) {
            target_pos_ne_m = pos_control->get_pos_estimate_NED_m().xy();
        }
        // 获取降落目标速度
        copter.precland.get_target_velocity_ms(pos_control->get_vel_estimate_NED_ms().xy(), target_vel_ne_ms);

        Vector2f accel_ne_zero;
        // 目标静止时速度保持为零
        pos_control->input_pos_vel_accel_NE_m(target_pos_ne_m, target_vel_ne_ms, accel_ne_zero);
    }
#endif

    if (!copter.ap.prec_land_active) {
        Vector2f accel_ne_zero;
#if MODE_DRONE_SHOW_ENABLED
        Vector2p target_ne_m;
        // 如果当前处于 SHOW 或 RTL，并且有可用的 RTK 降落目标，
        // 则直接用 RTK 目标位置进行水平控制
        if ((copter.flightmode == &copter.mode_drone_show || copter.flightmode == &copter.mode_rtl) &&
            copter.mode_drone_show.get_rtk_landing_target(target_ne_m)) {
            Vector2f vel_zero;
            pos_control->input_pos_vel_accel_NE_m(target_ne_m, vel_zero, accel_ne_zero);
        } else
#endif
        {
            // 使用飞手修正速度
            pos_control->input_vel_accel_NE_m(vel_correction_ms, accel_ne_zero);
        }
    }

    // 运行水平位置控制器
    pos_control->NE_update_controller();
    Vector3f thrust_vector = pos_control->get_thrust_vector();

    // 根据推力向量和自动偏航目标驱动姿态控制器
    attitude_control->input_thrust_vector_heading(thrust_vector, auto_yaw.get_heading());
}

/// @brief 运行普通降落或精确降落
/// @param pause_descent true 表示暂停下降
void Mode::land_run_normal_or_precland(bool pause_descent)
{
#if AC_PRECLAND_ENABLED
    if (pause_descent || !copter.precland.enabled()) {
        // 不下降或未启用精确降落时，运行普通降落控制
        land_run_horiz_and_vert_control(pause_descent);
    } else {
        // 精确降落启用且允许下降，交给精确降落状态机处理
        precland_run();
    }
#else
    land_run_horiz_and_vert_control(pause_descent);
#endif
}

#if AC_PRECLAND_ENABLED
/// @brief 精确降落重试时飞向新的位置
/// @param retry_pos_ned_m 重试位置，NED 坐标系，单位 m
void Mode::precland_retry_position(const Vector3p &retry_pos_ned_m)
{
    if (rc().has_valid_input()) {
        // 高油门取消降落
        if ((g.throttle_behavior & THR_BEHAVE_HIGH_THROTTLE_CANCELS_LAND) != 0 && copter.rc_throttle_control_in_filter.get() > LAND_CANCEL_TRIGGER_THR){
            LOGGER_WRITE_EVENT(LogEvent::LAND_CANCELLED_BY_PILOT);
            if (!set_mode(Mode::Number::LOITER, ModeReason::THROTTLE_LAND_ESCAPE)) {
                set_mode(Mode::Number::ALT_HOLD, ModeReason::THROTTLE_LAND_ESCAPE);
            }
        }

        // 允许飞手在重试过程中接管水平位置
        // 这段代码与 land_run_horizontal_control() 类似
        if (g.land_repositioning) {
            float target_roll_rad = 0.0f;
            float target_pitch_rad = 0.0f;
            // 根据飞手输入生成期望倾角
            get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, loiter_nav->get_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());

            // 记录飞手是否干预
            if (!is_zero(target_roll_rad) || !is_zero(target_pitch_rad)) {
                if (!copter.ap.land_repo_active) {
                    LOGGER_WRITE_EVENT(LogEvent::LAND_REPO_ACTIVE);
                }
                // 后续精确降落状态机检查该标志并取消重试
                copter.ap.land_repo_active = true;
            }
        }
    }

    // 设置重试目标位置
    pos_control->input_pos_NED_m(retry_pos_ned_m, 0.0f, 10.0);

    // 运行位置控制器
    pos_control->NE_update_controller();
    pos_control->D_update_controller();

    // 根据推力向量和偏航目标驱动姿态控制器
    attitude_control->input_thrust_vector_heading(pos_control->get_thrust_vector(), auto_yaw.get_heading());
}

/// @brief 运行精确降落状态机
///
/// 处理正常精确降落、重试以及失败后的处理；
/// 任何希望进行精确降落的模式都可以调用此函数。
void Mode::precland_run()
{
    // 如果飞手接管了水平位置，直接降落，不再运行自动重试流程
    if (!copter.ap.land_repo_active) {
        // 状态机可能返回新的重试位置
        Vector3p retry_pos_ned_m;

        switch (copter.precland_statemachine.update(retry_pos_ned_m)) {
        case AC_PrecLand_StateMachine::Status::RETRYING:
            // 尝试飞向重试位置
            precland_retry_position(retry_pos_ned_m);
            break;

        case AC_PrecLand_StateMachine::Status::FAILSAFE: {
            // 进入失败保护，根据配置选择继续下降或保持位置
            switch (copter.precland_statemachine.get_failsafe_actions()) {
            case AC_PrecLand_StateMachine::FailSafeAction::DESCEND:
                // 目标不可见，继续普通下降
                land_run_horiz_and_vert_control();
                break;
            case AC_PrecLand_StateMachine::FailSafeAction::HOLD_POS:
                // 停止下降，保持位置
                land_run_horiz_and_vert_control(true);
                break;
            }
            break;
        }
        case AC_PrecLand_StateMachine::Status::ERROR:
            // 理论上不应出现，报告内部错误后继续下降
            INTERNAL_ERROR(AP_InternalError::error_t::flow_of_control);
            FALLTHROUGH;
        case AC_PrecLand_StateMachine::Status::DESCEND:
            // 正常下降；如果目标可见则朝目标下降，否则直接垂直下降
            land_run_horiz_and_vert_control();
            break;
        }
    } else {
        // 飞手已接管，直接普通降落
        land_run_horiz_and_vert_control();
    }
}
#endif

/// @brief 返回当前悬停油门
float Mode::throttle_hover() const
{
    return motors->get_throttle_hover();
}

/// @brief 将飞手手动油门输入转换为 0~1 之间的油门输出
/// @details 在中位摇杆附近做指数曲线处理，使悬停油门位于中点。
float Mode::get_pilot_desired_throttle() const
{
    int16_t mid_stick = copter.get_throttle_mid();
    // 防止中位值为 0 导致除零
    if (mid_stick <= 0) {
        mid_stick = 500;
    }

    int16_t throttle_control = channel_throttle->get_control_in();
    // 将油门输入限制在合理范围
    throttle_control = constrain_int16(throttle_control,0,1000);

    // 计算归一化油门输入
    float throttle_in;
    if (throttle_control < mid_stick) {
        throttle_in = ((float)throttle_control)*0.5f/(float)mid_stick;
    } else {
        throttle_in = 0.5f + ((float)(throttle_control-mid_stick)) * 0.5f / (float)(1000-mid_stick);
    }

    const float thr_mid = throttle_hover();
    const float expo = constrain_float(-(thr_mid-0.5f)/0.375f, -0.5f, 1.0f);
    // 使用指数函数计算输出油门
    float throttle_out = throttle_in*(1.0f-expo) + expo*throttle_in*throttle_in*throttle_in;
    return throttle_out;
}

/// @brief 根据避障系统调整后的垂直速度，返回调整后的爬升率
/// @param target_rate_ms 目标爬升率，单位 m/s
float Mode::get_avoidance_adjusted_climbrate_ms(float target_rate_ms)
{
#if AP_AVOIDANCE_ENABLED
    float target_rate_cms = target_rate_ms * 100.0;
    AP::ac_avoid()->adjust_velocity_z(pos_control->D_get_pos_p().kP(), pos_control->D_get_max_accel_mss() * 100.0, target_rate_cms, G_Dt);
    return target_rate_cms * 0.01;
#else
    return target_rate_ms;
#endif
}

/// @brief 向电机发送输出，子类可以重写此函数
void Mode::output_to_motors()
{
    motors->output();
}

/// @brief 返回高度保持模式的状态机状态
/// @param target_climb_rate_ms 目标爬升率，单位 m/s
Mode::AltHoldModeState Mode::get_alt_hold_state_D_ms(float target_climb_rate_ms)
{
    // 高度保持状态机判断

    if (!motors->armed()) {
        // 未解锁时，电机应进入关断流程
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::SHUT_DOWN);

        // 随着电机逐渐停转，返回相应状态
        switch (motors->get_spool_state()) {

        case AP_Motors::SpoolState::SHUT_DOWN:
            return AltHoldModeState::MotorStopped;

        case AP_Motors::SpoolState::GROUND_IDLE:
            return AltHoldModeState::Landed_Ground_Idle;

        default:
            return AltHoldModeState::Landed_Pre_Takeoff;
        }

    } else if (takeoff.running() || takeoff.triggered_ms(target_climb_rate_ms)) {
        // 已经解锁，并且正在起飞或满足起飞条件，目标是正爬升率且电机处于无限油门
        // 飞机应进入起飞流程
        return AltHoldModeState::Takeoff;

    } else if (!copter.ap.auto_armed || copter.ap.land_complete) {
        // 已解锁但仍在地面
        if (target_climb_rate_ms < 0.0f && !copter.ap.using_interlock) {
            // 目标向下，回到地面怠速
            motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::GROUND_IDLE);
        } else {
            // 准备即将起飞，电机进入无限油门
            motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
        }

        if (motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE) {
            // 等待在地面怠速
            return AltHoldModeState::Landed_Ground_Idle;

        } else {
            // 随时可以离地
            return AltHoldModeState::Landed_Pre_Takeoff;
        }

    } else {
        // 已经处于飞行状态
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
        return AltHoldModeState::Flying;
    }
}

/// @brief 将飞手偏航输入转换为期望偏航角速度
/// @return 期望偏航角速度，单位 rad/s
float Mode::get_pilot_desired_yaw_rate_rads() const
{
    if (!rc().has_valid_input()) {
        return 0.0f;
    }

    // 读取偏航输入
    const float yaw_in_norm = channel_yaw->norm_input_dz();

    // 根据飞手模型参数将输入转换为期望偏航角速度
    return radians(g2.command_model_pilot_y.get_rate()) * input_expo(yaw_in_norm, g2.command_model_pilot_y.get_expo());
}

/// @brief 返回飞手期望的爬升率，单位 m/s
float Mode::get_pilot_desired_climb_rate_ms() const
{
    return copter.get_pilot_desired_climb_rate_ms();
}

/// @brief 返回悬停油门的一半，用于判断非起飞油门阈值
float Mode::get_non_takeoff_throttle() const
{
    return copter.get_non_takeoff_throttle();
}

/// @brief 根据 SIMPLE / SUPER_SIMPLE 模式旋转摇杆输入
/// @param roll 横滚输入，输入输出使用同一比例
/// @param pitch 俯仰输入，输入输出使用同一比例
void Mode::apply_simple_mode(float &roll, float &pitch) const
{
    // 不是简单模式时直接返回
    if (copter.simple_mode == Copter::SimpleMode::NONE) {
        return;
    }

    float roll_out, pitch_out;

    if (copter.simple_mode == Copter::SimpleMode::SIMPLE) {
        // SIMPLE 模式：按初始朝向旋转输入
        roll_out = roll*copter.simple_cos_yaw - pitch*copter.simple_sin_yaw;
        pitch_out = roll*copter.simple_sin_yaw + pitch*copter.simple_cos_yaw;
    } else {
        // SUPER_SIMPLE 模式：按当前朝向与返航方向的夹角旋转
        roll_out = roll*copter.super_simple_cos_yaw - pitch*copter.super_simple_sin_yaw;
        pitch_out = roll*copter.super_simple_sin_yaw + pitch*copter.super_simple_cos_yaw;
    }

    // 从“北向坐标系”旋转到飞行器视角
    roll = roll_out*copter.ahrs.cos_yaw() + pitch_out*copter.ahrs.sin_yaw();
    pitch = -roll_out*copter.ahrs.sin_yaw() + pitch_out*copter.ahrs.cos_yaw();
}

/// @brief 请求切换飞行模式
/// @param mode 目标模式编号
/// @param reason 切换原因
/// @return true 表示切换成功
bool Mode::set_mode(Mode::Number mode, ModeReason reason)
{
    return copter.set_mode(mode, reason);
}

/// @brief 设置“降落完成”标志
void Mode::set_land_complete(bool b)
{
    return copter.set_land_complete(b);
}

/// @brief 返回 Copter 对外的 GCS 接口
GCS_Copter &Mode::gcs() const
{
    return copter.gcs();
}

/// @brief 返回飞手最大上升速度
float Mode::get_pilot_speed_up_ms() const
{
    return g2.pilot_speed_up_ms;
}

/// @brief 返回飞手最大下降速度
float Mode::get_pilot_speed_dn_ms() const
{
    return copter.get_pilot_speed_dn_ms();
}

/// @brief 返回飞手垂直加速度限制
float Mode::get_pilot_accel_D_mss() const
{
    return g2.pilot_accel_d_mss;
}

/// @brief 返回当前位置的停止点，使用相对于原点的绝对高度基准
Location Mode::get_stopping_point() const
{
    Vector3p stopping_point_ned_m;
    // 分别获取水平方向和垂直方向的停止点
    copter.pos_control->get_stopping_point_NE_m(stopping_point_ned_m.xy());
    copter.pos_control->get_stopping_point_D_m(stopping_point_ned_m.z);
    return Location::from_ekf_offset_NED_m(stopping_point_ned_m, Location::AltFrame::ABOVE_ORIGIN);
}