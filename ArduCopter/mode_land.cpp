#include "Copter.h"

/*
 * 降落模式实现。
 *
 * 根据位置估计是否可用，降落在两种控制方式之间选择：
 * - GPS/位置估计可用：使用位置控制器控制水平位置，并支持普通降落和精确降落；
 * - 位置估计不可用：只运行垂直下降控制，水平姿态由飞手输入控制。
 */

// 用户可设置的参数表
const AP_Param::GroupInfo ModeLand::var_info[] = {

    // 降落最后阶段的下降速度
    // @Param: SPD_MS
    // @DisplayName: Land speed
    // @Description: The descent speed for the final stage of landing in m/s
    // @Units: m/s
    // @Range: 0.3 2
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("SPD_MS", 1, ModeLand, land_speed_ms, LAND_SPD_MS_DEFAULT),

    // 降落第一阶段的下降速度；设为 0 时使用 WP_SPD_DN
    // @Param: SPD_HIGH_MS
    // @DisplayName: Land speed high
    // @Description: The descent speed for the first stage of landing in m/s. If this is zero then WP_SPD_DN is used
    // @Units: m/s
    // @Range: 0 5
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("SPD_HIGH_MS", 2, ModeLand, land_speed_high_ms, 0),

    // 降落到该高度后，下降速度降低为 SPD_MS
    // @Param: ALT_LOW_M
    // @DisplayName: Land alt low
    // @Description: Altitude during Landing at which vehicle slows to LAND_SPD_MS
    // @Units: m
    // @Range: 1 100
    // @Increment: 0.1
    // @User: Advanced
    AP_GROUPINFO("ALT_LOW_M", 3, ModeLand, land_alt_low_m, 10),

    AP_GROUPEND
};

/// @brief 构造降落模式对象并加载参数默认值
ModeLand::ModeLand() : Mode()
{
    // 加载参数默认值
    AP_Param::setup_object_defaults(this, var_info);
}

/// @brief 将旧版 LAND 参数转换为新版参数
void ModeLand::convert_params()
{
    // PARAMETER_CONVERSION - Added: Jan 2026

    // 如果新参数已经配置过，说明不需要再进行转换
    if (land_speed_ms.configured() || land_speed_high_ms.configured() || land_alt_low_m.configured()) {
        return;
    }

    // 旧参数到新参数的映射关系
    static const AP_Param::ConversionInfo conversion_info[] = {
        { Parameters::k_param_land_speed_cms, 0, AP_PARAM_INT16, "LAND_SPD_MS" },     // LAND_SPEED 迁移到 LAND_SPD_MS
        { Parameters::k_param_land_speed_high_cms, 0, AP_PARAM_INT16, "LAND_SPD_HIGH_MS" },   // LAND_SPEED_HIGH 迁移到 LAND_SPD_HIGH_MS
        { Parameters::k_param_g2, 25, AP_PARAM_INT16, "LAND_ALT_LOW_M" },  // LAND_ALT_LOW 迁移到 LAND_ALT_LOW_M
    };
    // 旧参数单位为 cm/s 或 cm，转换时缩放 0.01
    AP_Param::convert_old_parameters_scaled(conversion_info, ARRAY_SIZE(conversion_info), 0.01, 0);
}

/// @brief 初始化降落控制器
/// @param ignore_checks 是否忽略模式进入检查（降落模式未使用）
/// @return true 表示初始化成功
bool ModeLand::init(bool ignore_checks)
{
    // 根据位置估计是否可用，决定是否使用位置控制降落
    control_position = copter.position_ok();

    // 设置水平速度和加速度限制
    pos_control->NE_set_max_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());
    pos_control->NE_set_correction_speed_accel_m(wp_nav->get_default_speed_NE_ms(), wp_nav->get_wp_acceleration_mss());

    // 使用位置控制时，初始化水平位置控制器
    if (control_position && !pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    // 设置垂直速度和加速度限制
    pos_control->D_set_max_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(wp_nav->get_default_speed_down_ms(), wp_nav->get_default_speed_up_ms(), wp_nav->get_accel_D_mss());

    // 初始化垂直位置控制器
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    // 记录降落开始时间，用于延迟下降判断
    land_start_time = millis();
    land_pause = false;

    // 清除“飞手在降落中接管水平位置”的标志
    copter.ap.land_repo_active = false;

    // 精确降落激活时会将该标志置为 true
    copter.ap.prec_land_active = false;

    // 降落时保持当前偏航
    auto_yaw.set_mode(AutoYaw::Mode::HOLD);

#if AP_LANDINGGEAR_ENABLED
    // 降落前放下起落架
    copter.landinggear.deploy_for_landing();
#endif

#if AC_PRECLAND_ENABLED
    // 初始化精确降落状态机
    copter.precland_statemachine.init();
#endif

    return true;
}

/// @brief 运行降落控制器
/// @details 该函数按 100Hz 或更高频率调用。
void ModeLand::run()
{
    if (control_position) {
        // 位置估计可用，使用位置控制降落
        gps_run();
    } else {
        // 位置估计不可用，只进行垂直控制
        nogps_run();
    }
}

/// @brief 使用位置控制的降落流程
/// @details 水平位置由位置控制器控制，可按需使用精确降落。
void ModeLand::gps_run()
{
    // 落地检测器确认已落地且电机处于地面怠速时，自动上锁
    if (copter.ap.land_complete && motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE) {
        copter.arming.disarm(AP_Arming::Method::LANDED);
    }

    // 判断当前是否未解锁或已经落地
    if (is_disarmed_or_landed()) {
        // 保持安全的地面处理
        make_safe_ground_handling();
    } else {
        // 电机进入无限油门状态
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

        // 等待延迟结束后再开始下降
        if (land_pause && millis()-land_start_time >= LAND_WITH_DELAY_MS) {
            land_pause = false;
        }

        // 运行普通降落或精确降落
        land_run_normal_or_precland(land_pause);
    }
}

/// @brief 不使用位置控制的降落流程
/// @details 飞手通过横滚/俯仰输入控制水平姿态，控制器只负责垂直下降。
void ModeLand::nogps_run()
{
    float target_roll_rad = 0.0f, target_pitch_rad = 0.0f;

    // 处理飞手输入
    if (rc().has_valid_input()) {
        // 高油门时取消降落并切换到 ALT_HOLD
        if ((g.throttle_behavior & THR_BEHAVE_HIGH_THROTTLE_CANCELS_LAND) != 0 && copter.rc_throttle_control_in_filter.get() > LAND_CANCEL_TRIGGER_THR){
            LOGGER_WRITE_EVENT(LogEvent::LAND_CANCELLED_BY_PILOT);
            // 退出降落
            copter.set_mode(Mode::Number::ALT_HOLD, ModeReason::THROTTLE_LAND_ESCAPE);
        }

        if (g.land_repositioning) {
            // 将飞手输入转换为期望倾角
            get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad, attitude_control->lean_angle_max_rad(), attitude_control->get_althold_lean_angle_max_rad());
        }
    }

    // 落地检测器确认已落地且电机处于地面怠速时，自动上锁
    if (copter.ap.land_complete && motors->get_spool_state() == AP_Motors::SpoolState::GROUND_IDLE) {
        copter.arming.disarm(AP_Arming::Method::LANDED);
    }

    // 判断当前是否未解锁或已经落地
    if (is_disarmed_or_landed()) {
        // 保持安全的地面处理
        make_safe_ground_handling();
    } else {
        // 电机进入无限油门状态
        motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

        // 等待延迟结束后再开始下降
        if (land_pause && millis()-land_start_time >= LAND_WITH_DELAY_MS) {
            land_pause = false;
        }

        // 只运行垂直下降控制
        land_run_vertical_control(land_pause);
    }

    // 用目标倾角和当前偏航目标驱动姿态控制器
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(target_roll_rad, target_pitch_rad, auto_yaw.get_heading().yaw_rate_rads);
}

/// @brief 强制停止使用 GPS/位置控制，改用飞手输入控制水平姿态
/// @details 在 GPS 失效保护期间调用，用于确保当前 LAND 模式不再依赖 GPS。
///          如果当前不是 LAND 模式，则没有影响。
void ModeLand::do_not_use_GPS()
{
    control_position = false;
}

/// @brief 判断是否使用飞手偏航输入
bool ModeLand::use_pilot_yaw() const
{
    // 只有开启降落重定位时才接受飞手偏航输入
    return g.land_repositioning;
}

/// @brief 切换到 LAND 模式，并触发下降前的短暂延迟
/// @param reason 模式切换原因
/// @details 该函数通常由失效保护调用，因此会发出失效保护模式切换通知。
void Copter::set_mode_land_with_pause(ModeReason reason)
{
    set_mode(Mode::Number::LAND, reason);
    // 开启下降前等待
    mode_land.set_land_pause(true);

    // 通知飞手发生了失效保护模式切换
    AP_Notify::events.failsafe_mode_change = 1;
}

/// @brief 判断飞行器当前是否正在使用位置控制进行降落
bool Copter::landing_with_GPS()
{
    return (flightmode->mode_number() == Mode::Number::LAND &&
            mode_land.controlling_position());
}
