#include <sys/types.h>

#include <AC_Fence/AC_Fence.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_GPS/AP_GPS.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_InertialSensor/AP_InertialSensor.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <AP_Motors/AP_Motors.h>
#include <AP_Notify/AP_Notify.h>
#include <AP_Notify/DroneShowNotificationBackend.h>
#include <AP_Param/AP_Param.h>
#include <GCS_MAVLink/GCS.h>

#include "AC_DroneShowManager.h"

#include <skybrush/skybrush.h>

#include "DroneShow_Constants.h"
#include "DroneShowLEDFactory.h"
#include "DroneShowPyroDeviceFactory.h"

/*
 * 无人机表演管理器实现。
 *
 * 主要职责：
 * - 初始化并管理表演文件、舞台、时间轴和坐标系统；
 * - 管理表演开始时间、授权、围栏和起飞前检查；
 * - 根据表演控制器计算位置、速度、偏航目标；
 * - 更新灯光、烟火设备、事件、失效保护和振动警告。
 */

extern const AP_HAL::HAL &hal;

// 用于创建 RGB LED 实例的灯光工厂单例
static DroneShowLEDFactory _rgb_led_factory_singleton;

// 用于创建烟火设备实例的工厂单例
static DroneShowPyroDeviceFactory _pyro_device_factory_singleton;

/// @brief 构造无人机表演管理器并初始化内部状态
AC_DroneShowManager::AC_DroneShowManager() :
    hard_fence(),
    _landing_monitor(*this),
    _rgb_status_stream(nullptr),
    _init_ok(false),
    _show_data(0),
    _projected_wall_clock_time_at_takeoff_sec(NAN),
    _vibration(),
    _start_time_requested_by(StartTimeSource::NONE),
    _start_time_on_internal_clock_usec(0),
    _start_time_unix_usec(0),
    _stage_in_drone_show_mode(DroneShow_Off),
    _trajectory_is_circular(false),
    _controller_update_delta_msec(1000 / DEFAULT_UPDATE_RATE_HZ),
    _pyro_device(0),
    _rgb_led(0),
    _rgb_led_input(),
    _last_time_axis_config_seq_no(0xFFFF),    // 0xFFFF 永远不是有效的序号
    _rc_switches_blocked_until(0),
    _boot_count(0)
{
    bool ok = true;

    // 加载参数默认值
    AP_Param::setup_object_defaults(this, var_info);

    // 初始化 libskybrush 内部对象
    ok &= (sb_trajectory_stats_init(&_trajectory_stats) == SB_SUCCESS);
    ok &= (sb_screenplay_init(&_screenplay) == SB_SUCCESS);
    ok &= (sb_screenplay_scene_init(&_main_show_scene) == SB_SUCCESS);
    ok &= (sb_show_controller_init(&_show_controller, &_screenplay) == SB_SUCCESS);
    ok &= (sb_show_metadata_init(&_show_metadata) == SB_SUCCESS);
    _clear_show_config_hash();

    _init_ok = ok;

    // 这里不要调用 _update_rgb_led_instance() 或 _update_pyro_device_instance()，
    // 因为此时舵机框架还没有初始化完成。
}

/// @brief 析构表演管理器并释放 libskybrush 内部对象
AC_DroneShowManager::~AC_DroneShowManager()
{
    delete _rgb_status_stream;
    sb_show_metadata_destroy(&_show_metadata);
    sb_show_controller_destroy(&_show_controller);
    SB_DECREF_STATIC(&_main_show_scene);
    sb_screenplay_destroy(&_screenplay);
    sb_trajectory_stats_destroy(&_trajectory_stats);
}

/// @brief 进入模式前的早期初始化
void AC_DroneShowManager::early_init()
{
    // 创建表演文件目录；任何一步失败都记录到 _init_ok
    _init_ok = _init_ok && _create_show_directory();
}

/// @brief 表演管理器的正式初始化
/// @param wp_nav 航点导航对象，用于获取起飞速度等参数
void AC_DroneShowManager::init(const AC_WPNav* wp_nav)
{
    // 读取飞控累计启动次数
    enum ap_var_type ptype;
    // 查找 STAT_BOOTCNT 参数，读取失败时使用 0
    AP_Int16* boot_count_param = static_cast<AP_Int16*>(AP_Param::find("STAT_BOOTCNT", &ptype));
    _boot_count = boot_count_param ? (*boot_count_param) : 0;

    // 查找电子围栏相关参数，保存引用以便后续频繁访问
    _find_fence_params();

    // 指向灯光和烟火设备工厂单例
    _pyro_device_factory = &_pyro_device_factory_singleton;
    _rgb_led_factory = &_rgb_led_factory_singleton;

    // 保存航点导航对象，用于获取起飞速度
    _wp_nav = wp_nav;

    // 清空表演开始时间和授权。此时参数系统已经完成 EEPROM 读取，
    // 因此可以安全地覆盖参数值，避免重启后沿用上一场的授权或时间。
    _params.start_time_gps_sec.set(-1);                 // -1 表示尚未指定开始时间
    _params.start_time_gps_msec_offset.set(0);          // 毫秒偏移清零
    _params.authorization.set(DroneShowAuthorization_Revoked); // 撤销授权

    // 从存储设备加载表演文件
    _load_show_file_from_storage();
    // 将表演文件元数据同步到参数系统
    _update_show_metadata_params();
    // 计算当前表演配置的哈希，用于判断配置是否变化
    _update_show_config_hash();
    // 创建当前编译目标的 RGB 状态流（例如 SITL 可视化）；无该能力的目标返回空指针
    _rgb_status_stream = DroneShowRGBStatusStream::create();
    // 根据配置创建或更新烟火设备实例
    _update_pyro_device_instance();
    // 根据配置创建或更新 RGB 灯光设备实例
    _update_rgb_led_instance();

    // 初始化硬性电子围栏和气泡围栏
    hard_fence.init();
    bubble_fence.init();
}

/// @brief 清除已排期的表演开始时间
/// @param force true 表示无论当前阶段都强制清除
/// @return true 表示已清除
bool AC_DroneShowManager::clear_scheduled_start_time(bool force)
{
    if (!force && _stage_in_drone_show_mode != DroneShow_WaitForStartTime)
    {
        // 只有等待开始时间阶段才允许清除；其他阶段忽略请求
        return false;
    }

    _params.start_time_gps_sec.set(-1);
    _params.start_time_gps_msec_offset.set(0);
    _start_time_on_internal_clock_usec = 0;
    _start_time_requested_by = StartTimeSource::NONE;
    _start_time_unix_usec = 0;

    return true;
}

/// @brief 配置表演坐标系统
/// @param lat 原点纬度
/// @param lng 原点经度
/// @param amsl_mm 原点海拔，单位毫米
/// @param orientation_deg 表演坐标系的朝向，单位度
/// @return true 表示配置成功
bool AC_DroneShowManager::configure_show_coordinate_system(
    int32_t lat, int32_t lng, int32_t amsl_mm, float orientation_deg
) {
    // 检查经纬度是否合法
    if (!check_latlng(lat, lng)) {
        return false;
    }

    // 检查海拔是否在合法范围内
    if (amsl_mm >= LARGEST_VALID_AMSL) {
        return false;
    }

    // 保存新值到 EEPROM。保存是异步的，但通常几毫秒内完成。
    _params.origin_lat.set_and_save(lat);
    _params.origin_lng.set_and_save(lng);
    _params.origin_amsl_mm.set_and_save(amsl_mm);
    _params.orientation_deg.set_and_save(orientation_deg);

#if HAL_LOGGING_ENABLED
    // 记录新的坐标系统参数
    AP_Logger *logger = AP_Logger::get_singleton();
    if (logger != nullptr) {
        logger->Write_Parameter("SHOW_ORIGIN_LAT", static_cast<float>(lat));
        logger->Write_Parameter("SHOW_ORIGIN_LNG", static_cast<float>(lng));
        logger->Write_Parameter("SHOW_ORIGIN_AMSL", static_cast<float>(amsl_mm));
        logger->Write_Parameter("SHOW_ORIENTATION", static_cast<float>(orientation_deg));
    }
#endif

    return true;
}

/// @brief 获取气泡围栏应执行的动作
/// @return 气泡围栏动作
AC_BubbleFence::FenceAction AC_DroneShowManager::get_bubble_fence_action()
{
    Vector3f dist;
    AC_BubbleFence::FenceAction action;

    // 只在表演执行阶段检查与期望位置的距离，其他阶段不做检查
    if (get_stage_in_drone_show_mode() == DroneShow_Performing) {
        get_distance_from_desired_position(dist);
        action = bubble_fence.notify_distance_from_desired_position(dist);
    } else {
        action = AC_BubbleFence::FenceAction::NONE;
    }

    return action;
}

/// @brief 生成当前时刻要发送给 Guided 模式的控制目标
/// @param command 输出控制目标
/// @param default_yaw_rad 默认偏航角，单位弧度
/// @param altitude_locked_above_takeoff_altitude 是否把高度锁定在起飞高度以上
/// @return true 表示成功生成目标
bool AC_DroneShowManager::get_current_guided_mode_command_to_send(
    GuidedModeCommand& command,
    float default_yaw_rad,
    bool altitude_locked_above_takeoff_altitude
) {
    Location loc;

    // 警告位：每个警告只发送一次，避免重复刷屏
    const uint8_t POSITION_WARNING = 1;
    const uint8_t VELOCITY_WARNING = 2;
    const uint8_t YAW_WARNING = 4;
    static uint8_t warnings_sent = 0;

    float elapsed = get_elapsed_time_since_start_sec();
    float yaw_cd = degrees(default_yaw_rad) * 100.0f; // 默认偏航角，单位百分之一度
    float yaw_rate_cd_s = 0;

    // 先清空目标，并设置默认偏航
    command.clear();
    command.yaw_cd = yaw_cd;

    if (!get_desired_global_position_at_seconds(elapsed, loc))
    {
        // 无法获取期望位置：可能是表演轨迹已经结束，也可能是控制器输出了
        // 不带全球位置的目标。前者属于正常结束。
        if (is_performance_completed()) {
            command.reached_end = true;
            return true;
        } else {
            return false;
        }
    }

    if (get_desired_yaw_cd_and_yaw_rate_cd_s_at_seconds(elapsed, yaw_cd, yaw_rate_cd_s))
    {
        // TODO(vasarhelyi): 还需要支持自动偏航模式

        // 防止非法的偏航目标进入 Guided 控制器
        if (isnan(yaw_cd) || isinf(yaw_cd) || isnan(yaw_rate_cd_s) || isinf(yaw_rate_cd_s))
        {
            if (!(warnings_sent & YAW_WARNING))
            {
                gcs().send_text(MAV_SEVERITY_WARNING, "Invalid yaw or yaw rate command; not using yaw control");
                warnings_sent |= YAW_WARNING;
            }
        }
        else
        {
            command.yaw_cd = yaw_cd;
            command.yaw_rate_cds = yaw_rate_cd_s;
        }
    }

    if (loc.get_vector_from_origin_NEU(command.pos))
    {
        // 如果启用了速度前馈，计算速度目标
        if (is_velocity_control_enabled())
        {
            float gain = get_velocity_feedforward_gain();

            if (gain > 0)
            {
                if (!get_desired_velocity_neu_in_cms_per_seconds_at_seconds(elapsed, command.vel))
                {
                    // 理论上不应失败；失败时使用零速度继续
                    command.vel.zero();
                }

                command.vel *= gain;
            }

            // 防止非法速度目标进入 Guided 控制器
            if (command.vel.is_nan() || command.vel.is_inf())
            {
                if (!(warnings_sent & VELOCITY_WARNING))
                {
                    gcs().send_text(MAV_SEVERITY_WARNING, "Invalid velocity command; using zero");
                    warnings_sent |= VELOCITY_WARNING;
                }
                command.vel.zero();
            }
        }

        // 防止飞行器在轨迹起飞较慢时暂时低于起飞高度
        if (altitude_locked_above_takeoff_altitude) {
            int32_t target_altitude_above_home_cm;
            int32_t takeoff_altitude_cm;

            if (loc.get_alt_cm(Location::AltFrame::ABOVE_HOME, target_altitude_above_home_cm)) {
                takeoff_altitude_cm = get_takeoff_altitude_cm();
                if (target_altitude_above_home_cm < takeoff_altitude_cm) {
                    // 把高度限制在起飞高度，同时清零速度和高度的加速度分量
                    loc.set_alt_cm(takeoff_altitude_cm, Location::AltFrame::ABOVE_HOME);
                    if (loc.get_vector_from_origin_NEU(command.pos)) {
                        command.vel.z = 0;
                        command.acc.z = 0;
                    } else {
                        // 理论上不应发生；释放高度锁定
                        command.unlock_altitude = true;
                    }
                } else {
                    // 目标高于起飞高度，可以解除高度锁定
                    command.unlock_altitude = true;
                }
            } else {
                // 获取相对 Home 高度失败不影响主要流程，直接解除锁定
                command.unlock_altitude = true;
            }
        }

        // 防止非法位置目标进入 Guided 控制器
        if (command.pos.is_nan() || command.pos.is_inf())
        {
            if (!(warnings_sent & POSITION_WARNING))
            {
                gcs().send_text(MAV_SEVERITY_WARNING, "Invalid position command");
                warnings_sent |= POSITION_WARNING;
            }
            return false;
        }

        return true;
    }
    else
    {
        // 还没有 EKF 原点，理论上不应发生
        return false;
    }
}

/// @brief 获取指定时刻的原始表演控制输出
const sb_control_output_t* AC_DroneShowManager::_get_raw_show_control_output_at_seconds(float time)
{
    // 将时间转换为毫秒并更新表演控制器
    uint32_t time_msec = static_cast<uint32_t>(time * 1000.0f);

    if (sb_show_controller_update_time_msec(&_show_controller, time_msec))
    {
        return nullptr;
    }

    // 返回当前时刻的控制器输出
    return sb_show_controller_get_current_output(&_show_controller);
}

/// @brief 获取指定时刻的期望全球位置
bool AC_DroneShowManager::get_desired_global_position_at_seconds(float time, Location& loc)
{
    const sb_control_output_t* output = _get_raw_show_control_output_at_seconds(time);
    sb_vector3_t position;

    // 没有输出或当前位置未设置时失败
    if (!output || !sb_control_output_get_position_if_set(output, &position))
    {
        return false;
    }

    // 将表演坐标转换为全球坐标
    _show_coordinate_system.convert_show_to_global_coordinate(position, loc);
    return true;
}

/// @brief 获取指定时刻的期望速度
/// @return 速度在 NEU 坐标系下，单位 cm/s
bool AC_DroneShowManager::get_desired_velocity_neu_in_cms_per_seconds_at_seconds(float time, Vector3f& vel)
{
    const sb_control_output_t* output = _get_raw_show_control_output_at_seconds(time);
    sb_vector3_t vec;
    float vel_north, vel_east;
    float orientation_rad = _show_coordinate_system.orientation_rad;

    if (!output || !sb_control_output_get_velocity_if_set(output, &vec))
    {
        return false;
    }

    // 将 X 轴旋转 -orientation_rad 使其指向北，同时翻转 Y 轴使其指向东
    vel_north = cosf(orientation_rad) * vec.x + sinf(orientation_rad) * vec.y;
    vel_east = sinf(orientation_rad) * vec.x - cosf(orientation_rad) * vec.y;

    // 速度目前单位是 mm/s，转换为 cm/s
    vel.x = vel_north / 10.0f;
    vel.y = vel_east / 10.0f;
    vel.z = vec.z / 10.0f;

    return true;
}

/// @brief 获取指定时刻的期望偏航角和偏航角速度
/// @param yaw_cd 输出的偏航角，单位百分之一度
/// @param yaw_rate_cd_s 输出的偏航角速度，单位百分之一度每秒
bool AC_DroneShowManager::get_desired_yaw_cd_and_yaw_rate_cd_s_at_seconds(float time, float& yaw_cd, float& yaw_rate_cd_s)
{
    const sb_control_output_t* output = _get_raw_show_control_output_at_seconds(time);
    float yaw_deg;
    float yaw_rate_deg_s;

    if (
        !output ||
        !sb_control_output_get_yaw_if_set(output, &yaw_deg) ||
        !sb_control_output_get_yaw_rate_if_set(output, &yaw_rate_deg_s)
    )
    {
        return false;
    }

    // 将表演坐标系的偏航角转换为全球偏航角并换算成百分之一度
    yaw_cd = _show_coordinate_system.convert_show_to_global_yaw_and_scale_to_cd(yaw_deg);
    yaw_rate_cd_s = yaw_rate_deg_s * 100.0f; /* [deg/s] -> [cdeg/s] */

    return true;
}

/// @brief 计算当前位置与期望位置之间的距离
/// @param vec 输出的距离向量，NEU 坐标系，单位 m
void AC_DroneShowManager::get_distance_from_desired_position(Vector3f& vec) const
{
    if (_stage_in_drone_show_mode == DroneShow_Performing) {
        if (!get_current_relative_position_NED_origin(vec)) {
            // EKF 还不知道自身位置
            vec.zero();
        } else {
            // 目标是厘米单位，需要转换单位；
            // 当前相对位置是 NED，目标是 NEU，因此 Z 轴要翻转
            vec.z *= -1;
            vec -= (_last_setpoint.pos / 100.0f);
        }
    } else {
        // 不在表演阶段时距离为零
        vec.zero();
    }
}

/// @brief 通知管理器：表演飞行模式已经完成初始化
bool AC_DroneShowManager::notify_drone_show_mode_initialized()
{
    _update_pyro_device_instance();
    _update_rgb_led_instance();
    _clear_start_time_if_set_by_switch();

    // 构造函数、early_init() 或 init() 中的任何初始化错误都会在这里体现
    return _init_ok;
}

/// @brief 通知管理器：表演飞行模式进入了新的阶段
void AC_DroneShowManager::notify_drone_show_mode_entered_stage(DroneShowModeStage stage)
{
    if (stage == _stage_in_drone_show_mode) {
        return;
    }

    _stage_in_drone_show_mode = stage;

    // 强制刷新起飞前检查结果，进入等待阶段时立刻看到错误
    _update_preflight_check_result(/* force = */ true);

    // 进入起飞阶段时记录当前时间轴配置；
    // 第一次配置通常因为电机未解锁而没有被记录
    if (stage == DroneShow_Takeoff) {
        write_screenplay_log_messages();
    }

    // 进入等待开始时间阶段时，重置降落监控的采样窗口与起飞点
    if (stage == DroneShow_WaitForStartTime) {
        _landing_monitor.reset_for_show_start();
        _rgb_led_input.set_type(
            _has_option(DroneShowOption_PixelGridTestOnGround)
                ? LightInputSource_PixelGrid
                : LightInputSource_Show
        );
    }

    // 开始表演、进行灯光测试或降落后，确保灯光源使用表演文件中的灯光程序
    if (
        stage == DroneShow_Performing ||
        stage == DroneShow_TestingLights ||
        stage == DroneShow_Landed
    ) {
        _rgb_led_input.set_type(LightInputSource_Show);
    }
}

/// @brief 通知管理器：表演飞行模式已经退出
void AC_DroneShowManager::notify_drone_show_mode_exited()
{
    // 清除降落监控的本次架次状态（RTK 起飞点等），RTL 停机坪仍保留备用
    _landing_monitor.reset_on_mode_exit();
    _update_pyro_device_instance();
    _update_rgb_led_instance();
    _clear_start_time_if_set_by_switch();
    _last_setpoint.clear();
}

/// @brief 通知管理器：已经向 Guided 控制器发送了控制目标
void AC_DroneShowManager::notify_guided_mode_command_sent(const GuidedModeCommand& command)
{
    // 保存最近一次目标，供后续距离检查等使用
    _last_setpoint = command;
}

/// @brief 处理遥控器上的“开始表演”开关
void AC_DroneShowManager::handle_rc_start_switch()
{
    // RC 失效保护期间会暂时屏蔽开关，避免误触发
    if (_are_rc_switches_blocked())
    {
        return;
    }

    if (schedule_delayed_start_after(10000 /* msec */)) {
        // 虽然内部通过延时调度实现，但记录来源为 RC 开关
        if (_start_time_requested_by == StartTimeSource::START_METHOD) {
            _start_time_requested_by = StartTimeSource::RC_SWITCH;
        }
    }
}

/// @brief 安排延迟指定时间后开始表演
bool AC_DroneShowManager::schedule_delayed_start_after(uint32_t delay_ms)
{
    bool success = false;

    // 只有等待开始时间阶段才允许安排
    if (_stage_in_drone_show_mode != DroneShow_WaitForStartTime)
    {
        return false;
    }

    if (uses_gps_time_for_show_start()) {
        // 使用 GPS 时间时，要求 GPS 时间有效
        if (_is_gps_time_ok()) {
            uint32_t desired_start_time = AP::gps().time_week_ms() + delay_ms;
            success = set_scheduled_start_time_in_gps_time_of_week(
                (desired_start_time / 1000) % GPS_WEEK_LENGTH_SEC,
                desired_start_time % 1000
            );
        }
    } else {
        // 使用内部时钟时，直接以当前微秒时间加上延迟
        _start_time_on_internal_clock_usec = AP_HAL::micros64() + (delay_ms * 1000);
        success = true;
    }

    if (success) {
        _start_time_requested_by = StartTimeSource::START_METHOD;
    }

    return success;
}

/// @brief 设置 GPS 周内秒格式的表演开始时间
bool AC_DroneShowManager::set_scheduled_start_time_in_gps_time_of_week(
    int32_t gps_sec, int16_t gps_msec_offset
) {
    bool success = true;

    if (gps_sec < 0) {
        // 负数表示清除开始时间
        _params.start_time_gps_sec.set(-1);
    } else if (gps_sec < GPS_WEEK_LENGTH_SEC) {
        // 合法的周内秒
        _params.start_time_gps_sec.set(gps_sec);
    } else {
        // 超过一周的秒数非法
        success = false;
    }

    if (success) {
        _params.start_time_gps_msec_offset.set(gps_msec_offset);
    }

    return success;
}

/// @brief 表演管理器的周期更新函数
void AC_DroneShowManager::update()
{
    static bool main_cycle = true;

    // 每个调度周期（50 Hz）都先更新降落监控；它在地面未解锁时为 RTK
    // 停机坪采样窗口喂数据，并校验 GPS 数据的新鲜度
    _landing_monitor.update();

    if (main_cycle) {
        // 主周期：执行所有状态检查和控制更新
        _check_changes_in_parameters();//检查参数变化
        _check_changes_in_geofence();//检查围栏配置或状态变化
        _check_events();//处理通知事件，例如罗盘校准成功或失败
        _check_radio_failsafe();//检查 RC 失效保护，并暂时屏蔽 RC 开关
        _update_preflight_check_result();//更新起飞前检查结果；函数内部通常限流到约 1 秒一次
        _update_vibration_warning();//根据 IMU 振动等级更新警告，带迟滞
        _trigger_show_events();//触发表演中的烟火和灯光事件
        _update_lights();//计算并更新 RGB 灯光输出
        _update_pyro_device();//更新烟火设备状态
    } else {
        // 交替周期：重复上一次 RGB 灯光命令
        _repeat_last_rgb_led_command();
    }

    main_cycle = !main_cycle;
}

/// @brief 判断 RC 开关当前是否被暂时屏蔽
bool AC_DroneShowManager::_are_rc_switches_blocked()
{
    return _rc_switches_blocked_until && _rc_switches_blocked_until >= AP_HAL::millis();
}

/// @brief 检查并处理来自通知后端的事件
void AC_DroneShowManager::_check_events()
{
    DroneShowNotificationBackend* backend = DroneShowNotificationBackend::get_singleton();

    // 罗盘校准失败或成功时闪烁灯光提示
    if (DroneShowNotificationBackend::events.compass_cal_failed) {
        _flash_leds_after_failure();
    } else if (DroneShowNotificationBackend::events.compass_cal_saved) {
        _flash_leds_after_success();
    }

    // 清除已经处理过的事件
    if (backend) {
        backend->clear_events();
    }
}

/// @brief 检查遥控器失效保护并屏蔽 RC 开关
void AC_DroneShowManager::_check_radio_failsafe()
{
    if (AP_Notify::flags.failsafe_radio) {
        // RC 失效保护期间，接下来 1 秒内屏蔽 RC 开关处理，避免用户在
        // RC 不在线时改变开关状态，重连后误触发功能
        _rc_switches_blocked_until = AP_HAL::millis() + 1000;
    }
}

/// @brief 如果当前开始时间来自 RC 开关，则清除它
void AC_DroneShowManager::_clear_start_time_if_set_by_switch()
{
    if (_start_time_requested_by == StartTimeSource::RC_SWITCH) {
        clear_scheduled_start_time(/* force = */ true);
    }
}

/// @brief 确保场景时间轴覆盖轨迹的相关部分
/// @param scene 剧本场景
/// @param initial_rate 初始时间缩放速率
/// @param final_rate 最终时间缩放速率
bool AC_DroneShowManager::_ensure_scene_covers_relevant_part_of_trajectory(
    sb_screenplay_scene_t* scene, float initial_rate, float final_rate
)
{
    float duration_sec;
    float landing_time_sec;
    float trajectory_duration_sec;
    sb_time_axis_t* time_axis;
    sb_time_segment_t segment;
    sb_trajectory_t* trajectory;

    time_axis = scene ? sb_screenplay_scene_get_time_axis(scene) : nullptr;
    if (!time_axis) {
        return false;
    }

    // 获取尚未被时间轴覆盖的轨迹时长
    if (sb_screenplay_scene_get_uncovered_trajectory_duration_sec(scene, &duration_sec) != SB_SUCCESS) {
        return false;
    }

    switch (sb_screenplay_scene_get_tag(scene)) {
        case SceneTag_MainShow:
            // 主表演场景最后下降到地面的部分由 ArduCopter 的降落控制器接管，
            // 因此时间轴只需覆盖到轨迹着陆点之前
            if (
                isfinite(_trajectory_stats.duration_sec) &&
                isfinite(_trajectory_stats.landing_time_sec) &&
                _trajectory_stats.duration_sec >= 0 &&
                _trajectory_stats.landing_time_sec >= 0 &&
                _trajectory_stats.landing_time_sec <= _trajectory_stats.duration_sec
            ) {
                duration_sec -= _trajectory_stats.duration_sec - _trajectory_stats.landing_time_sec;
            }
            break;

        case SceneTag_CRTH:
            // 集体返航轨迹会一直下降到地面；到达起飞高度后，
            // 后续降落由 ArduCopter 接管，因此截掉这一段
            trajectory = sb_screenplay_scene_get_trajectory(scene);
            if (trajectory != nullptr) {
                trajectory_duration_sec = sb_trajectory_get_total_duration_sec(trajectory);
                landing_time_sec = sb_trajectory_propose_landing_time_sec(
                    trajectory, get_takeoff_altitude_mm(), 50.0f /* [mm] */
                );
                if (
                    isfinite(landing_time_sec) &&
                    landing_time_sec >= 0 &&
                    landing_time_sec <= trajectory_duration_sec
                ) {
                    duration_sec -= trajectory_duration_sec - landing_time_sec;
                }
            }
            break;

        default:
            break;
    }

    if (duration_sec <= 0) {
        return true;
    }

    // 向时间轴追加一段新的缩放段，覆盖剩余的轨迹部分
    segment = sb_time_segment_make_warped(duration_sec, initial_rate, final_rate);
    return sb_time_axis_append_segment(time_axis, segment) == SB_SUCCESS;
}

/// @brief 判断飞行器是否处于当前期望的位置附近
bool AC_DroneShowManager::_is_at_expected_position() const
{
    if (_stage_in_drone_show_mode != DroneShow_Performing)
    {
        // 不在表演阶段时，不要求处于期望位置
        return true;
    }

    // 最近一次发送的目标位置，转换为相对原点的 Location
    Location expected_loc(_last_setpoint.pos.tofloat(), Location::AltFrame::ABOVE_ORIGIN);
    return _is_close_to_position(
        expected_loc, _params.max_xy_drift_during_show_m,
        _params.max_z_drift_during_show_m
    );
}

/// @brief 判断当前位置是否在目标位置的允许误差范围内
/// @param target_loc 目标位置
/// @param xy_threshold 水平误差阈值，单位 m
/// @param z_threshold 垂直误差阈值，单位 m
bool AC_DroneShowManager::_is_close_to_position(
    const Location& target_loc, float xy_threshold, float z_threshold
) const
{
    Location current_loc;
    ftype alt_dist;

    // 获取当前位置失败时返回 false
    if (!get_current_location(current_loc)) {
        // EKF 还没有位置估计，视为不在目标位置
        return false;
    }

    // get_distance() 只检查水平距离
    if (xy_threshold > 0 && current_loc.get_distance(target_loc) > xy_threshold) {
        return false;
    }

    if (z_threshold > 0) {
        // 获取相对目标高度的高度差
        if (!current_loc.get_height_above(target_loc, alt_dist)) {
            // 高度参考不可用，理论上不应发生
            return false;
        }
        // 检查高度差的绝对值是否超过阈值
        if (fabsF(alt_dist) > z_threshold) {
            return false;
        }
    }

    return true;
}

/// @brief 更新振动警告状态
void AC_DroneShowManager::_update_vibration_warning()
{
    const float threshold = _params.vibration_warning_threshold;

    // 阈值不大于 0 时关闭振动警告
    if (threshold <= 0) {
        _vibration.warning = false;
        _vibration.threshold_crossed_at_msec = 0;
        return;
    }

    // IMU 的振动等级已经过低通滤波，这里取所有可用加速度计、
    // 所有轴中的最大值；取平均会掩盖单轴异常。
    const AP_InertialSensor &ins = AP::ins();
    const uint8_t num_accels = MIN(ins.get_accel_count(), INS_VIBRATION_CHECK_INSTANCES);
    float level = 0;

    for (uint8_t i = 0; i < num_accels; i++) {
        if (ins.use_accel(i)) {
            const Vector3f vibe = ins.get_vibration_levels(i);
            level = MAX(level, MAX(vibe.x, MAX(vibe.y, vibe.z)));
        }
    }

    // 警告产生和清除使用不同阈值，并带迟滞；只有持续超过/低于阈值一定时间
    // 才切换状态，避免在阈值附近反复抖动。
    const bool crossed = _vibration.warning
        ? level < threshold * VIBRATION_WARNING_CLEAR_RATIO
        : level > threshold;

    if (!crossed) {
        _vibration.threshold_crossed_at_msec = 0;
        return;
    }

    const uint32_t now = AP_HAL::millis();
    if (_vibration.threshold_crossed_at_msec == 0) {
        _vibration.threshold_crossed_at_msec = now;
    }

    const uint32_t delay_ms = _vibration.warning
        ? VIBRATION_WARNING_CLEAR_DELAY_MSEC
        : VIBRATION_WARNING_RAISE_DELAY_MSEC;
    if (now - _vibration.threshold_crossed_at_msec >= delay_ms) {
        _vibration.warning = !_vibration.warning;
        _vibration.threshold_crossed_at_msec = 0;
    }
}

/// @brief 更新起飞前检查结果
/// @param force true 表示立即更新，不受 1 秒限流限制
void AC_DroneShowManager::_update_preflight_check_result(bool force)
{
    static uint32_t last_updated_at = 0;

    // 默认每秒最多检查一次
    uint32_t now = AP_HAL::millis();
    if (!force && (now - last_updated_at) < 1000) {
        return;
    }

    last_updated_at = now;

    _preflight_check_failures = 0;

    // 只有等待开始时间阶段才执行检查
    if (_stage_in_drone_show_mode != DroneShow_WaitForStartTime) {
        return;
    }

    // 未加载表演文件、未设置原点或朝向时，视为尚未配置完成
    if (
        !loaded_show_data_successfully() ||
        !has_explicit_show_origin_set_by_user() ||
        !has_explicit_show_orientation_set_by_user()
    ) {
        _preflight_check_failures |= DroneShowPreflightCheck_ShowNotConfiguredYet;
    }

    // 坐标系统有效但飞行器不在起飞点时给出提示
    if (_tentative_show_coordinate_system.is_valid() && !_is_at_takeoff_position_xy()) {
        _preflight_check_failures |= DroneShowPreflightCheck_NotAtTakeoffPosition;
    }
}

/// @brief 清除表演坐标系统
void AC_DroneShowManager::ShowCoordinateSystem::clear()
{
    origin_lat = origin_lng = origin_amsl_mm = 0;
    orientation_rad = 0;
    origin_amsl_valid = false;
}

/// @brief 将表演坐标系下的偏航角转换为全球偏航角，并缩放为百分之一度
float AC_DroneShowManager::ShowCoordinateSystem::convert_show_to_global_yaw_and_scale_to_cd(
    float yaw
) const {
    // 表演坐标的偏航角是相对 X 轴的度数；需要转换为相对北的百分之一度
    return (degrees(orientation_rad) + yaw) * 100.0f;
}

/// @brief 将全球坐标转换为表演坐标
/// @param loc 全球位置
/// @param vec 输出的表演坐标向量，单位 mm
void AC_DroneShowManager::ShowCoordinateSystem::convert_global_to_show_coordinate(
    const Location& loc, sb_vector3_t& vec
) const {
    Location origin;
    Vector3f diff;

    origin.zero();
    origin.lat = origin_lat;
    origin.lng = origin_lng;

    if (origin_amsl_valid) {
        // 表演坐标使用海拔高度
        origin.set_alt_cm(
            origin_amsl_mm / 10.0 /* [mm] -> [cm] */,
            Location::AltFrame::ABSOLUTE
        );
    } else {
        // 表演坐标使用相对 Home 高度。EKF 原点可能在初始化早期就建立，
        // 而 Home 是解锁时设置的点，因此这里使用相对 Home 高度。
        origin.set_alt_cm(0.0f, Location::AltFrame::ABOVE_HOME);
    }

    diff = origin.get_distance_NED_alt_frame(loc);

    // 单位转换：m -> mm，东向翻转为西向，向下翻转为向上
    diff.x *= 1000.0f;
    diff.y *= -1000.0f;
    diff.z *= -10.0f;

    // 旋转坐标轴，使其朝向表演坐标系的 orientation
    vec.x = cosf(-orientation_rad) * diff.x + sinf(-orientation_rad) * diff.y;
    vec.y = -sinf(-orientation_rad) * diff.x + cosf(-orientation_rad) * diff.y;
    vec.z = diff.z;
}

/// @brief 将表演坐标转换为全球坐标
/// @param vec 表演坐标向量，单位 mm
/// @param loc 输出的全球位置
void AC_DroneShowManager::ShowCoordinateSystem::convert_show_to_global_coordinate(
    sb_vector3_t vec, Location& loc
) const {
    float offset_north, offset_east, altitude;

    // 将 X 轴旋转 -orientation_rad 使其指向北，同时翻转 Y 轴使其指向东
    offset_north = cosf(orientation_rad) * vec.x + sinf(orientation_rad) * vec.y;
    offset_east = sinf(orientation_rad) * vec.x - cosf(orientation_rad) * vec.y;

    // 将 mm 转换为水平坐标所需的 m，以及高度所需的 cm
    offset_north = offset_north / 1000.0f; // [mm] -> [m]
    offset_east = offset_east / 1000.0f;   // [mm] -> [m]
    altitude = vec.z / 10.0f;              // [mm] -> [cm]

    // 将表演原点与计算出的北/东偏移组合成全球位置
    loc.zero();
    loc.lat = origin_lat;
    loc.lng = origin_lng;

    if (origin_amsl_valid) {
        // 表演坐标使用海拔高度
        loc.set_alt_cm(
            static_cast<int32_t>(altitude) /* [cm] */ +
            origin_amsl_mm / 10.0 /* [mm] -> [cm] */,
            Location::AltFrame::ABSOLUTE
        );
    } else {
        // 表演坐标使用相对 Home 高度
        loc.set_alt_cm(
            static_cast<int32_t>(altitude) /* [cm] */,
            Location::AltFrame::ABOVE_HOME
        );
    }

    loc.offset(offset_north, offset_east);
}