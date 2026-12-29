/// @file   AC_DroneShowManager_LandingMonitor.cpp
/// @brief  独立的 RTK 降落目标监控单元（实现）
///
/// 本文件是缺陷 D-05/D-06 重构的核心：所有 RTK 降落相关决策
/// （采样、锁定、接受/拒绝/降级）都收敛在这个编译单元内。

#include <AP_AHRS/AP_AHRS.h>
#include <AP_GPS/AP_GPS.h>
#include <GCS_MAVLink/GCS.h>

#include "AC_DroneShowManager.h"
#include "AC_DroneShowManager_LandingMonitor.h"

// ---------------------------------------------------------------------------
// AC_DroneShowManager 的公开转发方法：
// 模式层（ModeDroneShow / ModeRTL / mode.cpp / AP_Arming / land_detector）
// 只允许通过这些方法触达降落监控，不允许直接引用监控单元或模式成员。
// ---------------------------------------------------------------------------

/// @brief 虚函数默认实现：基类不提供飞行器状态
bool AC_DroneShowManager::get_landing_vehicle_state(
    AC_DroneShowManager_LandingMonitor::VehicleState &state) const
{
    // 载具子类（AC_DroneShowManager_Copter）覆写此钩子；
    // 库单独使用时监控单元保持休眠
    state.clear();
    return false;
}

/// @brief 模式层唯一读取接口：取当前降落修正目标
bool AC_DroneShowManager::get_landing_target(Vector2p &target_ne_m)
{
    return _landing_monitor.get_landing_target(target_ne_m);
}

/// @brief 起飞开始时采样 RTK 起飞点
bool AC_DroneShowManager::capture_rtk_takeoff_pad(Location &pad)
{
    return _landing_monitor.capture_takeoff_pad(pad);
}

/// @brief 本架次是否已有有效的 RTK 起飞点
bool AC_DroneShowManager::rtk_takeoff_pad_valid() const
{
    return _landing_monitor.takeoff_pad_valid();
}

/// @brief 解锁钩子：锁定 RTL 停机坪
void AC_DroneShowManager::lock_rtk_rtl_pad()
{
    _landing_monitor.lock_rtl_pad();
}

/// @brief SHOW 模式进入降落阶段
void AC_DroneShowManager::start_show_landing(bool track_takeoff)
{
    _landing_monitor.start_show_landing(track_takeoff);
}

/// @brief RTL 降落开始
void AC_DroneShowManager::start_rtl_landing(const Location &destination)
{
    _landing_monitor.start_rtl_landing(destination);
}

/// @brief RTL 降落中止
void AC_DroneShowManager::cancel_rtl_landing()
{
    _landing_monitor.cancel_rtl_landing();
}

/// @brief 落地通知
void AC_DroneShowManager::finish_rtk_landing()
{
    _landing_monitor.finish_landing();
}

// ---------------------------------------------------------------------------
// 监控单元本体
// ---------------------------------------------------------------------------

/// @brief 从 manager 虚函数钩子刷新飞行器状态快照
bool AC_DroneShowManager_LandingMonitor::refresh_vehicle_state()
{
    if (!_manager->get_landing_vehicle_state(_vehicle_state)) {
        _vehicle_state.clear();
        return false;
    }
    return true;
}

/// @brief 50Hz 周期更新：给采样窗口喂数据
void AC_DroneShowManager_LandingMonitor::update()
{
    if (!refresh_vehicle_state()) {
        return;
    }

    // 未解锁且已落地时为 RTL 停机坪采样（取代原 Copter.cpp
    // throttle_loop() 的侵入调用；解锁瞬间由 lock_rtl_pad() 锁定结果）
    if (!_vehicle_state.armed && _manager->use_rtk_home_rtl()) {
        sample_rtk_takeoff(nullptr);
    }

    // 等待开始时间阶段为环形轨迹的起飞点采样（起飞时由
    // capture_takeoff_pad() 取走结果）
    if (_manager->get_stage_in_drone_show_mode() == DroneShow_WaitForStartTime &&
        _manager->use_rtk_landing()) {
        sample_rtk_takeoff(nullptr);
    }
}

/// @brief 判断当前 GPS/EKF 状态是否满足 RTK 采样与修正要求
bool AC_DroneShowManager_LandingMonitor::rtk_position_ok() const
{
    const auto &gps = AP::gps();
    float hacc;

    return
        // 条件 1：主 GPS 必须是 RTK 整数固定解（FIXED），
        // 3D Fix / DGPS / RTK FLOAT 都不满足
        gps.status() == AP_GPS::GPS_OK_FIX_3D_RTK_FIXED &&

        // 条件 2：fix 必须新鲜（SHOW_RTK_MAXAGE，默认 500ms）；
        // 无符号减法在时间戳回绕时也能正确表示"相距多久"
        // ——这就是缺陷 D-06 指出的数据新鲜度校验
        AP_HAL::millis() - gps.last_fix_time_ms() <=
        static_cast<uint32_t>(_manager->_params.rtk_max_age_ms.get()) &&

        // 条件 3：水平精度可用、有效且不超过 SHOW_RTK_HACC（默认 5cm）；
        // is_positive() 排除 0（0 表示"未知"，不能当成完美精度）
        gps.horizontal_accuracy(hacc) && is_positive(hacc) &&
        hacc <= _manager->_params.rtk_max_hacc_m.get() &&

        // 条件 4：EKF 位置估计必须可用（含 failsafe 状态检查）
        _vehicle_state.position_ok;
}

/// @brief 用当前 GPS fix 喂采样窗口；窗口满且稳定时输出平均起飞点
bool AC_DroneShowManager_LandingMonitor::sample_rtk_takeoff(Location *target)
{
    auto &window = _window;

    // 只有已落地才允许采样；离地则之前的样本全部作废
    if (!_vehicle_state.land_complete) {
        window.count = 0;
        return false;
    }

    const auto &gps = AP::gps();
    const uint32_t fix_ms = gps.last_fix_time_ms();

    // RTK 状态不满足、或地面速度超过 SHOW_RTK_SPEED（默认 0.10m/s，
    // 避免移动中记录"起飞点"）时清空窗口，防止保留不稳定样本
    if (!rtk_position_ok() ||
        !(AP::ahrs().groundspeed_vector().length() <= _manager->_params.rtk_max_speed_ms.get())) {
        window.count = 0;
        return false;
    }

    // GPS 实例变了、或距上一个样本超过 SHOW_RTK_MAXAGE（数据断档）
    // 时整体清零，并记录当前接收机编号，防止混用两个接收机
    if (window.receiver != gps.primary_sensor() ||
        fix_ms - window.last_fix_ms >
        static_cast<uint32_t>(_manager->_params.rtk_max_age_ms.get())) {
        window = {};
        window.receiver = gps.primary_sensor();
    }

    // 本函数调用频率（50Hz）远高于 GPS 更新率（5-10Hz），
    // 只有出现新 fix 时才入库，避免同一 fix 被重复计入窗口
    if (window.count == 0 || window.last_fix_ms != fix_ms) {
        Location loc;
        if (!AP::ahrs().get_location(loc)) {
            window = {};
            return false;
        }

        // 保存 AHRS/EKF 融合位置而非 GPS 原始经纬度；
        // RTK 状态已由 rtk_position_ok() 保证
        window.samples[window.next] = loc;

        window.next = (window.next + 1) % window.SIZE;
        if (window.count < window.SIZE) {
            window.count++;
        }
        window.last_fix_ms = fix_ms;
    }

    // 以下情况不能返回最终结果：
    // - target 为 null：调用者只想喂窗口；
    // - 窗口未满 5 个样本；
    // - 当前 AHRS 位置读取失败
    if (target == nullptr || window.count < window.SIZE || !AP::ahrs().get_location(*target)) {
        return false;
    }

    // 在原生坐标单位（1e-7 度）内做一次取整平均；高度保持当前值
    int64_t lat_sum = 0;
    int64_t lng_delta_sum = 0;
    for (const auto &sample : window.samples) {
        // 任意样本相对当前定位的偏差超过 SHOW_RTK_SPREAD（默认 5cm）
        // 说明窗口不稳定，放弃本次结果
        if (target->get_distance(sample) > _manager->_params.rtk_max_spread_m.get()) {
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

/// @brief 起飞开始时采样并保存环形轨迹的降落目标（本架次起飞点）
bool AC_DroneShowManager_LandingMonitor::capture_takeoff_pad(Location &pad)
{
    if (!refresh_vehicle_state()) {
        return false;
    }
    if (!_manager->use_rtk_landing()) {
        return false;
    }
    _takeoff_pad_valid = sample_rtk_takeoff(&_takeoff_pad);
    if (_takeoff_pad_valid) {
        pad = _takeoff_pad;
    }
    return _takeoff_pad_valid;
}

/// @brief 解锁瞬间锁定本架次的 RTL 停机坪
void AC_DroneShowManager_LandingMonitor::lock_rtl_pad()
{
    // 三个条件全部满足才锁定成功：
    // 1. SHOW_OPTIONS bit 5（RTKHomeRTL）开启；
    // 2. AHRS Home 未被显式锁定（GCS 可用命令固定 Home）；
    // 3. 采样窗口已积累 5 个稳定样本并能算出平均点
    _rtl_pad_valid = refresh_vehicle_state() &&
                     _manager->use_rtk_home_rtl() &&
                     !AP::ahrs().home_is_locked() &&
                     sample_rtk_takeoff(&_rtl_pad);

    // 记录样本来源 GPS 实例；降落时会校验主 GPS 是否仍是它
    _rtl_receiver = _window.receiver;

    _phase = _rtl_pad_valid ? Phase::Locked : Phase::Idle;

    if (_rtl_pad_valid) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: RTK pad locked");
    }
}

/// @brief SHOW 模式进入降落阶段：决定是否跟踪本架次起飞点
void AC_DroneShowManager_LandingMonitor::start_show_landing(bool track_takeoff)
{
    _tracking_rtl = false;
    _phase = track_takeoff ? Phase::Align : Phase::Idle;
}

/// @brief RTL 降落开始：仅修正"返回本架次未锁定 Home"的航线
void AC_DroneShowManager_LandingMonitor::start_rtl_landing(const Location &destination)
{
    // 任一条件不满足都不修正（退回标准降落）：
    // - 本架次没有锁定的停机坪；
    // - SHOW_OPTIONS bit 5 未开启；
    // - Home 已被显式锁定（说明操作者指定了固定点）；
    // - 目的地不是 Home（比如返航到 SmartRTL 路径点）；
    // - 目的地与停机坪距离超过 SHOW_RTK_CORRMAX（默认 0.25m）
    if (!_rtl_pad_valid || !_manager->use_rtk_home_rtl() ||
        AP::ahrs().home_is_locked() ||
        !destination.same_latlon_as(AP::ahrs().get_home()) ||
        destination.get_distance(_rtl_pad) > _manager->_params.rtk_max_correction_m.get()) {
        _phase = Phase::Idle;
        return;
    }
    _tracking_rtl = true;
    _phase = Phase::Align;
}

/// @brief RTL 降落中止：停机坪保留，本架次再次 RTL 仍可用
void AC_DroneShowManager_LandingMonitor::cancel_rtl_landing()
{
    _phase = _rtl_pad_valid ? Phase::Locked : Phase::Idle;
    _tracking_rtl = false;
}

/// @brief 判定当前降落是否应使用 RTK 修正目标（模式层唯一读取接口）
bool AC_DroneShowManager_LandingMonitor::get_landing_target(Vector2p &target_ne_m)
{
    if (!refresh_vehicle_state()) {
        return false;
    }
    // 只有 Align / Descend 两个相位才提供目标
    if (_phase != Phase::Align && _phase != Phase::Descend) {
        return false;
    }
    // 接近地面时进入 Final 相位并停止修正
    if (_vehicle_state.land_complete_maybe || _vehicle_state.land_complete) {
        _phase = Phase::Final;
        return false;
    }

    const Location &pad = current_pad();
    const uint8_t receiver = current_receiver();
    // 资格检查：
    // - RTL 跟踪分支：停机坪有效 + RTL 确实在降落子阶段 + 选项开启 +
    //   Home 未锁定 + Home 与停机坪距离在 SHOW_RTK_CORRMAX 内；
    // - 环形轨迹分支：SHOW 模式正处于降落阶段 + 轨迹已被修正为
    //   返回本架次起飞点
    const bool eligible = _tracking_rtl ?
        (_rtl_pad_valid && _vehicle_state.rtl_is_landing && _manager->use_rtk_home_rtl() &&
         !AP::ahrs().home_is_locked() &&
         AP::ahrs().get_home().get_distance(pad) <= _manager->_params.rtk_max_correction_m.get()) :
        (_manager->get_stage_in_drone_show_mode() == DroneShow_Landing &&
         _manager->landing_returns_to_takeoff());

    // 任一门限不满足都进入 Degraded：退回标准降落，只警告一次
    if (!eligible || _vehicle_state.land_repo_active ||
        _vehicle_state.precland_enabled ||
        !_vehicle_state.pos_offset_NED_m.xy().is_zero() ||
        !rtk_position_ok() || AP::gps().primary_sensor() != receiver ||
        !pad.get_vector_xy_from_origin_NE_m(target_ne_m) ||
        !((target_ne_m - _vehicle_state.pos_estimate_NED_m.xy()).tofloat().length() <=
          _manager->_params.rtk_max_correction_m.get())) {
        _phase = Phase::Degraded;
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTK trim off: standard landing");
        return false;
    }
    if (_phase == Phase::Align && _tracking_rtl) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTL: RTK landing target accepted");
    }
    _phase = Phase::Descend;
    return true;
}

/// @brief 落地通知：报告实际落地偏移并清理本架次状态
void AC_DroneShowManager_LandingMonitor::finish_landing()
{
    // 只有 Final / Descend 两个相位说明 RTK 修正真正参与过本次降落
    const bool report = _phase == Phase::Final || _phase == Phase::Descend;
    _phase = Phase::Idle;
    _rtl_pad_valid = false;
    _window.count = 0;
    if (!report) {
        return;
    }
    if (!refresh_vehicle_state()) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTK landing offset unavailable");
        return;
    }
    Location location;
    const uint8_t receiver = current_receiver();
    if (rtk_position_ok() && AP::gps().primary_sensor() == receiver &&
        AP::ahrs().get_location(location)) {
        const Location &pad = current_pad();
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "RTK landing estimated offset %.2f m",
                      (double)pad.get_distance(location));
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "RTK landing offset unavailable");
    }
}

/// @brief SHOW 模式退出：重置修正相位与起飞点，保留 RTL 停机坪
void AC_DroneShowManager_LandingMonitor::reset_on_mode_exit()
{
    _phase = Phase::Idle;
    _takeoff_pad_valid = false;
}

/// @brief 重新进入等待开始时间阶段：清空采样窗口与起飞点
void AC_DroneShowManager_LandingMonitor::reset_for_show_start()
{
    _window = {};
    _takeoff_pad_valid = false;
    _phase = Phase::Idle;
}
