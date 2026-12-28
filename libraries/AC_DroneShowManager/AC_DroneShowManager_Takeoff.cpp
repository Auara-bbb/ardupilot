#include "AC_DroneShowManager.h"

#include <GCS_MAVLink/GCS.h>

bool AC_DroneShowManager::get_global_takeoff_position(Location& loc) const
{
    // This function may be called any time, not only during the show, so we
    // need to take the parameters provided by the user, convert them into a
    // ShowCoordinateSystem object, and then use that to get the GPS coordinates
    sb_vector3_t vec;

    if (!_tentative_show_coordinate_system.is_valid())
    {
        return false;
    }

    vec.x = _takeoff_position_mm.x;
    vec.y = _takeoff_position_mm.y;
    vec.z = _takeoff_position_mm.z;

    _tentative_show_coordinate_system.convert_show_to_global_coordinate(vec, loc);

    return true;
}

float AC_DroneShowManager::get_motor_spool_up_time_sec() const {
    float value = 0.0f;

    if (AP_Param::get("MOT_SPOOL_TIME", value)) {
        if (value >= 0.0f) {
            return value;
        }
    }

    return DEFAULT_MOTOR_SPOOL_UP_TIME_SEC;
}

float AC_DroneShowManager::get_takeoff_speed_m_sec() const {
    float result = _wp_nav ? _wp_nav->get_default_speed_up_ms() : 0;
    if (result <= 0 || !isfinite(result)) {
        /* safety check */
        result = DEFAULT_TAKEOFF_SPEED_METERS_PER_SEC;
    }
    return result;
}

float AC_DroneShowManager::get_time_until_takeoff_sec()
{
    //这个作用是计算距离起飞时间还有多少秒。它首先检查是否已经计算过预计的起飞时间，如果没有，则调用 sb_screenplay_get_time_sec_for_scene_tag_and_warped_time_in_scene 函数来获取预计的起飞时间，并将其存储在 _projected_wall_clock_time_at_takeoff_sec 变量中。如果获取失败，则将其设置为无穷大。最后，它返回距离起飞时间的秒数，即当前时间与预计起飞时间的差值。
    if (isnan(_projected_wall_clock_time_at_takeoff_sec)) {
        //这个应该不会发生，但如果发生了，我们就使用无穷大
        _projected_wall_clock_time_at_takeoff_sec = sb_screenplay_get_time_sec_for_scene_tag_and_warped_time_in_scene(
            &_screenplay, SceneTag_MainShow, _trajectory_stats.takeoff_time_sec
        );
        //
        if (isnan(_projected_wall_clock_time_at_takeoff_sec)) {
            // This should not happen, but if it does, we just use infinity
            _projected_wall_clock_time_at_takeoff_sec = INFINITY;
        }
    }
    //返回距离起飞时间的秒数，即当前时间与预计起飞时间的差值
    return get_time_until_start_sec() + _projected_wall_clock_time_at_takeoff_sec;
}

bool AC_DroneShowManager::is_prepared_to_take_off() const
{
    return (!_preflight_check_failures && _is_gps_time_ok());
}

bool AC_DroneShowManager::notify_takeoff_attempt()
{
    // A modified trajectory still contains the previous flight's landing target.
    if (use_rtk_landing() && _trajectory_modified_for_landing) {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Show: reload before RTK takeoff");
        return false;
    }

    if (!is_prepared_to_take_off())
    {
        return false;
    }

    if (!_copy_show_coordinate_system_from_parameters_to(_show_coordinate_system))
    {
        return false;
    }

    return true;
}

void AC_DroneShowManager::notify_takeoff_started(const Location *rtk_target)
{
    Location takeoff_location;      // 实际起飞位置（用于修正轨迹终点）
    sb_trajectory_t* trajectory;    // 当前主表演场景的轨迹指针
    sb_screenplay_scene_t* scene;   // 剧本中的场景
    sb_time_axis_t* time_axis;      // 场景的时间轴
    sb_vector3_t end;               // 轨迹终点（表演坐标系，单位 mm）
    float land_speed_mm_s;          // 降落速度，mm/s
    size_t i, num_scenes;
    int32_t wall_clock_duration_msec;           // 时间轴映射得到的墙钟时长
    uint32_t wall_clock_duration_msec_unsigned; // 无符号版本，供 set 接口使用
    float offset_m;                 // 修正失败时，实际起飞点与计划起飞点的水平偏差
    sb_error_t retval;

    // 只有当轨迹是“闭合/环形”的（起点终点相同，即原计划原地降落），
    // 并且还没有为降落修改过轨迹时，才需要做这次修正。
    // _trajectory_modified_for_landing 是防重入/防重复修改的标志。
    //
    // 现实中无人机起飞位置和规划位置会有偏差，所以要让终点对齐“实际起飞点”，
    // 而不是“理论起飞点”。这个修正不是关键功能，失败就直接放弃修正并继续。
    if (!_trajectory_is_circular || _trajectory_modified_for_landing) {
        return;
    }

    // 分支一：启用 RTK 降落时，使用 RTK 提供的目标位置作为实际起飞点
    if (use_rtk_landing()) {
        Location planned;
        // 必须满足下面所有条件才使用 RTK 修正：
        // 1. rtk_target 非空；
        // 2. 能拿到全局的规划起飞位置 planned；
        // 3. max_xy_placement_error_m 参数为正（否则不能作为有效阈值）；
        // 4. RTK 目标与规划起飞点的水平距离不超过允许的最大放置误差。
        if (rtk_target == nullptr || !get_global_takeoff_position(planned) ||
            !is_positive(_params.max_xy_placement_error_m.get()) ||
            planned.get_distance(*rtk_target) > _params.max_xy_placement_error_m) {
            // 不满足条件：只发告警，不做修正，继续按原计划执行
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Show: RTK correction skipped, using plan");
            return;
        }
        takeoff_location = *rtk_target;   // 采用 RTK 实际位置
    } else {
        // 分支二：未启用 RTK 时，需要显式开启“圆形轨迹修正降落位置”选项，
        // 且能获取当前飞机位置；否则也不做修正。
        if (!_has_option(DroneShowOption_CorrectLandingPositionForCircularTrajectories) ||
            !get_current_location(takeoff_location)) {
            return;
        }
    }

    // 把全局坐标（经纬度/海拔）转换到表演坐标系（局部笛卡尔坐标，单位 mm）
    _show_coordinate_system.convert_global_to_show_coordinate(takeoff_location, end);

    // 说明：水平方向的修正我们希望发生在降落过程进行到一半时（即起飞高度下降到 50% 时）。
    // takeoff_altitude_cm 单位是 cm，乘以 5 等价于：
    //   cm -> mm 是 ×10，再取一半是 ×0.5，合起来就是 ×5。
    // 因此把轨迹终点抬高“一半起飞高度”，使水平修正点到位于半高处。
    end.z += get_takeoff_altitude_cm() * 5; /* [cm] --> [mm] (一半高度) */

    // 从主表演场景中取出轨迹，稍后用它来修改终点
    trajectory = sb_screenplay_scene_get_trajectory(&_main_show_scene);
    if (trajectory == nullptr) {
        return;
    }

    // 把轨迹终点替换为“在 end 处以指定速度降落”的终点。
    // 参数含义：轨迹指针、统计信息、新终点、水平/垂直终端速度（这里都用降落速度）。
    // 失败常见原因是新终点与现有轨迹的缩放因子（scaling factor）不匹配，会返回 SB_EINVAL。
    land_speed_mm_s = get_landing_speed_m_sec() * 1000.0f;   /* [m/s] -> [mm/s] */
    retval = sb_trajectory_replace_end_to_land_at_with_terminal_velocity(
        trajectory, &_trajectory_stats, end, land_speed_mm_s, land_speed_mm_s
    );
    if (retval != SB_SUCCESS) {
        // 计算新终点与轨迹初始点之间的水平距离（mm -> m），用于日志/告警
        offset_m = hypotf(
            end.x - _trajectory_stats.initial_pos.x,
            end.y - _trajectory_stats.initial_pos.y
        ) / 1000.0f; /* [mm] -> [m] */
        gcs().send_text(
            MAV_SEVERITY_WARNING, "Landing correction failed: error %d, %.2fm",
            static_cast<int>(retval), static_cast<double>(offset_m)
        );
        return;
    }

    // 修改了轨迹之后，如果剧本的最后一个场景正好在播放这条轨迹，
    // 并且该场景标记为“动态时长”（意味着场景时长可以自由调整），
    // 就需要把场景时长重新计算为修改后轨迹完整播放所需的时间。
    num_scenes = sb_screenplay_size(&_screenplay);
    if (num_scenes > 0) {
        i = num_scenes - 1;
        scene = sb_screenplay_get_scene_ptr(&_screenplay, i);
        if (
            scene &&
            sb_screenplay_scene_get_trajectory(scene) == trajectory &&
            sb_screenplay_scene_has_flag(scene, SB_SCREENPLAY_SCENE_FLAG_DYNAMIC_DURATION)
        ) {
            // 时间轴 reverse_map：把“表演时间”转换成播放该场景所需的“墙钟时间”
            time_axis = sb_screenplay_scene_get_time_axis(scene);
            wall_clock_duration_msec = sb_time_axis_reverse_map(time_axis, _trajectory_stats.duration_sec);
            if (wall_clock_duration_msec <= 0) {
                // 理论上不应发生；防御性处理，设为 1ms，避免后续使用非法时长
                wall_clock_duration_msec_unsigned = 1;
            } else {
                wall_clock_duration_msec_unsigned = static_cast<uint32_t>(wall_clock_duration_msec);
            }
            // 将场景时长更新为新计算出的墙钟时长，确保轨迹能完整播放
            sb_screenplay_scene_set_duration_msec(scene, wall_clock_duration_msec_unsigned);
        }
    }

    // 标记已为降落修改过轨迹，避免本函数被重复调用时再次修改
    _trajectory_modified_for_landing = true;
}

bool AC_DroneShowManager::_is_at_takeoff_position_xy(float xy_threshold) const
{
    Location takeoff_loc;

    if (!_tentative_show_coordinate_system.is_valid())
    {
        // User did not set up the takeoff position yet
        return false;
    }

    if (!get_global_takeoff_position(takeoff_loc))
    {
        // Show coordinate system not set up yet
        return false;
    }

    return _is_close_to_position(
        takeoff_loc,
        xy_threshold > 0 ? xy_threshold : _params.max_xy_placement_error_m,
        0
    );
}
