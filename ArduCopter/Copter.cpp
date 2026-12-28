/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 *  ArduCopter (also known as APM, APM:Copter or just Copter)
 *  Wiki:           copter.ardupilot.org
 *  Creator:        Jason Short
 *  Lead Developer: Randy Mackay
 *  Lead Tester:    Marco Robustini
 *  Based on code and ideas from the Arducopter team: Leonard Hall, Andrew Tridgell, Robert Lefebvre, Pat Hickey, Michael Oborne, Jani Hirvinen,
                                                      Olivier Adler, Kevin Hester, Arthur Benemann, Jonathan Challinger, John Arne Birkeland,
                                                      Jean-Louis Naudin, Mike Smith, and more
 *  Thanks to: Chris Anderson, Jordi Munoz, Jason Short, Doug Weibel, Jose Julio
 *
 *  Special Thanks to contributors (in alphabetical order by first name):
 *
 *  Adam M Rivera       :Auto Compass Declination
 *  Amilcar Lucas       :Camera mount library
 *  Andrew Tridgell     :General development, Mavlink Support
 *  Andy Piper          :Harmonic notch, In-flight FFT, Bi-directional DShot, various drivers
 *  Angel Fernandez     :Alpha testing
 *  AndreasAntonopoulous:GeoFence
 *  Arthur Benemann     :DroidPlanner GCS
 *  Benjamin Pelletier  :Libraries
 *  Bill King           :Single Copter
 *  Christof Schmid     :Alpha testing
 *  Craig Elder         :Release Management, Support
 *  Dani Saez           :V Octo Support
 *  Doug Weibel         :DCM, Libraries, Control law advice
 *  Emile Castelnuovo   :VRBrain port, bug fixes
 *  Gregory Fletcher    :Camera mount orientation math
 *  Guntars             :Arming safety suggestion
 *  HappyKillmore       :Mavlink GCS
 *  Hein Hollander      :Octo Support, Heli Testing
 *  Igor van Airde      :Control Law optimization
 *  Jack Dunkle         :Alpha testing
 *  James Goppert       :Mavlink Support
 *  Jani Hiriven        :Testing feedback
 *  Jean-Louis Naudin   :Auto Landing
 *  John Arne Birkeland :PPM Encoder
 *  Jose Julio          :Stabilization Control laws, MPU6k driver
 *  Julien Dubois       :PosHold flight mode
 *  Julian Oes          :Pixhawk
 *  Jonathan Challinger :Inertial Navigation, CompassMot, Spin-When-Armed
 *  Kevin Hester        :Andropilot GCS
 *  Max Levine          :Tri Support, Graphics
 *  Leonard Hall        :Flight Dynamics, Throttle, Loiter and Navigation Controllers
 *  Marco Robustini     :Lead tester
 *  Michael Oborne      :Mission Planner GCS
 *  Mike Smith          :Pixhawk driver, coding support
 *  Olivier Adler       :PPM Encoder, piezo buzzer
 *  Pat Hickey          :Hardware Abstraction Layer (HAL)
 *  Robert Lefebvre     :Heli Support, Copter LEDs
 *  Roberto Navoni      :Library testing, Porting to VRBrain
 *  Sandro Benigno      :Camera support, MinimOSD
 *  Sandro Tognana      :PosHold flight mode
 *  Sebastian Quilter   :SmartRTL
 *  ..and many more.
 *
 *  Code commit statistics can be found here: https://github.com/ArduPilot/ardupilot/graphs/contributors
 *  Wiki: https://copter.ardupilot.org/
 *
 */

#include "Copter.h"
#include <AP_InertialSensor/AP_InertialSensor_rate_config.h>

#define FORCE_VERSION_H_INCLUDE
#include "version.h"
#undef FORCE_VERSION_H_INCLUDE

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

#define SCHED_TASK(func, rate_hz, _max_time_micros, _prio) SCHED_TASK_CLASS(Copter, &copter, func, rate_hz, _max_time_micros, _prio)
#define FAST_TASK(func) FAST_TASK_CLASS(Copter, &copter, func)

/*
  scheduler table - all tasks should be listed here.

  All entries in this table must be ordered by priority.

  This table is interleaved with the table in AP_Vehicle to determine
  the order in which tasks are run.  Convenience methods SCHED_TASK
  and SCHED_TASK_CLASS are provided to build entries in this structure:

SCHED_TASK arguments:
 - name of static function to call
 - rate (in Hertz) at which the function should be called
 - expected time (in MicroSeconds) that the function should take to run
 - priority (0 through 255, lower number meaning higher priority)

SCHED_TASK_CLASS arguments:
 - class name of method to be called
 - instance on which to call the method
 - method to call on that instance
 - rate (in Hertz) at which the method should be called
 - expected time (in MicroSeconds) that the method should take to run
 - priority (0 through 255, lower number meaning higher priority)

 */
const AP_Scheduler::Task Copter::scheduler_tasks[] = {
    // update INS immediately to get current gyro data populated
    FAST_TASK_CLASS(AP_InertialSensor, &copter.ins, update),
    // run low level rate controllers that only require IMU data
    FAST_TASK(run_rate_controller_main),
#if AC_CUSTOMCONTROL_MULTI_ENABLED
    FAST_TASK(run_custom_controller),
#endif
#if FRAME_CONFIG == HELI_FRAME
    FAST_TASK(heli_update_autorotation),
#endif //HELI_FRAME
    // send outputs to the motors library immediately
    FAST_TASK(motors_output_main),
     // run EKF state estimator (expensive)
    FAST_TASK(read_AHRS),
#if FRAME_CONFIG == HELI_FRAME
    FAST_TASK(update_heli_control_dynamics),
#endif //HELI_FRAME
    // Inertial Nav
    FAST_TASK(read_inertia),
    // check if ekf has reset target heading or position
    FAST_TASK(check_ekf_reset),
    // run the attitude controllers
    FAST_TASK(update_flight_mode),
    // update home from EKF if necessary
    FAST_TASK(update_home_from_EKF),
    // check if we've landed or crashed
    FAST_TASK(update_land_and_crash_detectors),
    // surface tracking update
    FAST_TASK(update_rangefinder_terrain_offset),
#if HAL_MOUNT_ENABLED
    // camera mount's fast update
    FAST_TASK_CLASS(AP_Mount, &copter.camera_mount, update_fast),
#endif
#if HAL_LOGGING_ENABLED
    FAST_TASK(Log_Video_Stabilisation),
#endif

    SCHED_TASK(rc_loop,              250,    130,  3),
    SCHED_TASK(throttle_loop,         50,     75,  6),
#if AP_FENCE_ENABLED
    SCHED_TASK(fence_and_show_specific_safety_features_check, 25, 100, 7),
#endif
    SCHED_TASK_CLASS(AP_GPS,               &copter.gps,                 update,          50, 200,   9),
#if AP_OPTICALFLOW_ENABLED
    SCHED_TASK_CLASS(AP_OpticalFlow,          &copter.optflow,             update,         200, 160,  12),
#endif
    SCHED_TASK(update_batt_compass,   10,    120, 15),
    SCHED_TASK_CLASS(RC_Channels, (RC_Channels*)&copter.g2.rc_channels, read_aux_all,    10,  50,  18),
#if TOY_MODE_ENABLED
    SCHED_TASK_CLASS(ToyMode,              &copter.g2.toy_mode,         update,          10,  50,  24),
#endif
    SCHED_TASK(auto_disarm_check,     10,     50,  27),
#if AP_COPTER_AHRS_AUTO_TRIM_ENABLED
    SCHED_TASK_CLASS(RC_Channels_Copter,   &copter.g2.rc_channels,      auto_trim_run,   10,  75,  30),
#endif
#if AP_RANGEFINDER_ENABLED
    SCHED_TASK(read_rangefinder,      20,    100,  33),
#endif
#if HAL_PROXIMITY_ENABLED
    SCHED_TASK_CLASS(AP_Proximity,         &copter.g2.proximity,        update,         200,  50,  36),
#endif
#if AP_BEACON_ENABLED
    SCHED_TASK_CLASS(AP_Beacon,            &copter.g2.beacon,           update,         400,  50,  39),
#endif
    SCHED_TASK(update_altitude,       10,    100,  42),
    SCHED_TASK(run_nav_updates,       50,    100,  45),
    SCHED_TASK(update_throttle_hover,100,     90,  48),
#if MODE_SMARTRTL_ENABLED
    SCHED_TASK_CLASS(ModeSmartRTL,         &copter.mode_smartrtl,       save_position,    3, 100,  51),
#endif
#if HAL_SPRAYER_ENABLED
    SCHED_TASK_CLASS(AC_Sprayer,           &copter.sprayer,               update,         3,  90,  54),
#endif
    SCHED_TASK(three_hz_loop,          3,     75, 57),
#if AP_SERVORELAYEVENTS_ENABLED
    SCHED_TASK_CLASS(AP_ServoRelayEvents,  &copter.ServoRelayEvents,      update_events, 50,  75,  60),
#endif
#if AC_PRECLAND_ENABLED
    SCHED_TASK(update_precland,      400,     50,  69),
#endif
#if FRAME_CONFIG == HELI_FRAME
    SCHED_TASK(check_dynamic_flight,  50,     75,  72),
#endif
#if HAL_LOGGING_ENABLED
    SCHED_TASK(loop_rate_logging, LOOP_RATE,    50,  75),
#endif
    SCHED_TASK(one_hz_loop,            1,    100,  81),
    SCHED_TASK(ekf_check,             10,     75,  84),
    SCHED_TASK(check_vibration,       10,     50,  87),
    SCHED_TASK(gpsglitch_check,       10,     50,  90),
    SCHED_TASK(takeoff_check,         50,     50,  91),
#if AP_LANDINGGEAR_ENABLED
    SCHED_TASK(landinggear_update,    10,     75,  93),
#endif
    SCHED_TASK(standby_update,        100,    75,  96),
    SCHED_TASK(lost_vehicle_check,    10,     50,  99),
    SCHED_TASK_CLASS(GCS,                  (GCS*)&copter._gcs,          update_receive, 400, 180, 102),
    SCHED_TASK_CLASS(GCS,                  (GCS*)&copter._gcs,          update_send,    400, 550, 105),
#if HAL_MOUNT_ENABLED
    SCHED_TASK_CLASS(AP_Mount,             &copter.camera_mount,        update,          50,  75, 108),
#endif
#if AP_CAMERA_ENABLED
    SCHED_TASK_CLASS(AP_Camera,            &copter.camera,              update,          50,  75, 111),
#endif
#if HAL_LOGGING_ENABLED
    SCHED_TASK(ten_hz_logging_loop,   10,    350, 114),
    SCHED_TASK(twentyfive_hz_logging, 25,    110, 117),
    SCHED_TASK_CLASS(AP_Logger,            &copter.logger,              periodic_tasks, 400, 300, 120),
#endif
    SCHED_TASK_CLASS(AP_InertialSensor,    &copter.ins,                 periodic,       400,  50, 123),

#if HAL_LOGGING_ENABLED
    SCHED_TASK_CLASS(AP_Scheduler,         &copter.scheduler,           update_logging, 0.1,  75, 126),
#endif
#if AP_TEMPCALIBRATION_ENABLED
    SCHED_TASK_CLASS(AP_TempCalibration,   &copter.g2.temp_calibration, update,          10, 100, 135),
#endif
#if HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED
    SCHED_TASK(avoidance_adsb_update, 10,    100, 138),
#endif  // HAL_ADSB_ENABLED || AP_ADSB_AVOIDANCE_ENABLED
#if AP_COPTER_ADVANCED_FAILSAFE_ENABLED
    SCHED_TASK(afs_fs_check,          10,    100, 141),
#endif
#if AP_TERRAIN_AVAILABLE
    SCHED_TASK(terrain_update,        10,    100, 144),
#endif
#if AP_WINCH_ENABLED
    SCHED_TASK_CLASS(AP_Winch,             &copter.g2.winch,            update,          50,  50, 150),
#endif
#ifdef USERHOOK_FASTLOOP
    SCHED_TASK(userhook_FastLoop,    100,     75, 153),
#endif
#if MODE_DRONE_SHOW_ENABLED //调度器里面定义了表演管理器以50HZ调度，每20ms运行一次，负责参数、启动时间、准备状态等管理工作
    SCHED_TASK_CLASS(AC_DroneShowManager, (AC_DroneShowManager*)&copter.g2.drone_show_manager, update, 50, 100, 155),
#endif
#ifdef USERHOOK_50HZLOOP
    SCHED_TASK(userhook_50Hz,         50,     75, 156),
#endif
#ifdef USERHOOK_MEDIUMLOOP
    SCHED_TASK(userhook_MediumLoop,   10,     75, 159),
#endif
#ifdef USERHOOK_SLOWLOOP
    SCHED_TASK(userhook_SlowLoop,      3.3,   75, 162),
#endif
#ifdef USERHOOK_SUPERSLOWLOOP
    SCHED_TASK(userhook_SuperSlowLoop, 1,     75, 165),
#endif
#if HAL_BUTTON_ENABLED
    SCHED_TASK_CLASS(AP_Button,            &copter.button,              update,           5, 100, 168),
#endif
#if AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED
    // don't delete this, there is an equivalent (virtual) in AP_Vehicle for the non-rate loop case
    SCHED_TASK(update_dynamic_notch_at_specified_rate_main,                       LOOP_RATE, 200, 215),
#endif
};


void Copter::get_scheduler_tasks(const AP_Scheduler::Task *&tasks,
                                 uint8_t &task_count,
                                 uint32_t &log_bit)
{
    tasks = &scheduler_tasks[0];
    task_count = ARRAY_SIZE(scheduler_tasks);
    log_bit = MASK_LOG_PM;
}

constexpr int8_t Copter::_failsafe_priorities[7];


#if AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED
#if MODE_GUIDED_ENABLED
/**
 * @brief  向 Guided 模式设置目标位置。
 * @param  target_loc 目标位置（包含经纬度、高度和高度坐标系）。
 * @return true 表示当前处于 Guided/Auto-Guided 且目标设置成功；
 *         false 表示当前模式不接受该接口。
 */
bool Copter::set_target_location(const Location& target_loc)
{
    // 只有 Guided 或 Auto-Guided 模式才允许外部设置目标。
    if (!flightmode->in_guided_mode()) {
        return false;
    }
    // 把目标交给 Guided 模式内部处理。
    return mode_guided.set_destination(target_loc);
}

/**
 * @brief  让 Guided 模式开始自动起飞。
 * @param  alt_m 起飞目标高度，单位米。
 * @return true 表示起飞命令已接受；false 表示当前模式不是 Guided 或起飞失败。
 */
bool Copter::start_takeoff(const float alt_m)
{
    // 非 Guided 模式拒绝。
    if (!flightmode->in_guided_mode()) {
        return false;
    }
    // 调用 Guided 的起飞流程；成功后标记 auto_armed，
    // 供降落检测和自动上锁逻辑判断飞行是否已经开始。
    if (mode_guided.do_user_takeoff_start_m(alt_m)) {
        copter.set_auto_armed(true);
        return true;
    }
    return false;
}
#endif //MODE_GUIDED_ENABLED
#endif //AP_SCRIPTING_ENABLED || AP_EXTERNAL_CONTROL_ENABLED

#if AP_SCRIPTING_ENABLED
#if MODE_GUIDED_ENABLED
/**
 * @brief  设置 Guided 模式的 NED 位置目标。
 * @param  target_pos_ned_m 目标位置，NED 坐标，单位米。
 * @param  use_yaw          是否使用偏航目标。
 * @param  yaw_deg          偏航目标角度，单位度。
 * @param  use_yaw_rate     是否使用偏航角速度目标。
 * @param  yaw_rate_degs    偏航角速度，单位度/秒。
 * @param  yaw_relative     偏航角是否相对当前航向。
 * @param  is_terrain_alt   目标高度是否使用地形高度坐标系。
 * @return true 表示目标设置成功；false 表示当前不是 Guided 模式。
 */
bool Copter::set_target_pos_NED(const Vector3f& target_pos_ned_m, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative, bool is_terrain_alt)
{
    // 只允许 Guided / Auto-Guided。
    if (!flightmode->in_guided_mode()) {
        return false;
    }
    // 角度参数在这里从度转换为弧度后交给 Guided。
    return mode_guided.set_pos_NED_m(target_pos_ned_m.topostype(), use_yaw, radians(yaw_deg), use_yaw_rate, radians(yaw_rate_degs), yaw_relative, is_terrain_alt);
}

/**
 * @brief  设置 Guided 模式的 NED 位置 + 速度目标。
 * @param  target_pos_ned_m 目标位置，NED，单位米。
 * @param  target_vel_ned_ms 目标速度，NED，单位米/秒。
 * @return true 表示设置成功；false 表示当前不是 Guided 模式。
 */
bool Copter::set_target_posvel_NED(const Vector3f& target_pos_ned_m, const Vector3f& target_vel_ned_ms)
{
    // 只允许 Guided / Auto-Guided。
    if (!flightmode->in_guided_mode()) {
        return false;
    }
    // 加速度使用零向量。
    return mode_guided.set_pos_vel_accel_NED_m(target_pos_ned_m.topostype(), target_vel_ned_ms, Vector3f());
}

/**
 * @brief  设置 Guided 模式的 NED 位置 + 速度 + 加速度目标。
 * @param  target_pos_ned_m      目标位置，NED，单位米。
 * @param  target_vel_ned_ms     目标速度，NED，单位米/秒。
 * @param  target_accel_ned_mss  目标加速度，NED，单位米/秒^2。
 * @param  use_yaw               是否使用偏航目标。
 * @param  yaw_deg               偏航目标，单位度。
 * @param  use_yaw_rate          是否使用偏航角速度目标。
 * @param  yaw_rate_degs         偏航角速度，单位度/秒。
 * @param  yaw_relative          偏航角是否相对当前航向。
 * @return true 表示设置成功；false 表示当前不是 Guided 模式。
 */
bool Copter::set_target_posvelaccel_NED(const Vector3f& target_pos_ned_m, const Vector3f& target_vel_ned_ms, const Vector3f& target_accel_ned_mss, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool yaw_relative)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }
    // 把目标交给 Guided。
    return mode_guided.set_pos_vel_accel_NED_m(target_pos_ned_m.topostype(), target_vel_ned_ms, target_accel_ned_mss, use_yaw, radians(yaw_deg), use_yaw_rate, radians(yaw_rate_degs), yaw_relative);
}

/**
 * @brief  设置 Guided 模式的 NED 速度目标。
 * @param  target_vel_ned_ms   目标速度，NED，单位米/秒。
 * @param  align_yaw_to_target 是否让机头朝速度方向。
 * @return true 表示设置成功；false 表示当前不是 Guided 模式。
 */
bool Copter::set_target_velocity_NED(const Vector3f& target_vel_ned_ms, bool align_yaw_to_target)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    // 默认不改变偏航。
    float yaw_rads = 0.0f;
    // 如果要求朝速度方向，并且水平速度足够大，
    // 用 atan2(东向速度, 北向速度) 计算航向。
    if (align_yaw_to_target) {
        const float speed_sq = target_vel_ned_ms.xy().length_squared();
        if (copter.position_ok() && (speed_sq > (YAW_LOOK_AHEAD_MIN_SPEED_MS * YAW_LOOK_AHEAD_MIN_SPEED_MS))) {
            yaw_rads = atan2f(target_vel_ned_ms.y, target_vel_ned_ms.x);
        }
    }
    // 速度控制，加速度为零。
    mode_guided.set_vel_accel_NED_m(target_vel_ned_ms, Vector3f(), align_yaw_to_target, yaw_rads);
    return true;
}

/**
 * @brief  设置 Guided 模式的速度 + 加速度目标。
 * @param  target_vel_ned_ms    目标速度，NED，单位米/秒。
 * @param  target_accel_ned_mss 目标加速度，NED，单位米/秒^2。
 * @param  use_yaw              是否使用偏航目标。
 * @param  yaw_deg              偏航目标，单位度。
 * @param  use_yaw_rate         是否使用偏航角速度目标。
 * @param  yaw_rate_degs        偏航角速度，单位度/秒。
 * @param  relative_yaw         偏航是否相对当前航向。
 * @return true 表示设置成功；false 表示当前不是 Guided 模式。
 */
bool Copter::set_target_velaccel_NED(const Vector3f& target_vel_ned_ms, const Vector3f& target_accel_ned_mss, bool use_yaw, float yaw_deg, bool use_yaw_rate, float yaw_rate_degs, bool relative_yaw)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    mode_guided.set_vel_accel_NED_m(target_vel_ned_ms, target_accel_ned_mss, use_yaw, radians(yaw_deg), use_yaw_rate, radians(yaw_rate_degs), relative_yaw);
    return true;
}

/**
 * @brief  设置 Guided 模式的姿态角和爬升率。
 * @param  roll_deg       横滚角，单位度。
 * @param  pitch_deg      俯仰角，单位度。
 * @param  yaw_deg        偏航角，单位度。
 * @param  climb_rate_ms  爬升率，单位米/秒。
 * @param  use_yaw_rate   是否使用偏航角速度；当前实现未使用该参数。
 * @param  yaw_rate_degs  偏航角速度；当前实现未使用该参数。
 * @return true 表示设置成功；false 表示当前不是 Guided 模式。
 *
 * @note   当前实现用四元数设置姿态角，并额外传入零速度；
 *         偏航速率参数保留在接口中，但函数体没有使用。
 */
bool Copter::set_target_angle_and_climbrate(float roll_deg, float pitch_deg, float yaw_deg, float climb_rate_ms, bool use_yaw_rate, float yaw_rate_degs)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    Quaternion q;
    q.from_euler(radians(roll_deg),radians(pitch_deg),radians(yaw_deg));

    // false 表示不使用单独的偏航速率控制。
    mode_guided.set_angle(q, Vector3f{}, climb_rate_ms, false);
    return true;
}

/**
 * @brief  设置 Guided 模式的机体角速度和油门。
 * @param  roll_rate_dps  横滚角速度，单位度/秒。
 * @param  pitch_rate_dps 俯仰角速度，单位度/秒。
 * @param  yaw_rate_dps   偏航角速度，单位度/秒。
 * @param  throttle       油门值。
 * @return true 表示设置成功；false 表示当前不是 Guided 模式。
 *
 * @note   用零四元数表示“不使用姿态角控制，而使用角速度控制”。
 */
bool Copter::set_target_rate_and_throttle(float roll_rate_dps, float pitch_rate_dps, float yaw_rate_dps, float throttle)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    // 零四元数是 Guided 的约定：按角速度而不是姿态角控制。
    Quaternion q;
    q.zero();

    // 把度/秒转换成弧度/秒。
    Vector3f ang_vel_body { roll_rate_dps, pitch_rate_dps, yaw_rate_dps };
    ang_vel_body *= DEG_TO_RAD;

    // Pass to guided mode
    mode_guided.set_angle(q, ang_vel_body, throttle, true);
    return true;
}

/**
 * @brief  同时设置 Guided 模式的姿态角、角速度和油门。
 * @param  roll_deg       横滚角，单位度。
 * @param  pitch_deg      俯仰角，单位度。
 * @param  yaw_deg        偏航角，单位度。
 * @param  roll_rate_degs 横滚角速度，单位度/秒。
 * @param  pitch_rate_degs俯仰角速度，单位度/秒。
 * @param  yaw_rate_degs  偏航角速度，单位度/秒。
 * @param  throttle       油门值。
 * @return true 表示设置成功；false 表示当前不是 Guided 模式。
 */
bool Copter::set_target_angle_and_rate_and_throttle(float roll_deg, float pitch_deg, float yaw_deg, float roll_rate_degs, float pitch_rate_degs, float yaw_rate_degs, float throttle)
{
    // exit if vehicle is not in Guided mode or Auto-Guided mode
    if (!flightmode->in_guided_mode()) {
        return false;
    }

    Quaternion q;
    q.from_euler(radians(roll_deg),radians(pitch_deg),radians(yaw_deg));

    // Convert from degrees per second to radians per second
    Vector3f ang_vel_body_degs { roll_rate_degs, pitch_rate_degs, yaw_rate_degs };
    ang_vel_body_degs *= DEG_TO_RAD;

    // true 表示启用角速度控制。
    mode_guided.set_angle(q, ang_vel_body_degs, throttle, true);
    return true;
}

/**
 * @brief  注册一个自定义 Guided 模式。
 * @param  num        自定义模式号。
 * @param  full_name  完整模式名。
 * @param  short_name 四字符短模式名。
 * @return 注册成功或已存在时返回模式状态指针；冲突或内存不足时返回 nullptr。
 *
 * @note   该函数把名称复制到堆上，因为调用方传入的字符串可能来自临时内存。
 *         注册成功后会通知 GCS 重新查询可用模式。
 */
AP_Vehicle::custom_mode_state* Copter::register_custom_mode(const uint8_t num, const char* full_name, const char* short_name)
{
    const Mode::Number number = (Mode::Number)num;

    // 如果该模式和名称已经注册过，直接返回旧状态，
    // 支持脚本重启后再次注册。
    for (uint8_t i = 0; i < ARRAY_SIZE(mode_guided_custom); i++) {
        if (mode_guided_custom[i] == nullptr) {
            break;
        }
        if ((mode_guided_custom[i]->mode_number() == number) &&
            (strcmp(mode_guided_custom[i]->name(), full_name) == 0) &&
            (strncmp(mode_guided_custom[i]->name4(), short_name, 4) == 0)) {
            return &mode_guided_custom[i]->state;
        }
    }

    // 模式号已被原生模式占用，不能注册。
    if (mode_from_mode_num(number) != nullptr) {
        return nullptr;
    }

    // 找空槽位。
    for (uint8_t i = 0; i < ARRAY_SIZE(mode_guided_custom); i++) {
        if (mode_guided_custom[i] == nullptr) {
            // 复制字符串，避免引用生命周期不确定的调用方内存。
            const char* full_name_copy = strdup(full_name);
            const char* short_name_copy = strndup(short_name, 4);
            if ((full_name_copy != nullptr) && (short_name_copy != nullptr)) {
                mode_guided_custom[i] = NEW_NOTHROW ModeGuidedCustom(number, full_name_copy, short_name_copy);
            }
            // 创建失败，释放刚复制的字符串。
            if (mode_guided_custom[i] == nullptr) {
                // Allocation failure
                free((void*)full_name_copy);
                free((void*)short_name_copy);
                return nullptr;
            }

            // 注册成功，通知 GCS 刷新模式列表。
            gcs().available_modes_changed();

            return &mode_guided_custom[i]->state;
        }
    }

    // 没有空槽位
    return nullptr;
}
#endif // MODE_GUIDED_ENABLED

#if MODE_CIRCLE_ENABLED
/**
 * @brief  读取 Circle 模式当前半径。
 * @param  radius_m 输出：半径，单位米。
 * @return 总是 true。
 */
bool Copter::get_circle_radius(float &radius_m)
{
    radius_m = circle_nav->get_radius_m();
    return true;
}

/**
 * @brief  设置 Circle 模式旋转角速度。
 * @param  rate_degs 角速度，单位度/秒。
 * @return 总是 true。
 */
bool Copter::set_circle_rate(float rate_degs)
{
    circle_nav->set_rate_degs(rate_degs);
    return true;
}
#endif

/**
 * @brief  设置当前飞行模式的期望水平速度。
 * @param  speed_ms 目标速度，单位米/秒。
 * @return 由具体飞行模式返回是否设置成功。
 */
bool Copter::set_desired_speed(float speed_ms)
{
    return flightmode->set_speed_NE_ms(speed_ms);
}

#if MODE_AUTO_ENABLED
/**
 * @brief  判断某个模式是否支持 NAV_SCRIPT_TIME 任务脚本。
 * @param  mode 模式号。
 * @return true 表示该模式支持任务脚本；当前仅 Auto 模式支持。
 */
bool Copter::nav_scripting_enable(uint8_t mode)
{
    return mode == (uint8_t)mode_auto.mode_number();
}

/**
 * @brief  读取当前正在执行的导航任务脚本命令。
 * @param[out] id   命令 ID。
 * @param[out] cmd  命令号。
 * @param[out] arg1 参数 1。
 * @param[out] arg2 参数 2。
 * @param[out] arg3 参数 3。
 * @param[out] arg4 参数 4。
 * @return true 表示当前有可以读取的脚本命令；
 *         false 表示当前不是 Auto 模式或没有活动命令。
 */
bool Copter::nav_script_time(uint16_t &id, uint8_t &cmd, float &arg1, float &arg2, int16_t &arg3, int16_t &arg4)
{
    // 只有 Auto 模式支持任务脚本。
    if (flightmode != &mode_auto) {
        return false;
    }

    return mode_auto.nav_script_time(id, cmd, arg1, arg2, arg3, arg4);
}

/**
 * @brief  通知 Auto 模式：某条任务脚本命令已执行完毕。
 * @param  id 已完成命令的 ID。
 * @return 无。
 */
void Copter::nav_script_time_done(uint16_t id)
{
    // 非 Auto 模式忽略。
    if (flightmode != &mode_auto) {
        return;
    }

    return mode_auto.nav_script_time_done(id);
}
#endif

/**
 * @brief  查询 EKF 是否已触发失效保护。
 * @return true 表示 EKF failsafe 已触发；否则 false。
 *
 * @note   该接口主要供 Lua 脚本使用。
 */
bool Copter::has_ekf_failsafed() const
{
    return failsafe.ekf;
}

/**
 * @brief  获取当前飞行模式的目标位置。
 * @param[out] target_loc 当前模式的目标位置。
 * @return true 表示成功获取；false 表示当前模式没有目标。
 */
bool Copter::get_target_location(Location& target_loc)
{
    return flightmode->get_wp(target_loc);
}

/**
 * @brief  安全地替换 Guided 目标位置。
 * @param  old_loc 调用者认为的旧目标位置。
 * @param  new_loc 新目标位置。
 * @return true 表示旧目标校验通过且新目标设置成功；false 表示目标已变化或高度坐标系不一致。
 *
 * @note   先检查旧目标仍是当前目标，避免脚本或模式切换期间
 *         把别的目标误认为自己要替换的目标。
 */
bool Copter::update_target_location(const Location &old_loc, const Location &new_loc)
{
    /*
      by checking the caller has provided the correct old target
      location we prevent a race condition where the user changes mode
      or commands a different target in the controlling lua script
    */
    Location next_WP_loc;
    flightmode->get_wp(next_WP_loc);
    // 当前目标必须与调用者提供的旧目标一致，且高度坐标系一致
    if (!old_loc.same_loc_as(next_WP_loc) ||
         old_loc.get_alt_frame() != new_loc.get_alt_frame()) {
        return false;
    }

    return set_target_location(new_loc);
}

#endif // AP_SCRIPTING_ENABLED

/**
 * @brief  查询飞行器是否正在降落。
 * @return true 表示当前飞行模式自认为正在降落。
 */
bool Copter::is_landing() const
{
    return flightmode->is_landing();
}

/**
 * @brief  查询飞行器是否正在起飞。
 * @return true 表示当前飞行模式自认为正在起飞。
 */
bool Copter::is_taking_off() const
{
    return flightmode->is_taking_off();
}

/**
 * @brief  查询当前飞行模式是否需要任务。
 * @return true 表示当前模式依赖任务；目前仅 Auto 模式。
 */
bool Copter::current_mode_requires_mission() const
{
#if MODE_AUTO_ENABLED
        return flightmode == &mode_auto;
#else
        return false;
#endif
}

/**
 * @brief  读取遥控器输入和飞行模式开关。
 * @return 无。
 *
 * @note   由调度器以 250 Hz 运行；只采集输入，不解释具体动作。
 */
void Copter::rc_loop()
{
    // Read radio and 3-position switch on radio
    // -----------------------------------------
    read_radio();
    rc().read_mode_switch();
}

/**
 * @brief  50 Hz 运行的后台循环。
 * @return 无。
 *
 * @details
 * 主要工作：
 *  - SHOW 模式下未解锁时采集 RTL 用 RTK 起飞点；
 *  - 更新油门混控；
 *  - 更新 auto_armed；
 *  - 直升机旋翼转速与降落斜盘；
 *  - 地面效应检测；
 *  - EKF 地形高度稳定标志。
 */
void Copter::throttle_loop()
{
#if MODE_DRONE_SHOW_ENABLED
    // 在电机未解锁时，持续采集 RTK 起飞点样本。
    //
    // 前提：编译时启用了 DroneShow 模式，并且 SHOW_OPTIONS 的
    // RTKHomeRTL（bit 5）选项打开；sample_rtl_pad() 内部会检查该选项。
    //
    // 之所以放在这里、且只在未解锁时执行，是因为此时飞机停在地面，
    // 适合用稳定的 RTK 定位结果反复采样，确定“本架次实际起飞点”。
    // 这里只是积累采样窗口（sample_rtk_takeoff 的 target 传 nullptr）；
    // 真正把这个起飞点锁定为 RTL 目标，是在解锁瞬间由 lock_rtl_pad() 完成的。
    if (!motors->armed()) {
        mode_drone_show.sample_rtl_pad();
    }
#endif

    // 更新油门补偿/油门优先级：
    // 低值表示更优先保证油门（总距），高值表示更优先保证姿态控制。
    // 在解锁前后的不同状态（未解锁、已落地、手动油门、自动油门等）下，
    // 会选择不同的优先级；该函数对传统直升机帧不生效。
    update_throttle_mix();

    // 更新 auto_armed 标志。
    // 注意它不是“自动解锁”：解锁后根据油门是否推起等条件，
    // 维护“本次飞行是否已经真正开始”的状态，供降落检测等逻辑使用。
    update_auto_armed();

#if FRAME_CONFIG == HELI_FRAME
    // 仅传统直升机帧需要：
    // 根据当前模式和参数更新旋翼转速目标。
    heli_update_rotor_speed_targets();

    // 更新降落时斜盘的运动（用于总距/周期变距在降落过程中的控制）。
    heli_update_landing_swash();
#endif

    // 地面效应检测与补偿：
    // 根据是否解锁、是否处于起飞/降落阶段、下降速度/水平速度等，
    // 设置 takeoff_expected / touchdown_expected 等状态，
    // 供 EKF 在起飞和接地阶段正确估计高度。
    update_ground_effect_detector();

    // 更新 EKF 的“地形高度稳定”标志。
    // 注意这不是地形跟随功能：它表示在起飞或降落阶段，
    // 允许 EKF 用测距仪稳定原本依赖气压计的高度估计。
    update_ekf_terrain_height_stable();
}

/**
 * @brief  检查普通围栏以及 SHOW 专用的硬围栏和气泡围栏。
 * @return 无。
 *
 * @note   由调度器以 25 Hz 运行。
 *         hard_fence_check() 必须在 fence_check() 之后调用，
 *         因为越界状态先由 fence_check() 更新。
 */
#if AP_FENCE_ENABLED
void Copter::fence_and_show_specific_safety_features_check(void)
{
    // 普通 ArduPilot 围栏。
    fence_check();

#if MODE_DRONE_SHOW_ENABLED
    // SHOW 硬围栏：持续越界时可请求强制上锁。
    hard_fence_check();

    // SHOW 气泡围栏：根据偏离期望轨迹的距离执行配置动作。
    bubble_fence_check();
#endif
}
#endif

/**
 * @brief  读取电池和罗盘数据。
 * @return 无。
 *
 * @note   10 Hz 调用。先读电池，因为罗盘补偿会用到电池电压。
 */
void Copter::update_batt_compass(void)
{
    // read battery before compass because it may be used for motor interference compensation
    battery.read();

    if(AP::compass().available()) {
        // 把当前油门和电池电压交给罗盘，供 CompassMot 补偿使用。
        compass.set_throttle(motors->get_throttle());
        compass.set_voltage(battery.voltage());
        compass.read();
    }
}

#if HAL_LOGGING_ENABLED
/**
 * @brief  按主循环频率记录姿态、角速度、PID 和 IMU 高频日志。
 * @return 无。
 *
 * @note   是否写入由日志位掩码和当前飞行模式决定；
 *         没有独立速率线程时，角速度和 PID 日志在这里写入。
 */
void Copter::loop_rate_logging()
{
   if (should_log(MASK_LOG_ATTITUDE_FAST) && !copter.flightmode->logs_attitude()) {
        Log_Write_Attitude();
        if (!using_rate_thread) {
            Log_Write_Rate();
            Log_Write_PIDS(); // only logs if PIDS bitmask is set
        }
    }
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
    if (should_log(MASK_LOG_FTN_FAST) && !using_rate_thread) {
        AP::ins().write_notch_log_messages();
    }
#endif
    if (should_log(MASK_LOG_IMU_FAST)) {
        AP::ins().Write_IMU();
    }

    motors->Log_Write_SPOL();
}

/**
 * @brief  10 Hz 常规日志。
 * @return 无。
 *
 * @details
 * 记录姿态、EKF 位置、位置控制器、RC 输入输出、振动、
 * 接近传感器、信标、绞盘和云台等日志。
 */
void Copter::ten_hz_logging_loop()
{
    // 始终以 10 Hz 写入 AHRS 姿态和姿态控制器目标姿态。
    ahrs.Write_Attitude(attitude_control->get_att_target_euler_rad() * RAD_TO_DEG);
    // 如果尚未以更高速率记录姿态，这里记录姿态和角速度。
    if (should_log(MASK_LOG_ATTITUDE_MED) && !should_log(MASK_LOG_ATTITUDE_FAST) && !copter.flightmode->logs_attitude()) {
        Log_Write_Attitude();
        if (!using_rate_thread) {
            Log_Write_Rate();
        }
    }
    // 如果未启用高频姿态日志，也记录 PID。
    if (!should_log(MASK_LOG_ATTITUDE_FAST) && !copter.flightmode->logs_attitude()) {
    // log at 10Hz if PIDS bitmask is selected, even if no ATT bitmask is selected; logs at looprate if ATT_FAST and PIDS bitmask set
        if (!using_rate_thread) {
            Log_Write_PIDS();
        }
    }
    // 如果未启用高频姿态日志，在这里记录 EKF 位置。
    if (!should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_EKF_POS();
    }
    // 直升机始终记录电机日志；其他机型按 MOTBATT 日志位记录。
    if ((FRAME_CONFIG == HELI_FRAME) || should_log(MASK_LOG_MOTBATT)) {
        // always write motors log if we are a heli
        motors->Log_Write();
    }
    // RC 输入日志和 RSSI。
    if (should_log(MASK_LOG_RCIN)) {
        logger.Write_RCIN();
#if AP_RSSI_ENABLED
        if (rssi.enabled()) {
            logger.Write_RSSI();
        }
#endif
    }
    // RC 输出日志。
    if (should_log(MASK_LOG_RCOUT)) {
        logger.Write_RCOUT();
    }
     // 需要位置估计的模式或非手动油门模式记录位置控制器日志。
    if (should_log(MASK_LOG_NTUN) && (flightmode->requires_position() || landing_with_GPS() || !flightmode->has_manual_throttle())) {
        pos_control->write_log();
    }
    // 任意 IMU 日志位启用时记录振动。
    if (should_log(MASK_LOG_IMU) || should_log(MASK_LOG_IMU_FAST) || should_log(MASK_LOG_IMU_RAW)) {
        AP::ins().Write_Vibration();
    }
    // 控制调参日志位启用时记录接近传感器和信标。
    if (should_log(MASK_LOG_CTUN)) {
#if HAL_PROXIMITY_ENABLED
        g2.proximity.log();  // Write proximity sensor distances
#endif
#if AP_BEACON_ENABLED
        g2.beacon.log();
#endif
    }
#if AP_WINCH_ENABLED
    if (should_log(MASK_LOG_ANY)) {
        g2.winch.write_log();
    }
#endif
#if HAL_MOUNT_ENABLED
    if (should_log(MASK_LOG_CAMERA)) {
        camera_mount.write_log();
    }
#endif
}

/**
 * @brief  25 Hz 日志：EKF、IMU、陀螺 FFT 和 SHOW 状态。
 * @return 无。
 */
void Copter::twentyfive_hz_logging()
{
    if (should_log(MASK_LOG_ATTITUDE_FAST)) {
        Log_Write_EKF_POS();
    }

    if (should_log(MASK_LOG_IMU) && !(should_log(MASK_LOG_IMU_FAST))) {
        AP::ins().Write_IMU();
    }

#if HAL_GYROFFT_ENABLED
    if (should_log(MASK_LOG_FTN_FAST)) {
        gyro_fft.write_log_messages();
    }
#endif

#if MODE_DRONE_SHOW_ENABLED
    // 记录当前 SHOW 阶段、授权、进度、轨迹和预检状态。
    g2.drone_show_manager.write_show_status_log_message();
#endif
}
#endif  // HAL_LOGGING_ENABLED

/**
 * @brief  3 Hz 慢速循环。
 * @return 无。
 *
 * @details
 * 检查 GCS 连接、地形数据、Dead Reckoning 失效保护，
 * 处理发射机调参，以及低空避障使能判断。
 */
void Copter::three_hz_loop()
{
    // GCS 失联保护。
    failsafe_gcs_check();

    // 地形数据丢失保护。
    failsafe_terrain_check();

    // Dead Reckoning 失效保护。
    failsafe_deadreckon_check();

#if AP_RC_TRANSMITTER_TUNING_ENABLED
    // 发射机上进行参数调参。
    tuning();
#endif  // AP_RC_TRANSMITTER_TUNING_ENABLED

    // 根据高度决定是否启用低空避障。
    low_alt_avoidance();
}

/**
 * @brief  把 Copter 的 AP 状态布尔量压缩成 32 位位图。
 * @return 位图：第 i 位对应 copter.ap 结构体中的第 i 个布尔量。
 *
 * @note   主要用于日志记录，用一个整数代替一组全局布尔状态。
 */
uint32_t Copter::ap_value() const
{
    uint32_t ret = 0;

    const bool *b = (const bool *)&ap;
    for (uint8_t i=0; i<sizeof(ap); i++) {
        if (b[i]) {
            ret |= 1U<<i;
        }
    }

    return ret;
}

/**
 * @brief  1 Hz 后台循环。
 * @return 无。
 *
 * @details
 * 记录 AP 状态位和围栏状态；未解锁时重新配置电机框架和油门范围；
 * 启用辅助舵机；记录地形；更新飞行标志、陷波采样率；
 * 必要时创建独立速率线程。
 */
void Copter::one_hz_loop()
{
#if HAL_LOGGING_ENABLED
    // 记录 Copter 的 AP 状态位图。
    if (should_log(MASK_LOG_ANY)) {
        Log_Write_Data(LogDataID::AP_STATE, ap_value());
    }
#endif
    // 只有未解锁时才允许更改电机框架/油门范围。
    if (!motors->armed()) {
        update_using_interlock();

        // check the user hasn't updated the frame class or type
        motors->set_frame_class_and_type((AP_Motors::motor_frame_class)g2.frame_class.get(), (AP_Motors::motor_frame_type)g.frame_type.get());

#if FRAME_CONFIG != HELI_FRAME
        // set all throttle channel settings
        motors->update_throttle_range();
#endif
    }

   // 更新辅助功能分配并使能辅助舵机。
    AP::srv().enable_aux_servos();

#if HAL_LOGGING_ENABLED
    // log terrain data
    terrain_logging();
#endif

#if MODE_DRONE_SHOW_ENABLED
    // 记录围栏状态，每秒一条。
    g2.drone_show_manager.write_fence_status_log_message();
#endif

#if HAL_ADSB_ENABLED
    adsb.set_is_flying(!ap.land_complete);
#endif

    AP_Notify::flags.flying = !ap.land_complete;

    // 用平均主循环频率更新姿态控制器的陷波采样率。
    if (!using_rate_thread) {
        attitude_control->set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
    }
    pos_control->D_get_accel_pid().set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
#if AC_CUSTOMCONTROL_MULTI_ENABLED
    custom_control.set_notch_sample_rate(AP::scheduler().get_filtered_loop_rate_hz());
#endif

#if AP_INERTIALSENSOR_FAST_SAMPLE_WINDOW_ENABLED
    // 如果需要高速率姿态控制，创建独立速率线程。
    if (!started_rate_thread && get_fast_rate_type() != FastRateType::FAST_RATE_DISABLED) {
        if (hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&Copter::rate_controller_thread, void),
                                         "rate",
                                         1536, AP_HAL::Scheduler::PRIORITY_RCOUT, 1)) {
            started_rate_thread = true;
        } else {
            AP_BoardConfig::allocation_error("rate thread");
        }
    }
#endif
}

/**
 * @brief  初始化 Simple / Super Simple 模式的航向基准。
 * @return 无。
 *
 * @note   保存当前 cos/sin 航向，并把 Super Simple 初始化为
 *         与 Simple 航向相差 180°，即初始指向 Home 方向。
 */
void Copter::init_simple_bearing()
{
    // capture current cos_yaw and sin_yaw values
    simple_cos_yaw = ahrs.cos_yaw();
    simple_sin_yaw = ahrs.sin_yaw();

    // initialise super simple heading (i.e. heading towards home) to be 180 deg from simple mode heading
    super_simple_last_bearing_rad = wrap_2PI(ahrs.get_yaw_rad() + radians(180.0));
    super_simple_cos_yaw = simple_cos_yaw;
    super_simple_sin_yaw = simple_sin_yaw;

#if HAL_LOGGING_ENABLED
    // log the simple bearing
    if (should_log(MASK_LOG_ANY)) {
        Log_Write_Data(LogDataID::INIT_SIMPLE_BEARING, ahrs.yaw_sensor);
    }
#endif
}

/**
 * @brief  根据 Home 方向更新 Super Simple 模式的航向基准。
 * @param  force_update 是否跳过模式、距离和角度变化过滤，强制更新。
 * @return 无。
 *
 * @details
 * 非强制更新时，只有 SUPERSIMPLE 模式且距离 Home 足够远才更新；
 * 并且 Home 方向变化超过 5° 才真正更新，避免频繁抖动。
 */
void Copter::update_super_simple_bearing(bool force_update)
{
    if (!force_update) {
        if (simple_mode != SimpleMode::SUPERSIMPLE) {
            return;
        }
        if (home_distance_m() < SUPER_SIMPLE_RADIUS_M) {
            return;
        }
    }

    const float bearing_rad = home_bearing_rad();

    // check the bearing to home has changed by at least 5 degrees
    // todo: consider updating this continuously
    if (fabsf(wrap_PI(super_simple_last_bearing_rad - bearing_rad)) < radians(5.0)) {
        return;
    }

    super_simple_last_bearing_rad = bearing_rad;
    const float angle_rad = super_simple_last_bearing_rad + radians(180.0);
    super_simple_cos_yaw = cosf(angle_rad);
    super_simple_sin_yaw = sinf(angle_rad);
}

/**
 * @brief  更新 AHRS 姿态/位置估计。
 * @return 无。
 *
 * @note   该函数在主循环的 FAST_TASK 中运行。
 *         INS 已在更早的任务里更新，因此向 AHRS 传 true，
 *         要求跳过重复的 INS 更新。
 */
void Copter::read_AHRS(void)
{
    // we tell AHRS to skip INS update as we have already done it in FAST_TASK.
    ahrs.update(true);
}

/**
 * @brief  读取气压计并记录控制调参及 IMU/陀螺日志。
 * @return 无。
 *
 * @note   由调度器以 10 Hz 运行。
 */
void Copter::update_altitude()
{
    // read in baro altitude
    read_barometer();

#if HAL_LOGGING_ENABLED
    if (should_log(MASK_LOG_CTUN)) {
        Log_Write_Control_Tuning();
        if (!should_log(MASK_LOG_FTN_FAST)) {
#if AP_INERTIALSENSOR_HARMONICNOTCH_ENABLED
            AP::ins().write_notch_log_messages();
#endif
#if HAL_GYROFFT_ENABLED
            gyro_fft.write_log_messages();
#endif
        }
    }
#endif
}

/**
 * @brief  获取当前模式到当前航点的水平距离。
 * @param[out] distance 距离，单位米。
 * @return 总是 true。
 */
bool Copter::get_wp_distance_m(float &distance) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    distance = flightmode->wp_distance_m();
    return true;
}

/**
 * @brief  获取当前模式到当前航点的方位角。
 * @param[out] bearing 方位角，单位度。
 * @return 总是 true。
 */
bool Copter::get_wp_bearing_deg(float &bearing) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    bearing = flightmode->wp_bearing_deg();
    return true;
}

/**
 * @brief  获取当前模式相对航线的横向偏差。
 * @param[out] xtrack_error 横向偏差，单位米。
 * @return 总是 true。
 *
 * @note   飞行模式返回的单位是厘米，这里转换成米。
 */
bool Copter::get_wp_crosstrack_error_m(float &xtrack_error) const
{
    // see GCS_MAVLINK_Copter::send_nav_controller_output()
    xtrack_error = flightmode->crosstrack_error_m() * 0.01;
    return true;
}

/**
 * @brief  获取目标地球坐标系角速度，供云台等模块使用。
 * @param[out] rate_ef_targets_rads 地球坐标系目标角速度，单位弧度/秒。
 * @return 总是 true。
 *
 * @note   已落地时返回零向量，避免地面状态给云台错误的姿态速率目标。
 */
bool Copter::get_rate_ef_targets(Vector3f& rate_ef_targets_rads) const
{
    // always returns zero vector if landed or disarmed
    if (copter.ap.land_complete) {
        rate_ef_targets_rads.zero();
    } else {
        rate_ef_targets_rads = attitude_control->get_rate_ef_target_rads();
    }
    return true;
}

/**
 * @brief  构造 Copter 主对象。
 * @return 无（构造函数）。
 *
 * @details
 * 初始化飞行模式表指针、位置/速度方差滤波器、默认飞行模式、
 * Simple/Super Simple 航向、降落检测滤波器、RC 油门滤波器和参数加载器。
 * 真正的硬件/模式初始化在后续 init 流程中完成。
 */
Copter::Copter(void)
    :
    flight_modes(&g.flight_mode1),
    pos_variance_filt(FS_EKF_FILT_DEFAULT),
    vel_variance_filt(FS_EKF_FILT_DEFAULT),
    flightmode(&mode_stabilize),
    simple_cos_yaw(1.0f),
    super_simple_cos_yaw(1.0),
    land_accel_ef_filter(LAND_DETECTOR_ACCEL_LPF_CUTOFF),
    rc_throttle_control_in_filter(1.0f),
    param_loader(var_info)
{
}
// 全局 Copter 实例，供 HAL 主入口和所有模块使用。
Copter copter;
AP_Vehicle& vehicle = copter;

// ArduPilot 主入口，启动 HAL 和主循环。
AP_HAL_MAIN_CALLBACKS(&copter);
