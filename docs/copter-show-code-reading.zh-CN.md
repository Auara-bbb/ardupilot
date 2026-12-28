# Copter.cpp 阅读注释（结合 SHOW / RTK 降落）

本文针对 `ArduCopter/Copter.cpp`，重点说明它在整个 Copter 中的角色、每个函数做什么，以及 SHOW 模式下真正重要的几处代码。

说明：

- `Copter.cpp` 是 Copter 主类的**装配、调度和公共接口**，不是降落算法文件。
- SHOW 状态机在 `ArduCopter/mode_drone_show.cpp`，轨迹、授权、时间和落点管理在 `libraries/AC_DroneShowManager/`。
- 本文件大多数函数是 ArduPilot 原生代码。为了不在上游核心代码中堆积学习注释，这里采用**独立阅读文档**；需要看 SHOW 相关代码时，直接对照本文的行号。
- 建议不要给整个 `Copter.cpp` 每个函数、每一行都加中文注释：会和上游代码冲突，也会让真正需要关注的 SHOW 入口被淹没。

## 1. 先看执行顺序

`Copter.cpp` 里最重要的是两样东西：

1. `scheduler_tasks[]`：所有周期任务及频率、优先级。
2. `Copter::get_scheduler_tasks()`：把这张任务表交给 ArduPilot 通用调度器。

SHOW 模式不是在单独的线程中运行的，它借用 Copter 的主调度：

```text
AP_HAL 主循环
  └─ scheduler
       ├─ 每次快循环：update_flight_mode()
       │                 └─ ModeDroneShow::run()
       │                      ├─ initialization_run / wait_for_start_time_run / ...
       │                      └─ performing_run → 下发 Guided 目标
       ├─ 50 Hz：Copter::throttle_loop()
       │           └─ 未解锁时采样 RTK RTL 起飞点
       ├─ 50 Hz：AC_DroneShowManager::update()
       │           ├─ 参数变化检查
       │           ├─ 预检
       │           ├─ 事件
       │           └─ 灯光
       ├─ 25 Hz：fence_and_show_specific_safety_features_check()
       ├─ 25 Hz：twentyfive_hz_logging() → SHOW 状态日志
       └─ 1 Hz：one_hz_loop() → 围栏状态日志
```

### 与 SHOW 直接相关的五处

| 位置 | 代码 | 作用 |
|---|---|---|
| [scheduler_tasks, L246](../ArduCopter/Copter.cpp#L246-L247) | 调度 AC_DroneShowManager 的 `update` | 让管理器每 20 ms 运行一次，更新参数、预检、事件、灯光 |
| [throttle_loop, L603](../ArduCopter/Copter.cpp#L603-L616) | 未解锁时调用 `sample_rtl_pad()` | 为 `SHOW_OPTIONS` bit 5 的 RTL RTK 修正采样起飞点 |
| [fence 检查, L652](../ArduCopter/Copter.cpp#L652-L667) | `fence_check()`、`hard_fence_check()`、`bubble_fence_check()` | 普通围栏 + SHOW 专用的硬围栏/气泡围栏 |
| [25 Hz 日志, L789](../ArduCopter/Copter.cpp#L789-L792) | `write_show_status_log_message()` | 每 25 Hz 记录 SHOW 状态到日志 |
| [1 Hz 日志, L863](../ArduCopter/Copter.cpp#L863-L866) | `write_fence_status_log_message()` | 每 1 Hz 记录围栏状态 |

SHOW 的起飞、授权、轨迹执行、RTK 落点判定都不在 `Copter.cpp`，需要继续看：

- `ArduCopter/mode_drone_show.cpp`
- `libraries/AC_DroneShowManager/`
- `ArduCopter/mode.cpp` 的 `land_run_horizontal_control()`（RTK 水平落点注入）
- `ArduCopter/land_detector.cpp` 的 `finish_rtk_landing()` 调用（落地后统计）

## 2. 调度表和执行机制

### `scheduler_tasks[]`

**作用**：列出 Copter 需要周期性运行的全部任务。

每个条目的含义：

```text
SCHED_TASK(函数名, 运行频率 Hz, 预估最大耗时 us, 优先级)
SCHED_TASK_CLASS(类名, 对象, 方法名, 频率, 耗时, 优先级)
FAST_TASK(函数名)        // 每个主循环都执行
```

规则：

- `FAST_TASK` 与主控制回路同频，用来更新传感器、姿态控制器、姿态估计、飞行模式和降落检测。
- `SCHED_TASK` 按给定频率运行。
- 表项按优先级排列，数字越小越先执行。
- SHOW 管理器以 50 Hz、优先级 155 运行，说明它是后台管理任务，不是最高优先级的姿态控制任务。

与 SHOW / 降落最相关的表项：

```cpp
    // 每次主循环：执行当前飞行模式
    FAST_TASK(update_flight_mode);

    // 每次主循环：更新 Home（EKF 必要时）
    FAST_TASK(update_home_from_EKF);

    // 每次主循环：落地/碰撞检测
    FAST_TASK(update_land_and_crash_detectors);

    // 50 Hz：未解锁时采样 RTK RTL pad；同时更新油门混控等
    SCHED_TASK(throttle_loop, 50, 75, 6);

    // 25 Hz：普通围栏 + hard fence + bubble fence
    SCHED_TASK(fence_and_show_specific_safety_features_check, 25, 100, 7);

    // 50 Hz：SHOW 管理器的周期任务
    SCHED_TASK_CLASS(AC_DroneShowManager,
                     (AC_DroneShowManager*)&copter.g2.drone_show_manager,
                     update, 50, 100, 155);
```

### `Copter::get_scheduler_tasks()`

**作用**：把 `scheduler_tasks` 数组交给通用框架，并把日志位掩码设置为 `MASK_LOG_PM`。

它不执行具体任务，只负责向调度系统报告“Copter 有哪些任务”。

## 3. 关键代码逐段注释

### 3.1 SHOW 管理器的 50 Hz 任务

```cpp
#if MODE_DRONE_SHOW_ENABLED
    // AC_DroneShowManager::update() 以 50 Hz 运行。
    // 它负责：
    // 1. 检查参数变化（授权、时间、原点、朝向、控制频率等）
    // 2. 更新预检结果
    // 3. 触发 SHOW 事件（包括 Pyro 和灯光事件）
    // 4. 更新灯光和状态日志
    // 优先级 155 表示它低于姿态/位置控制任务。
    SCHED_TASK_CLASS(AC_DroneShowManager,
                     (AC_DroneShowManager*)&copter.g2.drone_show_manager,
                     update, 50, 100, 155);
#endif
```

注意：管理器 50 Hz 更新并不等于轨迹控制 50 Hz。表演目标默认按 `SHOW_CTRL_RATE=10 Hz` 下发，`ModeDroneShow` 自己运行在 400 Hz 主循环中，但只在控制周期到达时查询轨迹目标。

### 3.2 `throttle_loop()` 中的 RTK 采样

`throttle_loop()` 每 50 Hz 运行，原本负责：

- 更新油门混控；
- 更新 `auto_armed` 状态；
- 直升机旋翼转速和斜盘；
- 地面效应检测；
- EKF 地形高度稳定标志。

SHOW 相关部分在函数开头：

```cpp
#if MODE_DRONE_SHOW_ENABLED
    // 仅在电机未解锁时采样。

    // 为什么必须未解锁？
    // 这时飞机仍在地面，位置稳定，适合把 RTK 位置当作“真实起飞点”。
    // 一旦解锁，说明飞行开始，采样窗口会被清空，不再更新。
    //
    // 这里只调用 sample_rtl_pad()，它内部会：
    // - 检查 SHOW_OPTIONS bit 5（RTKHomeRTL）是否打开；
    // - 调用 sample_rtk_takeoff(nullptr)，只积累样本，不返回最终点；
    // - 需要 5 个稳定样本，样本偏差不超过 5 cm，地面速度不超过 0.1 m/s。
    //
    // 注意：这里只是在“积累窗口”。
    // 真正锁定 RTL 降落点是在解锁瞬间的 lock_rtl_pad()，
    // 由 AP_Arming_Copter.cpp 在解锁流程中调用。
    if (!motors->armed()) {
        mode_drone_show.sample_rtl_pad();
    }
#endif
```

RTK 采样不是 SHOW 模式专属：即使飞机在 `GUIDED` 模式下解锁、随后执行 `mode rtl`，只要 `SHOW_OPTIONS` bit 5 打开，这条路径也会工作。

### 3.3 围栏检查

```cpp
void Copter::fence_and_show_specific_safety_features_check(void)
{
    // 1. 普通 ArduPilot 围栏
    fence_check();

#if MODE_DRONE_SHOW_ENABLED
    // 2. SHOW 硬围栏：持续越界达到条件时强制上锁
    //    必须放在 fence_check() 之后，因为需要先更新 breach 状态。
    hard_fence_check();

    // 3. SHOW 气泡围栏：根据离期望轨迹的距离触发
    //    REPORT_ONLY / FLASH_LIGHTS / RTL / LAND / DISARM 等动作。
    bubble_fence_check();
#endif
}
```

### 3.4 日志

`twentyfive_hz_logging()` 中的：

```cpp
#if MODE_DRONE_SHOW_ENABLED
    // 每 25 Hz 写一条 SHOW 状态日志，便于回放时查看
    // 当前阶段、授权、轨迹、预检、目标高度等信息。
    g2.drone_show_manager.write_show_status_log_message();
#endif
```

`one_hz_loop()` 中的：

```cpp
#if MODE_DRONE_SHOW_ENABLED
    // 每 1 Hz 写围栏状态到日志，记录围栏是否越界、当前围栏状态。
    g2.drone_show_manager.write_fence_status_log_message();
#endif
```

## 4. Copter.cpp 全部函数速查

### 调度和模式入口

| 函数 | 作用 |
|---|---|
| `Copter::get_scheduler_tasks()` | 返回调度任务表、任务数量和日志位掩码 |
| `Copter::update_flight_mode()`（定义在 `mode.cpp`） | 执行当前飞行模式；SHOW 模式的 `run()` 从它进入 |
| `Copter::rc_loop()` | 250 Hz 读取遥控器输入和飞行模式开关 |
| `Copter::throttle_loop()` | 50 Hz 更新油门相关状态；未解锁时进行 SHOW RTK RTL 采样 |
| `Copter::fence_and_show_specific_safety_features_check()` | 25 Hz 检查普通围栏、SHOW 硬围栏和气泡围栏 |
| `Copter::is_landing()` / `Copter::is_taking_off()` | 把当前模式的降落/起飞状态提供给外部模块 |
| `Copter::current_mode_requires_mission()` | 判断当前模式是否依赖任务（仅 Auto） |

### 脚本/外部控制接口

这些函数主要给 Lua 脚本或外部控制使用，只有 Guided 模式或相应模式才会接受。

| 函数 | 作用 |
|---|---|
| `set_target_location()` | 给 Guided 设置目标经纬度 |
| `start_takeoff()` | 让 Guided 开始起飞，并标记 auto_armed |
| `set_target_pos_NED()` | 设置 NED 位置目标，可带偏航 |
| `set_target_posvel_NED()` | 设置 NED 位置 + 速度目标 |
| `set_target_posvelaccel_NED()` | 设置 NED 位置 + 速度 + 加速度目标 |
| `set_target_velocity_NED()` | 设置 NED 速度目标，可选择让机头朝向速度方向 |
| `set_target_velaccel_NED()` | 设置速度 + 加速度目标 |
| `set_target_angle_and_climbrate()` | 设置姿态角和爬升率 |
| `set_target_rate_and_throttle()` | 设置角速度和油门 |
| `set_target_angle_and_rate_and_throttle()` | 设置姿态角、角速度和油门 |
| `register_custom_mode()` | 注册一个自定义 Guided 模式 |
| `get_circle_radius()` / `set_circle_rate()` | Circle 模式的半径和角速度接口 |
| `set_desired_speed()` | 设置当前模式的水平速度 |
| `nav_scripting_enable()` | 判断当前模式是否支持任务脚本 |
| `nav_script_time()` | 读取当前任务脚本命令及参数 |
| `nav_script_time_done()` | 告诉飞控某个任务脚本命令完成 |
| `has_ekf_failsafed()` | 提供给 Lua 检查 EKF 是否已触发失效保护 |
| `get_target_location()` | 获取当前模式的目标位置 |
| `update_target_location()` | 在校验旧目标一致后更新目标，避免并发切换造成错目标 |

### 日志和后台任务

| 函数 | 作用 |
|---|---|
| `loop_rate_logging()` | 主循环频率的高频姿态/IMU 日志 |
| `ten_hz_logging_loop()` | 10 Hz 常规日志：姿态、EKF、位置控制器、振动等 |
| `twentyfive_hz_logging()` | 25 Hz 日志，包括 SHOW 状态 |
| `one_hz_loop()` | 1 Hz 杂物：日志、电机框架、辅助舵机、围栏状态、飞行标志等 |
| `three_hz_loop()` | 3 Hz 失效保护检查：GCS、地形、Dead Reckoning，以及低空避障 |
| `update_batt_compass()` | 10 Hz 读取电池和罗盘 |
| `ap_value()` | 把 `copter.ap` 中的布尔状态压缩成 32 位掩码，便于日志 |
| `update_altitude()` | 10 Hz 读取气压计并记录控制调参日志 |
| `read_AHRS()` | 每个快循环更新 AHRS（姿态/位置估计） |

### 简单航向辅助

| 函数 | 作用 |
|---|---|
| `init_simple_bearing()` | 初始化 Simple / Super Simple 模式使用的航向基准 |
| `update_super_simple_bearing()` | 当 Home 方向变化超过一定角度时更新 Super Simple 航向 |

### 导航状态查询

这些函数让 GCS/日志/上层代码读取当前模式的导航结果。

| 函数 | 作用 |
|---|---|
| `get_wp_distance_m()` | 到当前航点的距离 |
| `get_wp_bearing_deg()` | 到当前航点的方位角 |
| `get_wp_crosstrack_error_m()` | 当前航点横向偏差 |
| `get_rate_ef_targets()` | 返回给云台等使用的地球坐标系角速度目标，落地时返回零 |

### 构造和程序入口

| 符号 | 作用 |
|---|---|
| `Copter::Copter()` | 构造函数：初始化飞行模式指针、位置/速度滤波器、简单航向、降落检测滤波器、参数加载器 |
| `Copter copter;` | 全局 Copter 实例 |
| `AP_HAL_MAIN_CALLBACKS(&copter)` | ArduPilot 启动入口，开始 HAL 与主循环 |

## 5. 推荐阅读顺序

如果目标是理解 SHOW 和降落，而不是通读整个 Copter：

1. 本文第 1 节的调度→SHOW 入口；
2. `mode.cpp` 的 `update_flight_mode()`；
3. `mode_drone_show.cpp` 的 `run()` 和各个 `*_start/*_run`；
4. `mode.cpp` 的 `land_run_horizontal_control()`，看 RTK 目标如何进入位置控制器；
5. `mode_drone_show.cpp` 的 `get_rtk_landing_target()`；
6. `AC_DroneShowManager` 的加载、授权、排期和轨迹；
7. 最后再回来看 `Copter.cpp` 的调度和日志。

## 6. 为什么没有把所有函数逐行加注释到 Copter.cpp

- `Copter.cpp` 是上游核心文件，包含很多长期稳定的原生逻辑；
- 大量中文学习注释会把真正的 SHOW 修改点淹没；
- 上游升级时容易产生合并冲突；
- 代码注释应该解释“为什么”，而不是逐行复述“做了什么”。

因此本文档用于学习理解；真正的代码维护仍应以 SHOW 相关函数和改动点为主。
