#pragma once

#include <cstdint>

/// @file   DroneShow_Enums.h
/// @brief  无人机表演状态管理库使用的枚举定义

/// @brief  无人机表演模式阶段
enum DroneShowModeStage {
    /// 未处于表演模式。
    DroneShow_Off,
    /// 已进入表演模式，正在初始化。
    DroneShow_Init,
    /// 等待计划的开演时间，并执行起飞前检查。
    DroneShow_WaitForStartTime,
    /// 执行自动起飞。
    DroneShow_Takeoff,
    /// 执行表演轨迹和事件。
    DroneShow_Performing,
    /// 表演结束后或异常终止后返航。
    DroneShow_RTL,
    /// 空中加入表演后或表演结束后保持悬停。
    DroneShow_Loiter,
    /// 表演结束后降落。
    DroneShow_Landing,
    /// 表演结束后已成功降落。
    DroneShow_Landed,
    /// 表演启动失败或无法继续，飞行器保持上锁。
    DroneShow_Error,
    /// 在地面测试表演灯光程序，不启动电机。
    DroneShow_TestingLights,
};

/// @brief  控制模式位图中的标志
enum DroneShowControlModeFlag {
    /// 将期望速度输入位置控制器。
    DroneShowControl_VelocityControlEnabled = 1,
    /// 已废弃，加速度控制不再实现。
    DroneShowControl_AccelerationControlEnabledNotImplementedAnyMore = 2,
};

/// @brief  开演授权范围
enum DroneShowAuthorization : int8_t {
    /// 未授权开始表演。
    DroneShowAuthorization_Revoked = 0,

    /// 正式演出模式授权（启用全部安全功能）。
    DroneShowAuthorization_Granted_Live = 1,

    /// 排练模式授权（气泡围栏动作强制设为仅报告）。
    DroneShowAuthorization_Granted_Rehearsal = 2,

    /// 仅灯光授权，不允许起飞。
    DroneShowAuthorization_Granted_Lights_Only = 3,

    /// 最后一个有效值。
    DroneShowAuthorization_Last = DroneShowAuthorization_Granted_Lights_Only
};

/// @brief  无人机表演专用起飞前检查的失败标志
///
/// 这些检查不属于 ArduPilot 标准 prearm 检查框架；在“等待开始时间”阶段，
/// 由本模块自行定期检查。
///
/// 数值很重要。状态包只为起飞前检查预留了四个位，但部分起飞前检查项目
/// 由于历史原因也会通过状态包的其他位置发送。必须通过这四个专用位发送的
/// 标志，其取值必须 >= 16。这样处理是为了保持向后兼容。
enum DroneShowPreflightCheckFlag {
    /// 表演尚未正确配置（未加载表演，或未显式设置原点/朝向）。
    DroneShowPreflightCheck_ShowNotConfiguredYet = (1 << 0),
    /// 从该标志开始，后续标志通过状态包的四个专用位发送；该标志表示飞行器
    /// 水平位置不在起飞点。
    DroneShowPreflightCheck_NotAtTakeoffPosition = (1 << 7),
};

/// @brief  无人机表演期间灯具的输入源类型
///
/// 这里指灯具在未被地面站或内部灯光信号覆盖时的通用输入源。
enum LightInputSourceType {
    /// 固定颜色，不受灯光程序影响。
    LightInputSource_Fixed,

    /// 使用表演灯光程序指定的颜色。
    LightInputSource_Show,

    /// 像素网格模式：地面站将整个无人机群视为像素网格进行交互控制，
    /// 此时忽略灯光程序。
    LightInputSource_PixelGrid,

    /// 最后一个有效值。
    LightInputSource_Last = LightInputSource_PixelGrid,
};

/// @brief  灯光效果类型
enum LightEffectType {
    /// 关闭灯光。
    LightEffect_Off,
    /// 常亮颜色。
    LightEffect_Solid,
    /// 周期闪烁。
    LightEffect_Blinking,
    /// 亮度平滑变化，形成呼吸效果。
    LightEffect_Breathing,
    /// 最后一个有效值。
    LightEffect_Last = LightEffect_Breathing
};

/// @brief  灯光效果优先级
///
/// 内部请求优先于单个用户请求，单个用户请求优先于地面站广播请求。
enum LightEffectPriority {
    /// 当前没有生效的灯光效果。
    LightEffectPriority_None = 0,
    /// 地面站广播的编队级首选颜色。
    LightEffectPriority_Broadcast = 1,
    /// 针对本机的单独请求颜色。
    LightEffectPriority_Individual = 2,
    /// 内部灯光信号，例如罗盘校准灯光。
    LightEffectPriority_Internal = 3
};

/// @brief  开演时间同步模式
enum TimeSyncMode {
    /// 忽略 SHOW_START_TIME，等待地面站发送倒计时消息。
    TimeSyncMode_Countdown = 0,
    /// 使用 SHOW_START_TIME，并基于 GPS 时间同步。
    TimeSyncMode_GPS = 1
};

/// @brief  表演结束后的动作
enum PostAction {
    /// 切换到 Loiter（悬停）飞行模式。
    PostAction_Loiter = 0,
    /// 切换到 Land（降落）飞行模式。
    PostAction_Land = 1,
    /// 无条件切换到 RTL（返航）飞行模式。
    PostAction_RTL = 2,
    /// 若处于圆形轨迹且接近起飞点，则返航；否则降落。
    PostAction_RTLOrLand = 3
};

/// @brief  执行无人机表演事件的返回码
enum DroneShowEventResult : uint8_t {
    /// 事件执行成功。
    DroneShowEventResult_Success = 0,
    /// 事件执行失败，未指定具体原因。
    DroneShowEventResult_Failure = 1,
    /// 不支持该事件类型。
    DroneShowEventResult_NotSupported = 2,
    /// 因安全原因未执行事件。
    DroneShowEventResult_Unsafe = 3,
    /// 因错过执行时间而未执行事件。
    DroneShowEventResult_TimeMissed = 4,
};

/// @brief  无人机表演选项位图中的标志
enum DroneShowOptionFlag {
    /// 飞行时关闭失效保护灯光。
    DroneShowOption_DisableFailsafeLights = (1 << 0),
    /// 使用实际起飞位置修正圆形轨迹的降落位置。
    DroneShowOption_CorrectLandingPositionForCircularTrajectories = (1 << 1),
    /// 禁止电机输出，仅用于测试。
    DroneShowOption_PreventMotorOutput = (1 << 2),
    /// 在地面时使用地面站像素网格控制灯光。
    DroneShowOption_PixelGridTestOnGround = (1 << 3),
    /// 使用 RTK 起飞采样修正圆形轨迹的降落位置。
    DroneShowOption_RTKLanding = (1 << 4),
    /// 使用 RTK 起飞采样修正返航（RTL）目标位置（Home 未锁定时）。
    DroneShowOption_RTKHomeRTL = (1 << 5),
};

/// @brief  参数集支持的遥测配置方案
enum TelemetryProfile {
    /// 发送标准遥测消息集。
    TelemetryProfile_Standard = 0,
    /// 发送精简遥测消息集。
    TelemetryProfile_Compact = 1
};

/// @brief  剧本中用于标识主场景和集体返航场景的标签
enum SceneTag {
    /// 主表演场景。
    SceneTag_MainShow = 1,
    /// 集体返航（Collective RTH）场景。
    SceneTag_CRTH = 2
};