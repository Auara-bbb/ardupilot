#pragma once

/// @file   AC_DroneShowManager_LandingMonitor.h
/// @brief  独立的 RTK 降落目标监控单元（编译单元级拆分）
///
/// 设计意图（对应缺陷 D-05 / D-06）：
/// - 原实现把"RTK 起飞点采样窗口、停机坪锁定、降落目标判定"分散在
///   ModeDroneShow（模式层）、Copter::throttle_loop（主循环）、
///   AP_Arming_Copter（解锁钩子）、mode_rtl（RTL 模式）四个文件里，
///   降级决策没有单一所有者；
/// - 本单元把这些状态与决策全部收敛到库层的一个独立编译单元，
///   对飞行模式层只暴露 get_landing_target() 一个读取接口；
/// - 监控单元不依赖任何具体飞行模式类：飞行器相关状态（是否已落地、
///   位置控制估计等）由 AC_DroneShowManager 的虚函数钩子注入，
///   Copter 侧的 AC_DroneShowManager_Copter 子类负责填充。
///
/// 精度门限参数化（SHOW_RTK_* 参数族）：
/// 原代码把 5cm 定位精度、0.10m/s 地面速度、5cm 样本离散度、0.25m 修正
/// 距离、500ms 数据新鲜度全部硬编码为 constexpr；现在全部改为参数
/// （SHOW_RTK_HACC / RTK_SPEED / RTK_SPREAD / RTK_CORRMAX / RTK_MAXAGE），
/// 默认值与原硬编码完全一致，行为等价。

#include <AP_Common/Location.h>
#include <AP_Math/AP_Math.h>

class AC_DroneShowManager;

class AC_DroneShowManager_LandingMonitor {
public:

    // 飞行器状态快照：由 AC_DroneShowManager 子类通过
    // get_landing_vehicle_state() 每周期填充。
    // 这样监控单元保持与具体飞行器/模式类解耦（库不能 include Copter.h）。
    struct VehicleState {
        bool armed;                 // 电机是否已解锁
        bool land_complete;         // 降落检测：已落地
        bool land_complete_maybe;   // 降落检测：可能已落地（用于进入 Final 相位）
        bool land_repo_active;      // 飞手正在用遥控修正降落位置（此时禁用 RTK 修正）
        bool precland_enabled;      // 精准降落（AP_PrecLand）已启用（优先级高于 RTK 修正）
        bool position_ok;           // EKF 位置估计可用（等价于 Copter::position_ok()）
        bool rtl_is_landing;        // RTL 模式当前是否处于降落子阶段
        Vector3p pos_estimate_NED_m;  // 位置控制器当前估计位置（NED，米）
        Vector3p pos_offset_NED_m;    // 飞手修正偏移（非零表示正在手动修正）

        void clear() {
            armed = false;
            land_complete = false;
            land_complete_maybe = false;
            land_repo_active = false;
            precland_enabled = false;
            position_ok = false;
            rtl_is_landing = false;
            pos_estimate_NED_m.zero();
            pos_offset_NED_m.zero();
        }
    };

    // 降落目标修正的内部相位。仅在单元内部流转，不对模式层暴露；
    // 相位转移关系：
    //   Idle --(lock_rtl_pad 成功)--> Locked --(RTL 降落开始)--> Align
    //   Align --(目标被接受)--> Descend --(接近地面)--> Final --(落地)--> Idle
    //   Align/Descend --(任一门限不满足)--> Degraded（退回标准降落）
    enum class Phase : uint8_t {
        Idle,       // 无 RTK 降落修正
        Locked,     // RTL 停机坪已锁定，等待 RTL 降落开始
        Align,      // 降落已开始，等待第一个被接受的降落目标
        Descend,    // 正在把下降目标修正到停机坪
        Final,      // 即将触地，暂停修正
        Degraded,   // 修正条件丢失，退回标准降落
    };

    explicit AC_DroneShowManager_LandingMonitor(AC_DroneShowManager& manager) :
        _manager(&manager)
    {
        _vehicle_state.clear();
        _window = {};
    }

    // 周期更新：由 AC_DroneShowManager::update() 以 50Hz 调用（调度器任务）。
    // 取代原 Copter.cpp throttle_loop() 里的 sample_rtl_pad() 侵入点：
    // 在飞机未解锁且已落地时给采样窗口喂数据（RTL 停机坪与环形轨迹
    // 起飞点共用同一个窗口）。每个 GPS fix 只会入库一次，且经过
    // SHOW_RTK_MAXAGE 新鲜度校验（对应缺陷 D-06 的时序风险）。
    void update();

    /* --- 模式层唯一读取接口 --- */

    // 当前降落过程中如果应该把水平目标修正到 RTK 停机坪，返回 true
    // 并填 target_ne_m（NE 平面位置，米，相对导航原点）。
    // 通用控制路径（mode.cpp）与 RTL 模式都只通过这个接口取目标，
    // 不再需要了解任何内部状态（对应缺陷 D-04/D-05 的解耦要求）。
    bool get_landing_target(Vector2p &target_ne_m);

    /* --- 生命周期钩子（均经由 AC_DroneShowManager 的公开方法路由）--- */

    // 起飞开始时采样 RTK 起飞点并保存，作为环形表演轨迹的降落目标。
    bool capture_takeoff_pad(Location &pad);

    // 本架次是否已有采样成功的 RTK 起飞点
    bool takeoff_pad_valid() const { return _takeoff_pad_valid; }

    // 解锁瞬间（电机真正启动之前）锁定本架次的 RTL 停机坪；
    // 由 AP_Arming_Copter 经 manager.lock_rtk_rtl_pad() 调用。
    void lock_rtl_pad();

    // SHOW 模式进入降落阶段时通知；track_takeoff 表示修正到
    // 环形轨迹的起飞点（否则为 Idle，不修正）
    void start_show_landing(bool track_takeoff);

    // RTL 降落开始时通知。只有"本架次锁定过、且目的地是未锁定 Home、
    // 且距离在 SHOW_RTK_CORRMAX 内"的返航才启用修正。
    void start_rtl_landing(const Location &destination);

    // RTL 降落被中止时通知（如 RTL 模式退出）；停机坪保留，
    // 本架次再次进入 RTL 时仍可用。
    void cancel_rtl_landing();

    // 落地时通知：报告实际落地偏移并清理本架次状态。
    // 由 land_detector.cpp 经 manager.finish_rtk_landing() 调用。
    void finish_landing();

    // SHOW 模式退出时重置修正状态；保留 RTL 停机坪
    // （由 notify_drone_show_mode_exited() 内部调用）
    void reset_on_mode_exit();

    // SHOW 模式重新进入"等待开始时间"阶段时清空采样窗口与起飞点
    // （由 notify_drone_show_mode_entered_stage() 内部调用）
    void reset_for_show_start();

private:

    // RTK 起飞点采样环形窗口：最多 SIZE 个样本，每个 GPS fix 只入库一次。
    // GPS 实例变化、fix 超过 SHOW_RTK_MAXAGE、精度/速度/离散度不满足
    // 都会整体清零，防止不可靠样本被保留。
    struct RTKWindow {
        static constexpr uint8_t SIZE = 5;
        Location samples[SIZE];
        uint32_t last_fix_ms;   // 最后一个样本对应的 GPS fix 时间戳
        uint8_t receiver;       // 样本来源的 GPS 实例（防止混用两个接收机）
        uint8_t count;          // 当前有效样本数
        uint8_t next;           // 下一个写入位置（环形）
    };

    // 从 manager 的虚函数钩子刷新飞行器状态快照；
    // 载具未提供钩子时返回 false，监控单元保持完全休眠
    bool refresh_vehicle_state() WARN_IF_UNUSED;

    // 判断当前 GPS/EKF 状态是否满足采样与修正要求：
    // RTK FIXED 解 + fix 新鲜度（SHOW_RTK_MAXAGE）+ 水平精度
    // （SHOW_RTK_HACC）+ EKF 位置可用
    bool rtk_position_ok() const;

    // 用当前 fix 喂采样窗口；target 非 null 且窗口满 5 个稳定样本时，
    // 输出窗口内样本的取整平均值（经纬度 1e-7 度单位内取整）并返回 true
    bool sample_rtk_takeoff(Location *target);

    // 当前修正目标停机坪：RTL 跟踪时用 RTL 停机坪，否则用本架次起飞点
    const Location &current_pad() const {
        return _tracking_rtl ? _rtl_pad : _takeoff_pad;
    }
    // 当前停机坪对应的 GPS 实例编号
    uint8_t current_receiver() const {
        return _tracking_rtl ? _rtl_receiver : _window.receiver;
    }

    // 持有的管理器引用：提供 SHOW_RTK_* 参数、SHOW_OPTIONS 选项、
    // 表演阶段与飞行器状态钩子
    AC_DroneShowManager *_manager;

    VehicleState _vehicle_state;
    RTKWindow _window{};

    Location _takeoff_pad;          // 本架次采样成功的起飞点（环形轨迹降落用）
    bool _takeoff_pad_valid = false;
    Location _rtl_pad;              // 解锁时锁定的 RTL 停机坪
    uint8_t _rtl_receiver = 0;      // RTL 停机坪来源的 GPS 实例
    bool _rtl_pad_valid = false;
    bool _tracking_rtl = false;     // 是否正在跟踪 RTL 停机坪
    Phase _phase = Phase::Idle;
};
