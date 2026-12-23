# YSerein Swarm 与 Skybrush 飞控的表演流程及架构审查

本次 AI 辅助审查以两个本地工作区的现有源码为准，包含未提交改动。地面站为 `D:\study\ground\yserein-swarm`，飞控为 `D:\study\firmware\ardupilot`。下文按 GPS 排期主路径整理，另列 RC、内部时钟和仅灯光分支。未编译、未运行 SITL 或实机联试。文中“已确认”指源码分支可核对，实际发生概率和物理后果尚未验证。

**读图要点**　地面站管理整场任务，飞控管理每架飞机。上传成功、飞控接受本场舞步、已授权、已收到排期、实际起飞、已落地上锁分别需要证据。尤其不能由地面站 END 推断全队已落地。

## 地面站状态机与飞控的对应关系

下图依据 `Frontend/DroneShowController/DroneShowStage.h:25` 和 `ShowTask` 中实际修改阶段的代码。只画主要任务边。枚举另有 ERR，本次跟踪的失败分支通常报告任务 FAILED，未发现这些分支统一转 ERR。

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> LOADED : 导入本地 yds 并生成单机文件
    LOADED --> SYSTEM : 建立坐标系和自动匹配
    SYSTEM --> UPLOADED : 上传任务阶段推进
    UPLOADED --> WAITING : 本轮有效授权目标非空且通过确认
    WAITING --> UPLOADED : 取消授权或排期前确认失效
    WAITING --> PERFORMING : 本地开始定时器到期
    PERFORMING --> END : 本地时间超过表演结束时间
    END --> IDLE : 清理本地任务
    note right of UPLOADED
        允许部分上传
        逐机检查文件和身份
    end note
    note right of WAITING
        先确认授权再提交排期
        此阶段可能还没有开始时间
    end note
    note right of END
        发起撤权和清时间
        落地及上锁另行确认
    end note
```

| 地面站观察 | 单机可能处于 | 还要确认什么 |
| --- | --- | --- |
| LOADED / SYSTEM | Off、等待或上一场 Landed | 表演包、飞机身份、槽位、原点与方向 |
| UPLOADED | 旧剧本仍在 RAM 或新剧本已生效 | 每架飞机的上传、重载后新鲜遥测、文件身份。有效位单独不能识别本场 |
| WAITING | WaitForStartTime 或 Landed | 授权目标集合、实际授权范围、排期回读、时钟与预检 |
| PERFORMING | 等待、起飞、执行、悬停、已降落或异常 | 单机阶段、解锁状态、轨迹时间、位置偏差和通信新鲜度 |
| END / IDLE | 仍执行、返航、悬停、降落、Landed 或外部模式 | 各机实际落地及上锁、清排期和撤权回读。Landed 也能由错过起飞进入 |

## 一场表演如何跨过两个工程

以下地面站文件名以 `Frontend/DroneShowController/ShowTask/` 为基准。飞控源码链接见第 2 至 4 节。

```mermaid
sequenceDiagram
    participant G as YSerein 地面站
    participant F as 飞控通信与文件系统
    participant M as 表演管理器及 libskybrush
    participant C as ModeDroneShow
    G->>G: 解包验证 yds、逐机生成 skyb、匹配槽位
    G->>F: 逐机 FTP 写入 show.skyb
    F-->>G: 传输结果
    G->>F: 上传成功约 3 秒后请求重载
    F->>M: MAV_CMD_USER_1 参数 0
    M->>M: 读文件、解析、检查轨迹
    M-->>G: 周期状态含剧本有效位
    G->>F: 配置坐标系、提交授权并清旧时间
    F->>M: START_CONFIG
    M-->>G: 新鲜授权及时间状态
    G->>G: 冻结本轮确认目标
    G->>F: 向确认目标提交开场时间 S
    F->>M: 更新 GPS 排期
    M-->>G: 排期回读和预检状态
    par 地面站本地时钟
        G->>G: 到 S 进入 PERFORMING
        G->>G: 超过表演时长进入 END
        G->>F: 请求撤权并清排期
    and 单机飞控时钟与传感器
        C->>M: 计算本机起飞时刻 T 和准备条件
        C->>C: 起飞及高度交接
        loop 执行轨迹
            C->>M: 按已过时间查询目标
            M-->>C: 位置、可选速度和航向
            C->>C: Guided 跟踪
        end
        C->>C: 降落、返航或悬停
        C-->>G: 经管理器回传阶段与状态
    end
```

### 地面站核心函数和异常分支

| 环节 | 源码位置及调用 | 实际完成条件与失败路径 |
| --- | --- | --- |
| 加载与编码 | `LoadShowFileTask.cpp:48,96,345` → `Worker/UnzipShowFileWorker.cpp:46` → `Worker/InitOneGenericDroneWorker.cpp:87,116` → SkybGenerate::add_trajectory / add_lights | 当前入口只接收本地 .yds。解包验证并按机生成程序目录下 temp/show/binary/〈名称〉.skyb。轨迹、灯光编码或打开文件失败时返回失败。写入后未比较实际写入字节数 |
| 坐标与匹配 | `AutoMatchedTask.cpp:279`、`UpdateSystemInfoTask.cpp`、`UploadShowFileController.cpp:86–108` | 上传任务按飞机顺序号、槽位文件路径及远端路径构造请求。参与集合变更或本地路径为空时拒绝。地面站建立坐标系和飞控已应用配置需分开核对 |
| 上传与自动重载 | VehicleFTPUploadScheduler → FTPManager → `UploadShowFileController::_handleFtpStateChanged` 第 163 行 | FTP 成功触发 3000 ms 单次定时器。回调重新核对车辆对象及实例，仍匹配才调用 requestReloadShowFile。飞控的通用 FTP 关闭会话本身不重载 |
| 手动重载与补查 | `RequestReloadShowFileTask.cpp:47–64` → MultiVehicleManager::requestReloadShowFile → Vehicle::uploadShowCommand。另见 `../ShowChecker/ShowStateChecker.cpp:35` | 手动任务提交后台请求即标记 SUCCESS。检查器只在上传成功且 hasShowFile 为假时补请求，旧有效位为真时该分支直接返回 |
| 授权 | `AuthToStartShowTask.cpp:40–107` → UpdateAuthStartInfoTask::submitConfiguration(true, QDateTime()) → Vehicle::sendMsgData | GPS 路径先发授权并清旧排期。检查当前参与者、授权门槛和状态。确认结束时仅保留已有新鲜回读的目标，晚确认不会自行加入。可能仅部分确认，非空有效子集可通过 |
| 排期 | `StartShowAfterSecondTask.cpp:60–78,107–147` → submitConfiguration(true, newTime) → configurationSubmitted | 排期前重新核对授权。入队数为 0 时清本地时间并失败。部分入队或结果未知时报告失败但保留原倒计时，状态回读另行跟踪。此时直接重发可能与已有排期重叠 |
| 协议与回读 | `UpdateAuthStartInfoTask.cpp:145–194,222–240,274–310`、`Backend/Vehicle/Vehicle.cpp:469`、`Frontend/VehicleController/Propertys/ShowPropertys.cpp:54–85` | 当前短包使用 DATA16 类型 0x5C，业务字段为子命令 1、GPS 周内秒和授权。飞控标准状态类型 0x5B。地面站核对实例、槽位、本地表演哈希、状态序号及新鲜度。当前组包没有追加毫秒偏移或内部倒计时扩展 |
| 收尾和换场 | `ShowPerformController.cpp:72–108` → `EndPerformTask.cpp:53–73` → UpdateAuthStartInfoTask::request。另见 `ClearShowTask.cpp:46–161` | 本地相对时间超过 relativeEndTime 时触发结束，清本地授权和时间并请求下发。WAITING 和 PERFORMING 禁止直接清场。清场可重置本地匹配、任务及状态，不能以此推断远端均已撤权 |

### 例子：为什么同一时刻会看到两种状态

假设全场开场 S 为 20:00:00，某机映射后的起飞偏移为 15 秒。20:00:00 地面站可显示 PERFORMING，该机仍在 WaitForStartTime。它的计划起飞时刻 T 为 20:00:15，能否实际进入 Takeoff 还由单机判定。同理，地面站到 END 时若某机仍在 Loiter，该机没有自动转 Landed 的内部路径。例子仅用于解释时间关系。

## 1. 飞控单机状态机

图中是 [DroneShowModeStage 的全部 11 个值](../libraries/AC_DroneShowManager/DroneShow_Enums.h#L9)。加载、授权、排期和解锁都是独立条件。图中的 RTL、Loiter、Landing 是 SHOW 内部阶段。外部切换飞行模式会调用 exit()，从任意活动阶段进入 Off，图中省略这些重复边。

```mermaid
stateDiagram-v2
    [*] --> Off
    Off --> Init : 进入 SHOW
    Init --> WaitForStartTime : 未解锁或已落地
    Init --> Loiter : 空中进入
    Init --> Error : 管理器初始化失败
    WaitForStartTime --> Takeoff : Live 且到起飞时刻并通过检查
    WaitForStartTime --> TestingLights : 仅灯光且到开场时间
    WaitForStartTime --> Landing : 集体返航已触发
    WaitForStartTime --> Landed : 迟到超过 6 秒且在地面
    WaitForStartTime --> Loiter : 迟到超过 6 秒且在空中
    WaitForStartTime --> Error : Home 或解锁或起飞准备失败
    Takeoff --> Performing : 正常交接
    Takeoff --> Loiter : 单独起飞命令完成
    Takeoff --> Landing : 集体返航或指定降落
    Takeoff --> Error : 意外上锁
    Performing --> Loiter : 指令失败或结束策略
    Performing --> RTL : 结束策略
    Performing --> Landing : 近地或集体返航结束或降落策略
    Performing --> Error : 意外上锁
    RTL --> Landed : 终段完成且地面怠速
    Landing --> Landed : 落地且怠速或停转
    Landed --> Init : 已排期且距开场大于 10 秒且不超过 12 小时
    TestingLights --> Init : 授权撤销
    note right of TestingLights
        预期结束后进入 Landed
        当前完成判断无法命中
    end note
    note right of Error
        请求上锁，无内部恢复边
    end note
```

[模式入口和分派](../ArduCopter/mode_drone_show.cpp#L122) 每轮先检测排期和授权变化，再按当前阶段执行一个 run 函数。[阶段切换](../ArduCopter/mode_drone_show.cpp#L1283) 同时更新时间戳、起飞高度保护和管理器镜像状态。Loiter 只调用 mode_loiter.run()，没有自动返回表演或转入 Landed 的分支。切换到其他飞行模式后，后续降落由外部模式负责。

## 2. 核心函数与数据流

| 入口 | 关键调用 | 输出和边界 |
| --- | --- | --- |
| [MAVFTP](../libraries/GCS_MAVLink/GCS_FTP.cpp#L61) | handle_file_transfer_protocol → worker → Session::handle_request → CreateFile / WriteFile / TerminateSession | 默认硬件路径 /COLLMOT/show.skyb，SITL 使用 ./collmot/show.skyb。关闭上传会话不会主动调用 Loader |
| [上电](../ArduCopter/system.cpp#L170) | early_init → _create_show_directory，init → _load_show_file_from_storage | 开机清排期、撤销授权、加载文件、更新元数据及配置哈希。SHOW_MODE_BOOT 位 0 控制开机进 SHOW |
| [显式重载](../libraries/AC_DroneShowManager/AC_DroneShowManager_Commands.cpp#L14) | MAV_CMD_USER_1 → reload_or_clear_show → _load_show_file_from_storage | param1 为 0 重载、1 删除并刷新。已解锁时拒绝该命令，此检查不覆盖通用 FTP 写入 |
| [解析](../libraries/AC_DroneShowManager/AC_DroneShowManager_Loader.cpp#L70) | 清旧场景 → stat → calloc → open/read → 核对长度 → sb_screenplay_update_from_binary_file_in_memory → 像素及元数据解析 → _recalculate_trajectory_properties | RAM 保留整份原始数据及主场景。要求起飞时间非负，降落晚于起飞。元数据可缺失，损坏则失败。关闭文件后按内存时间轴取点 |
| [管理器调度](../ArduCopter/Copter.cpp#L247) | [update](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L560) → 参数、围栏、事件、预检、灯光 | 调度 50 Hz，主分支隔次运行约 25 Hz，另一分支重复灯光命令。预检通常约 1 Hz，切换阶段强制刷新 |
| [排期与授权](../libraries/AC_DroneShowManager/AC_DroneShowManager_Commands.cpp#L342) | START_CONFIG → _handle_start_time_configuration_packet → 参数或内部倒计时 → [_check_changes_in_parameters](../libraries/AC_DroneShowManager/AC_DroneShowManager_Parameters.cpp#L406) | 也可用参数配置。SHOW_MODE_BOOT 位 1 允许授权时请求进 SHOW，Copter 适配器仅在未解锁时切换 |
| [准备](../ArduCopter/mode_drone_show.cpp#L319) | initialization_start → initialization_run → wait_for_start_time_start → wait_for_start_time_run | 初始化导航、清 Guided 限制、保持航向、重置校准标志。等待期间复位控制器，按时间准备 Home 和电机 |
| [起飞](../ArduCopter/mode_drone_show.cpp#L552) | takeoff_start → notify_takeoff_attempt → notify_takeoff_started → auto_takeoff.start_m → auto_takeoff.run → takeoff_completed | 起飞时锁定表演坐标系。可选圆形轨迹落点修正失败只告警。目标高度使用当前相对 EKF 原点高度加配置起飞高度 |
| [执行](../ArduCopter/mode_drone_show.cpp#L848) | performing_run → send_guided_mode_command_during_performance → [get_current_guided_mode_command_to_send](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L192) → sb_show_controller_update_time_msec → sb_show_controller_get_current_output → set_pos_vel_accel_NED_m | SHOW_CTRL_RATE 默认 10 Hz 更新目标。mode_guided.run 每个执行循环运行。NEU 厘米转 NED 米，垂直轴反号。支持速度前馈和航向，当前加速度字段清零，没有独立轨迹加速度前馈 |
| [收尾](../libraries/AC_DroneShowManager/AC_DroneShowManager_Landing.cpp#L4) | performing_completed → get_action_at_end_of_show → landing_run / rtl_run / loiter_run → 满足相应条件后 landed_run | 输出有效且控制器到达末尾才正常结束。默认 Land。Loiter 需要外部后续处理 |

## 3. 从排期到起飞

[授权枚举](../libraries/AC_DroneShowManager/DroneShow_Enums.h#L30) 与 [启动电机判定](../libraries/AC_DroneShowManager/AC_DroneShowManager_Authorization.cpp#L13) 分开处理。

| SHOW_START_AUTH | SHOW 自动流程 |
| --- | --- |
| 0 Revoked | 等待阶段停止由模式标记为已启动的电机。进入起飞或执行后，撤权本身不会触发中止 |
| 1 Live | 允许进入自动启动电机分支，仍需通过预检、解锁检查和时间条件 |
| 2 Rehearsal | 被视为有授权，但不启动电机，也不走仅灯光分支 |
| 3 Lights Only | 开场时进入 TestingLights，期间请求上锁 |

START_CONFIG 中授权 255 表示保持原值，其他超范围值撤权。GPS 周内时间在 Off、Init、WaitForStartTime、Landed 可应用，其他阶段可暂存参数变化。[内部倒计时](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L510) 仅在 WaitForStartTime 接受。RC 开始开关请求延迟 10 秒。未设置时间时秒级接口使用大负值表示尚未开始。

定义 S 为开场时刻，[T 为 S 加主场景起飞点在时间轴上映射后的偏移](../libraries/AC_DroneShowManager/AC_DroneShowManager_Takeoff.cpp#L47)。以下时间均相对本机 T，灯光按 S 启动。

| 时间或条件 | 代码动作 |
| --- | --- |
| 等待中 | [预检](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L787) 检查剧本、显式原点与朝向，临时坐标系有效时检查水平摆放误差。is_prepared_to_take_off 另要求 GPS 周号大于 0，内部时钟也经过这一判断。GPS 周号本身不表示定位质量或时间新鲜度 |
| T 前 10 秒内 | 更新气压计校准，尝试把 Home 设为当前位置。计划变化会重置校准及 Home 标志 |
| 通常 T 前 8 秒 | 正的自动上锁延时短于 10 秒时提前量取其 80%。Live 且准备通过后调用 AP::arming().arm(SCRIPTING, true)。已解锁或禁止电机输出时有单独分支 |
| T 到达 | 要求 _motors_started 和 _home_position_set。检查当前位置、准备状态、坐标系复制、相对原点高度。正常路径设置自动解锁标志并清除落地标记 |
| 延迟进入 | [自动启动分支](../ArduCopter/mode_drone_show.cpp#L515) 在迟到小于 5 秒时允许重试，解锁失败后限制 1 秒内再次尝试。迟到 5 到 6 秒且 Live 仍未启动时转 Error。超过 6 秒优先按错过起飞处理。已启动电机另行判断 |
| 起飞交接 | [正常表演](../ArduCopter/mode_drone_show.cpp#L730) 要求实际相对 Home 高度达到配置起飞高度的 70%，且此刻轨迹目标高度不低于实际高度。进入 Performing 后初期设置高度下限，轨迹达到配置高度后解锁。禁止电机输出时跳过实际爬升 |

[独立 GCS 起飞](../ArduCopter/mode_drone_show.cpp#L82) 调用准备检查和 takeoff_start，指定下一阶段为 Loiter。该入口与 Live 自动开演的授权语义不同。这里描述 SHOW 局部逻辑，外层还存在 Copter 命令和解锁检查。

## 4. 降落、异常和换场

- **正常结束**。已触发集体返航或高度低于近地阈值时优先原地降落。其他情况按 SHOW_POST_ACTION 选择 Land、Loiter、RTL、RTLOrLand。最后一种仅在圆形轨迹且接近起飞点时选 RTL。无法取得高度时近地判定返回假，继续检查结束策略。
- **集体返航**。管理器以剧本场景数大于 1 判定已触发。[时间轴配置](../libraries/AC_DroneShowManager/AC_DroneShowManager_Commands.cpp#L557) 可从 RTH 计划生成返航场景。等待或起飞时检测到该标志转 Landing。执行中沿更新后的剧本取点，结束转 Landing。普通 RTL 由 mode_rtl 执行。
- **确认落地**。[Landing](../ArduCopter/mode_drone_show.cpp#L948) 要求 land_complete 且电机状态为 GROUND_IDLE 或 SHUT_DOWN。[RTL](../ArduCopter/mode_drone_show.cpp#L987) 要求 FINAL_DESCENT 或 LAND 子阶段完成且为 GROUND_IDLE。RTL 运行时传入 disarm_on_land=false。进入 Landed 后每轮若仍解锁则请求上锁。
- **下一场**。[landed_run](../ArduCopter/mode_drone_show.cpp#L1026) 在已有排期且 10 秒 < 距开场时间 ≤ 43200 秒时调用 initialization_start。它不检查场次编号，不主动重新读取文件，也不要求授权先撤销再授予。超过 12 小时的排期可随时间进入窗口。过近或过期的排期不会触发此边。重复使用剧本时需注意上次时间轴及落点修正可能仍在内存中。
- **建议的换场验收顺序**。确认实际落地、上锁、当前状态和撤权结果，清旧排期。核对下一场文件与单机编号，显式重载并核对剧本有效位、配置哈希、原点、朝向、排期及预检。验证已回到 WaitForStartTime 后再单独确认本场授权。此顺序是审查建议，当前固件没有把它强制为一个事务。

| 事件 | 当前处理 | 恢复边界 |
| --- | --- | --- |
| 文件缺失、空文件、读失败、解析失败 | 缺失视作空配置并可返回成功，其余失败。旧场景在读新文件之前已清空 | 不能只看命令 ACK，需核对[遥测有效位](../libraries/AC_DroneShowManager/AC_DroneShowManager_Telemetry.cpp#L144)。加载失败本身不等于进入 Error |
| Home、自动启动、定位、坐标系或高度检查失败 | 等待或起飞入口转 Error，部分路径发送关键消息并记录导航错误 | [error_run](../ArduCopter/mode_drone_show.cpp#L1058) 只在仍解锁时请求上锁，未实现自动重新准备或空中降落。需区分有效的外部模式切换和内部恢复 |
| 起飞或表演中意外上锁 | 进入 Error | 不自动尝试空中重新解锁 |
| 航向非法、速度无效 | 航向回退默认值，速度清零，部分警告按静态标记限次 | 可继续执行 |
| 目标生成失败 | 能取得当前相对位置时尝试原位零速度保持。若已正常到末尾则单独处理 | 失败时本轮仍执行 Guided，再进 Loiter |
| Guided 拒收正常目标 | [直接返回 false](../ArduCopter/mode_drone_show.cpp#L1168)，不经过上行保持分支 | 同样在本轮 Guided 后进入 Loiter |
| 无线电失联 | [Copter 失联处理](../ArduCopter/events.cpp#L77) 有允许继续 SHOW 的选项，管理器另对 RC 开关短时屏蔽 | 实际动作还受其他失效保护、模式、参数影响，不能从 SHOW 单独推出所有失联、围栏、电池或 EKF 结果 |

## 5. 架构缺陷和验证优先级

下表区分可从源码确定的分支和需要仿真确认的后果。P1 优先做安全评审，P2 优先做连续表演和恢复性回归。建议的故障动作需由飞控维护者确认。

| 优先级 | 证据与后果 | 建议及 SITL 验收 |
| --- | --- | --- |
| P1 | [Home 设置失败](../ArduCopter/mode_drone_show.cpp#L466) 调用 error_start 后没有 return，同轮仍可进入 Live 解锁分支。阶段改变又会[清零非等待阶段的预检失败位](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L798)。是否真正解锁还取决于通用检查 | 错误转移后立即结束本轮。注入 Home 失败并记录 arm 调用次数，要求为零 |
| P1 | [正常起飞交接](../ArduCopter/mode_drone_show.cpp#L751) 若持续取不到当前或目标高度，或目标已低于实际高度，会持续返回 false。10 秒判断只用于非表演路径且是最短等待。正常分支没有本地超时边 | 注入取点中断和错过上升段，记录停留时间。由维护者按空地状态确定有界退出策略，不能直接复用请求上锁的 Error |
| P1 | [重载](../libraries/AC_DroneShowManager/AC_DroneShowManager_Loader.cpp#L18) 与 [落地再初始化](../ArduCopter/mode_drone_show.cpp#L1037) 均未将 Live 授权绑定到具体剧本和排期。保持旧授权再改时间，可能沿用上场许可。单次测试不能证明地面站一定会撤权 | 用同文件、换文件、只改时间、丢失撤权包分别跑两场。建议将剧本版本、时间轴和授权绑定并定义失效条件 |
| P1 | [电机启动函数](../ArduCopter/mode_drone_show.cpp#L1206) 把已经解锁也视为成功，调用方随后置 _motors_started。撤权或推迟时可能对原先外部解锁的电机请求上锁 | 区分当前已解锁和本模式发起解锁。验证外部预先解锁、撤权、延期、自动上锁四条路径 |
| P2 | [灯光结束](../ArduCopter/mode_drone_show.cpp#L1091) 调用 [is_performance_completed](../libraries/AC_DroneShowManager/AC_DroneShowManager.h#L475)，TestingLights 落入 default 返回 false。持续灯光授权下无法通过自然结束转 Landed | 以灯光专用时间源判断完成。测试保持授权跨过末帧、撤权、第二场 |
| P2 | [内部倒计时](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L514) 只接收等待阶段的新排期。Landed 需要未来排期才能回到等待。内部时钟下，旧时间已过时仅靠新倒计时无法闭环 | 明确 Landed 接收下一场排期的接口。分别验证 GPS、内部倒计时以及 10 秒和 12 小时边界 |
| P2 | [授权变化缓存](../libraries/AC_DroneShowManager/AC_DroneShowManager_Parameters.cpp#L410) 用 bool 保存 0–3 枚举。2、3 会重复判为变化，2 或 3 转 1 又可能漏判。影响自动请求切模式，模式内部另有枚举缓存 | 改用枚举缓存。记录 0→2→3→1→0 的模式请求次数及手动退出后是否被重新切回 |
| P2 | [加载器](../libraries/AC_DroneShowManager/AC_DroneShowManager_Loader.cpp#L70) 先清旧数据，再读新文件。文件缺失和读取成功可能有相同 ACK，读取长度一致也无法证明上传内容符合预期 | 暂存文件后验证再发布，区分空配置、读取失败、解析失败和就绪。评估 RAM 上限。注入断传、缺文件、内存不足、损坏元数据 |
| P2 | [落点修正](../libraries/AC_DroneShowManager/AC_DroneShowManager_Takeoff.cpp#L104) 会修改内存轨迹并置标记。[重新计算轨迹属性](../libraries/AC_DroneShowManager/AC_DroneShowManager_Loader.cpp#L402) 才清标记。只重排时间可能复用上场修正，集体返航多场景也需核对是否已替换 | 连飞两场，改变起飞偏移，比较重载和不重载的终点、场景数、时间轴。建议分离原始剧本与单场运行状态 |

## 6. 测试与观测

现有 [SkybrushShow](../Tools/autotest/arducopter.py#L13867) 可作为回归入口。应在 SITL 记录阶段、授权、排期、剧本有效位、预检位、实际解锁状态、电机状态、位置目标和故障提示。至少覆盖正常两场、撤权后改期、灯光跨末帧、起飞交接失败、指令拒收、集体返航后重排。本文仅核对静态调用关系，未验证飞行表现。
