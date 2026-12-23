# Skybrush 单机表演流程与问题排查

AI 辅助静态审查，基于 ArduPilot 工作区 b44cbffabb 及当前未提交修改。范围从单机文件到达飞控开始。地面站内部任务见[已有跨工程笔记](skybrush-show-lifecycle.zh-CN.md)，本文未复核外部地面站。以下建议未修改固件，未做 SITL 或实飞验证。

**先问三个问题。** 飞控内存里是哪份舞步？本机什么时候获准启动？飞机现在实际处于什么状态？分别查剧本和配置、授权和排期、飞行阶段和传感器。三者可独立变化。

## 1. 一架飞机如何走完两场？

下图覆盖[全部阶段](../libraries/AC_DroneShowManager/DroneShow_Enums.h#L9)。加载和授权是条件，不能在阶段枚举里找到它们。任一活动阶段退出 SHOW 都经 [exit](../ArduCopter/mode_drone_show.cpp#L44) 回 Off，下图省略重复边。Loiter、RTL、Landing 表示 SHOW 内部调用相应控制器。

```mermaid
stateDiagram-v2
    [*] --> Off
    Off --> Init : 进入 SHOW
    Init --> WaitForStartTime : 未解锁或已落地
    Init --> Loiter : 已解锁且在空中
    Init --> Error : 管理器初始化失败
    WaitForStartTime --> Takeoff : Live 且到本机时刻且准备通过
    WaitForStartTime --> TestingLights : 仅灯光且到开场时刻
    WaitForStartTime --> Landing : 集体返航
    WaitForStartTime --> Landed : 迟到超过6秒且未解锁或已落地
    WaitForStartTime --> Loiter : 迟到超过6秒且已解锁在空中
    WaitForStartTime --> Error : Home失败或启动超期或起飞入口失败
    Takeoff --> Performing : 高度交接通过
    Takeoff --> Loiter : 独立起飞完成
    Takeoff --> Landing : 集体返航或指定降落
    Takeoff --> Error : 意外上锁
    Performing --> Landing : 近地或集体返航结束或策略降落
    Performing --> RTL : 策略返航
    Performing --> Loiter : 目标失败或策略悬停
    Performing --> Error : 意外上锁
    Landing --> Landed : 检测落地且怠速或停转
    RTL --> Landed : 返航末段完成且怠速
    TestingLights --> Init : 撤权
    Landed --> Init : 已排期且距开场大于10秒并在12小时内
    note right of TestingLights
        自然结束分支当前不可达
    end note
    note right of Error
        每轮检查并请求上锁
        无自动恢复边
    end note
```

[ModeDroneShow::run](../ArduCopter/mode_drone_show.cpp#L122) 先检测排期和授权变化，再分派阶段。每个 *_start 负责进入阶段，*_run 周期执行。[_set_stage](../ArduCopter/mode_drone_show.cpp#L1372) 写阶段、时间戳和高度保护标志，通知管理器同步阶段、刷新预检。它不会自动终止调用者，见问题 1。

## 2. 谁调用谁？数据怎样变成飞行目标？

```mermaid
sequenceDiagram
    participant G as 地面站
    participant F as 飞控文件系统
    participant M as AC_DroneShowManager
    participant B as libskybrush
    participant C as ModeDroneShow
    participant A as Copter控制器
    G->>F: MAVFTP 写入 show.skyb
    F-->>G: 传输结果
    G->>M: MAV_CMD_USER_1 请求重载
    M->>B: 解析剧本并计算轨迹属性
    M-->>G: 命令结果及周期状态
    G->>M: START_CONFIG 设置授权与开场时间
    M-->>G: 回读实际生效状态
    C->>M: 查询本机起飞时间和预检
    C->>A: 更新 Home 和请求解锁
    C->>M: notify_takeoff_attempt 和 notify_takeoff_started
    C->>A: auto_takeoff.start_m 和 run
    C->>M: 比较当前高度和此刻轨迹高度
    loop Performing
        C->>M: 到刷新周期时请求目标
        M->>B: 按开场后经过时间更新并取样
        B-->>M: 当下场景输出
        M-->>C: 位置、速度、航向和结束标志
        C->>A: 写入有效目标并逐轮运行 Guided
    end
    C->>M: 查询结束动作
    C->>A: Land 或 RTL 或 Loiter
    C->>M: 进入 Landed 后查询下一场排期
```

| 问题 | 调用链和判断依据 |
| --- | --- |
| 上传成功就能飞吗？ | 文件写入和内存加载分开确认。[上电](../ArduCopter/system.cpp#L171) early_init 创建目录，[init](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L111) 清时间、撤权并读文件。显式[命令](../libraries/AC_DroneShowManager/AC_DroneShowManager_Commands.cpp#L14) param1=0 重载，1 删除后刷新。已解锁拒绝 reload_or_clear_show。 |
| 哪些数据会进入内存？ | [_load_show_file_from_storage](../libraries/AC_DroneShowManager/AC_DroneShowManager_Loader.cpp#L115) 清旧场景，按文件长度分配、读取，调用 sb_screenplay_update_from_binary_file_in_memory，解析像素和元数据，调用 _recalculate_trajectory_properties。要求起飞时间非负、降落晚于起飞。保留原始缓冲和主场景，最后一个有轨迹的末场景按降落时间设时长。 |
| 准备工作由谁刷新？ | [Copter 调度](../ArduCopter/Copter.cpp#L247) 以 50 Hz 调用 [update](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L568)，隔轮处理参数、围栏、事件、灯光和预检。常规预检间隔至少 1 秒，阶段变化强制刷新。[等待阶段](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L795) 检查剧本、显式原点和朝向，临时坐标系有效时检查水平起点偏差。is_prepared_to_take_off 另查 GPS 周号大于零，内部计时也经过此判断。 |
| 谁批准启动？ | [START_CONFIG](../libraries/AC_DroneShowManager/AC_DroneShowManager_Commands.cpp#L343) 可同时带授权与时间。255 保持授权，其他非法授权值撤权。[授权函数](../libraries/AC_DroneShowManager/AC_DroneShowManager_Authorization.cpp#L10) 区分非零授权和自动启动资格。0 撤权，1 Live 可自动启动，2 Rehearsal 不自动启动也不进入灯光测试，3 Lights Only 在开场进入灯光测试。撤权在等待阶段调用 stop_motors_if_started，起飞和执行阶段没有对应中止边。 |
| 什么时候排期生效？ | [参数处理](../libraries/AC_DroneShowManager/AC_DroneShowManager_Parameters.cpp#L444) 在 Off、Init、WaitForStartTime、Landed 应用 GPS 时间，按最近半周处理跨周。其他阶段可延后应用。内部倒计时走 [schedule_delayed_start_after](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L518)，只接受等待阶段，RC 开关调用它请求延迟 10 秒。 |
| 怎么交给 Guided？ | [performing_start](../ArduCopter/mode_drone_show.cpp#L842) 初始化 Guided。performing_run → send_guided_mode_command_during_performance → [get_current_guided_mode_command_to_send](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L200) → sb_show_controller_update_time_msec → sb_show_controller_get_current_output。目标默认 10 Hz，按 SHOW_CTRL_RATE 调节。每轮运行 mode_guided.run。 |
| 坐标怎么转换？ | 表演坐标经起飞时确定的坐标系转全局，再转相对 EKF 原点的 NEU 厘米。[写目标](../ArduCopter/mode_drone_show.cpp#L1192) 时乘 0.01、垂直轴反号，交给 set_pos_vel_accel_NED_m。速度可选，当前加速度前馈为零。刚交接时尝试将目标高度限制在起飞高度以上，达到后解除。 |

## 3. 为什么开场了还没起飞？

令 S 为全场开场，T 为本机计划起飞。先从[轨迹统计起飞时间扣除电机升速时间并将负值置零](../libraries/AC_DroneShowManager/AC_DroneShowManager_Loader.cpp#L594)，再[映射到主场景时间轴](../libraries/AC_DroneShowManager/AC_DroneShowManager_Takeoff.cpp#L47)，所得偏移加 S 才是 T。找不到映射时偏移为正无穷。例子中若 S 为 20:00:00，映射后偏移 15 秒，本机通常在 20:00:07 才开始尝试解锁，20:00:15 才到 T。轨迹仍按相对 S 的时间取样。

| 相对 T | [等待和起飞代码](../ArduCopter/mode_drone_show.cpp#L393) |
| --- | --- |
| 进入等待 | 初始化导航、清 Guided 限制、保持航向，尝试更新 Home。排期变化清校准和 Home 完成标记。 |
| 提前 10 秒内 | 更新气压计校准，确认 Home。此段早于 Live 判断。 |
| 通常提前 8 秒 | 若 0 < 自动上锁延时 < 10 秒，提前量为该延时的 80%。Live 且准备通过才尝试 arm(SCRIPTING, true)，失败后暂停重试 1 秒。 |
| 到 T | 要求启动标志和 Home 完成。[takeoff_start](../ArduCopter/mode_drone_show.cpp#L552) 检查位置，notify_takeoff_attempt 复核准备并复制坐标系，读取相对原点高度。notify_takeoff_started 可修正闭合轨迹落点。auto_takeoff.start_m 的目标为相对原点当前高度加配置起飞高度。禁止电机输出时跳过实际爬升。 |
| 迟到 | 迟到不足 5 秒可重试。迟到 5 至 6 秒且 Live 仍未启动则 Error。超过 6 秒优先按未解锁或已落地转 Landed，其余转 Loiter。已启动者不套用未启动超期判断。 |
| 交接 | [takeoff_completed](../ArduCopter/mode_drone_show.cpp#L730) 要求相对 Home 实高 ≥ 配置起飞高度的 70%，同时轨迹目标高度 ≥ 实高。两者缺一不可。[独立起飞入口](../ArduCopter/mode_drone_show.cpp#L82) 另走完成后 Loiter 的路径，不能据此推断自动表演授权。 |

## 4. 演完、落地、上锁有何区别？

[正常结束判定](../libraries/AC_DroneShowManager/AC_DroneShowManager.h#L475) 在 Performing 要求输出有效且控制器到末尾。[结束策略](../libraries/AC_DroneShowManager/AC_DroneShowManager_Landing.cpp#L5) 优先处理集体返航结束和近地，均选 Land。近地阈值通常为 1 米与正起飞高度一半的较小值，取不到高度则不命中。然后看 SHOW_POST_ACTION。RTLOrLand 仅在闭合轨迹且靠近起飞点时选 RTL，其余选 Land。

| 路径 | 何时结束 |
| --- | --- |
| [Landing](../ArduCopter/mode_drone_show.cpp#L935) | mode_land.run 后 land_complete 为真，同时电机为 GROUND_IDLE 或 SHUT_DOWN，转 Landed。 |
| [RTL](../ArduCopter/mode_drone_show.cpp#L977) | mode_rtl.run(false) 不负责落地上锁。FINAL_DESCENT 或 LAND 子阶段完成且 GROUND_IDLE 才转 Landed。 |
| [Loiter](../ArduCopter/mode_drone_show.cpp#L1014) | 只运行悬停控制器，没有自动降落或恢复轨迹的内部转移。外部切模式后由新模式接管。 |
| [Landed](../ArduCopter/mode_drone_show.cpp#L1039) | 若仍解锁，每轮请求上锁。随后独立判断是否重新初始化，未检查 disarm 返回值。错过起飞也可能到此。 |

**第二场什么时候重新准备？** 已有排期且 10 秒 < 距 S 的时间 ≤ 43200 秒时，landed_run → initialization_start → initialization_run。恰好 10 秒不进入，恰好 12 小时可以进入。超过 12 小时可等到窗口内。此处不读文件、不校验新场次、不要求重新授权。再次进入 Init 后仍按空地情况分流。

建议在仿真中逐机验收换场。先从独立遥测确认落地和已上锁，再核对旧授权与旧排期已清。核对飞机和槽位，重载并确认新剧本、原点和朝向。GPS 测试可先在撤权状态排下一场，确认进入等待、预检更新后再验证新授权。该顺序是测试建议，固件未强制执行。

## 5. 异常走哪条路？

| 现象 | 代码行为 | 排查重点 |
| --- | --- | --- |
| 重载 ACK 成功但没有舞步 | ENOENT 返回成功，空文件、读取或解析错误返回失败。加载失败不会直接切 Error | 检查新鲜有效位及文件身份，不能只看 ACK |
| Home 失败、起飞位置未知、准备复核失败或高度不可用 | 进入 Error，相关分支发消息并记录导航错误 | [error_run](../ArduCopter/mode_drone_show.cpp#L1074) 仅在解锁时请求上锁，无自动恢复或降落流程 |
| 爬升或执行中意外上锁 | 正常电机输出路径进入 Error | 不会自动空中再次解锁 |
| 航向或速度异常 | 回退默认航向或将速度清零 | 可继续执行，查看取样和坐标转换 |
| 生成目标失败 | 排除正常结束后，能取得相对位置才尝试零速度原位保持，保持被拒会告警 | [发送函数](../ArduCopter/mode_drone_show.cpp#L1248) 仍返回失败 |
| Guided 拒收正常目标 | 直接返回失败，跳过上述保持尝试 | [本轮仍运行 Guided](../ArduCopter/mode_drone_show.cpp#L890)，随后按意外上锁、指令失败、正常结束的顺序处理，指令失败通常进 Loiter |
| 集体返航 | [时间轴命令](../libraries/AC_DroneShowManager/AC_DroneShowManager_Commands.cpp#L565) 可追加返航场景。管理器以场景数大于一识别触发。等待或起飞时进 Landing，执行中沿新剧本飞完再降落 | 和 mode_rtl 的常规 RTL 路径分开看 |
| RC 失联 | [Copter 事件处理](../ArduCopter/events.cpp#L77) 存在允许 SHOW 继续的选项 | 结合实际模式、失效保护参数和事件日志。电池、围栏、EKF 也要查外层处理，不能统一推断为 RTL |

## 6. 先修什么？怎么证明修好了？

以下优先级是审查建议。源码能确认控制流，实际电机动作和故障概率仍需验证。涉及空中处置的策略应先由维护者评审。

### 问题 1　为什么已经 Error 还可能尝试解锁？（高）

[Home 失败](../ArduCopter/mode_drone_show.cpp#L466) 调用 error_start 后没有 return。同轮还能走到 Live 分支。切阶段又触发预检刷新，[非等待阶段先清失败位再返回](../libraries/AC_DroneShowManager/AC_DroneShowManager.cpp#L806)。这意味着有机会调用解锁逻辑，实际是否成功仍受通用检查限制。

**怎么解决**　失败转移后立即结束本轮，并让预检区分“未检查”和“通过”。在解锁窗口注入 Home 失败，断言阶段为 Error、该轮 arm 调用数为零。只看最终是否上锁会漏掉短暂尝试。

### 问题 2　已经爬升，为何迟迟不执行轨迹？（高）

[正常表演交接](../ArduCopter/mode_drone_show.cpp#L749) 遇到持续取样失败或目标一直低于实高时一直返回 false。第 812 行的 10 秒条件只在非表演路径和到达航点同时成立时生效，是最短等待条件。正常交接没有本地超时出口。

**怎么解决**　记录实高、目标高度、连续失败时间和原因，给交接设置有界等待。分别注入读高失败、取点失效、错过上升段，验证能退出等待并报告原因。空中退出动作须另行评审，不能直接复用请求上锁的 Error。

### 问题 3　为什么换了文件却可能沿用上场许可？（高）

[重载](../libraries/AC_DroneShowManager/AC_DroneShowManager_Loader.cpp#L22) 更新剧本和哈希，Landed 只看时间窗口。Live 没有绑定剧本、时间轴和排期。[配置哈希](../libraries/AC_DroneShowManager/AC_DroneShowManager_ConfigHash.cpp#L55) 输入包含 show_id、坐标和围栏等，不能证明逐机文件全部字节或场次一致。

**怎么解决**　区分剧本版本和场次编号，授权明确绑定当前场次及配置版本。地面准备时换剧本或改期需重新确认，空中撤权语义单独定义。测试同剧本改期、换剧本、丢撤权包、旧授权迟到，要求旧许可不能启动新场次。

### 问题 4　为什么撤权可能影响外部解锁？（高）

[start_motors_if_not_running](../ArduCopter/mode_drone_show.cpp#L1283) 对原本已解锁也返回成功，调用者置 _motors_started。撤权或延期可能因此请求上锁。此外 Landed 请求上锁后可同轮进入 Init。

**怎么解决**　分别记录实际解锁状态、解锁发起者和上锁确认。换场前显式验证落地与上锁。测试外部预解锁、SHOW 解锁、自动上锁、上锁被拒和延期，逐项核对调用来源。

### 问题 5　为什么灯光不结束，或者第二场倒计时无效？

[灯光完成函数](../ArduCopter/mode_drone_show.cpp#L1116) 调用 is_performance_completed，TestingLights 在该函数落入 default false。另一处循环依赖是内部倒计时只在等待时受理，而 Landed 需要未来时间才能回到等待。

**怎么解决**　灯光使用实际播放时间和末帧判定。给已落地上锁的下一场提供接受内部排期的入口。验证保持灯光授权跨末帧、撤权、GPS 和内部时钟连续两场，以及 10 秒和 12 小时两侧。

### 问题 6　为什么授权变化可能多报或漏报？

[管理器参数缓存](../libraries/AC_DroneShowManager/AC_DroneShowManager_Parameters.cpp#L410) 用 bool 保存四值授权。2 和 3 存入后都变成 1，重复读取可能反复触发模式请求，转回 1 又可能漏报。[模式内部](../ArduCopter/mode_drone_show.cpp#L203) 另有正确的枚举缓存。

**怎么解决**　统一使用 DroneShowAuthorization，明确由谁发布变化。输入 0→2→2→3→1→0，检查变化通知只有四次，并单独核对自动切模式开关。

### 问题 7　为什么重载失败会丢旧舞步，不重载又可能沿用旧落点？

加载器先清空旧场景再读文件。[落点修正](../libraries/AC_DroneShowManager/AC_DroneShowManager_Takeoff.cpp#L106) 修改运行轨迹并置标志，[重算属性](../libraries/AC_DroneShowManager/AC_DroneShowManager_Loader.cpp#L587) 才清标志。只改排期不会重建原始轨迹，也需检查集体返航场景是否残留。

**怎么解决**　分离原始剧本与每场运行状态。暂存并验证新文件后再切换，失败明确标记本场不可用，评估内存峰值。用损坏文件、断传、两场不同起点和集体返航后重排测试，比较场景数、终点和有效位。

## 7. 看日志时先查哪些字段？

[标准状态编码](../libraries/AC_DroneShowManager/AC_DroneShowManager_Telemetry.cpp#L143) 中 flags 位 7 表示已加载且轨迹合理，位 6 有排期，位 5 和 4 为原点与方向，位 2 为任意授权。flags2 低四位是阶段，高四位是预检失败位。flags3 位 2–3 才是授权范围。扩展状态另有 config_hash。记录接收时间，避免使用上一场缓存。

从 [SkybrushShow](../Tools/autotest/arducopter.py#L13867) 扩展 SITL 回归。每次按同一时间轴记录 S、T、阶段、授权、预检、实际解锁、land_complete、电机状态、实际和目标高度、目标接受结果和外部模式切换原因。先跑正常两场作对照，再每次只注入一个异常。上述用例均为待验证建议。
