# SeryFC（Skybrush 编队表演定制固件）架构评估报告

## 0. 摘要

| 维度 | 评价 | 关键结论 |
|---|---|---|
| 功能性 | ★★★★☆ | 表演全生命周期（剧本加载→起飞→表演→降落→RTL）功能完整，但降落逻辑与表演模式过度绑定 |
| 性能 | ★★★★☆ | 主循环侵入可控（50Hz），但 Loader 一次性 `calloc` 整个剧本文件存在内存峰值风险 |
| 可靠性 | ★★★☆☆ | 有 RTK 精度检查与降级路径，但降级判定散落在 1400 行的模式文件中，覆盖测试不足 |
| 可维护性 | ★★☆☆☆ | **最大短板**：核心库逐行中文注释污染、git blame 被破坏、单文件 1429 行 |
| 安全性 | ★★★☆☆ | 有授权（Authorization）机制，但 GCS_FTP 等通信面被修改且未给出安全论证 |
| 成本效益 | ★★★☆☆ | 仓库卫生问题严重（47MB+ 日志/二进制入库），升级成本随侵入面扩大而快速增长 |
| 可移植性 | ★★☆☆☆ | 库内 21 处 SITL 条件编译、依赖 WSL 构建环境，跨平台构建脆弱 |

**总体判断**：库本体（`AC_DroneShowManager`）的模块划分与工厂模式设计是合格的，但**与 ArduCopter 核心的接壤层严重失控**——逐行注释污染、跨模式透传接口、核心文件散布式侵入，使该分支正在偏离"可长期跟进官方主线"的形态。

---

## 1. 评估对象与改动规模

相对基线 `08d1a80352`，核心代码改动（不含 buildlogs/docs/Tools）：

```text
21 个文件，+2488 / -1308 行

ArduCopter/Copter.cpp            491 行改动   ← 调度器接入 + guided 透传接口 + RTL 降落采样
ArduCopter/mode.cpp              472 行改动   ← 通用模式逻辑插入 SHOW 分支（+242 行注释 / +29 行代码）
ArduCopter/mode_guided.cpp       583 行改动   ← （+292 行注释 / +33 行代码）
ArduCopter/mode_drone_show.cpp   686 行改动   ← 单文件已达 1429 行
libraries/AC_DroneShowManager/   8 个文件改动 ← Loader +557、Manager +346
libraries/GCS_MAVLink/           94 行改动    ← GCS_FTP.cpp +79、GCS_Common.cpp +15
```

`AC_DroneShowManager` 库本体共 58 个文件，主要组成：

| 模块 | 行数 | 职责 |
|---|---|---|
| `AC_DroneShowManager.cpp` + `.h` | 834 + 1018 | 状态机编排、初始化、主入口 |
| `_Loader.cpp` | 563 | `.skyb` 二进制剧本解析（calloc 整文件入内存） |
| `_Commands.cpp` | 707 | 命令处理 |
| `_Lights.cpp` + `DroneShowLED_*`（8 个驱动） | 680 | 灯光控制，工厂模式（`DroneShowLEDFactory`） |
| `_Parameters.cpp` | 489 | 46 个 `SHOW_` 参数 |
| `_PixelGrid.cpp` / `_Pyro.cpp` / `_Telemetry.cpp` / `_Timing.cpp` | 212/126/242/160 | 像素网格、烟火、遥测、时序 |
| `_Landing.cpp` / `_Takeoff.cpp` / `_Authorization.cpp` / `_Fence.cpp` | 66/197/21/173 | 降落/起飞/授权/围栏 |

---

## 2. 核心质量属性评估

### 2.1 功能性

**现状**：功能链路完整——`DroneShowModeStage` 状态机（`DroneShow_Enums.h:8-58`）覆盖 Off → Init → WaitForStartTime → Takeoff → Performing → Landing → RTL → Error；授权机制区分 Live/Rehearsal/Lights_Only；46 个参数支持起飞时间、原点坐标、朝向等配置。

**缺陷**：

1. **降落能力错位**。RTK 精准降落逻辑（`mode_drone_show.cpp:1161-1215`）封装在表演模式内部，导致"精准降落"这一通用能力无法被 Land/RTL/Guided 等其他模式复用。ArduPilot 官方同类能力（Precision Landing）是独立的 `AP_PrecLand` 库，任何模式都可挂接。当前做法等于重新发明了一个只服务 SHOW 模式的降落子系统。
2. **功能与官方主线漂移**。`mode_drone_show` 基于官方 `ModeGuided` 派生逻辑但绕开标准接口，见 §3。

### 2.2 性能

**现状**：表演管理器以 50Hz（20ms）由主调度器驱动（`Copter.cpp` 调度器表改动）；`mode_drone_show.cpp:121-202` 的 `run()` 实际运行在 400Hz 主循环频率。

**缺陷**：

1. **Loader 内存峰值**：`AC_DroneShowManager_Loader.cpp:115-193` 用 `calloc` 将整个 `.skyb` 文件一次性读入内存再解析，无流式处理或分段加载。大型剧本（多机长时演出）下内存占用不可预估，在 RAM 受限的 H7 以下飞控上有分配失败导致表演无法加载的风险，且失败路径只给 GCS 发一条消息，无结构化的"剧本过大/内存不足"分级处理。
2. **调度预算未见论证**：50Hz 任务在调度器表中的时间片预算与最坏执行时间（WCET）没有文档化说明；`run()` 每循环都做状态分发，Performing 阶段内轨迹计算的开销没有分频设计。

### 2.3 可靠性与可用性

**现状**：有分层防护——RTK 精度门限检查（`mode_drone_show.cpp:1161-1215`）、授权撤销时停电机（`mode_drone_show.cpp:411-570`）、`fence_and_show_specific_safety_features_check` 挂入调度器的周期安全检查、围栏参数（`_Fence.cpp` 173 行）。

**缺陷**：

1. **降级路径分散**。RTK 丢失时的决策（接受/拒绝 RTK 降落目标、降级为普通降落、切换 RTL）逻辑同时存在于 `mode_drone_show.cpp`、`Copter.cpp`、`mode.cpp`、`mode_rtl.cpp` 四处，没有一个单一的所有者模块。故障场景下行为正确性依赖多处状态一致，这是典型的可靠性反模式。
2. **`Error` 阶段行为不完整**：状态机定义了 `Error` 舞台，但从仓库内文档和代码看，进入 Error 后的可观测性（日志、灯效、GCS 通知）与恢复路径没有系统化设计。
3. **传感器信任问题**：降落监控直接判断 RTK 精度值，但采样链路（`throttle_loop()` → `sample_rtl_pad()`，`Copter.cpp:764-787`）在 50Hz 油门线程中执行，与 GPS 数据更新率（典型 5-10Hz）不匹配，存在重复采样/陈旧数据判定风险，未见到对样本时间戳一致性的显式防护。

### 2.4 可维护性（最严重短板）

1. **官方核心库注释污染**。"修复降落代码"提交（`8cffe090ad`）的主体内容是给 `GCS_FTP.cpp`（+79 行）、`GCS_Common.cpp`、`mode_guided.cpp`（+292 行注释 / +33 行实际代码）、`mode.cpp`（+242 行注释 / +29 行实际代码）添加逐行中文教学注释。这直接违反 ArduPilot 贡献规范（"No random comment around the files"、"Document only what was changed"），后果：
   - `git blame` 全部指向本次提交，历史溯源失效；
   - 后续 rebase 到官方 master 将产生大规模冲突，每行注释都是冲突点；
   - 注释与代码语义重复，属于负维护资产。
2. **单文件膨胀**：`mode_drone_show.cpp` 1429 行、`AC_DroneShowManager.h` 1018 行（头文件承载了过多实现细节）。降落监控（1161-1215）、RTL pad 采样（1091-1122）、灯光测试等本应是独立编译单元。
3. **文档与代码的双语言割裂**：docs/ 下 5 份中文文档质量不错，但代码注释、提交信息（"增加降落代码"、"修复降落代码"——不符合 `Subsystem: description` 规范）、文档三者风格不一致，团队协作时认知成本高。
4. **正面项**：库本体职责划分清晰（Loader/Lights/Pyro/Telemetry/Timing 各自成文件，LED 用工厂 + 8 个具体驱动解耦），参数定义带完整 `@Param` 注释（`_Parameters.cpp:12-64`），这部分符合 ArduPilot 规范。

### 2.5 安全性

1. **GCS_FTP 修改无安全论证**：`GCS_FTP.cpp` 被改动了文件传输协议处理逻辑。FTP 是地面站直通文件系统的攻击面，对它的修改（即使是注释性重构）必须附带：修改前后行为等价性论证、模糊测试/回归证据。仓库中未见。
2. **授权机制是亮点**：`Authorization` 区分 Live/Rehearsal/Lights_Only 并在无授权时禁止电机启动，这是安全关键的正向设计；但 `_Authorization.cpp` 仅 21 行，授权的撤销/超时逻辑与状态机耦合处需要补充单元测试。
3. **烟火（Pyro）子系统**：`_Pyro.cpp` 126 行 + 5 个设备驱动，涉及真火工品，未见到硬件级互锁（如独立使能通道、上电自检）的文档化说明。

### 2.6 成本效益

1. **仓库卫生灾难**：`buildlogs/`（含 15MB `sitl.tar.gz`、12 万行日志、1417 行 ×2 的参数快照 `mav_0_1.parm`/`mav_2_1.parm`）全部提交进 git，单次提交膨胀 4.4 万行。任何 clone/fetch/CI 都在为这些一次性产物付费，应立即迁移到 artifact 存储或 `.gitignore`。
2. **升级成本曲线陡峭**：核心侵入面（§3）每增加一处，未来跟进官方 master 的人工 rebase 成本线性增长。按当前 6 个核心文件的侵入规模，每次官方大版本合并预计需要 1-2 天的冲突解决。
3. **测试资产是正向收益**：6 个 SITL 测试（`SkybrushRTKLanding/RTKLoss/RTKExitToLand/RTKHomeRTL/RTKHomeOverride`）+ `show_monitor` 监控脚本 + unittest，这套资产可以随时回归，值得持续投入。

### 2.7 兼容性与可移植性

1. **SITL 代码混入飞行库**：`AC_DroneShowManager` 中 21 处 `HAL_BOARD_SITL` 条件编译（`AC_DroneShowManager.cpp:134-135` 打开 RGB 灯光 Socket、`_Timing.cpp:48,64`、`_Lights.cpp:651,722`、`DroneShow_Constants.h:82-89` 等）。ArduPilot 的惯例是平台差异经 HAL 抽象；在库内直接 socket 编程（即使是 SITL 专用）使该库无法在非 POSIX 目标上干净编译，也让"飞行代码"与"仿真代码"的边界模糊化。应下沉为 `AP_HAL::Utility` 扩展或独立的仿真后端。
2. **构建环境脆弱**：Windows 原生工具链不可用（无 g++），依赖 WSL Ubuntu-24.04；`Tools/gazebo_rtk_test/` 的 Gazebo 联仿测试又引入第三套环境依赖。CI 化（GitHub Actions）是唯一可持续路径。

---

## 3. 结构形式评估（高内聚 / 低耦合）

### 3.1 组件依赖图

```mermaid
graph TD
    subgraph ArduCopter 核心文件[ArduCopter 核心文件（被侵入）]
        COPTER[Copter.cpp<br/>调度器+油门循环]
        MODE[mode.cpp<br/>通用模式框架]
        MG[mode_guided.cpp]
        ML[mode_land.cpp]
        MRTL[mode_rtl.cpp]
        LD[land_detector.cpp]
        ARM[AP_Arming_Copter.cpp]
    end

    MDS[mode_drone_show.cpp<br/>1429 行]
    DSM[AC_DroneShowManager<br/>58 文件/4800+ 行]
    GCS[GCS_MAVLink<br/>GCS_FTP/GCS_Common 被改]

    COPTER -->|50Hz 调度 + 采样调用| MDS
    MODE -->|MODE_DRONE_SHOW_ENABLED 分支| MDS
    MDS -->|状态机驱动| DSM
    MDS -->|绕过标准接口的<br/>guided 目标透传| MG
    MDS -->|复用降落| ML
    MDS -->|触发 RTL| MRTL
    DSM -->|FTP 传输剧本| GCS
```

### 3.2 发现的结构缺陷

1. **横向耦合：模式→模式直接驱动**。`Copter.cpp` 中新增的一组 guided 透传函数（`set_guided_target` 系列，见 `8cffe090ad` diff 中的 doxygen 注释块）表明 SHOW 模式直接操纵 Guided 模式的目标接口，而非通过 `AP_Mission`/`AC_WPNav` 标准导航栈。模式间直接调用违背 ArduCopter "模式是独立状态机、经 `flightmode->run()` 分发" 的架构约定，是循环依赖的温床（Show → Guided → Show 的潜在回环）。
2. **侵入面清单**（本应可封装为库回调或观察者）：

   | 侵入点 | 位置 | 本应的封装方式 |
   |---|---|---|
   | 调度器接入安全检查 | `Copter.cpp` 调度器表 | 已有 `USERHOOK` 或库自持调度 |
   | `throttle_loop()` 调 `sample_rtl_pad()` | `Copter.cpp:764-787` | 由 SHOW 模式 `run()` 自行采样 |
   | `mode.cpp` 通用分支 | `mode.cpp:891-901` | Mode 基类虚函数多态 |
   | `land_detector.cpp` 改动 | 5 行 | 应作为 land detector 的第三方 detector 注册 |
   | RTL 触发 | `mode_rtl.cpp` +14 | 经 `flightmode->exit()` 标准路径 |

3. **头文件过重**：`AC_DroneShowManager.h` 1018 行，包含大量本可前向声明或移入 .cpp 的内容，导致任何引用该类的编译单元（几乎全 ArduCopter）都承受完整依赖链，编译时间与耦合度双输。

---

## 4. 效果评估（架构是否解决问题）

- **核心痛点已解决**：多机编队表演"按 GPS 时间统一起飞、按剧本轨迹飞行、按剧本降落"的链路是通的，且有 `show-validation/final/verified.log`（2126 行）、`regression.log`（2220 行）等仓库内 SITL 验证记录佐证。
- **提效点**：剧本格式（Skybrush `.skyb`）直接加载而非转译为 mission item，省去了 GCS 侧格式转换；`ConfigHash` 用于校验多机剧本一致性，是合理的工程设计。
- **未解决/新造的问题**：为 SHOW 专建的 RTK 降落子系统没有沉淀为可复用能力（对比官方 `AP_PrecLand`），复杂度投入没有转化为通用资产——架构的"剩余价值"低于同等复杂度投入的官方方案。

---

## 5. 实施评估（落地性）

- **人力/时间成本**：库本体 4800+ 行 + 模式 1400 行 + 6 个 SITL 测试，规模可控；但如 §4 所述，每一处核心侵入都是后续版本的持续成本。
- **维护成本**：注释污染与二进制产物入库意味着"下一个接手的工程师"要先做一次清理 commit 才能正常协作。建议立即执行 §7 的 P0 项。

---

## 6. ATAM 场景化分析

| 类型 | 场景 | 风险 |
|---|---|---|
| **敏感点** | RTK 精度门限（`mode_drone_show.cpp:1161`） | 门限过松→偏移降落；过紧→RTK 抖动导致频繁降级。当前无参数化（硬编码），调参需改代码 |
| **敏感点** | Loader 的 `calloc` 大小 | 与剧本规模线性相关，RAM 是硬约束，无优雅失败分级 |
| **权衡点** | 50Hz SHOW 调度 vs 主循环 400Hz 预算 | SHOW 任务挤占时会影响姿态控制最坏响应；未做 WCET 标定 |
| **权衡点** | 逐行注释（教学价值） vs git 历史/合流成本 | 短期教学收益 << 长期维护损失，应移入 docs/ |
| **风险点（非风险但需陈述）** | SITL socket 逻辑在飞行库内 | 条件编译保护下当前无害，但边界一旦失守（如宏漏写）会把仿真 I/O 带上真机 |

---

## 7. 缺陷清单与整改建议

### P0（立即执行，成本极低收益极高）

1. **清除核心库逐行注释**：对 `GCS_FTP.cpp`、`GCS_Common.cpp`、`mode_guided.cpp`、`mode.cpp`、`Copter.cpp` 中纯注释性改动，恢复上游原状，把教学内容沉淀到 `docs/`（该目录已有 5 份中文文档，符合团队习惯）。
2. **移除 buildlogs/ 二进制与日志产物**：加 `.gitignore`、`git rm --cached`，历史产物归档到 release 附件。
3. **提交信息规范化**：后续提交遵循 `Subsystem: description`（如 `Copter: add RTK pad sampling for show landing`）。

### P1（近期重构，降低升级成本）

4. **降落监控下沉**：把 RTK 降落目标判定（`mode_drone_show.cpp:1161-1215` + `Copter.cpp` 采样链路）重构为独立编译单元（如 `AC_DroneShowManager_LandingMonitor`），对模式层暴露 `get_landing_target()` 单一接口；精度门限参数化（`SHOW_RTK_*` 参数族）。
5. **消除模式间透传**：Copter.cpp 中的 guided 目标 wrapper 改为经 `AP_Mission`/导航栈的标准路径，或让 SHOW 模式直接继承/组合 `ModeGuided`（参照官方 `ModeGuidedNoGPS` 的做法）。
6. **拆分 `mode_drone_show.cpp`**：按舞台（takeoff/performing/landing）拆为 `mode_drone_show_*.cpp`，每文件 ≤600 行。
7. **SITL I/O 移出飞行库**：RGB 灯光 socket（`AC_DroneShowManager.cpp:134-135`）改为 `AP_HAL` 抽象或编译期注入。

### P2（长期演进）

8. **Loader 流式化**：分段解析 `.skyb`，加入"内存预算检查 → 分级失败"路径。
9. **CI 化**：WSL/GitHub Actions 跑 `SkybrushRTK*` 六项测试 + C++ 单测，替代手工 buildlogs 归档。
10. **Pyro 互锁文档化**：明确硬件级使能链路与自检流程。

---

## 8. 附录：SITL 验证方法

```bash
# WSL 内构建（Windows 原生无 g++，需 WSL Ubuntu-24.04）
wsl -d Ubuntu-24.04 -- bash -c 'cd /mnt/d/study/firmware/ardupilot && \
  python3 ./waf configure --board sitl && python3 ./waf copter -j8'

# 回归表演降落测试套件（6 项）
Tools/autotest/autotest.py build.Copter test.Copter.SkybrushRTKLanding
Tools/autotest/autotest.py test.Copter.SkybrushRTKLoss
Tools/autotest/autotest.py test.Copter.SkybrushRTKExitToLand
Tools/autotest/autotest.py test.Copter.SkybrushRTKHomeRTL
Tools/autotest/autotest.py test.Copter.SkybrushRTKHomeOverride

# Python 单测
pytest Tools/autotest/unittest/show_monitor_unittest.py
```

本次评估的实机验证结果见 §9。

---

## 9. SITL 验证记录

（待本次构建与测试执行完成后回填）
