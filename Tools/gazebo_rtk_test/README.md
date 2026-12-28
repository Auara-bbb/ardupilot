# Gazebo Sim 下的 RTK 返航降落对照实验

在 WSL Ubuntu 24.04 的 ArduPilot 根目录运行。需要已编译的
`build/sitl/bin/arducopter`、Gazebo Harmonic、`~/ardupilot_gazebo` 中的
Iris 模型和已编译插件。Python 3.12 虚拟环境需要 pymavlink、numpy、matplotlib，
系统 Python 提供 gz.transport13 与 gz.msgs10。

```bash
source ~/venv-ardupilot/bin/activate
python Tools/gazebo_rtk_test/run.py --rounds 3
```

每轮运行两次，奇数轮先运行普通 RTL，偶数轮先运行 RTK RTL。
默认无界面，追加 `--gui` 可在有图形支持的环境中观察每架次。
不需要打开 MAVProxy 或预先启动仿真。程序只控制自己启动的本机
JSON SITL 实例，使用独立的 Gazebo 分区、模型副本、参数文件、EEPROM
与日志目录。请串行运行，保留 SITL 实例号 42 给此工具。
工具直接使用已有二进制文件，改动固件后须先重新编译 SITL。

## 每架次流程

1. 启动 iris_runway 和 iris_with_gimbal，通过 Gazebo 话题
   `/world/iris_runway/pose/info` 采集模型世界坐标。
2. 读回 PLND_ENABLED=0、SIM_GPS1_ACC=0.02 和 SHOW_OPTIONS。
   普通组为 0，RTK 组为 32。等待模拟 GPS 报告固定解。
3. 记录解锁前模型原点。GUIDED 起飞至 5 m，向北飞 20 m。
   水平位移超过 19 m 后等待 3 秒，再请求 RTL。
4. 等待自动上锁，再等 2 秒仿真时间。计算此时相对起飞点的
   水平距离。该值包含触地后的滑移，不代表首次触地误差。
5. 每架次退出后释放子进程，保存结果并更新图表。按 Ctrl+C 可中断。

## 结果与判定

默认输出到 `~/gazebo-rtl-results/rtl-*`。用 `--output 路径` 指定父目录。
在 WSL 中可用 `explorer.exe .` 打开当前结果目录。
如需重新绘制已完成的结果，在仓库根目录执行
`python Tools/gazebo_rtk_test/run.py --report 结果目录`。

- `summary.csv` 每行一个架次，记录分组、状态、锁定、接管、降级、XY 偏移和水平误差，单位为米。
- `trajectory.png` 包括相对起飞点的平面航迹和高度剖面。
- `landing_scatter.png` 的单位为厘米，虚线圆半径为 15 cm。
- 各架次目录保存 `pose.csv`、`endpoints.csv`、`events.txt`、`trial.parm`、
  `sitl.log`、`gz.log` 和飞控日志。位姿时间是 Gazebo 仿真秒。

普通组要求没有 RTK 锁定、接管和降级事件。RTK 组要求锁定和接管、
无降级且误差不超过 0.15 m，与仓库 SkybrushRTKHomeRTL 的距离上限一致。
普通组保留原始误差供比较，不应用此上限。FAIL 会继续下一架次，
ERROR 表示执行中断，需要检查日志。存在任意失败或异常时程序以非零状态退出。
组内均值和 P95 包含有落点数据的失败架次，避免只统计成功样本。

此实验覆盖普通 RTL 的 RTK 修正路径，不执行 SHOW 编队任务。
模式接管消息能证明控制路径被选中，不能证明施加了多大的修正量。
SIM_GPS1_ACC 是模拟精度设置，不能替代独立的定位漂移、风扰或接收机故障试验。
本工具没有主动随机化初始条件，重复同一场景仅用于观察重复性。

本工具由 AI 辅助编写，限仿真使用。
