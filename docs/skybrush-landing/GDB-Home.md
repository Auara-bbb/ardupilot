# 用 GDB 验证 SHOW 设置 Home 失败后是否继续解锁

2026-12-25 在本机 WSL 的 SITL 中完成自动和手动验证。**已复现**。在已授权、距计划起飞约 6 秒时，强制本轮 Home 更新返回失败，GDB 依次停在错误处理、尝试解锁、解锁成功和重新上锁分支。没有连接真实飞控。本文与测试脚本由 AI 辅助编写。

## 1. 本机检查

| 项目 | 检查结果 |
| --- | --- |
| Windows 工程 | `D:\study\firmware\ardupilot`，分支 `SeryFC-4.7-show`，HEAD 为 `af40677412`，有未提交修改 |
| 系统 | WSL 2，Ubuntu-24.04，发行版 24.04.5 LTS |
| 工具 | GNU GDB 15.1、GCC 13.3.0、Python 3.12.3、pymavlink 2.4.50 |
| Python 环境 | `~/venv-ardupilot`，启动脚本会自动激活 |
| 当前调试固件 | `build/sitl/bin/arducopter`，61,904,488 字节，含 DWARF 调试信息，编译数据库中 SHOW 为 `-g -O0` |
| GDB 兼容性 | 已实际解析源码、打印局部变量、注入返回值并命中成功分支。系统 ptrace_scope 为 1，采用 GDB 直接启动 SITL，无需附加到其他进程 |
| 源码 | 当前 `mode_land.cpp` 首尾已无 Markdown 围栏。本次使用现有固件副本，没有重新编译，无法据此保证所有未提交修改均已编入 |
| 独立实验目录 | `/home/ljl/show-gdb-czNvBE`。保留了自动和手动入口。未改原工程的飞控、自动测试、舞步或固件 |

本次使用固件的 SHA-256 为 `a840432c00399e652cdf25fb86c88c89e99af37e6c4d3aef27ed773bf4d01b7a`。这个目录保存的是调试快照，修改原工程后不会自动同步。实验目录中 `build/sitl/bin/arducopter` 是 GDB 启动脚本，实际固件为同目录的 `copter.elf`。

## 2. 先跑一次自动验证

只在软件仿真中使用。先退出自己打开的其他 SITL 实例，避免占用 5760 端口。打开 PowerShell，输入：

```powershell
wsl -d Ubuntu-24.04
```

进入 Ubuntu 后运行：

```bash
cd ~/show-gdb-czNvBE
./debug.sh
```

等待终端恢复提示符。无需单独启动 MAVProxy、Gazebo、另一个 SITL 或 GDB。最近一次实际输出如下，剩余时间每次略有不同。

```text
B1 remaining=6.019
$1 = DroneShow_WaitForStartTime
$2 = false
B2 error_start
B3 try arm
$3 = DroneShow_Error
$4 = false
B4 arm succeeded
$5 = DroneShow_Error
B5 disarm
$6 = DroneShow_Error
$7 = true
AT-0008.1: AP: Could not set home position, giving up
AT-0008.1: AP: Arming motors
AT-0008.2: AP: Disarming motors
AT-0008.5: Final armed=False
```

**判断依据**　B3 的状态是 Error，说明错误后仍尝试解锁。B4 命中的是实际调用 arm 成功的分支。B5 进入的是检测到已解锁后执行 disarm 的分支。最终上锁不能排除中途解锁。

实验副本复用了 `SkybrushRTKLanding` 的准备步骤，加载 `hover_3m.skyb`，配置 `SHOW_OPTIONS=16` 和 `SHOW_SYNC_MODE=1`，先授权再排期约 6 秒后起飞。测试结尾改为等待 Home 失败消息并记录最终解锁状态。**这里的 PASSED 只表示故障场景脚本运行完成**，不能作为安全检查通过或正常降落用例通过的证据。原测试保存在 `before.py`。

## 3. 手动单步复现

完成自动测试后，在同一个 Ubuntu 终端运行：

```bash
cd ~/show-gdb-czNvBE
./debug.sh manual
```

看到 `Stopped at line 488` 和 `(gdb)` 后，再逐条输入以下命令。手动入口通过 GDB Python 转发单行命令。每执行一次 `c` 都建议用 `bt` 确认当前位置。不要直接粘贴全部命令。此入口用 `done` 收尾。

### 第一步　确认故障注入位置

```gdb
p time_until_takeoff_sec
p _stage
p _home_position_set
bt 3
```

应停在 [wait_for_start_time_run() 第 488 行](../../ArduCopter/mode_drone_show.cpp#L488)，剩余约 6 秒，状态为 `DroneShow_WaitForStartTime`，Home 标志为 false。另两处调用在第 408、1424 行，分别与进入等待和授权变化有关，不能在这些调用上注入本次故障。

### 第二步　仅强制本次 Home 更新返回失败

```gdb
tbreak ModeDroneShow::try_to_update_home_position
c
bt 3
```

确认第 0 帧为 `try_to_update_home_position()`，第 1 帧为 `wait_for_start_time_run()` 第 488 行。只有符合这两个条件才执行：

```gdb
return (bool)0
```

这会让当前函数直接返回 false，跳过本次更新。它验证的是调用方如何处理失败，无法证明某类真实 GPS 故障一定会导致 Home 更新失败。

### 第三步　设置四个临时断点

```gdb
tbreak ModeDroneShow::error_start
tbreak ModeDroneShow::try_to_start_motors_if_prepared_to_take_off
tbreak mode_drone_show.cpp:1582
tbreak mode_drone_show.cpp:1363
info breakpoints
```

`tbreak` 仅命中一次。上述行号针对这次验证的文件版本。

### 第四步　确认错误处理入口

```gdb
c
bt 2
```

预期第 0 帧为 [error_start() 第 1353 行](../../ArduCopter/mode_drone_show.cpp#L1353)，第 1 帧来自第 491 行。此时尚未执行完阶段切换，下一步再判断状态。

### 第五步　确认 Error 后仍调用解锁逻辑

```gdb
c
p _stage
p _home_position_set
bt 3
```

预期输出 `DroneShow_Error` 和 `false`，第 0 帧为解锁尝试函数，第 1 帧回到[同一个等待函数第 538 行](../../ArduCopter/mode_drone_show.cpp#L538)。建议截取这两个变量和调用栈。

### 第六步　确认实际解锁成功

```gdb
c
p _stage
bt 3
```

检查第 0 帧是否到了[第 1582 行](../../ArduCopter/mode_drone_show.cpp#L1582)。第 1577 行的 `AP::arming().arm(..., true)` 返回成功才会走到这里。只停在函数入口无法证明解锁成功。

### 第七步　观察重新上锁

```gdb
c
p _stage
p _motors_started
bt 3
```

预期为 `DroneShow_Error`、`true`。第 0 帧位于 [error_run() 第 1363 行](../../ArduCopter/mode_drone_show.cpp#L1363)，第 1 帧为 `ModeDroneShow::run()` 第 190 行。此时即将调用 disarm。输入：

```gdb
done
```

脚本关闭断点，继续处理仿真并退出。终端应出现 `Disarming motors` 和 `Final armed=False`。GDB 暂停会改变运行时序，不要用此处的时间差测量解锁持续时间。

## 4. 证据和排查

在实验目录执行以下命令，查看自动断点栈和最近一次自动测试消息：

```bash
cat trace.log
grep -E 'Could not set home|Arming motors|Disarming motors|Final armed' run.log
diff -u before.py Tools/autotest/arducopter.py
```

`diff` 有输出时返回 1 属正常。每次运行会更新 `run.log`。首次自动验证留存在 `first.log` 和 `first-test.log`，首次成功的手动场景消息保存在 `manual-test.log`。手动模式建议直接截图保存变量和调用栈。

- **提示 5760 被占用**。执行 `ss -lntp 'sport = :5760'`，确认并退出自己的旧仿真实例。
- **提示舞步文件存在**。先确认没有实验在运行，只在实验目录检查 `collmot/show.skyb`，将上次中断遗留的文件另存。不要移动原工程的舞步文件。
- **继续后没有预期输出**。先用 `bt 3` 确认实际栈帧。若错过注入位置，输入 `done` 结束本轮，再运行手动入口。没有观察到意外解锁时，不应只凭最终上锁就判定问题修复。
- **准备验证新固件**。当前快照只验证本次二进制。重新构建后需同步固件与源码，重新核对断点行号。修复判据是已进入 Error 且同轮解锁调用为零，同时正常 SHOW 起飞和降落用例仍通过。
