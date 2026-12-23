# SHOW 阶段监测与回放

此工具只读。它根据收到的阶段变化报警，不发送飞行指令，不判断物理间距。
每次运行只监测一场表演中计划起飞的飞机。地面站应先完成机号映射，
给每架飞机分配唯一字符串 ID。多链路可能重复使用 MAVLink SYSID。

## 示例

将下面的示例保存为 plan.json。数字只用于演示，不是飞行建议。

```json
{"timeout":3,"flights":[{"id":"A","launch_by":2,"perform_by":6,"end":20}]}
```

从仓库根目录运行以下 PowerShell 命令。预期依次输出 STILL_WAITING、
LATE_TAKEOFF、CLEARED、LOITER 和 STALE。

```powershell
@'
{"t":2,"id":"A","message":"DATA16","type":91,"data":"0000000000000002000000000000"}
{"t":3,"id":"A","message":"DATA16","type":91,"data":"0000000000000003000000000000"}
{"t":6,"id":"A","message":"DATA16","type":91,"data":"0000000000000004000000000000"}
{"t":7,"id":"A","message":"DATA16","type":91,"data":"0000000000000006000000000000"}
{"t":10}
'@ | python Tools/scripts/show_monitor.py plan.json
```

## 接入地面站

所有时间单位为秒。用地面站单调时钟相对共同开演时刻的接收时间 t，
按接收顺序输入。不要使用包内的 elapsed_time，它可能是取整后的场景时间。
每架飞机分别指定最晚进入起飞阶段的时间 launch_by、最晚进入表演阶段的时间
perform_by 和正常退出表演阶段的时间 end。到 end 即停止该机检查。
请计入分批起飞和通信延迟。暂停、变速、集体返航后原计划可能失效，应重新核对。

从已校验的 MAVLink 消息中提取 DATA16 或 DATA96 的 type 和 data。
data 是解码后的字节数组，按消息 len 截取后转十六进制，保留补齐的尾部零。
集成 Python 时可直接调用 monitor.packet(t, drone_id, msg.get_type(),
msg.type, bytes(msg.data[:msg.len]))。仅 0x5b 状态包更新接收时间。
必须由独立定时器定期调用 monitor.tick(t) 或写入只有 t 的行，即使完全收不到包。
输入停止时命令行不会自行计时。监视进程退出、数据源断开和解析错误需单独报警。

只在报警发生变化时输出。NO_STATUS 表示从未收到，STALE 表示超过 timeout 未更新。
LAUNCH_UNCONFIRMED 表示截止时只有早先的等待状态，STILL_WAITING 表示截止后仍收到等待状态。
LATE_TAKEOFF 要求先观察到超期等待，STILL_TAKING_OFF 表示到期仍处于起飞阶段。
LOITER 表示报告了悬停阶段，POSITION_WARNING 表示表演中位置异常标志置位。
CLEARED 只说明本次检查条件解除。丢包、延时或乱序会影响判断。阶段不能证明飞机已离地、
已停止移动或已恢复安全间距。现场使用前请先用真实地面站记录回放、核对时间和机号。
