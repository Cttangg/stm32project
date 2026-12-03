# 完整任务运行与慢步骤记录

`tools/run_job_trace.py`通过F407调试串口调用现有`job start`：Y避让16mm（电机正转2圈）→新HELLO/DETECT→Y回位→执行全部目标→XYZR回零。只运行一轮，不重复抓取、不自动重试。当前机械X/Y=8mm/r、Z=2mm/r，需配套新的Y=8主机固件。

## 使用

要求Python 3.9以上及pyserial。先关闭占用调试串口的工具，树莓派识别程序和UART应已就绪。

```powershell
python -m pip install pyserial
cd D:\stm32project\stm32_CAN_UPPERMACHINE_f407ver
python tools/run_job_trace.py --port COM14
```

默认沿用已有INIT和软件零点，必须从XYZ零位、Z吸附高度开始。主机仍会执行自己的回零位置和节点健康检查。脚本检查X组为节点1、2，拒绝三节点组；不会自动改组。

若刚上电，且**确认当前位置就是XYZ机械零点，Z在吸附高度**，显式初始化并设零：

```powershell
python tools/run_job_trace.py --port COM14 --init --zero-current
```

只监控已有任务，不启动、不设零、不初始化、不发停止：

```powershell
python tools/run_job_trace.py --port COM14 --monitor-only
```

默认每0.5秒轮询Job/Pick，每2秒采集完整诊断；阶段改变也可触发快照，但限制频率。实际采样周期包含串口响应时间，快照较长时会延后下一次轮询。新版按实际位置差、速度、反馈新鲜度和保持状态分类，正常长行程不会因为超过5秒而提示异常。`--slow-seconds`表示同一类等待持续多久才提醒，不改变固件超时。

```powershell
python tools/run_job_trace.py --port COM14 --slow-seconds 3 --detail-seconds 2 --max-seconds 900
```

## 输出与判断

默认输出目录为`%USERPROFILE%\Documents\Job_Trace_<时间>`；也可用`--output <尚不存在的目录>`指定。

| 文件 | 内容 |
| --- | --- |
| `steps.csv` | Job阶段及每行Pick步骤的观测起止时间、耗时 |
| `nodes.csv` | 五节点位置、目标来源、角度差、速度、保持状态、故障、反馈年龄 |
| `can.csv` | CAN错误计数及收发统计的时间序列 |
| `diagnostics.csv` | 行进/近目标等待保持/无进展等分类、等待节点及证据 |
| `pid_config.json` | 启动前只读获取的五节点PID参数、死区、保持速度门槛、稳定时间及STEP计数 |
| `events.jsonl` | 每次TX/RX原始字节、响应延迟、状态、慢步骤提醒、完整回复 |
| `serial.log` | 可直接阅读的全部串口交互 |
| `summary.json` | 最终结果、慢步骤清单、耗时、脚本异常 |

## 新版等待分类与离线回放

- `TRAVEL`：至少一个相关节点仍有明显速度或位置差在减小；X先到、Y仍在长距离行进也属于此类，不触发持续等待提醒。
- `WAIT_HOLD`：相关节点均接近目标且速度小，但有节点未进入HOLDING。连续观测5秒后提示具体节点，并记录`axis_state`，帮助识别Motion已DONE而Pick仍等待的情况。
- `WAIT_START`：主运动状态明确显示相关轴尚未启动；不当作已经运动但卡住。
- `NO_PROGRESS`：仍远离目标，既无明显速度，也未观测到位置差减小；持续后提醒排查，不直接宣判机械卡死。
- `WAIT_OTHER_GUARD`：所查相关节点都已保持，但步骤尚未推进；提醒检查其他条件，不能据此猜测ACK等内部原因。
- `INSUFFICIENT_DATA`：目标未知、反馈年龄超过100ms或状态不可靠；不归因于HOLDING。
- `PHASE_CHANGED`：快照前后任务/步骤变化，放弃本次等待判定。持续时间遇到阶段、目标或等待节点变化会重置。
- `WAIT_VISION`/`WAIT_CONTROL`：视觉或其他业务等待，不按电机卡住处理。

近目标参考值按日志导程及毫米要求换算，当前X/Z为2°、Y为0.5°、R为0.4°，速度参考值为2°/s，仅用于诊断，未修改任何控制容差或HOLDING条件。`remaining_hint_s`仅是当前误差/速度的提示值，不是轨迹预计完成时间。串口输出仍不包含从机`vel_ref`，因此无法用脚本确认内部参考速度条件是否阻止保持。

## PID参数与缺失内部量

自动执行模式默认在`job start`之前，串行读取节点1～5的实际profile、细分、P/I/D、进入/退出死区、保持速度门槛、稳定时间、静摩擦补偿及STEP计数。不会写参数；这些额外读取会增加启动准备时间，主机记录的任务elapsed不包含它。只读监控模式不读取参数，避免在活动Job中发送禁止的SDO。

`diagnostics.csv`的evidence会区分：主机尚未确认启动、误差尚未进入实际PID死区，以及已经进入死区但仍未保持。`p_only_velocity_hint_dps`只是使用运行前P值的估算，忽略I/D/前馈，绝不是实测`vel_ref`；当估算超过保持门槛时只给候选原因。运行中固件可能改变参数，启动前读回不等同于全程参数跟踪。

当前F407丢弃TPDO2中的`vel_cmd/vel_ref`，活动Job禁止`rd`；稳定计时也未暴露。脚本不绕过门禁、不临时停止任务取数。`nodes.csv`预留`vel_cmd_dps`、`vel_ref_dps`、`step_count`、`settle_acc_ms`和`pid_diag_age_ms`，固件未提供就留空；`summary.json`明确列出缺失字段。仅在未来诊断输出明确提供对应单位、且年龄不超过100ms时，才引用内部参考速度给出实测证据。

终态再次读取STEP计数，整轮起止变化保存在`summary.json`的`step_counter_windows`和事件日志中。它不是卡顿期间的连续采样，不能据此判定卡顿时是否发出脉冲，计数还可能受方向抵消/复位影响。要区分脉冲未输出与机械未响应，仍需增加固件只读诊断或外部脉冲测量。

若要保持原来的准备流程，可跳过新增读回：

```powershell
python tools/run_job_trace.py --port COM14 --skip-pid-baseline
```

字段读取被明确拒绝时记录为不可用；通信超时则中止本轮，不重发请求、不在尚未启动时发送停止。没有修改主机/从机固件，也不要求重烧。

已有日志可直接回放，无需机构运动或安装pyserial，也不会修改原日志：

```powershell
python tools/run_job_trace.py --analyze "$env:USERPROFILE\Documents\Job_Trace_20261129_150626_424577"
```

结果写入原目录下新的`analysis_<时间>`目录，包含`analysis.json`和`diagnostics.csv`。旧日志使用前后相邻轮询确认阶段一致；短暂停顿或跨阶段样本可能不计入，结果是保守的观测，不代表完整控制周期状态。

优先按`steps.csv`的`duration_s`找慢步骤，再对照同一时间的`nodes.csv`和`events.jsonl`：

- `XYR_PLACE`：检查X/Y是否完成、R是否HOLDING、R角度差是否持续接近或超过0.4°，以及速度是否仍变化。
- `Z_*`、`XY_GRAB`：检查相关节点位置差、保持状态和反馈年龄。关注是否目标未发出，或位置已近目标但状态仍未满足。
- `HELLO`/`DETECT`：查看`vision status`的ACK、重试、CRC/格式错误、结果数和树莓派对应会话日志；识别等待长不等于电机问题。
- 所有阶段：比较CAN的TEC/REC、BUSOFF增量，节点EMCY、SDO错误和反馈年龄是否增长。

运行中只使用固件允许的只读命令。`motion_manager`表示主机运动目标，`sent_control_cache`表示已发送控制缓存；两者均不证明从机实际PID目标。缺少可靠目标时留空，不把无效`tgt=0`当成真实目标。终态再用SDO读取`0x2100`，来源为`slave_sdo_2100`。

位置与目标是顺序采样；运动中的`error_deg`只作排查线索，不能直接作为稳态精度。调试口记录不是控制周期跟踪，100/200ms的短步骤可能漏采，步骤时间存在轮询延迟。新增快照也会增加调试口及少量CAN负载，应结合轻量轮询比较，不能据此单独认定根因。

## 故障和中断

主机进入FAULT时先保留原始`job status`/首次故障，不自动清故障、恢复运动或释放电磁铁。终态SDO诊断失败也不会覆盖已记录的任务故障。

自动启动模式下，Ctrl+C、脚本超时或通信异常会尝试一次`job stop`并记录停止是否确认；断线时无法保证命令送达，需要人工确认。只读监控模式不发送停止。任务请求响应超时不重发，避免重复运动。串口错误、拒绝、初始化失败均写入日志。

本脚本经模拟串口测试，尚未在实机运行；仅执行脚本测试不会打开串口或发运动：

```powershell
python -m unittest discover -s tests -p test_job_trace.py -v
```


2026-12-01：自动执行前核对主机读回导程必须为X=8、Y=8、Z=2mm/r；不匹配或缺少读回时拒绝启动，且在INIT/设零之前拒绝。`--monitor-only`和`--analyze`仍可用于旧配置，旧日志中的Y=2mm/r采用2°诊断阈值，不修改原数据。`summary.json`新增`mechanics_pitch_mm`。
