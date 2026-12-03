# 自动任务总入口

## 入口与前提

- `job start`：新识别并自动执行完整流程。
- `job capture`：仅完成避让、识别和返回，停在READY，不执行取放。
- `job execute`：仅执行一次最近成功job capture的未消费缓存，不重新识别；受理成功后不能重复执行。
- `job status`：查询阶段、缓存、目标数量、会话和错误。
- `job stop`：活动时停止本轮；READY时只撤销缓存，不介入独立手动运动。不自动回零或释放电磁铁。
- `job clear`：确认已停止后清除总流程故障，缓存作废，不会自动续跑。

机构先置于本轮XYZ实际零位，Z为吸附高度；等待CAN INIT READY后用pick zero捕获软件原点。总入口要求XYZ仍在该零位附近，不自动设零。R基准继续使用编码器0刻度。

## 总流程

1. 检查零点、INIT、节点、反馈、故障与运动占用。
2. Y定位到逻辑−16mm，等价于move 3 +2圈；使用运动管理器的受限避让入口。
3. 到位且静止后创建新视觉session，HELLO握手成功才发空载荷DETECT。
4. 最多等待60秒识别结果；校验协议、CRC和本轮session/seq，缓存0～5个目标。
5. Y回软件0mm并确认静止。
6. capture模式停在READY；start模式自动调用execute。
7. execute调用既有Trajectory_Start，将识别数据转换为PickRow并由Pick步骤表执行。

普通任务Y坐标范围仍从0mm开始；新增的Motion_SubmitYClearance仅允许−16～0mm，不放宽普通坐标校验。视觉会话与CAN INIT会话仍是独立协议。

## 每个目标的动作

Z搬运高度6mm → R回编码器0 → XY到抓取点 → Z降到0 → 两路输出ON并等待两路确认 → 等200ms → Z升6mm → XY搬运且R转到目标绝对角 → Z降0 → 两路输出OFF并等待两路确认 → 等100ms → Z升6mm → R回0。

下一行保持Z=6mm直接去抓取点；最后一行后XY回0，再将Z降至0。非空任务完成时XYZ回捕获零位、R回编码器0。识别数量为0时不启动取放，Y返回后完成。

两路输出默认节点5，掩码0x03；每路仍可用output命令独立调试，取反位仍在从机配置。逐路SDO不是原子操作；若中途失败，任务停止并保留已经设置的输出，不自动反向操作。

## 使用示例

```text
init status
pick zero
job start
job status
```

分阶段检查：

```text
job capture
job status
vision result
job execute
job status
```

必须等job status显示READY后再execute。缓存由总流程单独保存，不会因为打印vision result而消耗。手动移动、重设零点或重启节点后，execute会复核原始编码器基准和坐标代次，不能以新零点误用旧识别坐标。

原有move、group、axis、pick、vision、output等分步调试入口保留；Job活动期间只允许状态查询和停止，避免覆盖流程。识别完成后不暂停拔线，自动返回并执行；CAN故障或BUSOFF计数增加会停止流程。

本实现验证新HELLO/DETECT及本轮响应，树莓派仍须正确响应新请求并重新采图。软件测试与编译已完成，未烧录或进行真实运动验证。


## 按轴机械参数

当前实装X/Y=8mm/r、Z=2mm/r，参数集中在`axis_mechanics.h`，见[Axis_Mechanics.md](Axis_Mechanics.md)。


XYZ速度、加速度和到位阈值已统一为毫米参数表，Pick只配置R角速度；见[Motion_Parameters.md](Motion_Parameters.md)。


## 暂缓的已知隐患

用户决定暂时保持X双电机偏斜阈值停机默认关闭，暂不实施轴协调层；现有启动确认和故障联停继续保留。详情见[X_Axis_Skew_Deferred.md](X_Axis_Skew_Deferred.md)。


缓存一次性执行、首次故障与显式恢复规则见[Task_Lifecycle.md](Task_Lifecycle.md)。
