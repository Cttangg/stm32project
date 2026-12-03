# XYZ 实机故障修复，第1轮

用户已授权修复。Codex 负责架构、文档和验收；你负责代码及测试。仅使用 opencode-go/deepseek-v4.1-flash high，禁止子代理和其他模型。最多两轮：本轮实现，之后仅一次定向复审修正。不要自行开展额外多轮重构。

工作项目 D:/stm32project/stm32_CAN_UPPERMACHINE_f407ver；从机 D:/stm32project/stm32_42MotorDriver_f103ver。先读从机 docs/XYZ回程故障原因排查.md 与 docs/COM19_XYZ实机验证记录.md。保留全部已有用户修改；先保存涉及文件的临时基线。禁止 git reset/checkout/clean/commit/push，禁止烧录、串口或运动控制，禁止输出环境凭据。

## 必须解决

1. X组 ENABLE→STAGE→COMMIT 启动确认竞态：当前 COMMITTED 全到即 RUNNING，缓存 sw=0x1030 导致 NODE_FAULT。逐条复核假设，特别确认 ENABLE/STAGE 实际顺序、ACK与旧TPDO关系；别把推测当作已证实根因。
2. 增加有界使能确认：ENABLE 实际提交并收到更新的 ENABLED/PID/ENC 健康反馈之后才允许 STAGE。COMMITTED 后增加有界运行确认，旧预装载反馈不能被立即判为运行中失能；确认各成员本次提交后的健康非ARMED反馈后才发布RUNNING。时间/计数代次、STOP取消和回绕处理完整。真正运行后失能/编码器坏/总线故障立即停止，不能宽泛忽略状态位或加固定盲延迟。
3. 空闲看门狗导致0x4002与FAULT门禁阻断置零/受理：独立会话保活或有界恢复，让初始在线静止、停止后静止均能恢复健康。NOP不能使能或改变目标，不得恢复旧运动，不得清真实锁存，不得关闭看门狗。不能以简单忽略FAULT位解决；区分控制参考超时与主站会话在线的语义，重点检查TRACKING状态。优先主机修复；必要从机改动必须说明原因及资源影响。
4. mailbox BUSY 与真实错误分开统计，避免主循环每次忙都增加txfail。提供有界重试/适度退避而不损害STOP优先、SDO截止、保活；不要把BUSY视为成功。txq_drop包含取消，报告准确说明。若本轮不宜改统计ABI，至少补独立计数和清晰CLI输出。
5. 检查Motion_Manager与CanGroup新增阶段衔接；故障清除必须显式且受健康条件约束，提供可用CLI恢复入口（若已有则复用），不可依赖重启或手工DISABLE争抢时间窗。

## 验证

用真实模块+HAL/CAN stub补行为回归：停止后的未使能起点；ENABLE确认前不STAGE；ACK先于新TPDO；旧TPDO乱序/同tick/延迟；确认超时停全组；RUNNING后新失能即停；初始空闲超时恢复；DONE停留超过看门狗周期再次往返；停止后NOP不复活；邮箱忙及STOP优先。避免初始全设HEALTHY掩盖时序。说明协议没有TPDO事务编号的相关性边界。

运行主机现有五组脚本tests/host、host_port、host_uart、host_cli、host_motion以及ARM构建；修改从机则跑相关从机测试及ARM构建。工具链在LOCALAPPDATA/stm32cube/bundles，host GCC在C:/mingw64/bin。使用UTF-8文档。

交付主机 docs/XYZ实机故障修复报告.md：根因证据、修复状态机、改动文件、测试命令与断言数、ARM资源、串口恢复/运动步骤、剩余边界。报告哪些为静态推断、哪些已由新增测试复现。完成本轮后结束返回，等待Codex最终一次定向审查。不得宣称实机已经通过。
