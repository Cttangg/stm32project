# XYZ 回程故障原因排查

范围：对照 COM19 实机记录与 F407/F103 当前源码，未修改固件，未继续发送运动命令。此次为故障定位，不启动新的修复轮次。

## 1. 实机事实及直接触发条件

- X 正向 0.1mm 请求 req=1 在 895ms 达到 DONE，双电机反馈接近各自目标。
- 空闲后返回请求先被 not ready 拒绝。测试为恢复控制链路，向节点 1..4 发了 DISABLE，再立即提交回程；因此本次失败属于“从停止状态重新启动”的路径，不能当成连续运动换向失败。
- req=2 的返回请求在 147ms 故障：GROUP、detail=6；组日志 NODE_FAULT、src=TASK、node=2、code=0、sw=0x1030、fb_age=2ms。
- 0x1030 = SYNC_ARMED(0x1000) + CAN_ONLINE(0x20) + ENC_OK(0x10)。ENABLED 和 PID_ACTIVE 均为 0，FAULT 和 GROUP_FAULT 也为 0。说明上位机当时采用的是“已预装载、尚未使能/PID关闭”的反馈。
- F407 `can_group.c:689` 在 RUNNING 中遇到上述使能/PID缺失，立即触发 NODE_FAULT。此条件精确匹配日志。不是本次日志中的编码器错误、心跳超时或位置误差触发。
- 随后的 GROUP_STOP 才会让从机锁存组故障，最终 0x2018 是故障处理后的结果，不能倒推为最初触发原因。

## 2. 主要代码缺口：COMMITTED 与运行反馈之间没有确认阶段

F407 `CanGroup_OnSyncAck()`（can_group.c:510 附近）收齐 COMMITTED 后立即切到 RUNNING；随后的 CanGroup_Task 直接使用缓存 status_word 做使能/PID门禁，未要求该反馈对应本次 COMMIT 后的状态。

F103 COMMIT 会清 pending、启动目标并独立发送 COMMITTED 应答（motor_can.c:801～812）；TPDO1 默认 10ms 周期，状态在构造报文时拍快照。ACK 软件优先级为 CRITICAL，TPDO 为较低优先级，两类报文独立排队。上位机收到应答不保证旧 TPDO 已被新的运行 TPDO 替换。

可触发的时序：

1. 上位机缓存 STAGE 阶段的 TPDO（例如 0x1030）。
2. 从机完成 COMMIT，主机先收齐 COMMITTED。
3. 上位机切 RUNNING，而本轮运行反馈尚未到达或未被消费。
4. 健康检查拿旧状态判 PID/驱动关闭，立即 GROUP_STOP，制造组锁存。

这是已确认存在的状态机缺口，且高度符合本次快照；但没有逐帧抓取 ENABLE/STAGE/COMMIT/TPDO，不能断言实机当时一定按上述完整时序发生，也不能排除真实 ENABLE 未生效或后续停机。特别是 0x1030 本身提示还需复核 ENABLE→STAGE 的排序和反馈阶段。不能用放宽全部运行期故障门禁来掩盖。

修复设计：ENABLE 实际提交后等待各成员新鲜 ENABLED/PID/ENC 健康反馈；再 STAGE/READY→COMMIT/COMMITTED；在有界的启动确认阶段等待本次提交后的非 SYNC_ARMED 运行反馈，之后才进入正式 RUNNING。确认阶段允许等待预期的过渡状态，真实编码器/总线/锁存故障仍立即停止。进入 RUNNING 后保持失能立即停的保护。没有事务编号的 TPDO 仍有相关性限制，需结合提交时间、计数和状态变化，必要时扩展反馈协议。

## 3. 另一个已确认问题：空闲看门狗与受理门禁互相阻挡

- F103 默认 link_timeout=1000ms；组节点用最近控制帧喂狗，而不是 SDO 查询（motor_can.c:1278）。超时上报 0x4002，build_status 设置 FAULT 位。
- F407 仅 ctrl_active 时发送周期控制/NOP（can_master.c:1618）；初始空闲或停止后 ctrl_active=0，缺少独立会话保活。
- Motion_Manager 的 node_fault_free()（motion_manager.c:199）虽然允许 fault_code=0x4002，但紧接着无条件拒绝 status_word 的 FAULT 位。
- 因而通信反馈新鲜、节点 OP，仍不能置零/受理；本次停止帧恢复后置零成功直接印证该现象。

修复设计：统一“会话在线”与“运动参考有效”的语义。增加受监督的空闲 NOP 保活/恢复流程，保持 STOP 后驱动关闭；恢复确认通过后才允许置零/新任务。不要关闭看门狗，不要普遍忽略 FAULT 位，也不要借新运动自动清真实锁存。

## 4. tx_busy/txfail 暴涨的含义

CanPort_SendTagged 在硬件邮箱无空位时也增加 tx_fail（can_bus_port.c:243），tx_pump 随即增加 tx_busy 并留队重试（can_master.c:268）。主循环会反复尝试同一待发帧，因此 10982 次不代表 10982 个报文物理发送失败或丢失。TEC/REC=0、busoff=0 也不支持直接判定为物理总线错误。

已确认统计混合“暂时忙”和“错误”，重试没有邮箱释放驱动/退避。建议区分 BUSY、HAL_ERROR、硬件发送成功/中止及队列等待时间；BUSY 采用中断唤醒或短退避，保留停止优先级和队列截止时间。是否发生异常负载仍需这些数据或 CAN 分析仪确认。txq_drop=2 也可能包含软件取消计数，不能直接认定为物理丢帧。

## 5. 既有测试未暴露问题的原因及后续验证

host_motion/test_motion.c 的 prep_node() 默认把节点设置为 ENABLED|PID_ACTIVE|ENC_OK；drive_group_running() 人工注入 READY/COMMITTED，未模拟停止后 ACK 已到但缓存仍为未使能/预装载 TPDO 的完整时序。现有断言通过不能证明此启动竞态不存在。

后续定向回归需覆盖：

- 初始空闲超过1秒后置零和首次运动恢复，不靠人工 DISABLE 喂狗。
- 停止状态启动时，ENABLE 确认之前不得 STAGE/COMMIT。
- COMMITTED 先到、旧 TPDO 后到或滞留，启动确认不误报；确认超时必须停。
- 正式 RUNNING 后新的 TPDO 显示失能，必须立即停全部参与轴。
- 第一程 DONE、停留超过看门狗周期、再回程，重复多次。
- 邮箱 BUSY 不膨胀错误统计，停止优先及真实失败仍能识别。

修复实施仍交由用户指定的 OpenCode DeepSeek V4.1 Flash high；本轮仅定位和设计，没有修改源码、补写测试或烧录。
