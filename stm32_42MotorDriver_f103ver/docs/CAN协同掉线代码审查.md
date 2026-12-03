# CAN 协同掉线代码审查（只读）

日期：2026-11-04。范围：F103 Core/Lib/can.c、motor_can.c、main/IRQ 与 F407 Core/Lib/can_bus/can_bus_port.c、can_master.c、can_group.c、motor_profile.c。未修改源码，未做总线实机测试。行号为审查时版本。

## 判断

代码存在足以制造假超时、复位顺序错误及通信丢帧的确定问题。尚无现场日志，不能断言某次历史掉线唯一原因；优先查时间基准及发送顺序，不能先把超时阈值调大掩盖问题。

## P1：从机时间快照早于接收处理，导致无符号下溢假超时

motor_can.c:1066 先保存 now，1068 消费队列；handle_frame:964 用较新 HAL_GetTick 更新 last_any/last_ctrl，STAGE 也更新 pending_time。若跨1ms，例 now=1000,last_ctrl=1001，则 (uint32_t)(now-last_ctrl)=4294967295，立即超过50/200/1000ms阈值；pending超时也可误触发。该问题在委派前备份中已存在（915/917/824），不是此次驱动修改才引入。

表现：物理总线无错、主机maxgap正常，从机0x4002、组故障/预装载REJECTED；节点越多、收队列越长，跨tick机会越多。修复设计：接收事件使用ISR时间戳f.tick，处理完再取得统一当前时间；比较时必须有明确时间先后及回绕策略。不要用旧快照与未来时间相减。

## P1：主机存在同类“先取now、后消费新帧”问题

can_master.c:828 固定now，831消费队列；心跳/TPDO使用f.tick_ms，ISR可在now取得后继续收帧。847/861对更新到较新tick的last_hb/last_fb做无符号相减，制造HB_STALE/FB_STALE。组RUNNING见fb_stale立即GROUP_STOP。接收队列清空后刷新now，且保留真实接收时间与明确比较语义。

## P1：主机优先队列交换删除打乱同优先级顺序

can_master.c:52-73 选择最高优先级项后与tail交换再弹出，破坏剩余FIFO。按原算法独立内存演算：输入 RESET1,RESET2,START1,START2,START1b,START2b,NOP1,NOP2（NMT=2,CTRL=0），输出 NOP1,NOP2,START1,START2,START1b,START2b,RESET1,RESET2。CanGroup_Reset:389-394正按此结构入队；NOP可由下一主循环send_ctrl追加。结果从机最后处于BOOTUP，主机可能持续RESET_TIMEOUT。应采用稳定优先队列，且Reset→确认→Start作为事务，不靠重复排入Start赌顺序。

## P1：发送“成功”只表示入队/入邮箱，但状态和计时已经推进

can_master.c:798-820 在tx_enqueue前清pending、递减重发、增加ctrl_tx、更新maxgap；忽略enqueue失败。SDO:123/179同样未确认入队即sent=1并启动50ms计时。STAGE/SYNC/STOP/ENABLE的公开API也忽略失败。队列满可丢真正命令，NOP却继续正常；maxgap=10ms只证明调度过，不证明线上送达。

队列深度16，组Reset一次3*N帧，N>=6时空队列也装不下；四节点12帧加普通流量也容易耗尽。当前STOP和COMMIT与普通NOP同软件优先级，满队列时无紧急保留位、不驱逐过期NOP。应分离排队、邮箱提交、TX完成、应用ACK状态；关键帧须反馈失败，SDO计时从实际发送启动。

## P1：主机单次发送而无TX完成/失败重试

can_bus_port.c:113 AutoRetransmission=DISABLE，Send只检查AddTxMessage；未开启/处理TX完成状态，未依据TXOK/ALST/TERR回补。HAL库的TX IRQ路径区分这些位，但上层没有闭环。进入邮箱不等于赢得仲裁/发送成功。协同情况下多个从机同时TPDO/ACK/EMCY增多，发送失败/仲裁丢失不会体现在当前tx_frames/maxgap中。需选择明确重传策略；无重传模式必须按TX结果对关键帧重试并保序，不能仅靠多发几次Start。

## P1：本轮新增统一RaiseFault停机破坏PTP语义

motor_can.c:260附近对所有RaiseFault无条件mcan_emergency_stop；Task:1155每次link/ctrl超时调用RaiseFault，因此即使未分组PTP的fatal=false也被停机。此项为本次底层委派新增回归，应修订“报告故障”和“执行安全动作”的职责；CAN具体模式决定停机策略。本次审查不修改。

## P1/P2：组完成/停止的主从状态不一致

主机CanGroup_Stop(USER):342广播GROUP_STOP，但350分支主站回IDLE且清锁存；从机GROUP_STOP:774锁存group_fault，主站认为可再启动、从机拒绝，必须Reset。RUNNING把0x4002视为可忽略，但实际从机可能已禁PID；主站不要求PID_ACTIVE/ENC_OK，也未按状态字FAULT统一停组，可能直到运行超时。应区分正常停止/故障锁存，并按实际状态确认停止及恢复。

## P2：从机无可靠TX排队，反馈和故障可静默丢失

can.c:118邮箱满直接失败；motor_can.c先更新hb_last/tpdo_last再尝试发送，无优先级、重试。EMCY先更新g_last_emcy再发送，失败则相同故障不再自动重试。SYNC_ACK同样可能失败，只有主站重试间接补救。TPDO/HB可占住三邮箱，高优先级故障仍无法进入。当前没有TX完成/邮箱驻留时间/硬件FIFO溢出统计，rx_dropped仅软件环形溢出，不能凭rx_dropped=0排除FIFO丢帧。

## P2：接收新鲜度、帧合法性与组序号判定不严

从机handle_frame忽略f.tick，积压老帧消费时被当“刚收到”；SYNC在验证组号/action/DLC前喂控制看门狗，其他组SYNC也能维持本组在线。RPDO/SDO缺严格DLC限制，主机短TPDO解码返回全零仍更新反馈时间。STAGE允许任意不同seq覆盖pending，未做模序旧序拒绝；COMMIT在队列消费阶段不检查pending实时过期，延迟到Task末尾才清缓存。旧流量可掩盖断线、旧事务可取消或覆盖新事务。

## P2：主机LOST后反馈超时检查被外层state门禁抑制

can_master.c:842只在OP/BOOTUP/PREOP里检查反馈；HB超时把state置LOST后下一轮不再执行fb检查，尽管注释说“不被LOST抑制”。如果HB先丢而TPDO后来也丢，fb_stale可能始终为0；若stop_on_hb_stale关闭，组可继续使用陈旧反馈。hb/fb健康必须独立于聚合state计算。

## 验证优先级及诊断

1. 模拟Task入口tick=1000，消费帧tick=1001，检查从机0x4002/pending及主机hb/fb均不误超时。
2. 按真实tx_pump复现混合优先级Reset/Start顺序，验证稳定FIFO及事务确认；满队列测试关键STOP不会丢。
3. 注入邮箱满、仲裁丢失、TX错误、ACK丢失、SDO排队延迟，分别验证上报/重试/超时状态。
4. 区分物理Bus-Off、HB_STALE、FB_STALE、控制新鲜度超时、ACK_TIMEOUT、NMT非OP、GROUP_FAULT；记录首发原因、接收ISR时间、消费时间、最大队列深度、TXOK/ALST/TERR和FOVR。
5. 主机与从机均在半负载/满负载及串口遥测开启条件测量最坏调度间隔。底层关中断计算/I2C阻塞是延迟风险，但当前无测量不能归为已证实物理掉线原因。

本轮完成代码审查与文档，不实施CAN修复、不调用OpenCode继续修改。下一轮如委派实现，仅使用deepseek-v4.1-flash/high，先修时间快照及稳定发队列，再处理收发确认和组状态机。
