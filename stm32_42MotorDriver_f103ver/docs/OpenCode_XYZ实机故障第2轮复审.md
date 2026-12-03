# XYZ 实机故障第2轮：最后一次定向修正

Codex 已检查第1轮当前实现。以下为第2轮限定要求；只使用 DeepSeek V4.1 Flash high，不得启动第三轮，不扩大重构。保留现有修改，先记录第1轮交付及临时备份。本任务须在第1轮进程结束后实施，禁止并行改同一源码。

## R1 重复 COMMITTED 无限重置确认窗口

can_group.c 的 COMMITTING 分支每收到 COMMITTED，若 committed_mask 已满就再次设置 startup_pending、startup_commit_ms、startup_deadline_ms 和所有 startup_fb_base。重复ACK可反复延后超时且丢弃已观察的反馈。必须仅在首次全员确认时初始化；重复ACK幂等，不能延长原有截止时间。补重复ACK持续到达而TPDO不满足的超时测试。

## R2 启动确认未排除预装载状态

startup_pending分支只要求 ENABLED/PID/ENC 和无GROUP_FAULT，没有排除SYNC_ARMED，也未严格要求FAULT清除。ENABLE后STAGE阶段本来就可同时有ENABLED/PID/ENC，因此旧预装载帧即使晚于ACK到达也能提前发布RUNNING。要求无SYNC_ARMED，启动确认使用本次反馈证据；补健康位全有但ARMED仍在的延迟TPDO测试，不能把其当作运行确认。

## R3 使能成功位永久锁存导致确认失效后仍STAGE

ENABLE阶段遇到enable_ok_mask已置位就continue，而group_start_fault不检查ENABLED/PID。因此节点1先确认后失能，节点2随后确认，仍可能STAGE两节点。确认应在下发STAGE前复查全员最新状态和新鲜度；一旦某成员已确认后新反馈显示失能，应停止或受控恢复，绝不能沿用旧成功位继续提交。STAGE等待READY以及COMMIT等待ACK也要明确健康门禁，不能只有等待全员ACK后的startup阶段才检查故障。

## R4 故障位过滤与会话恢复

group_start_fault忽略状态字FAULT本身；code=0、fault_reg=0但新TPDO的FAULT=1（EMCY尚未到）的情况会漏判，启动成功条件也未阻止。保持真实运行故障立即停止，只有明确证实的过渡态才允许有界等待。

Motion node_fault_free新实现将recent hardware submission当作SessionOnline，并在0x4002+FAULT下允许受理。这只是邮箱提交，不证明从机收到了恢复控制帧。请优先通过空闲NOP让真实FAULT清除后再允许正常受理；如必须有恢复态，要求控制提交之后的新反馈且从机CAN_ONLINE/健康状态证明恢复，不能让旧故障状态直接成为可运动健康状态。复核TRACKING看门狗的语义，保持STOP后NOP不使能、不重放旧目标。

## 交付要求

针对R1～R4新增行为测试，不仅修改断言使测试变绿。完成主机五组测试、ARM构建、UTF-8严格解码和新增替换字符检查。主机测试结果和资源占用更新到 docs/XYZ实机故障修复报告.md，注明第2轮最终结果与无实机复验。检查新增CLI axis clear恢复路径的真实行为。首轮编码问题必须确认没有丢失中文注释或用户改动，不只检查U+FFFD计数。

禁止烧录或串口运动。最后报告完整改动清单、已解决与残留问题后退出；不得自行再开新一轮。
