# CAN v1.5 实现与验证记录

日期：2026-11-24。对应协议：[运行报文](CAN_v1.5_Runtime.md)。

## 代码范围

- F103：`Core/Lib/motor_can.c/.h`，增加广播保活、自动启动 MOVE、同动作 SPEED、带序号 DONE，以及重复命令和停止后的防重放处理。
- F407：`can_master.c/.h`、`motor_profile.h`、`can_group.c`、`motion_manager.c`、`can_cli.c`，按版本选择运行流程；组启动省去 ENABLE，单轴需应答和新的健康反馈确认启动。
- 保留旧协议和 SDO 配置/诊断。修复取消后立即提交跳过停机确认、组复位无 BOOTUP 仍提前 START、组任务过期却判成功的问题。

## 已完成的自动验证

| 工程 / 测试 | 检查数 | 结果 |
|---|---:|---|
| F103 `tests/host/run_tests.ps1` | 252 | 通过 |
| F103 `tests/host_can/run_can_tests.ps1` | 68 | 通过 |
| F407 `tests/host_motion/run_motion_tests.ps1` | 720 | 通过 |
| F407 `tests/host/run_tests.ps1` | 292 | 通过 |
| F407 `tests/host_cli/run_cli_tests.ps1` | 191 | 通过 |
| F407 `tests/host_port/run_port_tests.ps1` | 124 | 通过 |
| F407 `tests/host_uart/run_uart_tests.ps1` | 88 | 通过 |

共 1735 项检查。新增用例覆盖自动使能、目标幂等及冲突、序号回绕、中途限速、广播保活、DONE、失联停机、停止后的旧命令拒绝、组启动、取消恢复、完整单轴到位及复位确认。主站原有 v1.4 用例保留并通过。

两端 Debug 固件均通过 ARM GCC 14.3.1 编译及链接：

- F103：`build/Debug/stm32_42MotorDriver_f103ver.elf`；Flash 62356 / 65536 B，RAM 12600 / 20480 B。
- F407：在本工作区 `build/master_v15_check/stm32_CAN_UPPERMACHINE_f407ver.elf`；Flash 112852 B，RAM 21448 B。该构建目录读取相邻 F407 工程源码。

主站写入前版本备份在本工作区已忽略目录 `build/can_v15_master_before/`，仅包含本次修改的主站文件原稿。

## 升级与实机验证

可先升级主站，再逐个升级从机。确认主站探测到版本 `0x00010005` 后检查 MOVE/FEED 流量。主站单独重启、序号状态丢失时，应先通过 NMT Reset（命令 `0x81`）确认从机进入 BOOTUP，再 START 并重新建立位置参考；仅发 FEED/START 不清除防重放历史。已有 `CanGroup_Reset()` 包含组成员 Reset/Start 确认流程。

本次未烧录、未进行电机运动。实机仍需验证单轴到位、中途加减速、双电机组启动及偏差、丢失 COMMIT/ACK、主站重启、断线及总线恢复后的停机行为。主机测试不代表这些硬件时序已经验收。
