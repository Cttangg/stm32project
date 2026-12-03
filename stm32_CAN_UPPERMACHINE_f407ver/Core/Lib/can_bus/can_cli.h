/**
 ******************************************************************************
 * @file    can_cli.h
 * @brief   CAN 主站串口命令行 (USART1, 115200-8N1)
 *
 * 命令格式参考从机原命令, 在参数最前补节点 id:
 *   pos <id> <deg> | cw/ccw <id> <n> | stop/enable <id>
 *   pkp/pki/pkd <id> <v> | vmax <id> <v> | ms <id> <8|16|32|64> | mode <id> <0|1>
 *   rd <id> <index_hex> [sub] | wr <id> <index_hex> <int32>
 *   nodes | node <id> | can | help
 ******************************************************************************
 */
#ifndef __CAN_CLI_H
#define __CAN_CLI_H

#include "can_master.h"
#include "can_group.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 绑定主站/组实例并注册逐字节接收帧 (在 UART_Open 之后调用)
 * @note  解析在 UART_Task() 的帧回调中执行
 */
void CanCli_Init(CanMaster *m, CanGroup *g);

/** @brief 兼容旧入口: 推进 Motion_Task; main 也可直接调用 Motion_Task */
void CanCli_Task(void);

/** @brief 是否存在活动自动运动请求 (诊断/停机取消) */
uint8_t CanCli_PendingMotion(void);
/** @brief 取消活动自动运动请求 (转发 Motion_Stop) */
void CanCli_CancelPendingMotion(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_CLI_H */
