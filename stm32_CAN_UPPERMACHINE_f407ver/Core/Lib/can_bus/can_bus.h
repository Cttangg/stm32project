/**
 ******************************************************************************
 * @file    can_bus.h
 * @brief   CAN 管理机制 - 协议无关层 (COB-ID / 字节序 / 通用常量)
 *
 * COB-ID = 功能码(4bit) << 7 | 节点号(7bit, 1~127)
 * 小端 (Little-Endian)。详见 docs/CAN_Bus_Management_Design.md
 ******************************************************************************
 */
#ifndef __CAN_BUS_H
#define __CAN_BUS_H

#include <stdint.h>
#include "can_bus_port.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================================================================= */
/*  COB-ID 构造 / 解析                                                        */
/* ========================================================================= */
#define CAN_COB(func, node)  ((((uint32_t)(func)) << 7) | ((uint32_t)(node) & 0x7Fu))
#define CAN_COB_FUNC(id)     (((id) >> 7) & 0x0Fu)
#define CAN_COB_NODE(id)     ((id) & 0x7Fu)

#define CAN_FUNC_NMT     0x0u
#define CAN_FUNC_EMCY    0x1u
#define CAN_FUNC_SYNC    0x1u
#define CAN_FUNC_TPDO1   0x3u
#define CAN_FUNC_RPDO1   0x4u
#define CAN_FUNC_TPDO2   0x5u
#define CAN_FUNC_RPDO2   0x6u
#define CAN_FUNC_SYNC_ACK 0x7u   /* v1.4: 0x380+ID */
#define CAN_FUNC_TSDO    0xBu
#define CAN_FUNC_RSDO    0xCu
#define CAN_FUNC_HB      0xEu

#define CAN_COB_NMT      0x000u
#define CAN_COB_SYNC     0x080u

/* ========================================================================= */
/*  NMT / 节点状态                                                            */
/* ========================================================================= */
#define CAN_NMT_START       0x01u
#define CAN_NMT_STOP        0x02u
#define CAN_NMT_PREOP       0x80u
#define CAN_NMT_RESET_NODE  0x81u
#define CAN_NMT_RESET_COMM  0x82u

#define CAN_ST_BOOTUP       0x00u
#define CAN_ST_STOPPED      0x04u
#define CAN_ST_OPERATIONAL  0x05u
#define CAN_ST_PREOP        0x7Fu

/* ========================================================================= */
/*  SDO 命令字                                                                */
/* ========================================================================= */
#define CAN_SDO_READ        0x40u
#define CAN_SDO_WRITE_1     0x2Fu
#define CAN_SDO_WRITE_2     0x2Bu
#define CAN_SDO_WRITE_3     0x27u
#define CAN_SDO_WRITE_4     0x23u
#define CAN_SDO_READ_RESP_1 0x4Fu
#define CAN_SDO_READ_RESP_2 0x4Bu
#define CAN_SDO_READ_RESP_4 0x43u
#define CAN_SDO_WRITE_ACK   0x60u
#define CAN_SDO_ABORT       0x80u

/* SDO 中止码 */
#define CAN_ABORT_NOT_EXIST     0x06020000u
#define CAN_ABORT_SUB_NOT_EXIST 0x06090011u
#define CAN_ABORT_READ_ONLY     0x06010002u
#define CAN_ABORT_RANGE         0x06090030u
#define CAN_ABORT_TYPE          0x06070010u

/* ========================================================================= */
/*  小端编解码 (静态内联)                                                     */
/* ========================================================================= */
static inline void can_put_u16(uint8_t *b, uint16_t v) { b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); }
static inline uint16_t can_get_u16(const uint8_t *b) { return (uint16_t)(b[0] | ((uint16_t)b[1] << 8)); }
static inline void can_put_i16(uint8_t *b, int16_t v) { can_put_u16(b, (uint16_t)v); }
static inline int16_t can_get_i16(const uint8_t *b) { return (int16_t)can_get_u16(b); }

static inline void can_put_u32(uint8_t *b, uint32_t v)
{
    b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); b[2] = (uint8_t)(v >> 16); b[3] = (uint8_t)(v >> 24);
}
static inline uint32_t can_get_u32(const uint8_t *b)
{
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static inline void can_put_i32(uint8_t *b, int32_t v) { can_put_u32(b, (uint32_t)v); }
static inline int32_t can_get_i32(const uint8_t *b) { return (int32_t)can_get_u32(b); }

#ifdef __cplusplus
}
#endif

#endif /* __CAN_BUS_H */
