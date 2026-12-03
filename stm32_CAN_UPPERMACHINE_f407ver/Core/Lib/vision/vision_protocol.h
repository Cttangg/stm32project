#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H
#include <stdint.h>

#define VISION_VERSION 1u
#define VISION_MAX_TARGETS 5u
#define VISION_TARGET_BYTES 10u
#define VISION_RESULT_MAX_BYTES (2u + VISION_TARGET_BYTES * VISION_MAX_TARGETS)
#define VISION_MAX_PAYLOAD 128u
#define VISION_MAX_FRAME (14u + VISION_MAX_PAYLOAD)
#define VISION_FRAME_TIMEOUT_MS 100u
enum { VISION_HELLO=0x01, VISION_HELLO_ACK=0x02, VISION_DETECT=0x10,
       VISION_DETECT_ACK=0x11, VISION_RESULT=0x20, VISION_RESULT_ACK=0x21 };
/* 坐标u16/0.01mm，角度i16/0.01度，以编码器0刻度为绝对基准；从拼图上方俯视逆时针为正，主机换算电机方向。业务范围由树莓派校验。 */
typedef struct {
    uint16_t start_x, start_y, end_x, end_y;
    int16_t deg;
} VisionTarget;
typedef struct {
    uint8_t status, count;
    VisionTarget targets[VISION_MAX_TARGETS];
} VisionResult;
typedef struct {
    uint8_t cmd;
    uint32_t session;
    uint16_t seq, length;
    const uint8_t *payload;
} VisionFrame;
typedef void (*VisionFrameFn)(void *ctx, const VisionFrame *frame);
typedef struct {
    uint8_t bytes[VISION_MAX_FRAME];
    uint16_t used;
    uint32_t last_byte, frames, crc_errors, format_errors, timeouts;
    VisionFrameFn receive;
    void *ctx;
} VisionParser;
uint16_t Vision_GetU16(const uint8_t *p);
uint32_t Vision_GetU32(const uint8_t *p);
void Vision_PutU16(uint8_t *p,uint16_t v);
void Vision_PutU32(uint8_t *p,uint32_t v);
uint16_t Vision_Crc16(const uint8_t *data,uint16_t length);
uint16_t Vision_Encode(uint8_t *out,uint16_t capacity,uint8_t cmd,uint32_t session,
                       uint16_t seq,const uint8_t *payload,uint16_t length);
void Vision_ParserInit(VisionParser *p,VisionFrameFn receive,void *ctx);
void Vision_ParserFeed(VisionParser *p,const uint8_t *data,uint16_t length,uint32_t now);
void Vision_ParserTick(VisionParser *p,uint32_t now);
int Vision_DecodeResult(const uint8_t *data,uint16_t length,VisionResult *result);
#endif
