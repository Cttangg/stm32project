#ifndef VISION_LINK_H
#define VISION_LINK_H
#include "vision_protocol.h"
#define VISION_ACK_TIMEOUT_MS 1000u
#define VISION_RESULT_TIMEOUT_MS 60000u
#define VISION_RETRIES 3u
typedef enum { VISION_OFFLINE, VISION_HANDSHAKE, VISION_READY, VISION_WAIT_RESULT } VisionState;
typedef enum { VISION_OK=0, VISION_ERR_PARAM=-1, VISION_ERR_BUSY=-2,
    VISION_ERR_STATE=-3, VISION_ERR_TIMEOUT=-4, VISION_ERR_TX=-5,
    VISION_ERR_REMOTE=-6, VISION_ERR_CANCELLED=-7 } VisionError;
typedef int (*VisionSendFn)(const uint8_t *data,uint16_t length,uint16_t *written);
typedef struct {
    VisionState state;
    uint32_t session;
    uint16_t seq;
    uint8_t acknowledged, retries, result_pending;
    uint8_t execute_requested, have_result;
    int error;
    uint32_t accepted_results, rejected_frames, duplicate_results, tx_errors;
    uint32_t crc_errors, format_errors, frame_timeouts;
} VisionStatus;
void Vision_Init(VisionSendFn send);
int Vision_Handshake(uint32_t session,uint32_t now);
int Vision_Detect(uint32_t now); /* 接收成功后允许启动轨迹 */
int Vision_Preview(uint32_t now); /* 只识别和校验，不向执行器提交结果 */
void Vision_Cancel(void);
void Vision_Feed(const uint8_t *data,uint16_t length,uint32_t now);
void Vision_Task(uint32_t now);
int Vision_TakeResult(VisionResult *out); /* 仅消费显式执行请求的结果 */
int Vision_GetResult(VisionResult *out); /* 非破坏性读取本次合法结果 */
uint8_t Vision_IsWaiting(void);
void Vision_GetStatus(VisionStatus *out);
const char *Vision_StateName(VisionState state);
#endif
