#include "vision_link.h"
#include <string.h>

/* 所有接口只在主循环调用；TX 按字节数推进，处理 UART 环形缓冲部分入队。 */
static VisionParser parser;
static VisionStatus status;
static VisionSendFn send_bytes;
static VisionResult result;
static uint32_t now_ms,started,last_request;
static uint16_t completed_seq,completed_length;
static uint8_t completed_valid,completed_payload[VISION_RESULT_MAX_BYTES];
typedef struct { uint8_t data[VISION_MAX_FRAME]; uint16_t length,offset; } Tx;
static Tx tx[4];
static uint8_t tx_head,tx_count;

static int enqueue(uint8_t cmd,uint16_t seq)
{
    Tx *t;
    if(tx_count==4u) { status.tx_errors++; return VISION_ERR_TX; }
    t=&tx[(tx_head+tx_count)%4u];
    t->length=Vision_Encode(t->data,sizeof(t->data),cmd,status.session,seq,0,0);
    t->offset=0; tx_count++; return VISION_OK;
}
static void receive(void *ctx,const VisionFrame *f)
{
    VisionResult r;
    (void)ctx;
    if(!status.session || f->session!=status.session) { status.rejected_frames++; return; }
    if(f->cmd==VISION_RESULT && completed_valid && f->seq==completed_seq) {
        if(f->length==completed_length && !memcmp(f->payload,completed_payload,f->length)) {
            status.duplicate_results++; (void)enqueue(VISION_RESULT_ACK,f->seq);
        } else status.rejected_frames++;
        return;
    }
    if(status.state==VISION_HANDSHAKE && f->cmd==VISION_HELLO_ACK && !f->seq && !f->length) {
        if((uint32_t)(now_ms-started)>=4000u) {status.rejected_frames++; return;}
        status.state=VISION_READY; status.error=0; status.acknowledged=1; return;
    }
    if(status.state!=VISION_WAIT_RESULT || f->seq!=status.seq ||
       (uint32_t)(now_ms-started)>=VISION_RESULT_TIMEOUT_MS) {status.rejected_frames++; return;}
    if(f->cmd==VISION_DETECT_ACK && !f->length) {status.acknowledged=1; return;}
    if(f->cmd!=VISION_RESULT || Vision_DecodeResult(f->payload,f->length,&r)!=0) {
        status.rejected_frames++; return;
    }
    /* RESULT 本身也证明请求已受理，允许 ACK 丢失后直接接收完整结果。 */
    completed_valid=1; completed_seq=f->seq; completed_length=f->length;
    memcpy(completed_payload,f->payload,f->length);
    result=r; status.have_result=1;
    status.result_pending=status.execute_requested; status.accepted_results++;
    status.state=VISION_READY; status.acknowledged=1;
    status.error=r.status ? VISION_ERR_REMOTE:0;
    (void)enqueue(VISION_RESULT_ACK,f->seq);
}
void Vision_Init(VisionSendFn send)
{
    memset(&status,0,sizeof(status)); memset(&result,0,sizeof(result));
    send_bytes=send; now_ms=started=last_request=0;
    tx_head=tx_count=completed_valid=0;
    Vision_ParserInit(&parser,receive,0);
}
int Vision_Handshake(uint32_t session,uint32_t now)
{
    if(!send_bytes || !session || session==status.session) return VISION_ERR_PARAM;
    if(Vision_IsWaiting() || status.result_pending) return VISION_ERR_BUSY;
    status.session=session; status.seq=0; status.state=VISION_HANDSHAKE;
    status.have_result=status.execute_requested=0;
    status.error=0; status.retries=0; status.acknowledged=0;
    tx_head=tx_count=completed_valid=0; parser.used=0;
    now_ms=started=last_request=now;
    return enqueue(VISION_HELLO,0);
}
static int detect(uint32_t now,uint8_t execute)
{
    if(status.state!=VISION_READY) return VISION_ERR_STATE;
    if(status.result_pending || tx_count) return VISION_ERR_BUSY;
    if(status.seq==65535u) return VISION_ERR_STATE; /* 不回绕，重新握手 */
    status.seq++; status.state=VISION_WAIT_RESULT;
    status.execute_requested=execute; status.have_result=0;
    status.acknowledged=status.retries=0; status.error=0;
    now_ms=started=last_request=now;
    return enqueue(VISION_DETECT,status.seq);
}
int Vision_Detect(uint32_t now) {return detect(now,1u);}
int Vision_Preview(uint32_t now) {return detect(now,0u);}
void Vision_Cancel(void)
{
    if(status.state==VISION_HANDSHAKE) status.state=VISION_OFFLINE;
    else if(status.state==VISION_WAIT_RESULT) status.state=VISION_READY;
    status.result_pending=0; status.error=VISION_ERR_CANCELLED;
    /* 尚未发送的帧作废；已交给 DMA 的帧可能仍到达，结果按状态/序号拒绝。 */
    tx_head=tx_count=0;
}
uint8_t Vision_IsWaiting(void) {return status.state==VISION_HANDSHAKE || status.state==VISION_WAIT_RESULT;}
void Vision_Feed(const uint8_t *data,uint16_t length,uint32_t now)
{
    now_ms=now; Vision_ParserFeed(&parser,data,length,now);
}
void Vision_Task(uint32_t now)
{
    now_ms=now; Vision_ParserTick(&parser,now);
    if(Vision_IsWaiting()) {
        uint8_t hello=status.state==VISION_HANDSHAKE;
        if((!hello && (uint32_t)(now-started)>=VISION_RESULT_TIMEOUT_MS) ||
           ((!status.acknowledged || hello) && status.retries>=VISION_RETRIES &&
            (uint32_t)(now-last_request)>=VISION_ACK_TIMEOUT_MS)) {
            status.error=VISION_ERR_TIMEOUT;
            status.state=hello ? VISION_OFFLINE:VISION_READY;
            tx_head=tx_count=0;
        } else if((hello || !status.acknowledged) &&
                  (uint32_t)(now-last_request)>=VISION_ACK_TIMEOUT_MS && !tx_count) {
            if(enqueue(hello?VISION_HELLO:VISION_DETECT,status.seq)==0) {
                status.retries++; last_request=now;
            }
        }
    }
    if(tx_count && send_bytes) {
        Tx *t=&tx[tx_head]; uint16_t written=0;
        int rc=send_bytes(t->data+t->offset,(uint16_t)(t->length-t->offset),&written);
        if(written>t->length-t->offset) written=0;
        t->offset=(uint16_t)(t->offset+written);
        if(rc!=0) status.tx_errors++;
        if(t->offset==t->length) {tx_head=(uint8_t)((tx_head+1u)%4u); tx_count--;}
    }
}
int Vision_TakeResult(VisionResult *out)
{
    if(!out || !status.result_pending || !status.execute_requested) return 0;
    *out=result; status.result_pending=0; return 1;
}
int Vision_GetResult(VisionResult *out)
{
    if(!out || !status.have_result) return 0;
    *out=result; return 1;
}
void Vision_GetStatus(VisionStatus *out)
{
    if(out) {
        *out=status; out->crc_errors=parser.crc_errors;
        out->format_errors=parser.format_errors; out->frame_timeouts=parser.timeouts;
    }
}
const char *Vision_StateName(VisionState state)
{
    static const char *const names[]={"OFFLINE","HANDSHAKE","READY","WAIT_RESULT"};
    return (unsigned)state<4u?names[state]:"UNKNOWN";
}
