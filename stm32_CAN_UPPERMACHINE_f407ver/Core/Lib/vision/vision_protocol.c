#include "vision_protocol.h"
#include <string.h>

_Static_assert(VISION_RESULT_MAX_BYTES <= VISION_MAX_PAYLOAD, "vision result exceeds frame payload");

uint16_t Vision_GetU16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
uint32_t Vision_GetU32(const uint8_t *p) { return (uint32_t)Vision_GetU16(p)|((uint32_t)Vision_GetU16(p+2)<<16); }
void Vision_PutU16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
void Vision_PutU32(uint8_t *p,uint32_t v) { Vision_PutU16(p,(uint16_t)v); Vision_PutU16(p+2,(uint16_t)(v>>16)); }
uint16_t Vision_Crc16(const uint8_t *data,uint16_t length)
{
    uint16_t crc=0xFFFFu,i; uint8_t b;
    for(i=0;i<length;i++) {
        crc^=data[i];
        for(b=0;b<8;b++) crc=(uint16_t)((crc>>1)^((crc&1u)?0xA001u:0u));
    }
    return crc;
}
uint16_t Vision_Encode(uint8_t *out,uint16_t capacity,uint8_t cmd,uint32_t session,
                       uint16_t seq,const uint8_t *payload,uint16_t length)
{
    if(!out || length>VISION_MAX_PAYLOAD || capacity<14u+length || (length&&!payload)) return 0;
    out[0]=0xAA; out[1]=0x55; out[2]=VISION_VERSION; out[3]=cmd;
    Vision_PutU32(out+4,session); Vision_PutU16(out+8,seq); Vision_PutU16(out+10,length);
    if(length) memcpy(out+12,payload,length);
    Vision_PutU16(out+12+length,Vision_Crc16(out+2,(uint16_t)(10u+length)));
    return (uint16_t)(14u+length);
}
void Vision_ParserInit(VisionParser *p,VisionFrameFn receive,void *ctx)
{
    memset(p,0,sizeof(*p)); p->receive=receive; p->ctx=ctx;
}
static void discard(VisionParser *p,uint16_t n)
{
    p->used=(uint16_t)(p->used-n);
    memmove(p->bytes,p->bytes+n,p->used);
}
static void parse(VisionParser *p)
{
    while(p->used>=2u) {
        uint16_t size,length;
        VisionFrame f;
        if(p->bytes[0]!=0xAA || p->bytes[1]!=0x55) { discard(p,1); continue; }
        if(p->used<12u) return;
        length=Vision_GetU16(p->bytes+10);
        if(p->bytes[2]!=VISION_VERSION || length>VISION_MAX_PAYLOAD) {
            p->format_errors++; discard(p,1); continue;
        }
        size=(uint16_t)(14u+length);
        if(p->used<size) return;
        if(Vision_GetU16(p->bytes+size-2)!=Vision_Crc16(p->bytes+2,(uint16_t)(size-4u))) {
            p->crc_errors++; discard(p,1); continue;
        }
        f.cmd=p->bytes[3]; f.session=Vision_GetU32(p->bytes+4);
        f.seq=Vision_GetU16(p->bytes+8); f.length=length; f.payload=p->bytes+12;
        p->frames++;
        if(p->receive) p->receive(p->ctx,&f);
        discard(p,size);
    }
}
void Vision_ParserTick(VisionParser *p,uint32_t now)
{
    if(p->used && (uint32_t)(now-p->last_byte)>=VISION_FRAME_TIMEOUT_MS) {
        p->used=0; p->timeouts++;
    }
}
void Vision_ParserFeed(VisionParser *p,const uint8_t *data,uint16_t length,uint32_t now)
{
    uint16_t i;
    Vision_ParserTick(p,now);
    for(i=0;i<length;i++) {
        if(p->used==VISION_MAX_FRAME) { discard(p,1); p->format_errors++; }
        p->bytes[p->used++]=data[i]; p->last_byte=now;
        parse(p);
    }
}
int Vision_DecodeResult(const uint8_t *data,uint16_t length,VisionResult *out)
{
    VisionResult r; uint8_t i;
    if(!data || !out || length<2u || data[0]>2u || data[1]>VISION_MAX_TARGETS ||
       length!=2u+VISION_TARGET_BYTES*data[1] || (data[0]!=0u && data[1]!=0u)) return -1;
    memset(&r,0,sizeof(r)); r.status=data[0]; r.count=data[1];
    for(i=0;i<r.count;i++) {
        const uint8_t *p=data+2u+VISION_TARGET_BYTES*i;
        VisionTarget *t=&r.targets[i]; int32_t deg;
        t->start_x=Vision_GetU16(p); t->start_y=Vision_GetU16(p+2);
        t->end_x=Vision_GetU16(p+4); t->end_y=Vision_GetU16(p+6);
        deg=Vision_GetU16(p+8); if(deg>=32768) deg-=65536;
        t->deg=(int16_t)deg;
    }
    *out=r; return 0;
}
