#include "vision_protocol.h"
#include "vision_link.h"
#include "trajectory_generator.h"
#include "motion_manager.h"
#include <stdio.h>
#include <string.h>

static int checks,failures;
#define CHECK(x) do {checks++; if(!(x)){failures++; printf("FAIL %d: %s\n",__LINE__,#x);}} while(0)
static uint8_t sent[8192];
static uint16_t sent_length,send_limit=65535u;
static uint32_t receive_count;
static VisionFrame last_frame;
static uint8_t last_payload[128];
static int send_bytes(const uint8_t *p,uint16_t n,uint16_t *written)
{
    if(n>send_limit) n=send_limit;
    if(sent_length+n>sizeof(sent)) {*written=0; return -1;}
    memcpy(sent+sent_length,p,n); sent_length=(uint16_t)(sent_length+n); *written=n; return 0;
}
static void receive(void *ctx,const VisionFrame *f)
{
    (void)ctx; receive_count++; last_frame=*f;
    memcpy(last_payload,f->payload,f->length);
}
static void feed(uint8_t cmd,uint32_t session,uint16_t seq,const uint8_t *payload,uint16_t length,uint32_t now)
{
    uint8_t frame[VISION_MAX_FRAME];
    uint16_t n=Vision_Encode(frame,sizeof(frame),cmd,session,seq,payload,length);
    CHECK(n!=0); Vision_Feed(frame,n,now);
}
static uint16_t make_result(uint8_t *out,uint8_t count)
{
    uint8_t i;
    memset(out,0,VISION_RESULT_MAX_BYTES); out[1]=count;
    for(i=0;i<count && i<VISION_MAX_TARGETS;i++) {
        uint8_t *p=out+2+10*i;
        Vision_PutU16(p,(uint16_t)(1000+100*i)); Vision_PutU16(p+2,2000);
        Vision_PutU16(p+4,12000); Vision_PutU16(p+6,0);
        Vision_PutU16(p+8,(uint16_t)(i&1u?18000:-18000));
    }
    return (uint16_t)(2+10*count);
}
static void handshake(void)
{
    Vision_Init(send_bytes); sent_length=0; send_limit=65535;
    CHECK(Vision_Handshake(0x12345678u,100)==0); Vision_Task(100);
    feed(VISION_HELLO_ACK,0x12345678u,0,0,0,101);
    {VisionStatus s; Vision_GetStatus(&s); CHECK(s.state==VISION_READY);}
}
static void test_codec_stream(void)
{
    VisionParser p; uint8_t result[VISION_RESULT_MAX_BYTES],frame[142],junk[]={0xAA,0xAA};
    uint16_t n,i;
    CHECK(Vision_Crc16((const uint8_t *)"123456789",9)==0x4B37u);
    n=Vision_Encode(frame,sizeof(frame),VISION_RESULT,0x12345678u,7,result,make_result(result,4));
    CHECK(n==56u); CHECK(frame[4]==0x78 && frame[7]==0x12);
    Vision_ParserInit(&p,receive,0); receive_count=0;
    Vision_ParserFeed(&p,junk,sizeof(junk),1);
    for(i=0;i<n;i++) Vision_ParserFeed(&p,frame+i,1,2);
    CHECK(receive_count==1); CHECK(last_frame.seq==7 && last_frame.length==42);
    CHECK(memcmp(last_payload,result,42)==0);
    frame[n-1]^=1; Vision_ParserFeed(&p,frame,n,3); CHECK(receive_count==1); CHECK(p.crc_errors==1);
    frame[n-1]^=1; Vision_ParserFeed(&p,frame,n,4); CHECK(receive_count==2);
    Vision_ParserFeed(&p,frame,5,5); Vision_ParserTick(&p,105); CHECK(p.used==0 && p.timeouts==1);
    Vision_ParserFeed(&p,frame,n,106); CHECK(receive_count==3);
    Vision_ParserFeed(&p,frame,n,107); Vision_ParserFeed(&p,frame,n,107); CHECK(receive_count==5);
    CHECK(Vision_Encode(frame,10,VISION_RESULT,1,1,result,42)==0);
}
static void test_result_bounds(void)
{
    uint8_t payload[VISION_RESULT_MAX_BYTES]; VisionResult r;
    make_result(payload,4); CHECK(Vision_DecodeResult(payload,42,&r)==0);
    CHECK(r.count==4 && r.targets[0].deg==-18000 && r.targets[1].deg==18000);
    CHECK(Vision_DecodeResult(payload,41,&r)!=0);
    payload[1]=5; CHECK(Vision_DecodeResult(payload,42,&r)!=0);
    make_result(payload,1); Vision_PutU16(payload+2,12001); CHECK(Vision_DecodeResult(payload,12,&r)==0); CHECK(r.targets[0].start_x==12001);
    make_result(payload,1); Vision_PutU16(payload+10,18001); CHECK(Vision_DecodeResult(payload,12,&r)==0); CHECK(r.targets[0].deg==18001);
    make_result(payload,1); Vision_PutU16(payload+10,(uint16_t)-18001); CHECK(Vision_DecodeResult(payload,12,&r)==0); CHECK(r.targets[0].deg==-18001);
    payload[0]=1; CHECK(Vision_DecodeResult(payload,12,&r)!=0);
    payload[1]=0; CHECK(Vision_DecodeResult(payload,2,&r)==0);
    payload[0]=3; CHECK(Vision_DecodeResult(payload,2,&r)!=0);
    payload[0]=payload[1]=0; CHECK(Vision_DecodeResult(payload,2,&r)==0);
}
static void test_link_duplicates_and_sessions(void)
{
    uint8_t payload[VISION_RESULT_MAX_BYTES]; VisionStatus s; VisionResult r;
    handshake(); CHECK(Vision_Detect(200)==0); Vision_Task(200);
    feed(VISION_DETECT_ACK,0x12345679u,1,0,0,201);
    Vision_GetStatus(&s); CHECK(!s.acknowledged && s.rejected_frames==1);
    feed(VISION_DETECT_ACK,0x12345678u,1,0,0,202);
    Vision_Task(5200); Vision_GetStatus(&s); CHECK(s.state==VISION_WAIT_RESULT && s.retries==0);
    make_result(payload,4); feed(VISION_RESULT,0x12345678u,1,payload,42,5201);
    CHECK(Vision_TakeResult(&r)==1 && r.count==4); CHECK(!Vision_TakeResult(&r));
    feed(VISION_RESULT,0x12345678u,1,payload,42,5202);
    CHECK(!Vision_TakeResult(&r)); Vision_GetStatus(&s); CHECK(s.duplicate_results==1 && s.accepted_results==1);
    payload[2]^=1; feed(VISION_RESULT,0x12345678u,1,payload,42,5203);
    Vision_GetStatus(&s); CHECK(s.rejected_frames==2);
    Vision_Task(5203); Vision_Task(5204);
    CHECK(Vision_Detect(5300)==0); Vision_Task(5300);
    Vision_Task(6300); Vision_Task(7300); Vision_Task(8300); Vision_Task(9300);
    Vision_GetStatus(&s); CHECK(s.state==VISION_READY && s.error==VISION_ERR_TIMEOUT && s.retries==3);
    make_result(payload,1); feed(VISION_RESULT,0x12345678u,2,payload,12,9400);
    CHECK(!Vision_TakeResult(&r));
    CHECK(Vision_Detect(10000)==0); Vision_Task(10000);
    feed(VISION_DETECT_ACK,0x12345678u,3,0,0,10001);
    Vision_Task(70000); Vision_GetStatus(&s); CHECK(s.error==VISION_ERR_TIMEOUT);
    CHECK(Vision_Detect(71000)==0); Vision_Task(71000); Vision_Cancel();
    feed(VISION_RESULT,0x12345678u,4,payload,12,71001); CHECK(!Vision_TakeResult(&r));
    CHECK(Vision_Handshake(0x12345678u,72000)==VISION_ERR_PARAM);
    CHECK(Vision_Handshake(0x12345679u,72000)==0); Vision_Task(72000);
    feed(VISION_HELLO_ACK,0x12345678u,0,0,0,72001);
    Vision_GetStatus(&s); CHECK(s.state==VISION_HANDSHAKE);
}
static void test_preview_never_submits_motion_result(void)
{
    uint8_t payload[VISION_RESULT_MAX_BYTES]; VisionResult r; VisionStatus s;
    handshake();
    CHECK(Vision_Preview(200)==0); Vision_Task(200);
    CHECK(Vision_Detect(201)==VISION_ERR_STATE);
    make_result(payload,1);
    feed(VISION_RESULT,0x12345678u,1,payload,12,210);
    Vision_GetStatus(&s);
    CHECK(s.have_result && !s.result_pending && !s.execute_requested);
    CHECK(Vision_GetResult(&r)==1 && r.count==1 && r.targets[0].end_x==12000);
    CHECK(!Vision_TakeResult(&r));
    CHECK(Vision_GetResult(&r)==1); /* 查看数据不消费、不启动 */
    Vision_Task(211);
    CHECK(Vision_Detect(220)==0); Vision_Task(220);
    CHECK(!Vision_GetResult(&r)); /* 新请求不能误显示旧结果 */
    feed(VISION_RESULT,0x12345678u,1,payload,12,221);
    CHECK(!Vision_TakeResult(&r)); /* 旧预览结果重发不能被升级为执行 */
    CHECK(Vision_Preview(222)==VISION_ERR_STATE);
    Vision_GetStatus(&s); CHECK(s.execute_requested);
    feed(VISION_RESULT,0x12345678u,2,payload,12,223);
    CHECK(Vision_TakeResult(&r)==1);
    CHECK(!Vision_TakeResult(&r));
    CHECK(Vision_GetResult(&r)==1);
}
static void test_lost_ack_and_partial_tx(void)
{
    uint8_t payload[VISION_RESULT_MAX_BYTES]; VisionResult r; VisionStatus s;
    Vision_Init(send_bytes); sent_length=0; send_limit=3;
    CHECK(Vision_Handshake(10,0)==0);
    for(unsigned i=0;i<5;i++) Vision_Task(i);
    CHECK(sent_length==14); CHECK(Vision_GetU16(sent+12)==Vision_Crc16(sent+2,10));
    feed(VISION_HELLO_ACK,10,0,0,0,10); CHECK(Vision_Detect(20)==0);
    for(unsigned i=20;i<25;i++) Vision_Task(i);
    make_result(payload,0); feed(VISION_RESULT,10,1,payload,2,30);
    CHECK(Vision_TakeResult(&r)==1 && !r.count);
    Vision_GetStatus(&s); CHECK(s.accepted_results==1 && s.state==VISION_READY);
    send_limit=65535;
}

/* 轨迹执行后端模拟：验证生成、受理、三段回零及取消，不驱动硬件。 */
static CanMaster motor_master;
static CanNode motor_nodes[5];
static PickStatus pick_status;
static MotionStatus motion_status;
static PickRow loaded[VISION_MAX_TARGETS];
static unsigned load_calls,start_calls,submit_calls;
CanNode *CanMaster_Find(CanMaster *m,uint8_t id) {(void)m; return id>=1&&id<=5?&motor_nodes[id-1]:0;}
uint8_t CanMaster_ConfigReady(const CanNode *n) {(void)n;return 1;}
uint8_t CanMaster_IsGroupActive(const CanMaster *m) {(void)m;return 0;}
uint8_t Pick_IsActive(void) {return pick_status.state==PICK_RUNNING || pick_status.state==PICK_STOPPING;}
void Pick_GetStatus(PickStatus *out,uint32_t now) {(void)now;*out=pick_status;}
int Pick_LoadRows(const PickRow *rows,uint16_t count) {memcpy(loaded,rows,count*sizeof(*rows));load_calls++;return 0;}
int Pick_Start(uint32_t now) {
    (void)now;start_calls++;pick_status.state=PICK_RUNNING;return 0;
}
void Pick_Stop(uint32_t now) {(void)now;pick_status.state=PICK_STOPPING;}
uint8_t Motion_IsActive(void) {return motion_status.active;}
int Motion_GetStatus(MotionStatus *out) {*out=motion_status;return 0;}
int Motion_Submit(const MotionRequest *r,uint32_t *id) {
    (void)r;submit_calls++;motion_status.request_id++;
    motion_status.state=MOTION_STATE_RUNNING;motion_status.active=1;
    *id=motion_status.request_id;return 0;
}
int Motion_Stop(void) {motion_status.active=0;motion_status.state=MOTION_STATE_CANCELLED;return 0;}
static void trajectory_setup(void)
{
    memset(&motor_master,0,sizeof(motor_master));memset(motor_nodes,0,sizeof(motor_nodes));
    memset(&pick_status,0,sizeof(pick_status));memset(&motion_status,0,sizeof(motion_status));
    pick_status.zero_ready=pick_status.z_zero_ready=1;
    motion_status.zero_valid_mask=MOTION_AXIS_MASK;
    load_calls=start_calls=submit_calls=0;
    for(unsigned i=0;i<5;i++) {
        CanNode *n=&motor_nodes[i];n->nmt_state=CAN_NODE_OP;n->have_pos=n->last_fb_valid=1;
        n->position_epoch=1;n->last_fb_ms=100;
        n->status_word=MOTOR_ST_ENC_OK|MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE|(4u<<MOTOR_ST_STATE_SHIFT);
    }
    Trajectory_Init(&motor_master);
}
static void test_trajectory(void)
{
    VisionResult r; PickRow plan[VISION_MAX_TARGETS]; uint8_t payload[VISION_RESULT_MAX_BYTES]; TrajectoryStatus ts;
    trajectory_setup();make_result(payload,4); CHECK(Vision_DecodeResult(payload,42,&r)==0);
    CHECK(Trajectory_Build(&r,plan)==0);
    CHECK(plan[0].x_mm==10 && plan[0].y_mm==20 && plan[0].place_x_mm==120 && plan[0].deg==-180);
    CHECK(plan[3].x_mm==13 && plan[3].place_y_mm==0 && plan[3].deg==180);
    CHECK(Trajectory_Start(&r,100)==0);CHECK(load_calls==1 && start_calls==1);
    CHECK(Trajectory_Start(&r,101)==PICK_ERR_BUSY);
    CHECK(loaded[0].place_x_mm==120 && loaded[3].deg==180);
    Trajectory_Task(101);Trajectory_GetStatus(&ts);CHECK(ts.state==TRAJECTORY_PICK);
    CHECK(submit_calls==0); /* Pick仍在执行时不能提前完成或额外生成回零。 */
    pick_status.state=PICK_DONE;Trajectory_Task(102);
    Trajectory_GetStatus(&ts);CHECK(ts.state==TRAJECTORY_DONE && submit_calls==0);
    trajectory_setup();r.count=0;CHECK(Trajectory_Start(&r,100)==0);CHECK(!load_calls&&!start_calls&&!submit_calls);
    trajectory_setup();r.count=6;CHECK(Trajectory_Start(&r,100)!=0);CHECK(!load_calls&&!start_calls);
    trajectory_setup();r.count=1;r.targets[0].end_x=12001;CHECK(Trajectory_Start(&r,100)==0);CHECK(load_calls==1);CHECK(loaded[0].place_x_mm==120.01);
    trajectory_setup();r.targets[0].end_x=100;r.status=0;CHECK(Trajectory_Start(&r,100)==0);
    Trajectory_Task(101);Trajectory_Stop(102);
    CHECK(Trajectory_IsActive());pick_status.state=PICK_CANCELLED;Trajectory_Task(103);
    Trajectory_GetStatus(&ts);CHECK(ts.state==TRAJECTORY_CANCELLED);
    trajectory_setup();CHECK(Trajectory_Start(&r,100)==0);motor_nodes[0].position_epoch++;
    Trajectory_Task(101);Trajectory_GetStatus(&ts);CHECK(ts.state==TRAJECTORY_STOPPING);
}
static void test_trusted_numeric_payload(void)
{
    uint8_t payload[VISION_RESULT_MAX_BYTES],frame[VISION_MAX_FRAME]; uint16_t n;
    VisionResult r; PickRow rows[VISION_MAX_TARGETS]; VisionStatus s;
    make_result(payload,1);
    Vision_PutU16(payload+2,65535u);Vision_PutU16(payload+4,12001u);
    Vision_PutU16(payload+6,12001u);Vision_PutU16(payload+8,65535u);
    Vision_PutU16(payload+10,32768u);
    handshake();CHECK(Vision_Preview(200)==0);Vision_Task(200);
    n=Vision_Encode(frame,sizeof(frame),VISION_RESULT,0x12345678u,1u,payload,12);
    frame[n-1]^=1u;Vision_Feed(frame,n,201);
    Vision_GetStatus(&s);CHECK(s.crc_errors==1u && !s.have_result && !s.accepted_results);
    frame[n-1]^=1u;Vision_Feed(frame,n,202);
    CHECK(Vision_GetResult(&r)==1);CHECK(r.targets[0].start_x==65535u && r.targets[0].deg==-32768);
    CHECK(Trajectory_Build(&r,rows)==0);
    CHECK(rows[0].x_mm==655.35 && rows[0].y_mm==120.01 && rows[0].deg==-327.68);
    CHECK(!Vision_TakeResult(&r)); /* 预览不能触发任务 */
    Vision_PutU16(payload+10,32767u);
    CHECK(Vision_DecodeResult(payload,12,&r)==0);CHECK(r.targets[0].deg==32767);
}

static void test_five_targets_end_to_end(void)
{
    uint8_t payload[VISION_RESULT_MAX_BYTES+VISION_TARGET_BYTES],frame[VISION_MAX_FRAME];
    VisionResult r;VisionStatus s;TrajectoryStatus ts;PickRow plan[VISION_MAX_TARGETS];
    uint16_t length=make_result(payload,5),size;
    CHECK(length==52 && VISION_RESULT_MAX_BYTES==52);
    CHECK(Vision_DecodeResult(payload,length,&r)==0 && r.count==5);
    CHECK(r.targets[4].start_x==1400 && r.targets[4].end_x==12000 && r.targets[4].deg==-18000);
    payload[1]=6;CHECK(Vision_DecodeResult(payload,62,&r)!=0);
    payload[1]=5;CHECK(Vision_DecodeResult(payload,51,&r)!=0);
    CHECK(Vision_DecodeResult(payload,53,&r)!=0);
    handshake();CHECK(Vision_Preview(200)==0);Vision_Task(200);
    size=Vision_Encode(frame,sizeof(frame),VISION_RESULT,0x12345678u,1,payload,length);
    CHECK(size==66);
    frame[12+2+4*VISION_TARGET_BYTES]^=1u;Vision_Feed(frame,size,201);
    Vision_GetStatus(&s);CHECK(s.crc_errors==1 && !s.have_result);
    frame[12+2+4*VISION_TARGET_BYTES]^=1u;
    for(uint16_t i=0;i<size;i++)Vision_Feed(frame+i,1,202);
    CHECK(Vision_GetResult(&r)==1 && r.count==5 && r.targets[4].start_x==1400);
    CHECK(!Vision_TakeResult(&r));
    feed(VISION_RESULT,0x12345678u,1,payload,length,203);
    Vision_GetStatus(&s);CHECK(s.duplicate_results==1 && s.accepted_results==1);
    payload[2+4*VISION_TARGET_BYTES]^=1u;
    feed(VISION_RESULT,0x12345678u,1,payload,length,204);
    Vision_GetStatus(&s);CHECK(s.rejected_frames==1 && s.accepted_results==1);
    CHECK(Vision_GetResult(&r)==1 && r.targets[4].start_x==1400);
    payload[2+4*VISION_TARGET_BYTES]^=1u;
    handshake();CHECK(Vision_Detect(200)==0);Vision_Task(200);
    feed(VISION_RESULT,0x12345678u,1,payload,length,201);
    CHECK(Vision_TakeResult(&r)==1 && r.count==5);CHECK(!Vision_TakeResult(&r));
    trajectory_setup();CHECK(Trajectory_Build(&r,plan)==0);
    CHECK(plan[4].x_mm==14 && plan[4].y_mm==20 && plan[4].place_x_mm==120 && plan[4].deg==-180);
    CHECK(Trajectory_Start(&r,100)==0 && load_calls==1 && start_calls==1);
    CHECK(loaded[4].x_mm==14 && loaded[4].deg==-180);
    Trajectory_GetStatus(&ts);CHECK(ts.count==5 && ts.state==TRAJECTORY_PICK);
    pick_status.state=PICK_DONE;Trajectory_Task(101);
    Trajectory_GetStatus(&ts);CHECK(ts.state==TRAJECTORY_DONE);
}

int main(void)
{
    test_five_targets_end_to_end();
    test_trusted_numeric_payload();
    test_codec_stream();test_result_bounds();test_link_duplicates_and_sessions();
    test_lost_ack_and_partial_tx();test_trajectory();
    test_preview_never_submits_motion_result();
    printf("vision/trajectory checks=%d failures=%d\n",checks,failures);
    return failures?1:0;
}
