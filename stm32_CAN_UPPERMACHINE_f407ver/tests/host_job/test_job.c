#include "job_manager.h"
#include "motion_manager.h"
#include "pick_task.h"
#include "trajectory_generator.h"
#include "vision_link.h"
#include <stdio.h>
#include <string.h>
static unsigned checks,failures;
#define CHECK(x) do {checks++;if(!(x)){failures++;printf("FAIL %d: %s\n",__LINE__,#x);}}while(0)
static CanMaster m;
static MotionStatus ms;
static TrajectoryStatus ts;
static VisionResult executed;
static VisionParser parser;
static uint32_t now,session;
static unsigned hellos,detects,executes,stops;
static uint8_t hold_stop;
static double target_y;
uint8_t CanMaster_SessionReady(const CanMaster *p) {return p->session.state==CAN_SESSION_READY;}
CanNode *CanMaster_Find(CanMaster *p,uint8_t id) {return id>=1 && id<=5?&p->nodes[id-1]:0;}
uint8_t CanMaster_ConfigReady(const CanNode *n) {(void)n;return 1;}
uint8_t CanMaster_IsGroupActive(const CanMaster *p) {(void)p;return 0;}
void CanMaster_CancelNodeMotion(CanMaster *p,uint8_t id) {(void)p;(void)id;}
int CanMaster_StopEx(CanMaster *p,uint8_t id,uint8_t c)
{(void)c;if(!hold_stop)p->nodes[id-1].status_word=MOTOR_ST_ENC_OK;stops++;return 0;}
uint8_t Motion_IsActive(void) {return ms.active;}
int Motion_GetStatus(MotionStatus *out) {*out=ms;return 0;}
uint8_t Motion_NodeReferenceMatches(uint8_t id,int32_t reference,double tolerance)
{
    double per_mm=360000.0/AxisMechanics_PitchMmPerRev(AxisMechanics_AxisForNode(id));
    double delta=(double)m.nodes[id-1u].pos_cont_mdeg-reference;
    return delta<=tolerance*per_mm && delta>=-tolerance*per_mm;
}
int Motion_SubmitYClearance(double y,uint32_t *id)
{
    CHECK(!ms.active && (y==0 || y==-16));
    target_y=y;ms.active=1;ms.state=MOTION_STATE_RUNNING;*id=++ms.request_id;return 0;
}
int Motion_Stop(void) {ms.active=0;ms.state=MOTION_STATE_CANCELLED;return 0;}
int Motion_ClearFault(void) {ms.state=MOTION_STATE_IDLE;return 0;}
uint32_t CanPort_TickMs(void) {return now;}
void Pick_GetStatus(PickStatus *out,uint32_t tick) {(void)tick;memset(out,0,sizeof(*out));}
uint8_t Pick_IsActive(void) {return 0;}
void Pick_Stop(uint32_t tick) {(void)tick;}
int Pick_Clear(void) {return 0;}
uint8_t Trajectory_IsActive(void) {return ts.state==TRAJECTORY_PICK;}
int Trajectory_Ready(void) {return 0;}
int Trajectory_Start(const VisionResult *r,uint32_t tick)
{(void)tick;CHECK(!ms.active && ms.feedback_mm[1]==0);executed=*r;executes++;ts.state=TRAJECTORY_PICK;return 0;}
void Trajectory_Stop(uint32_t tick) {(void)tick;ts.state=TRAJECTORY_CANCELLED;}
void Trajectory_GetStatus(TrajectoryStatus *out) {*out=ts;}
static void observe(void *ctx,const VisionFrame *f)
{
    (void)ctx;
    if(f->cmd==VISION_HELLO) {hellos++;session=f->session;CHECK(f->seq==0 && f->length==0);}
    if(f->cmd==VISION_DETECT) {detects++;CHECK(f->session==session && f->seq==1 && f->length==0);}
}
static int send_bytes(const uint8_t *data,uint16_t n,uint16_t *written)
{*written=n;Vision_ParserFeed(&parser,data,n,now);return 0;}
static void tick(void)
{now+=10;for(unsigned i=0;i<5;i++)m.nodes[i].last_fb_ms=now;Vision_Task(now);Job_Task(now);}
static void feed(uint8_t cmd,uint32_t sid,uint16_t seq,const uint8_t *p,uint16_t len)
{
    uint8_t b[VISION_MAX_FRAME];uint16_t n=Vision_Encode(b,sizeof(b),cmd,sid,seq,p,len);
    CHECK(n>0);Vision_Feed(b,n,now);
}
static void finish_y(void)
{
    ms.active=0;ms.state=MOTION_STATE_DONE;ms.feedback_mm[1]=target_y;
    m.nodes[2].pos_cont_mdeg=(int32_t)(-target_y*360000.0/XYZ_Y_PITCH_MM_PER_REV);tick();
}
static JobState state(void) {JobStatus s;Job_GetStatus(&s,now);return s.state;}
static void setup(void)
{
    memset(&m,0,sizeof(m));memset(&ms,0,sizeof(ms));memset(&ts,0,sizeof(ts));now=100;
    m.session.state=CAN_SESSION_READY;m.session.session=7;ms.zero_valid_mask=MOTION_AXIS_MASK;
    for(unsigned i=0;i<5;i++) {
        CanNode *n=&m.nodes[i];n->cfg.id=(uint8_t)(i+1);n->nmt_state=CAN_NODE_OP;
        n->have_pos=n->last_fb_valid=1;n->last_fb_ms=now;
        n->status_word=MOTOR_ST_ENC_OK|MOTOR_ST_PID_ACTIVE|(4u<<MOTOR_ST_STATE_SHIFT);
    }
    hellos=detects=executes=stops=0;target_y=0;hold_stop=0;
    Vision_ParserInit(&parser,observe,0);Vision_Init(send_bytes);Job_Init(&m);
}
static void identify(void)
{
    uint8_t p[12]={0,1,0x10,0x27,0x20,0x4e,0x30,0x75,0x40,0x9c,0xd8,0xdc};
    unsigned h=hellos,d=detects;finish_y();tick();
    CHECK(hellos==h+1 && detects==d && state()==JOB_HELLO);
    feed(VISION_HELLO_ACK,session,0,0,0);tick();tick();CHECK(detects==d+1 && state()==JOB_DETECT);
    feed(VISION_RESULT,session+1u,1,p,sizeof(p));tick();CHECK(state()==JOB_DETECT);
    feed(VISION_RESULT,session,1,p,sizeof(p));tick();CHECK(state()==JOB_Y_RETURN && target_y==0);
}
static void test_split_and_auto(void)
{
    JobStatus js;uint32_t old_session;
    setup();CHECK(Job_Execute(now)!=0);CHECK(Job_Capture(now,0)==0);
    tick();CHECK(hellos==0 && target_y==-16 && state()==JOB_Y_CLEAR);
    CHECK(Job_Capture(now,0)==PICK_ERR_BUSY);
    identify();finish_y();CHECK(state()==JOB_READY && executes==0);
    Job_GetStatus(&js,now);CHECK(js.have_result && js.count==1);old_session=js.session;
    CHECK(Job_Execute(now)==0 && state()==JOB_EXECUTING && executes==1);
    CHECK(executed.targets[0].start_x==10000 && executed.targets[0].end_y==40000 && executed.targets[0].deg==-9000);
    ts.state=TRAJECTORY_DONE;tick();CHECK(state()==JOB_DONE);
    CHECK(Job_Capture(now,1)==0);identify();finish_y();CHECK(state()==JOB_EXECUTING && executes==2);
    CHECK(session!=old_session);ts.state=TRAJECTORY_DONE;tick();CHECK(state()==JOB_DONE);
}
static void test_faults(void)
{
    setup();ms.zero_valid_mask=0;CHECK(Job_Capture(now,0)==PICK_ERR_ZERO);
    setup();ms.feedback_mm[0]=1;CHECK(Job_Capture(now,0)==PICK_ERR_ZERO);
    setup();CHECK(Job_Capture(now,0)==0);Job_Stop(now);tick();
    CHECK(state()==JOB_CANCELLED && stops==5 && !hellos);CHECK(Job_Clear()==0);
    setup();CHECK(Job_Capture(now,0)==0);m.nodes[0].position_epoch++;tick();tick();CHECK(state()==JOB_FAULT && !executes);
    setup();CHECK(Job_Capture(now,0)==0);finish_y();for(unsigned i=0;i<450;i++)tick();
    CHECK(state()==JOB_FAULT && !executes && !detects);
    setup();CHECK(Job_Capture(now,0)==0);identify();finish_y();
    m.nodes[0].pos_cont_mdeg=180000;CHECK(Job_Execute(now)==PICK_ERR_ZERO);
    m.nodes[0].pos_cont_mdeg=0;m.busoff_count++;CHECK(Job_Execute(now)!=0);
    setup();CHECK(Job_Capture(now,1)==0);identify();finish_y();
    ts.state=TRAJECTORY_FAULT;ts.error=PICK_ERR_MAGNET;tick();tick();CHECK(state()==JOB_FAULT);
}
static void test_result_is_single_use_and_capture_resets_session(void)
{
    JobStatus status;
    setup();CHECK(Job_Capture(now,0)==0);identify();finish_y();
    CHECK(Job_Execute(now)==0);Job_GetStatus(&status,now);
    CHECK(status.consumed && !status.have_result && status.result_id==1u);
    CHECK(Job_Execute(now)==PICK_ERR_BUSY);
    ts.state=TRAJECTORY_DONE;tick();
    CHECK(Job_Execute(now)==PICK_ERR_STATE && executes==1);
    CHECK(Job_Capture(now,0)==0);Job_GetStatus(&status,now);
    CHECK(!status.consumed && !status.have_result && status.session==0u && status.result_id==2u);
}
static void test_ready_cancel_discards_cache_without_motion(void)
{
    JobStatus status;
    setup();CHECK(Job_Capture(now,0)==0);identify();finish_y();
    Job_Stop(now);Job_GetStatus(&status,now);
    CHECK(status.state==JOB_CANCELLED && !status.have_result && !stops);
    CHECK(Job_Execute(now)==PICK_ERR_STATE);
    CHECK(Job_Clear()==0);Job_GetStatus(&status,now);
    CHECK(status.state==JOB_IDLE && !status.fault.valid && !status.have_result && executes==0);
}
static void test_first_fault_and_stop_timeout_are_independent(void)
{
    JobStatus status;uint32_t failure_time;
    setup();CHECK(Job_Capture(now,0)==0);hold_stop=1;
    m.nodes[2].first_emcy_valid=1;m.nodes[2].first_emcy_code=MOTOR_FAULT_CAN_BUSOFF;
    m.nodes[2].first_emcy_reg=MOTOR_FR_CAN;m.nodes[2].first_emcy_ms=now;
    m.nodes[2].fault_code=MOTOR_FAULT_CAN_TIMEOUT;tick();Job_GetStatus(&status,now);
    CHECK(status.state==JOB_STOPPING && status.fault.phase==JOB_Y_CLEAR);
    CHECK(status.fault.source==JOB_SOURCE_CAN && status.fault.node==3u && status.fault.code==MOTOR_FAULT_CAN_BUSOFF);
    failure_time=status.fault.at_ms;
    for(unsigned i=0;i<310;i++)tick();
    Job_GetStatus(&status,now);
    CHECK(status.state==JOB_FAULT && status.stop_error==PICK_ERR_STOP_UNKNOWN);
    CHECK(status.error==PICK_ERR_NOT_READY && status.fault.at_ms==failure_time && status.fault.code==MOTOR_FAULT_CAN_BUSOFF);
    m.session.state=CAN_SESSION_FAILED;
    CHECK(Job_Clear()==PICK_ERR_NOT_READY);Job_GetStatus(&status,now);CHECK(status.fault.valid);
    m.session.state=CAN_SESSION_READY;
    for(unsigned i=0;i<5;i++){m.nodes[i].status_word=MOTOR_ST_ENC_OK;m.nodes[i].fault_code=m.nodes[i].fault_reg=0;}
    CHECK(Job_Clear()==0);Job_GetStatus(&status,now);
    CHECK(status.state==JOB_IDLE && !status.fault.valid && !status.have_result && executes==0);
}
static void test_init_failure_copied_before_stop(void)
{
    JobStatus status;
    setup();CHECK(Job_Capture(now,0)==0);
    m.session.state=CAN_SESSION_FAILED;m.session.error=-3;m.session.failed_at=now;
    m.session.failed_from=CAN_SESSION_CONFIG;m.session.fault_node=5;
    m.session.failed_code=MOTOR_FAULT_CAN_BUSOFF;m.session.failed_reg=MOTOR_FR_CAN;
    tick();tick();Job_GetStatus(&status,now);
    CHECK(status.state==JOB_FAULT && status.fault.source==JOB_SOURCE_INIT);
    CHECK(status.fault.node==5u && status.fault.code==MOTOR_FAULT_CAN_BUSOFF && status.fault.phase==JOB_Y_CLEAR);
    m.session.failed_code=0;m.nodes[4].fault_code=MOTOR_FAULT_CAN_TIMEOUT;
    Job_GetStatus(&status,now);CHECK(status.fault.code==MOTOR_FAULT_CAN_BUSOFF);
}
static void test_ready_cache_invalidated_when_init_fails(void)
{
    JobStatus status;
    setup();CHECK(Job_Capture(now,0)==0);identify();finish_y();
    CHECK(state()==JOB_READY);
    m.session.state=CAN_SESSION_FAILED;m.session.error=-3;m.session.failed_at=now;
    m.session.failed_from=CAN_SESSION_READY;m.session.fault_node=3;
    m.session.failed_code=MOTOR_FAULT_CAN_BUSOFF;
    tick();Job_GetStatus(&status,now);
    CHECK(status.state==JOB_FAULT && !status.have_result && stops==0);
    CHECK(status.fault.phase==JOB_READY && status.fault.node==3u && status.fault.code==MOTOR_FAULT_CAN_BUSOFF);
    CHECK(Job_Execute(now)==PICK_ERR_STATE && !executes);
}
static void test_rejected_capture_does_not_replace_good_cache(void)
{
    JobStatus before,after;
    setup();CHECK(Job_Capture(now,0)==0);identify();finish_y();Job_GetStatus(&before,now);
    m.nodes[0].last_fb_ms=now-101u;
    CHECK(Job_Capture(now,0)==PICK_ERR_NOT_READY);Job_GetStatus(&after,now);
    CHECK(after.state==JOB_READY && after.have_result && !after.consumed);
    CHECK(after.result_id==before.result_id && after.session==before.session);
}
static void test_vision_failure_is_preserved_before_cancel(void)
{
    JobStatus status;VisionStatus vision;
    setup();CHECK(Job_Capture(now,0)==0);finish_y();
    for(unsigned i=0;i<450;i++)tick();
    Job_GetStatus(&status,now);Vision_GetStatus(&vision);
    CHECK(status.state==JOB_FAULT && status.fault.phase==JOB_HELLO);
    CHECK(status.fault.source==JOB_SOURCE_VISION && status.error==VISION_ERR_TIMEOUT);
    CHECK(vision.error==VISION_ERR_CANCELLED && status.fault.error==VISION_ERR_TIMEOUT);
}

static void test_five_target_capture_and_execute(void)
{
    uint8_t payload[VISION_RESULT_MAX_BYTES+VISION_TARGET_BYTES]={0};JobStatus js;
    setup();CHECK(Job_Capture(now,1)==0);finish_y();tick();
    feed(VISION_HELLO_ACK,session,0,0,0);tick();tick();CHECK(state()==JOB_DETECT);
    payload[1]=6;feed(VISION_RESULT,session,1,payload,62);tick();
    CHECK(state()==JOB_DETECT && executes==0);
    payload[1]=5;
    for(unsigned i=0;i<5;i++) {
        uint8_t *p=payload+2+VISION_TARGET_BYTES*i;
        Vision_PutU16(p,(uint16_t)(1000+i*100));Vision_PutU16(p+2,2000);
        Vision_PutU16(p+4,3000);Vision_PutU16(p+6,4000);Vision_PutU16(p+8,(uint16_t)-9000);
    }
    feed(VISION_RESULT,session,1,payload,52);tick();CHECK(state()==JOB_Y_RETURN && executes==0);
    finish_y();CHECK(state()==JOB_EXECUTING && executes==1);
    Job_GetStatus(&js,now);CHECK(js.count==5 && js.consumed && !js.have_result);
    CHECK(executed.count==5 && executed.targets[4].start_x==1400 && executed.targets[4].deg==-9000);
    feed(VISION_RESULT,session,1,payload,52);tick();CHECK(executes==1);
    ts.state=TRAJECTORY_DONE;tick();CHECK(state()==JOB_DONE);
    CHECK(Job_Execute(now)==PICK_ERR_STATE && executes==1);
}

int main(void)
{
    test_five_target_capture_and_execute();
    test_result_is_single_use_and_capture_resets_session();
    test_ready_cancel_discards_cache_without_motion();
    test_first_fault_and_stop_timeout_are_independent();
    test_init_failure_copied_before_stop();
    test_ready_cache_invalidated_when_init_fails();
    test_rejected_capture_does_not_replace_good_cache();
    test_vision_failure_is_preserved_before_cancel();
    test_split_and_auto();test_faults();
    printf("job manager + real vision checks=%u failures=%u\n",checks,failures);return failures?1:0;
}
