#include "pick_task.h"
#include "motion_manager.h"
#include "motor_profile.h"
#include "can_bus_port.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>

static unsigned checks,failures;
#define CHECK(x) do {checks++;if(!(x)){failures++;printf("FAIL %d: %s\n",__LINE__,#x);}}while(0)
static CanMaster master;
static CanGroup group;
static CanNode nodes[5];
static MotionStatus motion;
static MotionRequest request;
static PickRow expected[2];
static uint32_t now,xyz_started,r_started;
static int magnet_result=1;
static unsigned r_speed_writes;
static int pending_xyz,pending_r,slow_r,slow_xyz,reject_transport,reject_home,slow_home;
static unsigned grabs,releases,z_zero_commands,z_travel_commands,r_commands,stop_calls[5],r_waits,xyz_waits,home_xy_commands;
static int32_t last_r_target;
static int32_t r_home_ref;
static uint8_t zero_mask;
#define R_ZERO r_home_ref
#define HEALTH (MOTOR_ST_ENC_OK|MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE|(4u<<MOTOR_ST_STATE_SHIFT))

uint32_t CanPort_TickMs(void) {return now;}
uint8_t CanMaster_SessionReady(const CanMaster *m) {return !m->session.required || m->session.state==CAN_SESSION_READY;}
uint8_t CanMaster_StoppedByInitAfter(const CanMaster *m,uint32_t since) {(void)m;(void)since;return 0;}
int CanMaster_RequestInit(CanMaster *m,uint32_t tick) {(void)tick;m->session.required=1;m->session.state=CAN_SESSION_CONFIG;return 0;}
CanNode *CanMaster_Find(CanMaster *m,uint8_t id) {(void)m;return id>=1&&id<=5?&nodes[id-1]:0;}
uint8_t CanMaster_ConfigReady(const CanNode *n) {(void)n;return 1;}
uint8_t CanMaster_IsGroupActive(const CanMaster *m) {(void)m;return 0;}
int CanMaster_SdoWrite(CanMaster *m,uint8_t id,uint16_t index,uint8_t sub,const void *data,uint8_t length,CanSdoDone done,void *ctx)
{
    (void)m;CHECK(id==5u && index==MOTOR_OD_MAX_SPEED && length==4);
    {float speed;memcpy(&speed,data,4);CHECK(speed==PICK_R_SPEED_DPS);r_speed_writes++;}
    if(done)done(ctx,id,index,sub,CAN_SDO_OK,0,0);
    return 0;
}
int CanMaster_SendTarget(CanMaster *m,uint8_t id,int32_t target)
{
    CanNode *n=&nodes[id-1];PickStatus ps;
    (void)m;CHECK(id==5);Pick_GetStatus(&ps,now);
    r_commands++;
    if(target==R_ZERO && releases>0) CHECK(nodes[3].pos_cont_mdeg==1080000);
    if(target!=R_ZERO) {
        CHECK(grabs==ps.row+1u && releases==ps.row);
        CHECK(nodes[3].pos_cont_mdeg==1080000);
        CHECK(target==R_ZERO-(int32_t)(expected[ps.row].deg*1000));
    }
    n->motion_gen++;n->motion_seq++;
    n->motion_ack_valid=1;n->motion_ack_seq=n->motion_seq;n->motion_ack_status=MOTOR_SYNC_ACK_COMMITTED;
    n->motion_ack_ms=now;n->rpdo_setangle_submit_count++;
    n->last_setangle_motion_gen=n->motion_gen;n->last_setangle_target_mdeg=target;
    n->last_setangle_submit_ms=now;n->last_setangle_submit_valid=1;
    n->status_word=HEALTH & ~(MOTOR_ST_STATE_MASK<<MOTOR_ST_STATE_SHIFT);
    n->status_word|=1u<<MOTOR_ST_STATE_SHIFT;
    last_r_target=target;pending_r=1;r_started=now;
    return 0;
}
void CanMaster_CancelNodeMotion(CanMaster *m,uint8_t id) {(void)m;if(id==5)pending_r=0;}
int CanMaster_StopEx(CanMaster *m,uint8_t id,uint8_t group_ctx)
{
    CanNode *n=&nodes[id-1];(void)m;(void)group_ctx;
    stop_calls[id-1]++;n->status_word=MOTOR_ST_ENC_OK;n->vel_dps=0;
    n->last_rpdo_submit_valid=1;n->last_rpdo_cmd=MOTOR_CMD_DISABLE;n->last_rpdo_submit_ms=now;
    return 0;
}
uint8_t Motion_IsActive(void) {return motion.active;}
uint8_t Motion_NodeConfigured(uint8_t id) {(void)id;return 1;}
int Motion_SetZero(uint8_t mask) {zero_mask=mask;motion.zero_valid_mask|=mask;return 0;}
int Motion_GetStatus(MotionStatus *out) {*out=motion;return 0;}
uint8_t Motion_NodePositionWithinTolerance(uint8_t id,int32_t target)
{return (uint8_t)(llabs((long long)nodes[id-1u].pos_cont_mdeg-target)<=(id==MOTION_NODE_Y?500:2000));}
int Motion_ClearFault(void) {motion.state=MOTION_STATE_IDLE;return 0;}
int Motion_Stop(void) {pending_xyz=0;motion.active=0;motion.state=MOTION_STATE_CANCELLED;return 0;}
int Motion_Submit(const MotionRequest *req,uint32_t *id)
{
    PickStatus ps;Pick_GetStatus(&ps,now);
    if(!strcmp(Pick_StepName(ps.step),"XY_HOME")) {
        CHECK(nodes[3].pos_cont_mdeg==1080000 && !pending_r);
        CHECK(last_r_target==R_ZERO);
        CHECK(ps.completed_rows==grabs && grabs==releases);
        CHECK(req->x_mm==0 && req->y_mm==0);
        home_xy_commands++;
        if(reject_home)return MOTION_ERR_NOT_READY;
    }
    if(!strcmp(Pick_StepName(ps.step),"Z_ZERO_END")) {
        CHECK(nodes[0].pos_cont_mdeg==0 && nodes[1].pos_cont_mdeg==0 && nodes[2].pos_cont_mdeg==0);
        CHECK(!pending_r && last_r_target==R_ZERO && home_xy_commands==1);
    }
    if(req->axis_mask==(MOTION_AXIS_X|MOTION_AXIS_Y) && req->x_mm==expected[ps.row].place_x_mm) {
        CHECK(pending_r); /* R先下发，XY在同一个执行周期受理 */
        CHECK(nodes[3].pos_cont_mdeg==1080000);
        if(reject_transport)return MOTION_ERR_NOT_READY;
    }
    if(req->axis_mask==MOTION_AXIS_Z && req->z_mm==0 && grabs>releases) {
        CHECK(!pending_r);
        CHECK(((nodes[4].status_word>>MOTOR_ST_STATE_SHIFT)&MOTOR_ST_STATE_MASK)==4);
        CHECK(llabs((long long)nodes[4].pos_cont_mdeg-last_r_target)<500);
        CHECK(nodes[0].pos_cont_mdeg==(int32_t)(expected[ps.row].place_x_mm*45000));
        CHECK(nodes[2].pos_cont_mdeg==(int32_t)(expected[ps.row].place_y_mm*360000.0/XYZ_Y_PITCH_MM_PER_REV));
    }
    if(req->axis_mask==MOTION_AXIS_Z) {
        CHECK(req->z_mm==0 || req->z_mm==6);
        if(req->z_mm==0)z_zero_commands++;else z_travel_commands++;
    }
    if(req->axis_mask==(MOTION_AXIS_X|MOTION_AXIS_Y) && ps.row>0 &&
       req->x_mm==expected[ps.row].x_mm) {
        CHECK(nodes[3].pos_cont_mdeg==1080000);
        CHECK(z_zero_commands==2u*ps.row); /* 行间没有额外降0。 */
        CHECK(last_r_target==R_ZERO);
    }
    request=*req;motion.request_id++;motion.state=MOTION_STATE_RUNNING;motion.active=1;
    motion.axis_mask=req->axis_mask;
    motion.target_mdeg[0]=motion.target_mdeg[1]=(int32_t)(req->x_mm*45000);
    motion.target_mdeg[2]=(int32_t)(req->y_mm*360000.0/XYZ_Y_PITCH_MM_PER_REV);
    motion.target_mdeg[3]=(int32_t)(req->z_mm*180000);
    pending_xyz=1;xyz_started=now;*id=motion.request_id;return 0;
}
int Pick_MagnetReady(void) {return 1;}
void Pick_MagnetReset(void) {}
int Pick_MagnetPoll(void) {return magnet_result;}
int Pick_MagnetNotify(CanMaster *m,uint8_t id,uint8_t on)
{
    PickStatus ps;Pick_GetStatus(&ps,now);(void)m;CHECK(id==5);
    CHECK(nodes[3].pos_cont_mdeg==0);
    if(on) {
        CHECK(last_r_target==R_ZERO);CHECK(nodes[4].pos_cont_mdeg==R_ZERO+300);
        CHECK(nodes[0].pos_cont_mdeg==(int32_t)(expected[ps.row].x_mm*45000));
        grabs++;
    } else {
        CHECK(last_r_target==R_ZERO-(int32_t)(expected[ps.row].deg*1000));
        CHECK(nodes[4].pos_cont_mdeg==last_r_target-300);
        CHECK(nodes[0].pos_cont_mdeg==(int32_t)(expected[ps.row].place_x_mm*45000));
        releases++;
    }
    return 0;
}
static void tick(void)
{
    PickStatus ps;now+=10;Pick_GetStatus(&ps,now);
    if(pending_xyz && !(slow_xyz && !strcmp(Pick_StepName(ps.step),"XYR_PLACE") && now-xyz_started<80) &&
       !(slow_home && !strcmp(Pick_StepName(ps.step),"XY_HOME") && now-xyz_started<80)) {
        uint8_t i;
        for(i=0;i<4;i++) {
            uint8_t axis=i<2?MOTION_AXIS_X:(i==2?MOTION_AXIS_Y:MOTION_AXIS_Z);
            if(request.axis_mask&axis) {nodes[i].pos_cont_mdeg=motion.target_mdeg[i];nodes[i].status_word=HEALTH;}
        }
        motion.state=MOTION_STATE_DONE;motion.active=0;group.state=CAN_GROUP_COMPLETE;pending_xyz=0;
    }
    if(pending_r && !(slow_r && last_r_target!=R_ZERO && now-r_started<80)) {
        /* 真实反馈允许±0.3度；仍需满足0.4度门限。 */
        nodes[4].pos_cont_mdeg=last_r_target+(last_r_target==R_ZERO?300:-300);
        nodes[4].status_word=HEALTH;pending_r=0;
    }
    for(unsigned i=0;i<5;i++) {nodes[i].last_fb_ms=now;nodes[i].tpdo1_count++;}
    Pick_Task(now);Pick_GetStatus(&ps,now);
    if(ps.state==PICK_RUNNING && !strcmp(Pick_StepName(ps.step),"XYR_PLACE")) {
        if(!pending_xyz && pending_r){r_waits++;CHECK(ps.step==7);}
        if(pending_xyz && !pending_r){xyz_waits++;CHECK(ps.step==7);}
    }
}
static void setup(void)
{
    memset(&master,0,sizeof(master));memset(&group,0,sizeof(group));memset(nodes,0,sizeof(nodes));
    memset(&motion,0,sizeof(motion));memset(stop_calls,0,sizeof(stop_calls));
    now=10;pending_xyz=pending_r=slow_r=slow_xyz=reject_transport=reject_home=slow_home=0;
    magnet_result=1;
    r_speed_writes=0;
    grabs=releases=z_zero_commands=z_travel_commands=r_commands=r_waits=xyz_waits=home_xy_commands=0;last_r_target=0;r_home_ref=0;zero_mask=0;
    expected[0]=(PickRow){0,0,-90,30,30};expected[1]=(PickRow){10,10,30,40,40};
    for(unsigned i=0;i<5;i++) {
        nodes[i].cfg.id=(uint8_t)(i+1);nodes[i].proto_ver=MOTOR_PROTO_V15;
        nodes[i].nmt_state=CAN_NODE_OP;nodes[i].pos_mode=CAN_POS_CONT;
        nodes[i].have_pos=nodes[i].last_fb_valid=1;nodes[i].last_fb_ms=now;nodes[i].status_word=HEALTH;
    }
    nodes[4].pos_cont_mdeg=R_ZERO;group.state=CAN_GROUP_IDLE;
    Pick_Init(&master,&group);Pick_Task(now);
    {PickStatus st;Pick_GetStatus(&st,now);CHECK(!st.zero_ready && !st.z_zero_ready);}
    CHECK(Pick_Zero()==0);CHECK(zero_mask==MOTION_AXIS_MASK);
}
static void test_run(unsigned count,int slowR,int slowXY)
{
    PickStatus ps;
    setup();slow_r=slowR;slow_xyz=slowXY;
    CHECK(Pick_LoadRows(expected,(uint16_t)count)==0);
    slow_home=1;CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++) {tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_DONE && ps.completed_rows==count);
    CHECK(grabs==count && releases==count);
    CHECK(r_speed_writes==1u);
    CHECK(nodes[4].pos_cont_mdeg==R_ZERO+300);
    CHECK(nodes[0].pos_cont_mdeg==0 && nodes[1].pos_cont_mdeg==0 && nodes[2].pos_cont_mdeg==0);
    CHECK(nodes[3].pos_cont_mdeg==0 && home_xy_commands==1);
    CHECK(z_zero_commands==2u*count+1u);
    CHECK(z_travel_commands==2u*count+1u);
    CHECK(r_commands==2u*count+1u);
    if(slowR)CHECK(r_waits>0);
    if(slowXY)CHECK(xyz_waits>0);
}
static void test_partial_submit_stops_all(void)
{
    PickStatus ps;
    setup();reject_transport=1;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++) {tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_FAULT && ps.fault==PICK_ERR_MOTION);
    CHECK(grabs==1 && releases==0 && !pending_r && !pending_xyz);
    for(unsigned i=0;i<5;i++)CHECK(stop_calls[i]>0);
}
static void test_zero_and_encoder_reference(void)
{
    PickStatus ps;
    setup();nodes[3].pos_cont_mdeg=900000;nodes[4].pos_cont_mdeg=100000;
    CHECK(Pick_Zero()==0);CHECK(zero_mask==MOTION_AXIS_MASK);
    CHECK(nodes[3].pos_cont_mdeg==900000 && nodes[4].pos_cont_mdeg==100000); /* 只校准XYZ，无运动。 */
    nodes[3].pos_cont_mdeg=0;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000 && grabs==0;i++)tick();
    CHECK(grabs==1 && last_r_target==0); /* pick zero时R=100度仍回编码器0。 */
    setup();r_home_ref=360000;nodes[4].pos_cont_mdeg=181000;
    Pick_Init(&master,&group);Pick_Task(now);CHECK(Pick_Zero()==0);
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_DONE);CHECK(last_r_target==360000); /* 181度至编码器零刻度走179度。 */
    setup();nodes[4].pos_cont_mdeg=360000;
    CHECK(Pick_Zero()==0);CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_FAULT && ps.fault==PICK_ERR_ZERO);CHECK(r_commands==0);
    setup();nodes[3].position_epoch++;Pick_Task(now);Pick_GetStatus(&ps,now);
    CHECK(!ps.zero_ready && !ps.z_zero_ready);CHECK(Pick_Zero()==0); /* Z重启后可显式重标，不自动换零。 */
}

static void test_absolute_r_half_turn_limits(void)
{
    PickStatus ps;
    PickRow invalid;
    setup();expected[0].deg=180.0;expected[1].deg=-180.0;
    CHECK(Pick_LoadRows(expected,2)==PICK_OK);
    invalid=expected[0];invalid.deg=180.01;
    CHECK(Pick_SetRow(0,&invalid)==PICK_ERR_PARAM);
    invalid.deg=-180.01;
    CHECK(Pick_SetRow(0,&invalid)==PICK_ERR_PARAM);
    CHECK(Pick_Start(now)==PICK_OK);
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_DONE && ps.completed_rows==2);
    CHECK(r_commands==5); /* +180与-180之间必须先回编码器零位，不直接转一圈。 */
}

static void test_ccw_positive_r_mapping(void)
{
    static const double angles[]={90.0,-90.0,180.0,-180.0};
    /* 固定期望值验证机构正负角映射，含非零连续整圈基准。 */
    static const int32_t targets[]={-90000,90000,-180000,180000};
    for(unsigned circle=0;circle<2;circle++) {
        for(unsigned j=0;j<4;j++) {
            setup();expected[0].deg=angles[j];
            if(circle) {
                r_home_ref=360000;nodes[4].pos_cont_mdeg=181000;
                Pick_Init(&master,&group);Pick_Task(now);CHECK(Pick_Zero()==0);
            }
            CHECK(Pick_LoadRows(expected,1)==PICK_OK);CHECK(Pick_Start(now)==PICK_OK);
            for(unsigned i=0;i<1000 && r_commands<2;i++)tick();
            CHECK(r_commands==2);
            CHECK(last_r_target==targets[j]+(circle?360000:0));
            PickStatus ps;
            for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
            CHECK(ps.state==PICK_DONE && ps.completed_rows==1);
            CHECK(last_r_target==(circle?360000:0));
        }
    }
}

static void test_final_home_failure_stops_before_z(void)
{
    PickStatus ps;
    setup();reject_home=1;
    CHECK(Pick_LoadRows(expected,2)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_FAULT && ps.fault==PICK_ERR_MOTION);
    CHECK(ps.completed_rows==2 && grabs==2 && releases==2);
    CHECK(nodes[3].pos_cont_mdeg==1080000 && z_zero_commands==4);
    for(unsigned i=0;i<5;i++)CHECK(stop_calls[i]>0);
}

static void test_r_disabled_during_final_home_blocks_z(void)
{
    PickStatus ps;
    setup();slow_home=1;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++) {
        tick();Pick_GetStatus(&ps,now);
        if(!strcmp(Pick_StepName(ps.step),"XY_HOME") && pending_xyz)break;
    }
    CHECK(home_xy_commands==1 && pending_xyz);
    nodes[4].status_word=MOTOR_ST_ENC_OK;
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_FAULT && ps.fault==PICK_ERR_MOTION);
    CHECK(ps.completed_rows==1 && z_zero_commands==2);
    CHECK(nodes[3].pos_cont_mdeg==1080000);
}

static void test_xy_disabled_during_final_z_never_done(void)
{
    PickStatus ps;
    setup();CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++) {
        tick();Pick_GetStatus(&ps,now);
        if(!strcmp(Pick_StepName(ps.step),"Z_ZERO_END") && pending_xyz)break;
    }
    CHECK(pending_xyz && home_xy_commands==1);
    nodes[0].status_word=MOTOR_ST_ENC_OK;
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_FAULT && ps.fault==PICK_ERR_MOTION);
    CHECK(ps.completed_rows==1);
}

static void test_pick_waits_for_init_barrier(void)
{
    PickStatus ps;
    setup();master.session.required=1u;master.session.state=CAN_SESSION_READY;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    Pick_GetStatus(&ps,now);CHECK(ps.state==PICK_INITIALIZING && Pick_IsActive());
    for(unsigned i=0;i<10;i++)tick();
    CHECK(r_commands==0 && z_travel_commands==0 && grabs==0);
    master.session.state=CAN_SESSION_READY;
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_DONE && ps.completed_rows==1);
    setup();master.session.required=1u;master.session.state=CAN_SESSION_READY;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    master.session.state=CAN_SESSION_FAILED;
    for(unsigned i=0;i<100;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_FAULT && r_commands==0 && z_travel_commands==0 && grabs==0);
    setup();master.session.required=1u;master.session.state=CAN_SESSION_READY;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);Pick_Stop(now);
    for(unsigned i=0;i<100;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_CANCELLED && r_commands==0 && z_travel_commands==0);
}

static void test_magnet_waits_for_ack(void)
{
    PickStatus ps;
    setup();magnet_result=0;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000 && !grabs;i++)tick();
    Pick_GetStatus(&ps,now);
    CHECK(grabs==1 && !strcmp(Pick_StepName(ps.step),"MAGNET_ON"));
    for(unsigned i=0;i<25;i++)tick();
    Pick_GetStatus(&ps,now);
    CHECK(!strcmp(Pick_StepName(ps.step),"MAGNET_ON") && z_travel_commands==1);
    magnet_result=1;tick();Pick_GetStatus(&ps,now);
    CHECK(!strcmp(Pick_StepName(ps.step),"GRIP_WAIT"));
    for(unsigned i=0;i<10;i++)tick();
    CHECK(z_travel_commands==1); /* 等待从ACK之后计时，不能提前搬运。 */
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_DONE);
    setup();magnet_result=0;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_FAULT && ps.fault==PICK_ERR_MAGNET && releases==0 && z_travel_commands==1);
    setup();magnet_result=PICK_ERR_MAGNET;
    CHECK(Pick_LoadRows(expected,1)==0);CHECK(Pick_Start(now)==0);
    for(unsigned i=0;i<1000;i++){tick();Pick_GetStatus(&ps,now);if(!Pick_IsActive())break;}
    CHECK(ps.state==PICK_FAULT && ps.fault==PICK_ERR_MAGNET && releases==0);
}

int main(void)
{
    test_magnet_waits_for_ack();
    test_zero_and_encoder_reference();
    test_pick_waits_for_init_barrier();
    test_absolute_r_half_turn_limits();
    test_ccw_positive_r_mapping();
    test_run(2,1,0);test_run(1,1,0);test_run(1,0,1);test_run(2,0,1);
    test_partial_submit_stops_all();
    test_final_home_failure_stops_before_z();
    test_r_disabled_during_final_home_blocks_z();
    test_xy_disabled_during_final_z_never_done();
    printf("pick sequence/parallel checks=%u failures=%u\n",checks,failures);
    return failures?1:0;
}
