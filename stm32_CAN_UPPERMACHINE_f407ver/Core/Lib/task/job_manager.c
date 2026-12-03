#include "job_manager.h"
#include "motion_manager.h"
#include "pick_task.h"
#include "trajectory_generator.h"
#include "vision_link.h"
#include <math.h>
#include <string.h>

#define JOB_HOME_TOL_MM 0.03
#define JOB_STOP_TIMEOUT_MS 3000u
static CanMaster *master;
static JobStatus status;
static VisionResult captured;
static uint32_t epochs[5],started,phase_started,busoff_count;
static int32_t home_encoder[4];
static uint8_t user_stop,stop_requested;

uint8_t Job_IsActive(void)
{
    return (uint8_t)((status.state>=JOB_Y_CLEAR && status.state<=JOB_Y_RETURN) ||
                     status.state==JOB_EXECUTING || status.state==JOB_STOPPING);
}
void Job_Init(CanMaster *m)
{
    master=m;memset(&status,0,sizeof(status));memset(&captured,0,sizeof(captured));stop_requested=0u;
}
static int node_healthy(const CanNode *n,uint32_t now)
{
    return n && CanMaster_ConfigReady(n) && n->nmt_state==CAN_NODE_OP &&
        n->have_pos && n->last_fb_valid && !n->fb_stale && (int32_t)(now-n->last_fb_ms)<=100 &&
        (n->status_word&MOTOR_ST_ENC_OK) && !n->fault_code && !n->fault_reg &&
        !(n->status_word&(MOTOR_ST_FAULT|MOTOR_ST_BUSOFF|MOTOR_ST_GROUP_FAULT));
}
static int healthy(uint32_t now)
{
    if (!master || master->busoff_count!=busoff_count) return 0;
    for (uint8_t i=0;i<5;i++) {
        CanNode *n=CanMaster_Find(master,(uint8_t)(i+1u));
        if(!node_healthy(n,now) || n->position_epoch!=epochs[i])return 0;
    }
    return 1;
}
static int at_home(void)
{
    MotionStatus ms;
    if (Motion_GetStatus(&ms) || ms.zero_valid_mask!=MOTION_AXIS_MASK) return 0;
    for (uint8_t i=0;i<3;i++) if (!isfinite(ms.feedback_mm[i]) || fabs(ms.feedback_mm[i])>JOB_HOME_TOL_MM) return 0;
    return 1;
}
static void copy_node_fault(JobFault *f,const CanNode *n)
{
    f->node=n->cfg.id;f->code=n->fault_code;f->reg=n->fault_reg;f->status=n->status_word;
    if(n->first_emcy_valid && (int32_t)(n->first_emcy_ms-started)>=0) {
        f->code=n->first_emcy_code;f->reg=n->first_emcy_reg;
    }
}
static void latch_fault(uint32_t now,int error,uint8_t user)
{
    MotionStatus ms;PickStatus ps;VisionStatus vs;
    JobFault *f=&status.fault;
    if(f->valid)return;
    memset(f,0,sizeof(*f));f->valid=1u;f->phase=status.state;f->at_ms=now;
    f->pick_step=255u;f->source=user?JOB_SOURCE_USER:JOB_SOURCE_JOB;f->error=error;
    if(master && master->session.state==CAN_SESSION_FAILED &&
       (int32_t)(master->session.failed_at-started)>=0) {
        f->source=JOB_SOURCE_INIT;f->node=master->session.fault_node;
        f->code=master->session.failed_code;f->reg=master->session.failed_reg;
        f->status=master->session.failed_status;f->detail=master->session.failed_from;
        f->error=master->session.error;return;
    }
    if(master && master->busoff_count!=busoff_count) {
        f->source=JOB_SOURCE_CAN;f->code=MOTOR_FAULT_CAN_BUSOFF;f->reg=MOTOR_FR_CAN;
        f->error=PICK_ERR_NOT_READY;return;
    }
    if(master)for(uint8_t i=1;i<=5;i++) {
        CanNode *node=CanMaster_Find(master,i);
        if(node && node->first_emcy_valid && (int32_t)(node->first_emcy_ms-started)>=0) {
            f->source=JOB_SOURCE_CAN;copy_node_fault(f,node);f->error=error?error:PICK_ERR_NOT_READY;return;
        }
    }
    memset(&ms,0,sizeof(ms));(void)Motion_GetStatus(&ms);
    if(ms.state==MOTION_STATE_FAULT) {
        f->source=JOB_SOURCE_MOTION;f->node=ms.fault_node;f->detail=ms.fault_detail;
        f->error=error?error:PICK_ERR_MOTION;
        if(master && f->node) {CanNode *node=CanMaster_Find(master,f->node);if(node)copy_node_fault(f,node);}
        return;
    }
    Pick_GetStatus(&ps,now);
    if(status.state==JOB_EXECUTING && (ps.state==PICK_FAULT || (ps.state==PICK_STOPPING && ps.fault))) {
        f->source=JOB_SOURCE_PICK;f->error=ps.fault;f->pick_step=ps.step;return;
    }
    Vision_GetStatus(&vs);
    if((status.state==JOB_HELLO || status.state==JOB_DETECT) && vs.error && vs.error!=VISION_ERR_CANCELLED) {
        f->source=JOB_SOURCE_VISION;f->error=vs.error;return;
    }
    if(master && error==PICK_ERR_RESTART)for(uint8_t i=0;i<5;i++) {
        CanNode *node=CanMaster_Find(master,(uint8_t)(i+1u));
        if(!node || node->position_epoch!=epochs[i]) {f->node=(uint8_t)(i+1u);return;}
    }
    if(master && error==PICK_ERR_NOT_READY)for(uint8_t i=1;i<=5;i++) {
        CanNode *node=CanMaster_Find(master,i);
        if(node && (node->fault_code || node->fault_reg ||
           (node->status_word&(MOTOR_ST_FAULT|MOTOR_ST_BUSOFF|MOTOR_ST_GROUP_FAULT)))) {
            f->source=JOB_SOURCE_CAN;copy_node_fault(f,node);return;
        }
    }
}
static void stop(uint32_t now,int error,uint8_t user)
{
    latch_fault(now,error,user);
    status.error=status.fault.error;status.have_result=0u;status.stop_error=0;
    user_stop=(uint8_t)(user && !status.error);stop_requested=1u;
    status.state=JOB_STOPPING;phase_started=now;
    Vision_Cancel();Trajectory_Stop(now);Pick_Stop(now);(void)Motion_Stop();
    if (master) for (uint8_t i=1;i<=5;i++) {
        CanMaster_CancelNodeMotion(master,i);(void)CanMaster_StopEx(master,i,1u);
    }
}
void Job_Stop(uint32_t now)
{
    if(Job_IsActive() && status.state!=JOB_STOPPING)stop(now,0,1u);
    else if(status.state==JOB_READY) {
        latch_fault(now,0,1u);status.error=status.fault.error;status.have_result=0u;
        status.state=status.error?JOB_FAULT:JOB_CANCELLED;
        status.elapsed_ms=now-started; /* 仅撤销待执行缓存，不介入其他手动运动。 */
    }
}
static int preflight(uint32_t now)
{
    VisionStatus vs;
    if (!master || Job_IsActive() || Pick_IsActive() || Motion_IsActive() ||
        Trajectory_IsActive() || Vision_IsWaiting() || CanMaster_IsGroupActive(master)) return PICK_ERR_BUSY;
    if (!CanMaster_SessionReady(master)) return PICK_ERR_NOT_READY;
    if (status.state==JOB_FAULT || status.state==JOB_CANCELLED) return PICK_ERR_STATE;
    Vision_GetStatus(&vs);if(vs.result_pending) return PICK_ERR_BUSY;
    if (!at_home()) return PICK_ERR_ZERO;
    if (Trajectory_Ready()!=PICK_OK) return PICK_ERR_NOT_READY;
    (void)now;return PICK_OK;
}
int Job_Capture(uint32_t now,uint8_t automatic)
{
    int rc;
    if(automatic>1u) return PICK_ERR_PARAM;
    rc=preflight(now);if(rc) return rc;
    for(uint8_t i=1;i<=5;i++)if(!node_healthy(CanMaster_Find(master,i),now))return PICK_ERR_NOT_READY;
    status.have_result=0u;status.count=0u;status.automatic=automatic;status.error=0;
    status.consumed=0u;status.stop_error=0;status.session=0u;status.motion_id=0u;
    memset(&status.fault,0,sizeof(status.fault));stop_requested=0u;
    if(++status.result_id==0u)status.result_id=1u;
    busoff_count=master->busoff_count;
    for(uint8_t i=0;i<5;i++)epochs[i]=CanMaster_Find(master,(uint8_t)(i+1u))->position_epoch;
    for(uint8_t i=0;i<4;i++)home_encoder[i]=CanMaster_Find(master,(uint8_t)(i+1u))->pos_cont_mdeg;
    started=phase_started=now;
    rc=Motion_SubmitYClearance(XYZ_Y_CLEARANCE_MM,&status.motion_id);
    if(rc) {status.state=JOB_Y_CLEAR;stop(now,rc,0u);return rc;}
    status.state=JOB_Y_CLEAR;return PICK_OK;
}
int Job_Execute(uint32_t now)
{
    int rc;
    if(Job_IsActive())return PICK_ERR_BUSY;
    if(status.state!=JOB_READY || !status.have_result || status.consumed)return PICK_ERR_STATE;
    rc=preflight(now);if(rc)return rc;
    if(!healthy(now))return PICK_ERR_NOT_READY;
    for(uint8_t i=0;i<4;i++) {
        if(!Motion_NodeReferenceMatches((uint8_t)(i+1u),home_encoder[i],JOB_HOME_TOL_MM)) return PICK_ERR_ZERO;
    }
    rc=Trajectory_Start(&captured,now);
    if(rc) {status.state=JOB_EXECUTING;stop(now,rc,0u);return rc;}
    status.have_result=0u;status.consumed=1u;
    status.state=JOB_EXECUTING;phase_started=now;return PICK_OK;
}
static int motion_done(void)
{
    MotionStatus ms;
    if(Motion_GetStatus(&ms) || ms.request_id!=status.motion_id ||
       ms.state==MOTION_STATE_FAULT || ms.state==MOTION_STATE_CANCELLED) return -1;
    return ms.state==MOTION_STATE_DONE;
}
static int stopped(uint32_t now)
{
    for(uint8_t i=1;i<=5;i++) {
        CanNode *n=CanMaster_Find(master,i);
        if(!n || !n->last_fb_valid || n->fb_stale || n->stop_pending || fabsf(n->vel_dps)>2.0f ||
           (n->status_word&(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE)) ||
           (int32_t)(n->last_fb_ms-phase_started)<=0) return 0;
    }
    return !Motion_IsActive() && !Pick_IsActive() && !Trajectory_IsActive() &&
           (uint32_t)(now-phase_started)<JOB_STOP_TIMEOUT_MS;
}
void Job_Task(uint32_t now)
{
    VisionStatus vs;TrajectoryStatus ts;int done,rc;
    if(status.state==JOB_READY && status.have_result) {
        int error=0;
        if(!master || master->session.state==CAN_SESSION_FAILED || master->busoff_count!=busoff_count)error=PICK_ERR_NOT_READY;
        if(master)for(uint8_t i=0;i<5;i++) {
            CanNode *n=CanMaster_Find(master,(uint8_t)(i+1u));
            if(!n || n->position_epoch!=epochs[i])error=PICK_ERR_RESTART;
            else if(n->first_emcy_valid && (int32_t)(n->first_emcy_ms-started)>=0)error=PICK_ERR_NOT_READY;
        }
        if(error) {
            latch_fault(now,error,0u);status.error=status.fault.error;
            status.have_result=0u;status.state=JOB_FAULT;status.elapsed_ms=now-started;
        }
        return; /* READY只管理缓存，不干预独立的手动运动。 */
    }
    if(!Job_IsActive()) return;
    status.elapsed_ms=now-started;
    if(status.state==JOB_STOPPING) {
        if(stopped(now)) status.state=user_stop?JOB_CANCELLED:JOB_FAULT;
        else if((uint32_t)(now-phase_started)>=JOB_STOP_TIMEOUT_MS) {status.state=JOB_FAULT;status.stop_error=PICK_ERR_STOP_UNKNOWN;}
        return;
    }
    if(master->busoff_count!=busoff_count) {stop(now,PICK_ERR_NOT_READY,0u);return;}
    for(uint8_t i=0;i<5;i++) {
        CanNode *n=CanMaster_Find(master,(uint8_t)(i+1u));
        if(!n || n->position_epoch!=epochs[i]) {stop(now,PICK_ERR_RESTART,0u);return;}
        if(n->first_emcy_valid && (int32_t)(n->first_emcy_ms-started)>=0) {stop(now,PICK_ERR_NOT_READY,0u);return;}
    }
    /* Pick初始化暂时进入PREOP，由已有INIT状态机负责健康验证。 */
    if(status.state==JOB_EXECUTING) {
        Trajectory_GetStatus(&ts);
        if(ts.state==TRAJECTORY_FAULT || ts.state==TRAJECTORY_CANCELLED) {stop(now,ts.error?ts.error:PICK_ERR_STATE,0u);return;}
        if(ts.state==TRAJECTORY_DONE) {status.state=JOB_DONE;return;}
        return;
    }
    if(!healthy(now) || !CanMaster_SessionReady(master)) {stop(now,PICK_ERR_NOT_READY,0u);return;}
    if((uint32_t)(now-started)>=PICK_JOB_TIMEOUT_MS) {stop(now,PICK_ERR_TIMEOUT,0u);return;}
    if(status.state==JOB_Y_CLEAR || status.state==JOB_Y_RETURN) {
        CanNode *y=CanMaster_Find(master,MOTION_NODE_Y);
        if((uint32_t)(now-phase_started)>=PICK_MOVE_TIMEOUT_MS) {stop(now,PICK_ERR_TIMEOUT,0u);return;}
        done=motion_done();
        if(done<0) {stop(now,PICK_ERR_MOTION,0u);return;}
        if(!done) return;
        if(fabsf(y->vel_dps)>2.0f || ((y->status_word&MOTOR_ST_PID_ACTIVE) &&
           ((y->status_word>>MOTOR_ST_STATE_SHIFT)&MOTOR_ST_STATE_MASK)!=4u)) return;
        if(status.state==JOB_Y_RETURN) {
            status.state=JOB_READY;
            if(status.automatic && (rc=Job_Execute(now))!=PICK_OK) stop(now,rc,0u);
            return;
        }
        Vision_GetStatus(&vs);
        /* 每次新HELLO会话，结果只从本轮PREVIEW取得，不消费旧缓存。 */
        status.session=(now*1664525u+1013904223u)^master->session.session;
        if(!status.session || status.session==vs.session) status.session=vs.session==0xffffffffu?1u:vs.session+1u;
        rc=Vision_Handshake(status.session,now);
        if(rc) {stop(now,rc,0u);return;}
        status.state=JOB_HELLO;phase_started=now;return;
    }
    Vision_GetStatus(&vs);
    if(vs.session!=status.session || vs.error) {stop(now,vs.error?vs.error:PICK_ERR_STATE,0u);return;}
    if(status.state==JOB_HELLO) {
        if(vs.state!=VISION_READY) return;
        rc=Vision_Preview(now);
        if(rc==VISION_ERR_BUSY) return; /* 等待HELLO发送队列排空。 */
        if(rc) {stop(now,rc,0u);return;}
        status.state=JOB_DETECT;phase_started=now;return;
    }
    if(status.state==JOB_DETECT && vs.state==VISION_READY && vs.have_result) {
        if(!Vision_GetResult(&captured) || captured.status || captured.count>VISION_MAX_TARGETS) {stop(now,PICK_ERR_PARAM,0u);return;}
        status.count=captured.count;status.have_result=1u;
        rc=Motion_SubmitYClearance(0.0,&status.motion_id);
        if(rc) {stop(now,rc,0u);return;}
        status.state=JOB_Y_RETURN;phase_started=now;
    }
}
int Job_Clear(void)
{
    uint32_t now=CanPort_TickMs();int rc;VisionStatus vs;
    Vision_GetStatus(&vs);
    if(Job_IsActive() || Pick_IsActive() || Motion_IsActive() || Trajectory_IsActive() ||
       Vision_IsWaiting() || vs.result_pending || (master && CanMaster_IsGroupActive(master)))return PICK_ERR_BUSY;
    if(!master || !CanMaster_SessionReady(master))return PICK_ERR_NOT_READY;
    for(uint8_t i=1;i<=5;i++) {
        CanNode *n=CanMaster_Find(master,i);
        if(!node_healthy(n,now) ||
           fabsf(n->vel_dps)>2.0f || n->ctrl_pending || n->ctrl_repeat || n->pending_target || n->stop_pending ||
           ((n->status_word&MOTOR_ST_PID_ACTIVE) &&
            ((n->status_word>>MOTOR_ST_STATE_SHIFT)&MOTOR_ST_STATE_MASK)!=4u))return PICK_ERR_NOT_READY;
        if(stop_requested && ((n->status_word&(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE)) ||
           (int32_t)(n->last_fb_ms-phase_started)<=0))return PICK_ERR_NOT_READY;
    }
    rc=Pick_Clear();if(rc)return rc;
    rc=Motion_ClearFault();if(rc)return rc;
    status.state=JOB_IDLE;status.error=status.stop_error=0;status.have_result=status.consumed=status.count=0u;
    status.session=status.motion_id=0u;memset(&status.fault,0,sizeof(status.fault));stop_requested=0u;
    return PICK_OK;
}
void Job_GetStatus(JobStatus *out,uint32_t now)
{
    if(out) {*out=status;if(Job_IsActive())out->elapsed_ms=now-started;}
}
const char *Job_StateName(JobState state)
{
    static const char *const names[]={"IDLE","Y_CLEAR","HELLO","DETECT","Y_RETURN","READY","EXECUTING","STOPPING","DONE","CANCELLED","FAULT"};
    return (unsigned)state<sizeof(names)/sizeof(names[0])?names[state]:"UNKNOWN";
}

const char *Job_SourceName(JobFaultSource source)
{
    static const char *const names[]={"NONE","JOB","INIT","CAN","MOTION","PICK","VISION","USER"};
    return (unsigned)source<sizeof(names)/sizeof(names[0])?names[source]:"UNKNOWN";
}
