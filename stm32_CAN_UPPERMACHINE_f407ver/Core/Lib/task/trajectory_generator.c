#include "trajectory_generator.h"
#include "motion_manager.h"
#include <string.h>
#include <math.h>

_Static_assert(VISION_MAX_TARGETS <= PICK_MAX_ROWS, "vision result exceeds pick table capacity");

static TrajectoryStatus status;
static CanMaster *master;
static uint32_t epochs[5],job_started;
static uint8_t cancelled;

void Trajectory_Init(CanMaster *m)
{
    master=m; memset(&status,0,sizeof(status)); cancelled=0;
}
uint8_t Trajectory_IsActive(void)
{
    return status.state>=TRAJECTORY_PICK && status.state<=TRAJECTORY_STOPPING;
}
int Trajectory_Build(const VisionResult *r,PickRow out[VISION_MAX_TARGETS])
{
    PickRow plan[VISION_MAX_TARGETS]; uint8_t i;
    if(!r || !out || r->status || r->count>VISION_MAX_TARGETS) return PICK_ERR_PARAM;
    memset(plan,0,sizeof(plan));
    for(i=0;i<r->count;i++) {
        const VisionTarget *t=&r->targets[i];
        plan[i].x_mm=t->start_x/100.0; plan[i].y_mm=t->start_y/100.0;
        plan[i].place_x_mm=t->end_x/100.0; plan[i].place_y_mm=t->end_y/100.0;
        plan[i].deg=t->deg/100.0;
    }
    memcpy(out,plan,sizeof(plan)); return PICK_OK;
}
int Trajectory_Ready(void)
{
    PickStatus ps; MotionStatus ms; uint8_t i;
    if(!master || Trajectory_IsActive() || Pick_IsActive() || Motion_IsActive()) return PICK_ERR_BUSY;
    Pick_GetStatus(&ps,0);
    if(ps.state==PICK_FAULT || ps.state==PICK_CANCELLED) return PICK_ERR_STATE;
    if(!ps.zero_ready || !ps.z_zero_ready) return PICK_ERR_ZERO;
    if(Motion_GetStatus(&ms)!=0 || ms.zero_valid_mask!=MOTION_AXIS_MASK ||
       ms.state==MOTION_STATE_FAULT || ms.state==MOTION_STATE_CANCELLED ||
       CanMaster_IsGroupActive(master)) return PICK_ERR_NOT_READY;
    for(i=1;i<=5;i++) {
        CanNode *n=CanMaster_Find(master,i);
        if(!n || !CanMaster_ConfigReady(n) || n->nmt_state!=CAN_NODE_OP || n->fb_stale ||
           !n->last_fb_valid || !n->have_pos || n->fault_code || n->fault_reg ||
           fabsf(n->vel_dps)>2.0f || n->ctrl_pending || n->ctrl_repeat || n->pending_target || n->stop_pending ||
           !(n->status_word&MOTOR_ST_ENC_OK) || (n->status_word&(MOTOR_ST_FAULT|MOTOR_ST_BUSOFF|MOTOR_ST_GROUP_FAULT)) ||
           ((n->status_word&MOTOR_ST_PID_ACTIVE) &&
            ((n->status_word>>MOTOR_ST_STATE_SHIFT)&MOTOR_ST_STATE_MASK)!=4u))
            return PICK_ERR_NOT_READY;
    }
    return PICK_OK;
}
int Trajectory_Start(const VisionResult *r,uint32_t now)
{
    PickRow rows[VISION_MAX_TARGETS]; uint8_t i; int rc;
    if(Trajectory_IsActive()) return PICK_ERR_BUSY;
    rc=Trajectory_Build(r,rows);
    if(rc) {status.state=TRAJECTORY_FAULT; status.error=rc; return rc;}
    if(!r->count) {status.state=TRAJECTORY_DONE; status.count=0; status.error=0; return 0;}
    rc=Trajectory_Ready();
    if(!rc) rc=Pick_LoadRows(rows,r->count);
    if(!rc) rc=Pick_Start(now);
    if(rc) {status.state=TRAJECTORY_FAULT; status.error=rc; return rc;}
    for(i=0;i<5;i++) epochs[i]=CanMaster_Find(master,(uint8_t)(i+1u))->position_epoch;
    status.state=TRAJECTORY_PICK; status.count=r->count; status.error=0; status.motion_id=0;
    job_started=now; cancelled=0;
    return 0;
}
static void stop(uint32_t now,int error,uint8_t user)
{
    status.error=error; cancelled=user; status.state=TRAJECTORY_STOPPING;
    /* 取放及最终回零由Pick统一执行，取消也沿用同一个停机入口。 */
    (void)Motion_Stop(); Pick_Stop(now);
}
void Trajectory_Stop(uint32_t now) {if(Trajectory_IsActive()) stop(now,0,1u);}
static int nodes_healthy(uint32_t now)
{
    uint8_t i;
    for(i=0;i<5;i++) {
        CanNode *n=CanMaster_Find(master,(uint8_t)(i+1u));
        if(!n || n->position_epoch!=epochs[i] || !n->last_fb_valid || n->fb_stale ||
           n->nmt_state!=CAN_NODE_OP || n->fault_code || n->fault_reg ||
           (uint32_t)(now-n->last_fb_ms)>100u || !(n->status_word&MOTOR_ST_ENC_OK) ||
           (n->status_word&(MOTOR_ST_FAULT|MOTOR_ST_BUSOFF|MOTOR_ST_GROUP_FAULT))) return 0;
    }
    return 1;
}
void Trajectory_Task(uint32_t now)
{
    PickStatus ps;
    if(!Trajectory_IsActive()) return;
    Pick_GetStatus(&ps,now);
    if(status.state==TRAJECTORY_STOPPING) {
        if(!Pick_IsActive()) status.state=cancelled?TRAJECTORY_CANCELLED:TRAJECTORY_FAULT;
        return;
    }
    if(ps.state==PICK_FAULT || ps.state==PICK_CANCELLED) {
        status.error=ps.fault?ps.fault:PICK_ERR_STATE; status.state=TRAJECTORY_FAULT; return;
    }
    if(ps.state==PICK_INITIALIZING) return;
    if(!nodes_healthy(now) || !ps.zero_ready || !ps.z_zero_ready) {stop(now,PICK_ERR_NOT_READY,0); return;}
    if((uint32_t)(now-job_started)>=PICK_JOB_TIMEOUT_MS) {stop(now,PICK_ERR_TIMEOUT,0); return;}
    /* Pick只有在XY/R回零且Z降至0之后才DONE；不再重复生成收尾运动。 */
    if(ps.state==PICK_DONE) status.state=TRAJECTORY_DONE;
}
void Trajectory_GetStatus(TrajectoryStatus *out) {if(out) *out=status;}
const char *Trajectory_StateName(TrajectoryState state)
{
    static const char *const names[]={"IDLE","PICK","STOPPING","DONE","CANCELLED","FAULT"};
    return (unsigned)state<sizeof(names)/sizeof(names[0])?names[state]:"UNKNOWN";
}
