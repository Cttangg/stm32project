#include "pick_task.h"
#include "motion_manager.h"
#include "motor_profile.h"
#include "can_bus_port.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>

typedef enum { Z_TRAVEL, R_HOME, XY_GRAB, XYR_PLACE, Z_WORK, MAG_ON,
               WAIT_GRIP, MAG_OFF, WAIT_RELEASE, XY_HOME, Z_END } StepOp;
typedef struct { StepOp op; const char *name; } Step;
/* R回编码器0刻度；行间保持6mm，跳过重复抬升/回R零位。 */
static const Step steps[] = {
    {Z_TRAVEL,"Z_TRAVEL"}, {R_HOME,"R_HOME"}, {XY_GRAB,"XY_GRAB"},
    {Z_WORK,"Z_GRAB"}, {MAG_ON,"MAGNET_ON"}, {WAIT_GRIP,"GRIP_WAIT"},
    {Z_TRAVEL,"Z_CARRY"}, {XYR_PLACE,"XYR_PLACE"}, {Z_WORK,"Z_PLACE"},
    {MAG_OFF,"MAGNET_OFF"}, {WAIT_RELEASE,"RELEASE_WAIT"},
    {Z_TRAVEL,"Z_CLEAR_AFTER_RELEASE"}, {R_HOME,"R_UNWIND"},
    {XY_HOME,"XY_HOME"}, {Z_END,"Z_ZERO_END"}
};
#define STEP_COUNT ((uint8_t)(sizeof(steps)/sizeof(steps[0])))
_Static_assert(PICK_INITIAL_ROWS <= PICK_MAX_ROWS, "too many pick rows");

static CanMaster *master;
static CanGroup *group;
static PickRow rows[PICK_MAX_ROWS];
static uint16_t row_count;
static PickStatus status;
static uint32_t job_started, step_started, stop_started, operation;
static uint32_t epochs[5], zero_epochs[5];
static uint8_t zero_ready, z_zero_ready, issued, finish_cancel;
/* 编码器零刻度在连续计数中的整圈映射，不由pick zero记录姿态。 */
static int32_t r_zero;
static uint8_t r_ref_ready;
static uint32_t r_ref_epoch;
static uint8_t move_mask, move_phase, speed_cursor, speed_pending, speed_failed;
static uint8_t r_speed_known;
static uint32_t motion_id, r_gen, r_base_count, r_fb_base;
static uint16_t r_seq;
static int32_t r_target;
static int32_t home_xy_target[3];
static uint8_t home_xy_valid;

static CanNode *node(uint8_t i) { return master ? CanMaster_Find(master,(uint8_t)(i+1u)) : 0; }
static uint8_t holding(const CanNode *n)
{
    return (uint8_t)(n && ((n->status_word >> MOTOR_ST_STATE_SHIFT) & MOTOR_ST_STATE_MASK)==4u);
}
static uint8_t healthy(const CanNode *n, uint32_t now)
{
    int32_t age;
    if (!n || !CanMaster_ConfigReady(n) || n->proto_ver<MOTOR_PROTO_V15 ||
        n->nmt_state!=CAN_NODE_OP || !n->have_pos || !n->last_fb_valid || n->fb_stale ||
        n->pos_mode!=CAN_POS_CONT || n->fault_code || n->fault_reg ||
        !(n->status_word&MOTOR_ST_ENC_OK) ||
        (n->status_word&(MOTOR_ST_FAULT|MOTOR_ST_BUSOFF|MOTOR_ST_GROUP_FAULT))) return 0u;
    age=(int32_t)(now-n->last_fb_ms);
    return (uint8_t)(age<0 || age<=100);
}
static uint8_t stationary(const CanNode *n)
{
    if (!n || fabsf(n->vel_dps)>2.0f || n->ctrl_pending || n->ctrl_repeat ||
        n->pending_target || n->stop_pending) return 0u;
    if (n->ctrl_active && (!holding(n) || !n->last_setangle_submit_valid ||
        (int32_t)(n->last_fb_ms-n->last_setangle_submit_ms)<=0)) return 0u;
    return (uint8_t)(holding(n) || !(n->status_word&MOTOR_ST_PID_ACTIVE));
}
/* 每个R坐标代次只选一次最近的编码器零刻度，避免初始359度回0时转近一圈。
 * 例如181度选择连续计数360度作为编码器0；+/-180目标绕此整圈基准展开。
 * pick zero不会重新选择圈数，保持线缆绕转范围不随校准改变。 */
static void update_r_reference(uint32_t now)
{
    CanNode *n=node(4u);
    int64_t origin;
    if(r_ref_ready && n && n->position_epoch!=r_ref_epoch) r_ref_ready=0u;
    if(r_ref_ready || Pick_IsActive() || !healthy(n,now) || !stationary(n)) return;
    origin=(int64_t)n->pos_cont_mdeg-Motor_WrapDiffMdeg(n->pos_cont_mdeg,0);
    if(origin<INT32_MIN || origin>INT32_MAX) return;
    r_zero=(int32_t)origin; r_ref_epoch=n->position_epoch; r_ref_ready=1u;
}

static uint8_t row_valid(const PickRow *r)
{
    return (uint8_t)(r && isfinite(r->x_mm) && isfinite(r->y_mm) && isfinite(r->deg) &&
        isfinite(r->place_x_mm) && isfinite(r->place_y_mm) &&
        r->x_mm>=XYZ_X_MIN_MM && r->x_mm<=XYZ_X_MAX_MM &&
        r->place_x_mm>=XYZ_X_MIN_MM && r->place_x_mm<=XYZ_X_MAX_MM &&
        r->y_mm>=XYZ_Y_MIN_MM && r->y_mm<=XYZ_Y_MAX_MM &&
        r->place_y_mm>=XYZ_Y_MIN_MM && r->place_y_mm<=XYZ_Y_MAX_MM &&
        fabs(r->deg)<=PICK_R_MAX_ABS_DEG);
}
static uint8_t speed_valid(float speed)
{
    return (uint8_t)(isfinite(speed) && speed>0 && speed<=MOTOR_MAX_COMMAND_DPS);
}
static uint8_t config_valid(void)
{
    return (uint8_t)(isfinite(PICK_Z_WORK_MM) && isfinite(PICK_Z_TRAVEL_MM) &&
        PICK_Z_WORK_MM>=XYZ_Z_MIN_MM && PICK_Z_TRAVEL_MM>PICK_Z_WORK_MM &&
        PICK_Z_TRAVEL_MM<=XYZ_Z_MAX_MM &&
        speed_valid(PICK_R_SPEED_DPS) && PICK_R_MAX_ABS_DEG>0 &&
        PICK_MOVE_TIMEOUT_MS>0u && PICK_JOB_TIMEOUT_MS>0u && PICK_STOP_TIMEOUT_MS>0u);
}

uint8_t Pick_IsActive(void) { return (uint8_t)(status.state==PICK_RUNNING || status.state==PICK_STOPPING || status.state==PICK_INITIALIZING); }
uint8_t Pick_StepCount(void) { return STEP_COUNT; }
const char *Pick_StepName(uint8_t step) { return step<STEP_COUNT ? steps[step].name : "END"; }
const char *Pick_StateName(PickState s)
{
    static const char *const names[]={"IDLE","RUNNING","STOPPING","DONE","CANCELLED","FAULT","INITIALIZING"};
    return (unsigned)s<sizeof(names)/sizeof(names[0]) ? names[s] : "UNKNOWN";
}
uint16_t Pick_RowCount(void) { return row_count; }
int Pick_GetRow(uint16_t i, PickRow *r)
{
    if (!r || i>=row_count) return PICK_ERR_PARAM;
    *r=rows[i]; return PICK_OK;
}
int Pick_SetRow(uint16_t i, const PickRow *r)
{
    if (Pick_IsActive()) return PICK_ERR_BUSY;
    if (status.state==PICK_FAULT || status.state==PICK_CANCELLED) return PICK_ERR_STATE;
    if (i>row_count || i>=PICK_MAX_ROWS || !row_valid(r)) return PICK_ERR_PARAM;
    rows[i]=*r;
    if (i==row_count) row_count++;
    return PICK_OK;
}
int Pick_LoadRows(const PickRow *input,uint16_t count)
{
    uint16_t i;
    if(Pick_IsActive() || Motion_IsActive() || (master && CanMaster_IsGroupActive(master))) return PICK_ERR_BUSY;
    if(status.state==PICK_FAULT || status.state==PICK_CANCELLED) return PICK_ERR_STATE;
    if(!input || !count || count>PICK_MAX_ROWS) return PICK_ERR_PARAM;
    for(i=0;i<count;i++) if(!row_valid(&input[i])) return PICK_ERR_PARAM;
    memcpy(rows,input,count*sizeof(rows[0])); row_count=count;
    return PICK_OK;
}
int Pick_ClearRows(void)
{
    if (Pick_IsActive()) return PICK_ERR_BUSY;
    row_count=0u; return PICK_OK;
}
void Pick_GetStatus(PickStatus *out, uint32_t now)
{
    if (!out) return;
    *out=status;
    out->row_count=row_count;
    out->zero_ready=zero_ready;
    out->z_zero_ready=z_zero_ready;
    out->magnet_ready=(uint8_t)(Pick_MagnetReady()>0);
    if (Pick_IsActive()) out->elapsed_ms=now-job_started;
}
void Pick_Init(CanMaster *m, CanGroup *g)
{
    master=m; group=g;
    Pick_MagnetReset();
    memset(&status,0,sizeof(status));
    r_speed_known=0u;
    memcpy(rows,PickInitialTable,sizeof(rows));
    row_count=PICK_INITIAL_ROWS;
    zero_ready=z_zero_ready=issued=r_ref_ready=0u;
    operation=0u; home_xy_valid=0u;
}

int Pick_Zero(void)
{
    if(master && !CanMaster_SessionReady(master)) return PICK_ERR_NOT_READY;
    uint8_t i;
    uint32_t now=CanPort_TickMs();
    if (Pick_IsActive() || Motion_IsActive() || (group && CanMaster_IsGroupActive(master))) return PICK_ERR_BUSY;
    for (i=0u;i<5u;i++) {
        if (!healthy(node(i),now) || !stationary(node(i))) return PICK_ERR_NOT_READY;
        if (i<4u && !Motion_NodeConfigured((uint8_t)(i+1u))) return PICK_ERR_NOT_READY;
    }
    update_r_reference(now);
    if (!r_ref_ready) return PICK_ERR_NOT_READY;
    if (Motion_SetZero(MOTION_AXIS_MASK)!=MOTION_OK) return PICK_ERR_NOT_READY;
    for(i=0u;i<5u;i++) zero_epochs[i]=node(i)->position_epoch;
    zero_ready=z_zero_ready=1u;
    return PICK_OK;
}
int Pick_Start(uint32_t now)
{
    uint8_t i;
    MotionStatus ms;
    if (!master || !group) return PICK_ERR_NOT_READY;
    if (group->fault_latched || group->reset_pending) return PICK_ERR_NOT_READY;
    if (Pick_IsActive() || Motion_IsActive() || CanMaster_IsGroupActive(master)) return PICK_ERR_BUSY;
    if (status.state==PICK_FAULT || status.state==PICK_CANCELLED) return PICK_ERR_STATE;
    if (!row_count || !config_valid()) return PICK_ERR_PARAM;
    for(i=0u;i<row_count;i++) if(!row_valid(&rows[i])) return PICK_ERR_PARAM;
    if (!zero_ready || !z_zero_ready || !r_ref_ready) return PICK_ERR_ZERO;
    if (!Pick_MagnetReady()) return PICK_ERR_MAGNET;
    if (Motion_GetStatus(&ms)!=0 || (ms.zero_valid_mask&MOTION_AXIS_MASK)!=MOTION_AXIS_MASK ||
        ms.state==MOTION_STATE_FAULT || ms.state==MOTION_STATE_CANCELLED) return PICK_ERR_NOT_READY;
    for(i=0u;i<5u;i++) {
        if(!healthy(node(i),now) || !stationary(node(i)) || node(i)->position_epoch!=zero_epochs[i]) return PICK_ERR_NOT_READY;
        if(i<4u && !Motion_NodeConfigured((uint8_t)(i+1u))) return PICK_ERR_NOT_READY;
        epochs[i]=node(i)->position_epoch;
    }
    if (master->session.required && !CanMaster_SessionReady(master)) return PICK_ERR_NOT_READY;
    if (master->session.required && CanMaster_RequestInit(master,now)!=0) return PICK_ERR_BUSY;
    status.job_id++;
    if(!status.job_id) status.job_id++;
    status.state=master->session.required ? PICK_INITIALIZING:PICK_RUNNING;
    status.row=status.step=status.completed_rows=0u;
    status.fault=0;
    issued=0u;
    home_xy_valid=0u;
    job_started=step_started=now;
    r_speed_known=0u;
    return PICK_OK;
}
static void stop_all(uint32_t now, int fault, uint8_t cancelled)
{
    uint8_t i;
    operation++; /* 使旧速度配置回调失效 */
    Pick_MagnetReset(); /* 旧输出应答不能推进后续任务。 */
    status.fault=fault;
    finish_cancel=cancelled;
    status.state=PICK_STOPPING;
    stop_started=now;
    (void)Motion_Stop();
    if (master) for(i=0u;i<5u;i++) {
        if(!node(i)) continue;
        CanMaster_CancelNodeMotion(master,(uint8_t)(i+1u));
        (void)CanMaster_StopEx(master,(uint8_t)(i+1u),1u);
    }
    /* 故障/取消不自动释放电磁铁，磁铁策略由其独立入口决定。 */
}
void Pick_Stop(uint32_t now)
{
    if(status.state==PICK_INITIALIZING || status.state==PICK_RUNNING || status.state==PICK_DONE) stop_all(now,0,1u);
}
static uint8_t stopped(uint32_t now)
{
    uint8_t i;
    if(CanMaster_StoppedByInitAfter(master,stop_started))return 1u;
    for(i=0u;i<5u;i++) {
        CanNode *n=node(i);
        if(!n || !n->last_fb_valid || n->fb_stale || n->stop_pending || fabsf(n->vel_dps)>2.0f ||
            (n->status_word&(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE)) ||
            !n->last_rpdo_submit_valid || n->last_rpdo_cmd!=MOTOR_CMD_DISABLE ||
            (int32_t)(n->last_rpdo_submit_ms-stop_started)<0 ||
            (int32_t)(n->last_fb_ms-n->last_rpdo_submit_ms)<=0 ||
            (uint32_t)(now-n->last_fb_ms)>100u) return 0u;
    }
    return 1u;
}
int Pick_Clear(void)
{
    MotionStatus ms;
    if(Pick_IsActive()) return PICK_ERR_BUSY;
    if((status.state==PICK_FAULT || status.state==PICK_CANCELLED) && !stopped(CanPort_TickMs())) return PICK_ERR_NOT_READY;
    if(Motion_GetStatus(&ms)==0 && (ms.state==MOTION_STATE_FAULT || ms.state==MOTION_STATE_CANCELLED)) {
        if(Motion_ClearFault()!=MOTION_OK) return PICK_ERR_NOT_READY;
    }
    status.state=PICK_IDLE; status.fault=0; issued=0u;
    return PICK_OK;
}

static void speed_done(void *ctx,uint8_t id,uint16_t index,uint8_t sub,
                       CanSdoResult result,const uint8_t *data,uint8_t len)
{
    (void)index; (void)sub; (void)data; (void)len;
    if((uint32_t)(uintptr_t)ctx!=operation || status.state!=PICK_RUNNING || move_phase!=0u || !speed_pending) return;
    speed_pending=0u;
    if(result!=CAN_SDO_OK || id!=5u) { speed_failed=1u; return; }
    r_speed_known=1u;
}
static void begin_move(StepOp op)
{
    operation++; if(!operation) operation++;
    move_phase=speed_cursor=speed_pending=speed_failed=0u;
    move_mask=op==XYR_PLACE ? 23u : ((op==XY_GRAB || op==XY_HOME) ? 7u : (op==R_HOME ? 16u : 8u));
}
static int start_r(StepOp op)
{
    CanNode *n=node(4u);
    double target=(double)r_zero;
    if(!r_ref_ready || n->position_epoch!=r_ref_epoch) return PICK_ERR_ZERO;
    if(op==R_HOME && llabs((long long)n->pos_cont_mdeg-r_zero)>(long long)(PICK_R_MAX_ABS_DEG*1000.0)+PICK_R_TOL_MDEG)
        return PICK_ERR_ZERO; /* 禁止因手动跨圈而自动转一整圈回零。 */
    if(op==XYR_PLACE) {
        if(llabs((long long)n->pos_cont_mdeg-r_zero)>=PICK_R_TOL_MDEG) return PICK_ERR_ZERO;
        /* 从拼图上方向下看，机构逆时针为正；本机编码器正向为顺时针。
         * deg以编码器零刻度为绝对基准，在唯一的R目标入口反向映射。 */
        target-=(double)rows[status.row].deg*1000.0;
    }
    if(!isfinite(target) || target<INT32_MIN || target>INT32_MAX) return PICK_ERR_PARAM;
    r_target=(int32_t)(target>=0 ? target+0.5 : target-0.5);
    r_base_count=n->rpdo_setangle_submit_count;
    r_fb_base=n->tpdo1_count;
    if(CanMaster_SendTarget(master,5u,r_target)!=0) return PICK_ERR_MOTION;
    r_gen=n->motion_gen; r_seq=n->motion_seq;
    return 0;
}
static int r_done(void)
{
    CanNode *n=node(4u);
    if(n->motion_gen!=r_gen) return PICK_ERR_MOTION;
    if(!n->motion_ack_valid || n->motion_ack_seq!=r_seq) return 0;
    if(n->motion_ack_status!=MOTOR_SYNC_ACK_COMMITTED && n->motion_ack_status!=MOTOR_SYNC_ACK_DONE &&
        n->motion_ack_status!=MOTOR_SYNC_ACK_RUNNING) return PICK_ERR_MOTION;
    if((int32_t)(n->last_fb_ms-n->motion_ack_ms)>0 &&
        (int32_t)(n->last_fb_ms-n->last_setangle_submit_ms)>0 &&
        (n->status_word&(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE))!=(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE))
        return PICK_ERR_MOTION;
    return (n->rpdo_setangle_submit_count!=r_base_count && n->last_setangle_motion_gen==r_gen &&
        n->last_setangle_target_mdeg==r_target && n->tpdo1_count!=r_fb_base &&
        (int32_t)(n->last_fb_ms-n->last_setangle_submit_ms)>0 &&
        (int32_t)(n->last_fb_ms-n->motion_ack_ms)>=0 && holding(n) &&
        (n->status_word&(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE))==(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE) &&
        fabsf(n->vel_dps)<=2.0f && llabs((long long)n->pos_cont_mdeg-r_target)<PICK_R_TOL_MDEG) ? 1:0;
}
static int xyz_done(uint32_t now)
{
    MotionStatus ms; uint8_t i;
    if(Motion_GetStatus(&ms)!=0 || ms.request_id!=motion_id || ms.state==MOTION_STATE_FAULT ||
        ms.state==MOTION_STATE_CANCELLED) return PICK_ERR_MOTION;
    if((move_mask&3u) && group->state==CAN_GROUP_FAULT) return PICK_ERR_MOTION;
    if(ms.state!=MOTION_STATE_DONE) return 0;
    for(i=0u;i<4u;i++) if(move_mask&(1u<<i)) {
        CanNode *n=node(i);
        if(!healthy(n,now) || !holding(n) ||
            (n->status_word&(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE))!=(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE) ||
            !Motion_NodePositionWithinTolerance((uint8_t)(i+1u),ms.target_mdeg[i])) return 0;
    }
    if((move_mask&3u) && group->state!=CAN_GROUP_COMPLETE) return 0;
    return 1;
}
static int xy_home_held(uint32_t now)
{
    uint8_t i;
    if(!home_xy_valid) return PICK_ERR_MOTION;
    for(i=0u;i<3u;i++) {
        CanNode *n=node(i);
        if(!healthy(n,now) ||
           (n->status_word&(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE))!=(MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE))
            return PICK_ERR_MOTION;
        if(!holding(n) || fabsf(n->vel_dps)>2.0f ||
           !Motion_NodePositionWithinTolerance((uint8_t)(i+1u),home_xy_target[i])) return 0;
    }
    return 1;
}
static int move_task(StepOp op,uint32_t now)
{
    PickRow *r=&rows[status.row];
    uint8_t i;
    if(move_phase==0u) {
        if(speed_failed) return PICK_ERR_MOTION;
        if(speed_pending) return 0;
        while(speed_cursor<5u) {
            float speed;
            i=speed_cursor++;
            if(i!=4u || !(move_mask&(1u<<i))) continue;
            speed=PICK_R_SPEED_DPS;
            if(r_speed_known) continue;
            speed_pending=1u;
            if(CanMaster_SdoWrite(master,(uint8_t)(i+1u),MOTOR_OD_MAX_SPEED,0u,&speed,4u,
                                  speed_done,(void *)(uintptr_t)operation)!=0) {
                speed_pending=0u; return PICK_ERR_MOTION;
            }
            return 0;
        }
        if(move_mask&16u) {
            int rc=start_r(op);
            if(rc<0) return rc;
        }
        if(move_mask&15u) {
            MotionRequest req;
            if(op==XY_HOME || op==Z_END) {
                int rc=r_done();
                if(rc<=0) return rc; /* 回零收尾保持R到位，未确认时不启动XY或Z下降。 */
            }
            if(op==Z_END) {
                int rc=xy_home_held(now);
                if(rc<=0) return rc;
            }
            memset(&req,0,sizeof(req)); req.timeout_ms=PICK_MOVE_TIMEOUT_MS;
            if(op==XY_GRAB || op==XYR_PLACE || op==XY_HOME) {
                req.axis_mask=MOTION_AXIS_X|MOTION_AXIS_Y;
                if(op!=XY_HOME) {
                    req.x_mm=op==XY_GRAB ? r->x_mm:r->place_x_mm;
                    req.y_mm=op==XY_GRAB ? r->y_mm:r->place_y_mm;
                } /* XY_HOME使用已标定的X/Y零位。 */
            } else {
                req.axis_mask=MOTION_AXIS_Z;
                req.z_mm=op==Z_TRAVEL ? PICK_Z_TRAVEL_MM:PICK_Z_WORK_MM;
            }
            if(Motion_Submit(&req,&motion_id)!=MOTION_OK) return PICK_ERR_MOTION;
        }
        move_phase=1u;
        return 0;
    }
    {
        int r_ready=1,xyz_ready=1;
        if((move_mask&16u) || op==XY_HOME || op==Z_END) r_ready=r_done();
        if(move_mask&15u) xyz_ready=xyz_done(now);
        if(r_ready<0) return r_ready;
        if(xyz_ready<0) return xyz_ready;
        if(op==XY_HOME && r_ready && xyz_ready) {
            MotionStatus ms;
            if(Motion_GetStatus(&ms)!=MOTION_OK || ms.request_id!=motion_id) return PICK_ERR_MOTION;
            memcpy(home_xy_target,ms.target_mdeg,sizeof(home_xy_target));
            home_xy_valid=1u;
        }
        if(op==Z_END) {
            int rc=xy_home_held(now);
            if(rc<=0) return rc; /* Z下降期间也不能把已失能或偏离零位的XY当成完成。 */
        }
        /* 搬运段并行下发，二者均完成才允许Z下降放置。 */
        return r_ready && xyz_ready;
    }
}

static void advance(uint32_t now)
{
    issued=0u;
    status.step++;
    if(status.step<STEP_COUNT && steps[status.step].op==XY_HOME) {
        status.completed_rows++; /* 本行已释放并解绕；整批回零期间保留真实完成行数。 */
        if(status.row+1u<row_count) {
            status.row++;
            status.step=2u; /* 行间保持6mm，直接去下一抓取点。 */
        }
    }
    if(status.step>=STEP_COUNT) {
        status.state=PICK_DONE;
        status.step=STEP_COUNT;
        status.elapsed_ms=now-job_started;
    }
}

void Pick_Task(uint32_t now)
{
    uint8_t i;
    StepOp op;
    if(!master || !group) return;
    update_r_reference(now);
    if(z_zero_ready && node(3u) && node(3u)->position_epoch!=zero_epochs[3]) z_zero_ready=0u;
    if(zero_ready) for(i=0u;i<5u;i++) {
        if(node(i) && node(i)->position_epoch!=zero_epochs[i]) zero_ready=0u;
    }
    if(status.state==PICK_INITIALIZING) {
        if(!zero_ready || !z_zero_ready) {stop_all(now,PICK_ERR_RESTART,0u);return;}
        if(master->session.state==CAN_SESSION_FAILED) {stop_all(now,PICK_ERR_NOT_READY,0u);return;}
        if(!CanMaster_SessionReady(master)) return;
        for(i=0u;i<5u;i++) if(!node(i) || node(i)->position_epoch!=epochs[i] || !healthy(node(i),now)) {
            stop_all(now,PICK_ERR_NOT_READY,0u);return;
        }
        status.state=PICK_RUNNING;step_started=now;return;
    }
    if(status.state==PICK_STOPPING) {
        if(stopped(now)) {
            status.state=finish_cancel ? PICK_CANCELLED:PICK_FAULT;
            status.elapsed_ms=now-job_started;
        } else if((uint32_t)(now-stop_started)>=PICK_STOP_TIMEOUT_MS) {
            status.state=PICK_FAULT;
            status.fault=PICK_ERR_STOP_UNKNOWN;
            status.elapsed_ms=now-job_started;
        }
        return;
    }
    if(status.state!=PICK_RUNNING) return;
    for(i=0u;i<5u;i++) {
        if(!node(i) || node(i)->position_epoch!=epochs[i]) { stop_all(now,PICK_ERR_RESTART,0u); return; }
        if(!healthy(node(i),now)) { stop_all(now,PICK_ERR_NOT_READY,0u); return; }
    }
    if(!zero_ready || !z_zero_ready || !Pick_MagnetReady()) { stop_all(now,PICK_ERR_NOT_READY,0u); return; }
    if((uint32_t)(now-job_started)>=PICK_JOB_TIMEOUT_MS) { stop_all(now,PICK_ERR_TIMEOUT,0u); return; }
    op=steps[status.step].op;
    if(!issued) {
        issued=1u;
        step_started=now;
        if(op==MAG_ON || op==MAG_OFF) {
            if(Pick_MagnetNotify(master,PICK_MAGNET_NODE_ID,(uint8_t)(op==MAG_ON))!=PICK_OK) { stop_all(now,PICK_ERR_MAGNET,0u); return; }
        }
        if(op!=WAIT_GRIP && op!=WAIT_RELEASE) begin_move(op);
    }
    if(op==MAG_ON || op==MAG_OFF) {
        int result=Pick_MagnetPoll();
        if(result<0 || (uint32_t)(now-step_started)>=PICK_MAGNET_ACK_TIMEOUT_MS) {
            stop_all(now,PICK_ERR_MAGNET,0u); return;
        }
        if(result>0) advance(now); /* 确认后才进入吸合/释放等待。 */
    } else if(op==WAIT_GRIP || op==WAIT_RELEASE) {
        uint32_t delay=op==WAIT_GRIP ? PICK_GRIP_WAIT_MS:PICK_RELEASE_WAIT_MS;
        if((uint32_t)(now-step_started)>=delay) advance(now);
    } else {
        int result;
        if((uint32_t)(now-step_started)>=PICK_MOVE_TIMEOUT_MS) { stop_all(now,PICK_ERR_TIMEOUT,0u); return; }
        result=move_task(op,now);
        if(result<0) stop_all(now,result,0u);
        else if(result>0) advance(now);
    }
}
