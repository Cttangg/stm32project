#include "motion_params.h"
#include "motor_profile.h"
#include <math.h>
#include <float.h>
#include <limits.h>

/* 直线参数唯一入口。X/Y=8mm/r，Z=2mm/r；角限速1440°/s、角加速度10800°/s²。
 * 容差用毫米常数表示，后续改导程不会自动改变期望的直线指标。 */
const MotionAxisParams MotionAxisParameters[3]={
    {32.0,240.0,2.0/45.0,10.0/9.0},   /* X: 8mm/r */
    {32.0,240.0,1.0/90.0, 5.0/18.0}, /* Y: 8mm/r，保留原毫米到位要求 */
    { 8.0, 60.0,1.0/90.0, 5.0/18.0}  /* Z: 2mm/r */
};
const MotionAxisParams *MotionParams_Get(uint8_t axis)
{
    if(axis==MOTION_AXIS_X) return &MotionAxisParameters[0];
    if(axis==MOTION_AXIS_Y) return &MotionAxisParameters[1];
    if(axis==MOTION_AXIS_Z) return &MotionAxisParameters[2];
    return 0;
}
int MotionParams_Convert(uint8_t axis,const MotionAxisParams *p,MotionAngularParams *out)
{
    double pitch=AxisMechanics_PitchMmPerRev(axis),speed,accel,tolerance,settle;
    MotionAngularParams converted;
    if(!p || !out || !isfinite(pitch) || pitch<=0 ||
       !isfinite(p->max_speed_mm_s) || p->max_speed_mm_s<=0 ||
       !isfinite(p->max_accel_mm_s2) || p->max_accel_mm_s2<=0 ||
       !isfinite(p->position_tol_mm) || p->position_tol_mm<=0 ||
       !isfinite(p->settle_speed_mm_s) || p->settle_speed_mm_s<0 ||
       p->settle_speed_mm_s>p->max_speed_mm_s) return -1;
    speed=p->max_speed_mm_s*360.0/pitch;
    accel=p->max_accel_mm_s2*360.0/pitch;
    tolerance=p->position_tol_mm*(double)MOTOR_MDEG_PER_REV/pitch;
    settle=p->settle_speed_mm_s*360.0/pitch;
    if(!isfinite(speed) || speed>MOTOR_MAX_COMMAND_DPS || !isfinite(accel) || accel>FLT_MAX ||
       !isfinite(tolerance) || tolerance<0.5 || tolerance>(double)INT32_MAX-0.5 ||
       !isfinite(settle) || settle>FLT_MAX) return -1;
    converted.max_speed_dps=(float)speed;converted.max_accel_dps2=(float)accel;
    if(converted.max_speed_dps<=0 || converted.max_accel_dps2<=0) return -1;
    converted.position_tol_mdeg=(int32_t)(tolerance+0.5);
    converted.settle_speed_dps=(float)settle;
    *out=converted;return 0;
}
