#ifndef MOTION_PARAMS_H
#define MOTION_PARAMS_H
#include "axis_mechanics.h"

typedef struct {
    double max_speed_mm_s;
    double max_accel_mm_s2;
    double position_tol_mm;
    double settle_speed_mm_s;
} MotionAxisParams;

/* 仅用于运动层/CAN边界的转换结果，任务层不自行使用角度阈值。 */
typedef struct {
    float max_speed_dps,max_accel_dps2,settle_speed_dps;
    int32_t position_tol_mdeg;
} MotionAngularParams;

extern const MotionAxisParams MotionAxisParameters[3]; /* X/Y/Z */
const MotionAxisParams *MotionParams_Get(uint8_t axis);
int MotionParams_Convert(uint8_t axis,const MotionAxisParams *params,MotionAngularParams *out);
#endif
