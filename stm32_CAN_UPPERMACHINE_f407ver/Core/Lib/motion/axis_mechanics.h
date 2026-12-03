#ifndef AXIS_MECHANICS_H
#define AXIS_MECHANICS_H
#include <stdint.h>

/* 机械参数唯一入口：节点映射、每轴导程与方向；不定义速度、PID或任务步骤。 */
#define MOTION_AXIS_X       0x01u
#define MOTION_AXIS_Y       0x02u
#define MOTION_AXIS_Z       0x04u
#define MOTION_AXIS_MASK    (MOTION_AXIS_X | MOTION_AXIS_Y | MOTION_AXIS_Z)

#define MOTION_NODE_COUNT   4u
#define MOTION_NODE_X1      1u
#define MOTION_NODE_X2      2u
#define MOTION_NODE_Y       3u
#define MOTION_NODE_Z       4u

/* 电机与丝杆直连；X两侧导程一致。单位：mm/rev。 */
#define XYZ_X_PITCH_MM_PER_REV 8.0
#define XYZ_Y_PITCH_MM_PER_REV 8.0
#define XYZ_Z_PITCH_MM_PER_REV 2.0
#define XYZ_SIGN_X (-1.0)
#define XYZ_SIGN_Y (-1.0)
#define XYZ_SIGN_Z (+1.0)

static inline double AxisMechanics_PitchMmPerRev(uint8_t axis)
{
    switch(axis) {
    case MOTION_AXIS_X: return XYZ_X_PITCH_MM_PER_REV;
    case MOTION_AXIS_Y: return XYZ_Y_PITCH_MM_PER_REV;
    case MOTION_AXIS_Z: return XYZ_Z_PITCH_MM_PER_REV;
    default: return 0.0;
    }
}
static inline uint8_t AxisMechanics_AxisForNode(uint8_t node_id)
{
    if(node_id==MOTION_NODE_X1 || node_id==MOTION_NODE_X2) return MOTION_AXIS_X;
    if(node_id==MOTION_NODE_Y) return MOTION_AXIS_Y;
    if(node_id==MOTION_NODE_Z) return MOTION_AXIS_Z;
    return 0u;
}
#endif
