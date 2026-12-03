#ifndef TRAJECTORY_GENERATOR_H
#define TRAJECTORY_GENERATOR_H
#include "vision_protocol.h"
#include "pick_task.h"

typedef enum { TRAJECTORY_IDLE, TRAJECTORY_PICK, TRAJECTORY_STOPPING,
    TRAJECTORY_DONE, TRAJECTORY_CANCELLED, TRAJECTORY_FAULT } TrajectoryState;
typedef struct {
    TrajectoryState state;
    uint8_t count;
    int error;
    uint32_t motion_id;
} TrajectoryStatus;
void Trajectory_Init(CanMaster *master);
int Trajectory_Build(const VisionResult *result,PickRow out[VISION_MAX_TARGETS]);
int Trajectory_Ready(void);
int Trajectory_Start(const VisionResult *result,uint32_t now);
void Trajectory_Task(uint32_t now);
void Trajectory_Stop(uint32_t now);
uint8_t Trajectory_IsActive(void);
void Trajectory_GetStatus(TrajectoryStatus *out);
const char *Trajectory_StateName(TrajectoryState state);
#endif
