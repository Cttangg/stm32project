#ifndef JOB_MANAGER_H
#define JOB_MANAGER_H
#include "can_master.h"

typedef enum { JOB_IDLE,JOB_Y_CLEAR,JOB_HELLO,JOB_DETECT,JOB_Y_RETURN,
    JOB_READY,JOB_EXECUTING,JOB_STOPPING,JOB_DONE,JOB_CANCELLED,JOB_FAULT } JobState;
typedef enum { JOB_SOURCE_NONE,JOB_SOURCE_JOB,JOB_SOURCE_INIT,JOB_SOURCE_CAN,
    JOB_SOURCE_MOTION,JOB_SOURCE_PICK,JOB_SOURCE_VISION,JOB_SOURCE_USER } JobFaultSource;
typedef struct {
    uint8_t valid,node,pick_step;
    JobState phase;
    JobFaultSource source;
    int error;
    uint16_t code,reg,status,detail;
    uint32_t at_ms;
} JobFault;

typedef struct {
    JobState state;
    uint8_t have_result,count,automatic,consumed; /* have_result只表示未消费的可执行缓存 */
    int stop_error;
    uint32_t result_id;
    JobFault fault;
    int error;
    uint32_t session,motion_id,elapsed_ms;
} JobStatus;
void Job_Init(CanMaster *master);
int Job_Capture(uint32_t now,uint8_t automatic); /* automatic=1:返回后直接执行 */
int Job_Execute(uint32_t now); /* 仅READY可受理；受理成功后消费缓存，禁止重复执行。 */
void Job_Task(uint32_t now);
void Job_Stop(uint32_t now);
int Job_Clear(void);
uint8_t Job_IsActive(void);
void Job_GetStatus(JobStatus *out,uint32_t now);
const char *Job_StateName(JobState state);
const char *Job_SourceName(JobFaultSource source);
#endif
