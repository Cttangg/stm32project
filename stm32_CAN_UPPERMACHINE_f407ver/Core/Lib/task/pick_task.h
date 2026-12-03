#ifndef PICK_TASK_H
#define PICK_TASK_H

#include "can_master.h"
#include "can_group.h"
#include "pick_config.h"

typedef enum {
    PICK_IDLE=0, PICK_RUNNING, PICK_STOPPING, PICK_DONE, PICK_CANCELLED, PICK_FAULT, PICK_INITIALIZING
} PickState;

typedef enum {
    PICK_OK=0, PICK_ERR_PARAM=-1, PICK_ERR_BUSY=-2, PICK_ERR_NOT_READY=-3,
    PICK_ERR_ZERO=-4, PICK_ERR_MAGNET=-5, PICK_ERR_STATE=-6,
    PICK_ERR_MOTION=-7, PICK_ERR_TIMEOUT=-8, PICK_ERR_RESTART=-9,
    PICK_ERR_STOP_UNKNOWN=-10
} PickResult;

typedef struct {
    PickState state;
    uint32_t job_id;
    uint16_t row;             /* 内部下标，CLI 显示时加 1 */
    uint16_t row_count;
    uint8_t step;
    uint8_t completed_rows;
    uint8_t zero_ready;
    uint8_t z_zero_ready;
    uint8_t magnet_ready;
    int fault;
    uint32_t elapsed_ms;
} PickStatus;

void Pick_Init(CanMaster *master, CanGroup *group);
void Pick_Task(uint32_t now);
int Pick_Start(uint32_t now); /* 整批结束自动在6mm完成XY/R回零，再降Z至0。 */
void Pick_Stop(uint32_t now);
int Pick_Clear(void);
int Pick_Zero(void);         /* 记录当前XYZ；Z为吸附高度。R固定编码器0刻度，不随此命令改变。 */
int Pick_SetRow(uint16_t index, const PickRow *row); /* 覆盖或顺序追加，禁止跳行 */
int Pick_GetRow(uint16_t index, PickRow *row);
int Pick_ClearRows(void);
int Pick_LoadRows(const PickRow *rows,uint16_t count); /* 校验整表后原子替换 */
uint16_t Pick_RowCount(void);
uint8_t Pick_IsActive(void);
void Pick_GetStatus(PickStatus *out, uint32_t now);
const char *Pick_StateName(PickState state);
const char *Pick_StepName(uint8_t step);
uint8_t Pick_StepCount(void);

/* 异步输出：Notify仅提交，Poll返回0等待、1已确认、负值失败。
 * Reset只作废旧回调，不改变物理输出；停止由既有节点取消逻辑撤销在途SDO。 */
int Pick_MagnetReady(void);
void Pick_MagnetReset(void);
int Pick_MagnetNotify(CanMaster *master, uint8_t node_id, uint8_t on);
int Pick_MagnetPoll(void);

#endif
