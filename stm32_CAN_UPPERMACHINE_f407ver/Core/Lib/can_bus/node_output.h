#ifndef NODE_OUTPUT_H
#define NODE_OUTPUT_H
#include "can_master.h"

#define NODE_OUTPUT_OD MOTOR_OD_OUTPUT
typedef struct {
    uint8_t node_id;
    uint8_t channel; /* 0=OUT0, 1=OUT1 */
} NodeOutput;

/* 返回0仅表示入队，最终结果通过done回调报告；不改变电机运动状态。 */
int NodeOutput_Set(CanMaster *master, const NodeOutput *output, uint8_t on,
                   CanSdoDone done, void *ctx);
int NodeOutput_Read(CanMaster *master, const NodeOutput *output,
                    CanSdoDone done, void *ctx);
#endif
