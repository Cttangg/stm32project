#ifndef PICK_CONFIG_H
#define PICK_CONFIG_H

#include <stdint.h>

#define PICK_MAX_ROWS 16u
/* 填写下面的表后修改有效行数；默认不启用任何抓取点。 */
#define PICK_INITIAL_ROWS 0u
/* pick zero时的可吸附高度为工作零位，所有XY移动都在搬运高度。 */
#define PICK_Z_WORK_MM 0.0
#define PICK_Z_TRAVEL_MM 6.0
/* 功能映射仅在主机定义，不用于裁剪从机代码。 */
#define PICK_MAGNET_NODE_ID 5u
#define PICK_MAGNET_OUTPUT_MASK 0x03u /* bit0=OUT0, bit1=OUT1；默认两路一起开关 */
#define PICK_MAGNET_ACK_TIMEOUT_MS 1000u
#define PICK_GRIP_WAIT_MS 200u
#define PICK_RELEASE_WAIT_MS 100u
#define PICK_MOVE_TIMEOUT_MS 60000u
#define PICK_JOB_TIMEOUT_MS 600000u
#define PICK_STOP_TIMEOUT_MS 3000u
#define PICK_R_MAX_ABS_DEG 180.0
#define PICK_R_TOL_MDEG 400
#define PICK_R_SPEED_DPS 180.0f

typedef struct {
    double x_mm;
    double y_mm;
    double deg;        /* 以编码器0为基准的机构绝对角；俯视逆时针正，限±180度。 */
    double place_x_mm;
    double place_y_mm;
} PickRow;

extern const PickRow PickInitialTable[PICK_MAX_ROWS];

#endif
