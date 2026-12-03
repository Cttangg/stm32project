/**
 ******************************************************************************
 * @file    motion_manager.h
 * @brief   XYZ 统一运动接口 (不依赖 CLI / UART / 视觉代码)
 *
 * 角色:
 *   - 将 mm 目标映射到节点 1/2 (X 组) 与节点 3/4 (Y/Z);
 *   - 在产生任何运动前完成在线/反馈/模式/零点/故障校验;
 *   - 管理自动配置、Y/Z 使能确认、目标提交证据、反馈稳定窗口与超时;
 *   - 对整个 XYZ 请求给出 IDLE/PREPARING/RUNNING/SETTLING/DONE/
 *     CANCELLED/FAULT 状态, 并保留最后一次终态与故障来源.
 *
 * 边界:
 *   - 底层 CAN master / group 仍是执行后端; 本模块不改线上报文格式.
 *   - 协议 TPDO 没有请求号, 完成保证是"目标实际提交 + 提交后的新鲜反馈 +
 *     代次 + 稳定窗口", 不是从机内部逐包绑定.
 *   - 一次只允许一个活动自动请求; 忙时返回 BUSY, 不覆盖旧目标.
 ******************************************************************************
 */
#ifndef __MOTION_MANAGER_H
#define __MOTION_MANAGER_H

#include <stdint.h>
#include "can_master.h"
#include "can_group.h"
#include "xyz_motion_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    MOTION_OK = 0,
    MOTION_ERR_PARAM = -1,
    MOTION_ERR_BUSY = -2,
    MOTION_ERR_NOT_READY = -3,
    MOTION_ERR_NODE = -4,
    MOTION_ERR_STATE = -5,
} MotionResult;

typedef enum {
    MOTION_STATE_IDLE = 0,
    MOTION_STATE_PREPARING,
    MOTION_STATE_RUNNING,
    MOTION_STATE_SETTLING,
    MOTION_STATE_DONE,
    MOTION_STATE_CANCELLED,
    MOTION_STATE_FAULT,
} MotionState;

typedef enum {
    MOTION_FAULT_NONE = 0,
    MOTION_FAULT_PARAM,
    MOTION_FAULT_NOT_READY,
    MOTION_FAULT_CONFIG,
    MOTION_FAULT_ENABLE,
    MOTION_FAULT_SUBMIT,
    MOTION_FAULT_GROUP,
    MOTION_FAULT_NODE,
    MOTION_FAULT_FEEDBACK,
    MOTION_FAULT_TIMEOUT,
    MOTION_FAULT_BUSOFF,
    MOTION_FAULT_RESTART,
    MOTION_FAULT_CANCELLED,
} MotionFault;

typedef struct {
    uint8_t  axis_mask;     /* MOTION_AXIS_X/Y/Z 任意组合 */
    double   x_mm;          /* 绝对坐标, mm */
    double   y_mm;
    double   z_mm;
    uint32_t timeout_ms;    /* 0 = XYZ_DEFAULT_TIMEOUT_MS */
} MotionRequest;

typedef struct {
    uint32_t    request_id;
    uint8_t     axis_mask;
    MotionState state;
    uint8_t     active;          /* 1=PREPARING/RUNNING/SETTLING */
    uint8_t     started_mask;    /* 目标已真正提交到硬件邮箱的轴 */
    uint8_t     inpos_mask;      /* 已满足稳定窗口的轴 */
    uint8_t     zero_valid_mask; /* 当前有效机械零点 */
    uint8_t     fault;           /* MotionFault */
    uint8_t     fault_axis;      /* 首个故障轴 */
    uint8_t     fault_node;      /* 首个故障节点, 0=无 */
    uint16_t    fault_detail;    /* 故障码/组原因等 */
    int32_t     target_mdeg[MOTION_NODE_COUNT];
    int32_t     feedback_mdeg[MOTION_NODE_COUNT];
    double      target_mm[3];    /* X/Y/Z */
    double      feedback_mm[3];  /* 当前机械坐标 */
    uint32_t    elapsed_ms;
} MotionStatus;

/** @brief 绑定 CanMaster 与 X 组; 静态分配, 可重复调用 */
int Motion_Init(CanMaster *m, CanGroup *g);

/**
 * @brief 受理一个 XYZ 运动请求.
 * @return 0=已受理 (不代表开始/到位); -2=忙; -3=节点/反馈/零点/故障不满足;
 *         -1=参数非法. 忙时报文不覆盖旧请求.
 */
int Motion_Submit(const MotionRequest *req, uint32_t *request_id);
/* 识别避让专用：只允许Y在[-16,0]mm定位，不扩大普通任务坐标范围。 */
int Motion_SubmitYClearance(double y_mm, uint32_t *request_id);

/** @brief 非阻塞推进: 自动配置、使能、提交、完成判定、超时/故障监测 */
void Motion_Task(uint32_t now_ms);

/** @brief 读取快照 (含最后一次终态) */
int Motion_GetStatus(MotionStatus *out);
/* 判断指定XYZ节点相对编码器基准的位移是否在毫米容差内；无效输入返回0。 */
uint8_t Motion_NodeReferenceMatches(uint8_t node_id, int32_t reference_mdeg, double tolerance_mm);
/* 使用对应轴的毫米位置容差，不代表速度/稳定窗口或PID已完成。 */
uint8_t Motion_NodePositionWithinTolerance(uint8_t node_id,int32_t target_mdeg);

/** @brief 手动原点捕获 (不是自动回零); 全部所选轴验证通过才一次性更新 */
int Motion_SetZero(uint8_t axis_mask);

/** @brief 取消整个相关运动请求, 撤销待启动意图并停止参与轴 */
int Motion_Stop(void);

/** @brief 仅在请求已停止/恢复后清除 DONE/FAULT/CANCELLED 终态; 不自动重跑 */
int Motion_ClearFault(void);

uint8_t Motion_IsActive(void);
uint8_t Motion_IsAxisBusy(uint8_t axis_mask);
uint8_t Motion_NodeIsParticipating(uint8_t node_id);
uint8_t Motion_NodeConfigured(uint8_t node_id);

/** @brief 手动运动/SDO 仲裁: 1=允许, 0=与活动自动请求冲突 */
uint8_t Motion_ManualMotionAllowed(uint8_t node_id);
uint8_t Motion_ManualSdoAllowed(uint8_t node_id);

/** @brief 手动 stop 适配: 参与节点停止会取消整个请求; 非参与节点无影响 */
void Motion_ManualStopNode(uint8_t node_id);
void Motion_ManualStopAll(void);

/** @brief 组成员与当前活动请求参与节点的交集 (1=冲突) */
uint8_t Motion_GroupMembersConflict(const uint8_t *members, uint8_t count);
/** @brief 组 stop/reset 前调用: 仅当成员与活动请求重叠时取消整个请求 */
void Motion_ManualStopGroup(const uint8_t *members, uint8_t count);

const char *Motion_StateStr(MotionState s);
const char *Motion_FaultStr(uint8_t fault);

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_MANAGER_H */
