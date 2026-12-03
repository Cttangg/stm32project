/**
 ******************************************************************************
 * @file    can_cli.c
 * @brief   CAN 主站串口命令行实现
 *
 * 注意: newlib-nano 默认不支持 sscanf/printf 的 %f, 故数字一律用
 *       strtoul()/strtof() 手工解析, 浮点输出用整数拆分 (见 cli_float).
 ******************************************************************************
 */
#include "can_cli.h"
#include "node_output.h"
#include "job_manager.h"
#include "motor_profile.h"
#include "motion_manager.h"
#include "pick_task.h"
#include "vision_link.h"
#include "trajectory_generator.h"
#include "uart.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <errno.h>

#define CLI_PORT      UART_P1
#define CLI_LINE_MAX  128

static CanMaster *s_m;
static CanGroup  *s_g;

/* ========================================================================= */
/*  axis单位cm；导程、方向及节点映射统一使用运动层机械配置。                 */
/*  实际运动/零点/完成判断由 Motion_Manager 统一负责                       */
/* ========================================================================= */

/* GROUP_FAULT / 组运动期间禁止普通单轴运动命令 */
static uint8_t group_motion_locked(void)
{
    if (!s_g) return 0u;
    if (s_g->reset_pending) return 1u;
    if (s_g->state == CAN_GROUP_FAULT ||
        s_g->state == CAN_GROUP_PREPARING ||
        s_g->state == CAN_GROUP_COMMITTING ||
        s_g->state == CAN_GROUP_RUNNING) return 1u;
    return 0u;
}
static char       s_line[CLI_LINE_MAX];
static uint16_t   s_len;
static uint8_t    s_line_overflow;   /* 超长行: 整行丢弃, 不执行截断结果 */
static uint8_t    s_mode_value[128]; /* mode 命令待 ACK 的目标值 */
static uint8_t    s_profile_value[128];
static UART_Frame s_cli_frame;
static void       cli_process(char *line);

/* ========================================================================= */
/*  输出辅助 (不依赖浮点 printf)                                              */
/* ========================================================================= */
static void cli_str(const char *s)
{
    if (s) UART_Send(CLI_PORT, (const uint8_t *)s, (uint16_t)strlen(s), NULL);
}
static void cli_sendl(const char *s)
{
    cli_str(s ? s : "");
    cli_str("\r\n");
}
static void cli_dec(uint32_t v)
{
    char b[16];
    snprintf(b, sizeof(b), "%lu", (unsigned long)v);
    cli_str(b);
}
static void cli_i32(int32_t v)
{
    char b[16];
    snprintf(b, sizeof(b), "%ld", (long)v);
    cli_str(b);
}
static void cli_hex16(uint32_t v)
{
    char b[16];
    snprintf(b, sizeof(b), "0x%04lX", (unsigned long)(v & 0xFFFFu));
    cli_str(b);
}
static void cli_hex32(uint32_t v)
{
    char b[16];
    snprintf(b, sizeof(b), "0x%08lX", (unsigned long)v);
    cli_str(b);
}
static void cli_float(float v)
{
    char b[24];
    long neg = 0, ip, fp;
    if (!isfinite(v)) { cli_str(v < 0.0f ? "-INF/NAN" : "INF/NAN"); return; }
    if (v < 0.0f) { neg = 1; v = -v; }
    /* long 在 ARM 为 32bit: 超范围只打印 OVR, 不做越界整数转换 */
    if (v > 2147483.0f) { cli_str(neg ? "-OVR" : "OVR"); return; }
    ip = (long)v;
    fp = (long)((v - (float)ip) * 1000.0f + 0.5f);
    if (fp >= 1000) { fp -= 1000; ip += 1; }
    snprintf(b, sizeof(b), "%s%ld.%03ld", neg ? "-" : "", ip, fp);
    cli_str(b);
}
static void cli_prompt(void) { cli_str("> "); }

/* ========================================================================= */
/*  轻量分词 (不用 sscanf, 规避 newlib-nano 无 %f)                            */
/* ========================================================================= */
static char *tok(char **p)
{
    char *s = *p;
    char *t;
    while (*s == ' ' || *s == '\t') s++;
    if (*s == '\0') { *p = s; return 0; }
    t = s;
    while (*s && *s != ' ' && *s != '\t') s++;
    if (*s) { *s = '\0'; s++; }
    *p = s;
    return t;
}

/* 严格数字解析: 拒绝空串/尾随垃圾/溢出/NaN/Inf */
static uint8_t parse_u32(const char *s, int base, uint32_t min, uint32_t max,
                         uint32_t *out)
{
    char *end;
    unsigned long v;
    if (!s || !*s || !out || *s == '-') return 0u;
    errno = 0;
    v = strtoul(s, &end, base);
    if (end == s || *end != '\0' || errno == ERANGE) return 0u;
    if (v < (unsigned long)min || v > (unsigned long)max) return 0u;
    *out = (uint32_t)v;
    return 1u;
}

static uint8_t parse_i32(const char *s, int base, int32_t *out)
{
    char *end;
    long v;
    if (!s || !*s || !out) return 0u;
    errno = 0;
    v = strtol(s, &end, base);
    if (end == s || *end != '\0' || errno == ERANGE) return 0u;
    if (v < INT32_MIN || v > INT32_MAX) return 0u;
    *out = (int32_t)v;
    return 1u;
}

static uint8_t parse_float_strict(const char *s, float *out)
{
    char *end;
    float v;
    if (!s || !*s || !out) return 0u;
    errno = 0;
    v = strtof(s, &end);
    if (end == s || *end != '\0' || errno == ERANGE) return 0u;
    if (!isfinite(v)) return 0u;
    *out = v;
    return 1u;
}

static uint8_t parse_node_id(const char *s, uint8_t *out)
{
    uint32_t v;
    if (!parse_u32(s, 0, 1u, 127u, &v)) return 0u;
    *out = (uint8_t)v;
    return 1u;
}

static uint8_t cli_reserved_od(uint16_t ix)
{
    return (uint8_t)(ix == MOTOR_OD_POS_MODE || ix == MOTOR_OD_PROFILE);
}

/* float 度 -> int32 mdeg: 转换前检查可表示范围, 避免越界 UB */
static uint8_t cli_deg_to_mdeg_checked(float deg, int32_t *out)
{
    double md;
    if (!out || !isfinite(deg)) return 0u;
    md = (double)deg * (double)MOTOR_MDEG_PER_DEG;
    if (md > (double)INT32_MAX || md < (double)INT32_MIN) return 0u;
    *out = (int32_t)((md >= 0.0) ? (md + 0.5) : (md - 0.5));
    return 1u;
}

/* 组激活期间, 组内节点不允许不兼容的单轴运动/危险重配置 */
static uint8_t node_in_busy_group(uint8_t id)
{
    uint8_t i;
    if (!s_g) return 0u;
    if (s_g->reset_pending) return 1u;
    if (s_g->state != CAN_GROUP_PREPARING &&
        s_g->state != CAN_GROUP_COMMITTING &&
        s_g->state != CAN_GROUP_RUNNING) return 0u;
    for (i = 0; i < s_g->count; i++)
        if (s_g->members[i] == id) return 1u;
    return 0u;
}

/* ========================================================================= */
/*  SDO 结果回调 (异步打印)                                                   */
/* ========================================================================= */
static void cli_sdo_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                         CanSdoResult res, const uint8_t *data, uint8_t len)
{
    (void)ctx;
    cli_str("SDO "); cli_dec(node);
    cli_str(" "); cli_hex16(index); cli_str("."); cli_dec(sub);
    if (res == CAN_SDO_OK) {
        cli_str(" OK ");
        if (len == 1u) {
            cli_dec(data[0]);
        } else if (len == 2u) {
            cli_dec(can_get_u16(data));
        } else if (len == 4u) {
            cli_hex32(can_get_u32(data));
            cli_str(" (i32="); cli_i32(can_get_i32(data)); cli_str(")");
        }
    } else {
        cli_str(" ERR res="); cli_dec((uint32_t)res);
    }
    cli_sendl("");
    cli_prompt();
}

/* SDO 读结果按 float 显示 (调参用: rf) */
static void cli_sdo_float_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                               CanSdoResult res, const uint8_t *data, uint8_t len)
{
    (void)ctx; (void)sub;
    if (res == CAN_SDO_OK && len == 4u) {
        float f;
        memcpy(&f, data, 4);
        cli_str("SDO "); cli_dec(node); cli_str(" "); cli_hex16(index);
        cli_str(" = ");  cli_float(f); cli_sendl("");
    } else {
        cli_sendl("SDO ERR");
    }
    cli_prompt();
}

/* mode 显式写完成: 只有 ACK 成功才提交 pos_mode 并重新等待有效反馈 */
static void cli_mode_write_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                                CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanNode *n = CanMaster_Find(s_m, node);
    uint8_t v = ctx ? *(const uint8_t *)ctx : 0u;
    if (n) {
        n->mode_pending = 0u;
        if (res == CAN_SDO_OK) {
            n->pos_mode = (v != 0u) ? CAN_POS_CONT : CAN_POS_WRAP;
            n->mode_probed = 1u;
            CanMaster_InvalidatePositionRef(n);   /* 显式 mode 成功: 零点失效 */
            cli_sendl("MODE applied; zero reference invalidated, waiting fresh feedback");
        } else {
            cli_sendl("MODE failed; previous mode metadata kept");
        }
    }
    cli_sdo_done(ctx, node, index, sub, res, data, len);
}

/* 用户显式 profile 写完成: 成功才提交 profile_set, 失败不标成功 */
static void cli_profile_write_done(void *ctx, uint8_t node, uint16_t index, uint8_t sub,
                                   CanSdoResult res, const uint8_t *data, uint8_t len)
{
    CanNode *n = CanMaster_Find(s_m, node);
    if (n) {
        if (res == CAN_SDO_OK) {
            n->profile_set = 1u;
            n->profile_failed = 0u;
            n->profile_retry = 0u;
        } else {
            n->profile_set = 0u;
            n->profile_failed = 1u;
        }
    }
    cli_sdo_done(ctx, node, index, sub, res, data, len);
}

/* ========================================================================= */
/*  查询                                                                      */
/* ========================================================================= */
static void cli_help(void)
{
    cli_sendl("cmds (参数最前为节点 id):");
    cli_sendl("  pick status|table|plan|zero|start|stop|reset|clearrows");
    cli_sendl("  pick row <n> <x_mm> <y_mm> <absolute_deg> <place_x_mm> <place_y_mm>");
    cli_sendl("  pos <id> <deg>          set target angle (deg)");
    cli_sendl("  speed <id> <max_deg/s>  update running v1.5 move speed");
    cli_sendl("  cw|ccw <id> <n> [rpm]   relative turns, optional speed");
    cli_sendl("  move <id> <signed_turns> [rpm]   +=ccw, -=cw");
    cli_sendl("  axis <x> <y> <z>        abs cm from zero; per-axis pitch; ACCEPTED != in-position");
    cli_sendl("                          X>=0, Y>=0, Z any; X=1+2 group, Y=3, Z=4");
    cli_sendl("  axis zero [x|y|z|all]   capture current positions as zero");
    cli_sendl("  axis status             request id/state/started/inpos/fault");
    cli_sendl("  roll <v>                reserved (motor5, not implemented)");
    cli_sendl("  auto: manager config 0x200C=2000, 0x2005=1440 (ACK required)");
    cli_sendl("  ol <id> <deg/s>         pure open-loop (PID off), 0=stop");
    cli_sendl("  stop <id> | enable <id>");
    cli_sendl("  clear                   explicit fault/DONE recovery (health gated)");
    cli_sendl("  axis clear              same as clear (recovery alias)");
    cli_sendl("  start <id> | preop <id>      NMT start / preop");
    cli_sendl("  pkp <id> <v> | pki <id> <v> | pkd <id> <v>   SDO tune gains");
    cli_sendl("  vmax <id> <deg/s> | ms <id> <8|16|32|64> | mode <id> <0|1>");
    cli_sendl("  profile <id> <0|1> | cmdmode <id> <0=PTP|1=TRACK>");
    cli_sendl("  softmin <id> <deg> | softmax <id> <deg> | soften <id> <0|1>");
    cli_sendl("  linkto <id> <ms>");
    cli_sendl("  job start|capture|execute|status|stop|clear");
    cli_sendl("  output <id> <channel 0|1> <on 0|1>");
    cli_sendl("  rd <id> <index_hex> [sub] | wr <id> <index_hex> <int32>");
    cli_sendl("  wf <id> <idx_hex> <float> | wb <id> <idx_hex> <byte> | w16 <id> <idx_hex> <u16>");
    cli_sendl("  rf <id> <idx_hex> [sub]   read as float");
    cli_sendl("  nodes | node <id> | scan | can | help");
    cli_sendl("  init | init status     stop/resync all nodes; READY required for motion");
    cli_sendl("  vision hello <session_u32> | vision preview|detect|result|status|stop");
    cli_sendl("  group init <gid> <id...> | group move <id> <turns> ...");
    cli_sendl("  group status | group stop | group reset | group cfg | group limit <mdeg>");
    cli_sendl("  stop 0 / enable 0 = ALL (NMT broadcast)");
}

static const char *mode_str(CanPosMode m)
{
    switch (m) {
    case CAN_POS_WRAP: return "WRAP";
    case CAN_POS_CONT: return "CONT";
    default:           return "?";
    }
}

/* v1.3 PID 状态机: 0=DISABLED 1=MOVING 2=APPROACHING 3=SETTLING 4=HOLDING */
static const char *pid_state_str(uint16_t st)
{
    switch ((st >> MOTOR_ST_STATE_SHIFT) & MOTOR_ST_STATE_MASK) {
    case 0: return "DISABLED";
    case 1: return "MOVING";
    case 2: return "APPROACHING";
    case 3: return "SETTLING";
    case 4: return "HOLDING";
    default: return "?";
    }
}

static void cli_nodes(void)
{
    uint8_t i;
    for (i = 0; i < s_m->node_count; i++) {
        CanNode *n = &s_m->nodes[i];
        cli_str("  id=");   cli_dec(n->cfg.id);
        cli_str(" ");       cli_str(n->cfg.name ? n->cfg.name : "-");
        cli_str(" ");       cli_str(CanMaster_StateStr(n->state));
        cli_str(" mode=");  cli_str(mode_str(n->pos_mode));
        cli_str(" pos=");   cli_i32(n->have_pos ? n->pos_cont_mdeg : 0);
        cli_str("mdeg fault="); cli_hex16(n->fault_code);
        cli_str(" ctrl=");  cli_dec(n->ctrl_active);
        cli_str(" stale="); cli_dec(n->fb_stale);
        cli_sendl("");
    }
}

/* 列出总线上出现过、但不在节点表里的心跳 ID (排查从机节点号) */
static void cli_scan(void)
{
    uint8_t i;
    cli_str("unknown HB ids:");
    if (s_m->seen_count == 0u) cli_str(" (none)");
    for (i = 0; i < s_m->seen_count; i++) { cli_str(" "); cli_dec(s_m->seen_ids[i]); }
    cli_sendl("");
    s_m->seen_count = 0;
}

static void cli_node_detail(uint32_t id)
{
    CanNode *n = CanMaster_Find(s_m, (uint8_t)id);
    if (!n) { cli_sendl("ERR: no such node"); return; }

    cli_str("node "); cli_dec(id); cli_str(" "); cli_sendl(n->cfg.name ? n->cfg.name : "-");
    cli_str("  state="); cli_str(CanMaster_StateStr(n->state));
    cli_str(" nmt=");    cli_str(CanMaster_StateStr(n->nmt_state));
    cli_str(" hb=");     cli_dec(n->hb_state);
    cli_str(" hb_stale="); cli_dec(n->hb_stale);
    cli_sendl("");
    cli_str("  mode=");   cli_str(mode_str(n->pos_mode));
    cli_str(" probed="); cli_dec(n->mode_probed);
    cli_str(" ver=");    cli_hex32(n->proto_ver);
    cli_sendl("");
    cli_str("  config_ready="); cli_dec(CanMaster_ConfigReady(n));
    cli_str(" profile_failed="); cli_dec(n->profile_failed);
    cli_str(" verify_step="); cli_dec(n->profile_verify_step); cli_sendl("");
    cli_str("  pos_cont="); cli_i32(n->pos_cont_mdeg);
    cli_str(" pos_raw=");   cli_i32(n->pos_mdeg);
    cli_str(" vel=");       cli_i32(n->vel_01dps);
    cli_str(" status=");    cli_hex16(n->status_word);
    cli_str(" pstate=");    cli_str(pid_state_str(n->status_word));
    cli_sendl("");
    cli_str("  ctrl=");    cli_dec(n->ctrl_active);
    cli_str(" pending=");  cli_dec(n->ctrl_pending);
    cli_str(" sent=");     cli_dec(n->have_sent);
    cli_str(" tgt=");      cli_i32(n->ctrl_target_mdeg);
    cli_str(" tx=");       cli_dec(n->ctrl_tx);
    cli_str(" cmd=");      cli_dec(n->last_cmd);
    cli_str(" tx_age=");   cli_dec(n->last_tx_ms ? (uint32_t)(CanPort_TickMs() - n->last_tx_ms) : 0u);
    cli_str("ms maxgap="); cli_dec(n->max_gap_ms);
    cli_sendl("");
    cli_str("  fault="); cli_hex16(n->fault_code);
    cli_str(" reg=");    cli_hex16(n->fault_reg);
    cli_str(" lastemcy="); cli_hex16(n->last_emcy_code);
    cli_str("/");          cli_hex16(n->last_emcy_reg);
    cli_str(" emcy=");   cli_dec(n->emcy_count);
    cli_sendl("");
    if(n->first_emcy_valid) {
        cli_str("  first_emcy=");cli_hex16(n->first_emcy_code);cli_str("/");cli_hex16(n->first_emcy_reg);
        cli_str(" at=");cli_dec(n->first_emcy_ms);cli_sendl("ms");
    }
    cli_str("  hb_count="); cli_dec(n->hb_count);
    cli_str(" hb_age="); cli_dec((uint32_t)(CanPort_TickMs() - n->last_hb_ms));
    cli_str("ms hb_stale_ev="); cli_dec(n->hb_stale_events);
    cli_sendl("");
    cli_str("  tpdo1=");  cli_dec(n->tpdo1_count);
    cli_str(" pos_upd="); cli_dec(n->pos_updates);
    cli_str(" fb_age="); cli_dec((uint32_t)(CanPort_TickMs() - n->last_fb_ms));
    cli_str("ms");
    cli_sendl("");
    cli_str("  sdo_ok="); cli_dec(n->sdo_ok);
    cli_str(" sdo_err="); cli_dec(n->sdo_err);
    cli_sendl("");
}

static void cli_can(void)
{
    const CanPortStats *ps = CanPort_GetStats(&s_m->port);
    cli_str("rx=");  cli_dec(s_m->rx_frames);
    cli_str(" txq_drop="); cli_dec(s_m->tx_dropped);
    cli_str(" (cancel=");  cli_dec(s_m->tx_cancelled);
    cli_str(" overflow="); cli_dec(s_m->tx_overflow);
    cli_str(")");
    cli_str(" tx_busy=");  cli_dec(s_m->tx_busy);
    cli_str(" tx_err=");   cli_dec(s_m->tx_error);
    cli_str(" unknown=");  cli_dec(s_m->rx_unknown);
    cli_str(" busoff=");   cli_dec(s_m->busoff_count);
    cli_sendl("");
    if (ps) {
        cli_str("  frames rx="); cli_dec(ps->rx_frames);
        cli_str(" tx=");         cli_dec(ps->tx_frames);
        cli_str(" hw_busy=");    cli_dec(ps->tx_busy);
        cli_str(" txfail=");     cli_dec(ps->tx_fail);
        cli_str(" drop=");       cli_dec(ps->rx_dropped);
        cli_str(" err=");        cli_dec(ps->error_count);
        cli_sendl("");
        cli_str("  busoff="); cli_dec(ps->bus_off);
        cli_str(" tec=");     cli_dec(ps->tec);
        cli_str(" rec=");     cli_dec(ps->rec);
        cli_str(" epv=");     cli_dec(ps->error_passive);
        cli_sendl("");
    }
}

/* ========================================================================= */
/*  SDO 参数写辅助                                                            */
/* ========================================================================= */
static void sdo_write_byte(uint32_t id, uint16_t index, uint8_t v)
{
    if (CanMaster_SdoWrite(s_m, (uint8_t)id, index, 0, &v, 1, cli_sdo_done, 0) != 0)
        cli_sendl("ERR: SDO busy/no node");
}
static void sdo_write_float(uint32_t id, uint16_t index, float f)
{
    if (CanMaster_SdoWrite(s_m, (uint8_t)id, index, 0, &f, 4, cli_sdo_done, 0) != 0)
        cli_sendl("ERR: SDO busy/no node");
}
static void sdo_write_i32(uint32_t id, uint16_t index, int32_t v)
{
    if (CanMaster_SdoWrite(s_m, (uint8_t)id, index, 0, &v, 4, cli_sdo_done, 0) != 0)
        cli_sendl("ERR: SDO busy/no node");
}
static void sdo_write_u16(uint32_t id, uint16_t index, uint16_t v)
{
    if (CanMaster_SdoWrite(s_m, (uint8_t)id, index, 0, &v, 2, cli_sdo_done, 0) != 0)
        cli_sendl("ERR: SDO busy/no node");
}

/* ========================================================================= */
/*  axis 命令: 以上电坐标为原点, 绝对长度 cm                                  */
/* ========================================================================= */
uint8_t CanCli_PendingMotion(void)
{
    return Motion_IsActive();
}

void CanCli_CancelPendingMotion(void)
{
    (void)Motion_Stop();
}

void CanCli_Task(void)
{
    if (!s_m) return;
    /* 兼容旧测试入口; main 直接调用 Motion_Task, 不重复推进 */
    Motion_Task(CanPort_TickMs());
}

static void cli_axis_status(void)
{
    MotionStatus st;
    uint8_t i;
    if (Motion_GetStatus(&st) != 0) {
        cli_sendl("ERR: motion manager not initialized");
        return;
    }
    cli_str("axis req="); cli_dec(st.request_id);
    cli_str(" state=");   cli_str(Motion_StateStr(st.state));
    cli_str(" active=");  cli_dec(st.active);
    cli_str(" mask=");    cli_dec(st.axis_mask);
    cli_str(" started="); cli_dec(st.started_mask);
    cli_str(" inpos=");   cli_dec(st.inpos_mask);
    cli_sendl("");
    cli_str("  target cm: X="); cli_float((float)(st.target_mm[0] / 10.0));
    cli_str(" Y=");             cli_float((float)(st.target_mm[1] / 10.0));
    cli_str(" Z=");             cli_float((float)(st.target_mm[2] / 10.0));
    cli_sendl("");
    cli_str("  feedback cm: X="); cli_float((float)(st.feedback_mm[0] / 10.0));
    cli_str(" Y=");               cli_float((float)(st.feedback_mm[1] / 10.0));
    cli_str(" Z=");               cli_float((float)(st.feedback_mm[2] / 10.0));
    cli_sendl("");
    cli_str("  zero: X="); cli_str((st.zero_valid_mask & MOTION_AXIS_X) ? "YES" : "NO");
    cli_str(" Y=");        cli_str((st.zero_valid_mask & MOTION_AXIS_Y) ? "YES" : "NO");
    cli_str(" Z=");        cli_str((st.zero_valid_mask & MOTION_AXIS_Z) ? "YES" : "NO");
    cli_str(" fault=");    cli_str(Motion_FaultStr(st.fault));
    cli_str(" node=");     cli_dec(st.fault_node);
    cli_str(" detail=");   cli_hex16(st.fault_detail);
    cli_sendl("");
    for (i = 0; i < MOTION_NODE_COUNT; i++) {
        cli_str("  n");      cli_dec((uint32_t)(i + 1u));
        cli_str(" tgt=");    cli_i32(st.target_mdeg[i]);
        cli_str(" fb=");     cli_i32(st.feedback_mdeg[i]);
        cli_str(" mdeg");
        cli_sendl("");
    }
    cli_str("  unit=cm on CLI; pitch mm/rev X=");cli_float((float)AxisMechanics_PitchMmPerRev(MOTION_AXIS_X));
    cli_str(" Y=");cli_float((float)AxisMechanics_PitchMmPerRev(MOTION_AXIS_Y));
    cli_str(" Z=");cli_float((float)AxisMechanics_PitchMmPerRev(MOTION_AXIS_Z));
    cli_str("; ");cli_dec(st.elapsed_ms);
    cli_sendl("ms since ACCEPTED");
}

static void cli_axis_move(float x_cm, float y_cm, float z_cm)
{
    MotionRequest req;
    uint32_t id = 0u;
    int rc;

    if (x_cm < 0.0f || y_cm < 0.0f) {
        cli_str("ERR: axis X/Y must be >= 0 (X="); cli_float(x_cm);
        cli_str(", Y="); cli_float(y_cm); cli_sendl(")");
        return;
    }

    if (group_motion_locked() && !Motion_IsActive()) {
        cli_sendl("ERR: group busy; wait COMPLETE or run group reset");
        return;
    }

    req.axis_mask = MOTION_AXIS_MASK;
    req.x_mm = (double)x_cm * 10.0;   /* CLI 继续使用 cm */
    req.y_mm = (double)y_cm * 10.0;
    req.z_mm = (double)z_cm * 10.0;
    req.timeout_ms = 0u;

    rc = Motion_Submit(&req, &id);
    if (rc == MOTION_OK) {
        cli_str("ACCEPTED axis req="); cli_dec(id);
        cli_sendl(" state=PREPARING (not in position; use axis status)");
    } else if (rc == MOTION_ERR_BUSY) {
        MotionStatus st;
        (void)Motion_GetStatus(&st);
        cli_str("ERR: motion busy req="); cli_dec(st.request_id);
        cli_str(" state="); cli_str(Motion_StateStr(st.state));
        cli_sendl("; stop/clear before new request");
    } else if (rc == MOTION_ERR_NOT_READY) {
        cli_sendl("ERR: axis not ready (node/feedback/zero/fault/group)");
    } else if (rc == MOTION_ERR_PARAM) {
        cli_sendl("ERR: axis param/range/overflow");
    } else {
        cli_str("ERR: axis submit rc="); cli_i32(rc); cli_sendl("");
    }
}

static void cli_axis_zero(char *sel)
{
    uint8_t mask;
    int rc;

    if (!sel || !strcmp(sel, "all")) mask = MOTION_AXIS_MASK;
    else if (!strcmp(sel, "x")) mask = MOTION_AXIS_X;
    else if (!strcmp(sel, "y")) mask = MOTION_AXIS_Y;
    else if (!strcmp(sel, "z")) mask = MOTION_AXIS_Z;
    else { cli_sendl("usage: axis zero [x|y|z|all]"); return; }

    rc = Motion_SetZero(mask);
    if (rc == MOTION_OK) {
        cli_sendl("ZERO done; selected axis coordinates now 0 (negative allowed)");
    } else if (rc == MOTION_ERR_BUSY) {
        cli_sendl("ERR: axis busy; stop before zero");
    } else if (rc == MOTION_ERR_NOT_READY) {
        cli_sendl("ERR: axis zero rejected (node/freshness/static/fault)");
    } else {
        cli_str("ERR: axis zero rc="); cli_i32(rc); cli_sendl("");
    }
}

static void cli_motion_clear(void)
{
    int rc = Motion_ClearFault();
    if (rc == MOTION_OK) {
        cli_sendl("OK clear (IDLE; explicit health-gated recovery)");
    } else if (rc == MOTION_ERR_BUSY) {
        cli_sendl("ERR: clear busy; stop active motion first");
    } else if (rc == MOTION_ERR_NOT_READY) {
        cli_sendl("ERR: clear rejected: wait fresh feedback/stopped axes; "
                  "group latch needs 'group reset'");
    } else {
        cli_str("ERR: clear rc="); cli_i32(rc); cli_sendl("");
    }
}

static void cli_axis(char *arg)
{
    char *p = arg;
    char *t1 = tok(&p);
    char *t2 = tok(&p);
    char *t3 = tok(&p);
    char *t4 = tok(&p);

    if (!t1 || !strcmp(t1, "status")) { cli_axis_status(); return; }
    if (!strcmp(t1, "clear")) {
        if (t2) { cli_sendl("usage: axis clear"); return; }
        cli_motion_clear();
        return;
    }
    if (!strcmp(t1, "zero")) {
        if (t3) { cli_sendl("usage: axis zero [x|y|z|all]"); return; }
        cli_axis_zero(t2);
        return;
    }
    if (!t2 || !t3) { cli_sendl("usage: axis <x_cm> <y_cm> <z_cm> (X/Y >= 0)"); return; }
    if (t4) { cli_sendl("ERR: axis <x> <y> <z> (roll reserved)"); return; }
    {
        float x, y, z;
        if (!parse_float_strict(t1, &x) || !parse_float_strict(t2, &y) ||
            !parse_float_strict(t3, &z)) {
            cli_sendl("ERR: axis values must be finite numbers");
            return;
        }
        cli_axis_move(x, y, z);
    }
}

/* ========================================================================= */
/*  v1.5 组命令                                                               */
/* ========================================================================= */
static void cli_group(char *arg)
{
    char *p = arg;
    char *sub = tok(&p);
    char *t;
    uint32_t gid;

    if (!s_g) { cli_sendl("ERR: group not bound"); return; }
    if (!sub) { cli_sendl("usage: group init|move|status|stop|reset|cfg|limit"); return; }

    if (!strcmp(sub, "init")) {
        uint8_t ids[CAN_GROUP_MAX_MEMBERS];
        uint8_t n = 0, i, j;

        t = tok(&p);
        if (!t || !parse_u32(t, 0, 1u, 255u, &gid)) {
            cli_sendl("usage: group init <gid 1..255> <id...>");
            return;
        }

        while ((t = tok(&p)) != 0) {
            uint8_t id;
            if (n >= CAN_GROUP_MAX_MEMBERS) {
                cli_sendl("ERR: too many members");
                return;
            }
            if (!parse_node_id(t, &id)) {
                cli_sendl("ERR: member id must be 1..127");
                return;
            }
            for (j = 0; j < n; j++)
                if (ids[j] == id) { cli_sendl("ERR: duplicate member id"); return; }
            ids[n++] = id;
        }
        if (n == 0) { cli_sendl("ERR: no member"); return; }
        if (Motion_GroupMembersConflict(ids, n)) {
            cli_sendl("ERR: new group members conflict with active automatic motion");
            return;
        }

        /* 原子提交: 先用当前 gid 验证/重设成员, 成功后才改 group_id.
           失败绝不破坏正在运行的组. */
        if (!CanGroup_SetMembers(s_g, ids, n)) {
            cli_sendl("ERR: group busy/fault, identity unchanged");
            return;
        }
        s_g->group_id = (uint8_t)gid;
        CanGroup_Configure(s_g);

        cli_str("OK group "); cli_dec(gid); cli_str(" members=");
        for (i = 0; i < n; i++) { cli_dec(ids[i]); cli_str(" "); }
        cli_sendl("");
        return;
    }

    if (!strcmp(sub, "move")) {
        float turns[CAN_GROUP_MAX_MEMBERS] = {0};
        uint8_t found[CAN_GROUP_MAX_MEMBERS] = {0};
        uint8_t i, ok = 1;

        if (Motion_GroupMembersConflict(s_g->members, s_g->count)) {
            cli_sendl("ERR: group members conflict with active automatic motion");
            return;
        }
        while ((t = tok(&p)) != 0) {
            uint8_t id;
            char *tt = tok(&p);
            float tv;

            if (!tt) { cli_sendl("usage: group move <id> <turns> ..."); return; }
            if (!parse_node_id(t, &id)) {
                cli_sendl("ERR: invalid node id");
                return;
            }
            if (!parse_float_strict(tt, &tv)) {
                cli_sendl("ERR: turns must be finite");
                return;
            }
            for (i = 0; i < s_g->count; i++) if (s_g->members[i] == id) break;
            if (i >= s_g->count) { cli_sendl("ERR: not a group member"); return; }
            if (found[i]) { cli_sendl("ERR: duplicate member in group move"); return; }
            turns[i] = tv;
            found[i] = 1u;
        }
        for (i = 0; i < s_g->count; i++) if (!found[i]) ok = 0u;
        if (!ok) { cli_sendl("ERR: every member needs a turn value"); return; }

        if (CanGroup_MoveTurns(s_g, turns, CanPort_TickMs())) {
            cli_str("OK group move seq="); cli_dec(s_g->seq); cli_sendl("");
        } else {
            cli_sendl("ERR: group not ready (requires v1.5/cfg/healthy members)");
        }
        return;
    }

    if (!strcmp(sub, "status")) {
        uint8_t i;
        cli_str("group="); cli_dec(s_g->group_id);
        cli_str(" state="); cli_str(CanGroup_StateStr(s_g->state));
        cli_str(" seq=");  cli_dec(s_g->seq);
        cli_str(" cfg=");  cli_dec(s_g->cfg_mask);
        cli_str(" unsupported="); cli_dec(s_g->unsupported_mask);
        cli_str(" ready="); cli_dec(s_g->ready_mask);
        cli_str(" commit="); cli_dec(s_g->committed_mask);
        if (s_g->startup_pending) cli_str(" startup=1");
        if (s_g->reset_pending) cli_str(" reset=1");
        cli_str(" hb_stop="); cli_dec(s_g->stop_on_hb_stale);
        cli_str(" hb_stale="); cli_dec(s_g->hb_stale_mask);
        cli_str(" stop="); cli_str(CanGroup_StopStr(s_g->stop_reason));
        cli_sendl("");
        if (s_g->sync_err_valid) {
            cli_str("  sync_err="); cli_i32(s_g->sync_err_mdeg); cli_str(" mdeg"); cli_sendl("");
        }
        if (s_g->fault_log_count) {
            const CanGroupFaultLog *l =
                &s_g->fault_log[(s_g->fault_log_head + CAN_GROUP_FAULT_LOG_DEPTH - 1u)
                                % CAN_GROUP_FAULT_LOG_DEPTH];
            cli_str("  lastfault t="); cli_dec(l->ms);
            cli_str(" seq="); cli_dec(l->seq);
            cli_str(" reason="); cli_str(CanGroup_StopStr((CanGroupStopReason)l->reason));
            cli_str(" src="); cli_str(CanGroup_FaultSrcStr(l->source));
            cli_str(" node="); cli_dec(l->node);
            cli_str(" ack="); cli_hex16(l->ack);
            cli_str(" nmt="); cli_str(CanMaster_StateStr((CanNodeState)l->nmt_state));
            cli_str(" hb="); cli_dec(l->hb_stale);
            cli_sendl("");
            cli_str("    hb_age="); cli_dec(l->hb_age_ms); cli_str("ms");
            cli_str(" hb_cnt="); cli_dec(l->hb_count);
            cli_str(" fb_age="); cli_dec(l->fb_age_ms); cli_str("ms");
            cli_sendl("");
            cli_str("    code="); cli_hex16(l->fault_code);
            cli_str(" sw="); cli_hex16(l->status_word);
            cli_str(" pos="); cli_i32(l->pos0); cli_str("/"); cli_i32(l->pos1);
            cli_str(" sync="); cli_i32(l->sync_err);
            cli_sendl("");
        }
        for (i = 0; i < s_g->count; i++) {
            CanNode *n = CanMaster_Find(s_m, s_g->members[i]);
            cli_str("  id="); cli_dec(s_g->members[i]);
            if (n) {
                cli_str(" state="); cli_str(CanMaster_StateStr(n->state));
                cli_str(" ver=");   cli_hex32(n->proto_ver);
                cli_str(" pstate="); cli_str(pid_state_str(n->status_word));
                cli_str(" pos=");   cli_i32(n->pos_cont_mdeg);
                cli_str(" fault="); cli_hex16(n->fault_code);
                cli_str(" gid=");   cli_dec(n->group_id);
                cli_str(" cfg=");   cli_dec(n->group_cfg_done);
                cli_str(" cap=");   cli_dec(n->sync_cap);
            } else {
                cli_str(" (no node)");
            }
            cli_sendl("");
        }
        return;
    }

    if (!strcmp(sub, "fault")) {
        uint8_t k, n = s_g->fault_log_count;
        for (k = 0; k < n; k++) {
            const CanGroupFaultLog *l =
                &s_g->fault_log[(s_g->fault_log_head + CAN_GROUP_FAULT_LOG_DEPTH - n + k)
                                % CAN_GROUP_FAULT_LOG_DEPTH];
            cli_str("fault t="); cli_dec(l->ms);
            cli_str(" seq="); cli_dec(l->seq);
            cli_str(" reason="); cli_str(CanGroup_StopStr((CanGroupStopReason)l->reason));
            cli_str(" src="); cli_str(CanGroup_FaultSrcStr(l->source));
            cli_str(" node="); cli_dec(l->node);
            cli_str(" ack="); cli_hex16(l->ack);
            cli_sendl("");
            cli_str("  gstate="); cli_str(CanGroup_StateStr((CanGroupState)l->group_state));
            cli_str(" nstate="); cli_str(CanMaster_StateStr((CanNodeState)l->node_state));
            cli_str(" nmt="); cli_str(CanMaster_StateStr((CanNodeState)l->nmt_state));
            cli_str(" hb="); cli_dec(l->hb_stale);
            cli_sendl("");
            cli_str("  hb_age="); cli_dec(l->hb_age_ms); cli_str("ms");
            cli_str(" hb_cnt="); cli_dec(l->hb_count);
            cli_str(" fb_age="); cli_dec(l->fb_age_ms); cli_str("ms");
            cli_sendl("");
            cli_str("  code="); cli_hex16(l->fault_code);
            cli_str(" sw="); cli_hex16(l->status_word);
            cli_str(" pos="); cli_i32(l->pos0); cli_str("/"); cli_i32(l->pos1);
            cli_str(" sync="); cli_i32(l->sync_err);
            cli_sendl("");
        }
        if (!n) cli_sendl("no group fault logged");
        return;
    }

    if (!strcmp(sub, "stop")) {
        /* 只取消与真实组成员重叠的活动自动请求 */
        Motion_ManualStopGroup(s_g->members, s_g->count);
        CanGroup_Stop(s_g, CAN_GROUP_STOP_USER, CanPort_TickMs());
        cli_sendl("OK group stop");
        return;
    }
    if (!strcmp(sub, "reset")) {
        Motion_ManualStopGroup(s_g->members, s_g->count);
        CanGroup_Reset(s_g);
        cli_sendl("OK group reset");
        return;
    }
    if (!strcmp(sub, "hb")) {
        uint32_t v;
        if (Motion_GroupMembersConflict(s_g->members, s_g->count)) {
            cli_sendl("ERR: group members conflict with active automatic motion");
            return;
        }
        t = tok(&p);
        if (t && parse_u32(t, 0, 0u, 1u, &v) && !tok(&p)) {
            s_g->stop_on_hb_stale = (uint8_t)v;
            cli_str("OK group hb_stop="); cli_dec(s_g->stop_on_hb_stale); cli_sendl("");
        } else {
            cli_sendl("usage: group hb <0|1>  0=degrade 1=stop");
        }
        return;
    }
    if (!strcmp(sub, "cfg")) {
        if (Motion_GroupMembersConflict(s_g->members, s_g->count)) {
            cli_sendl("ERR: group members conflict with active automatic motion");
            return;
        }
        CanGroup_Configure(s_g);
        cli_sendl("OK group cfg (async)");
        return;
    }
    if (!strcmp(sub, "limit")) {
        int32_t v;
        if (Motion_GroupMembersConflict(s_g->members, s_g->count)) {
            cli_sendl("ERR: group members conflict with active automatic motion");
            return;
        }
        t = tok(&p);
        if (t && parse_i32(t, 0, &v) && !tok(&p)) {
            s_g->sync_err_limit_mdeg = v;
            cli_sendl("OK group limit");
        } else {
            cli_sendl("usage: group limit <mdeg>");
        }
        return;
    }

    cli_sendl("ERR: unknown group cmd");
}

/* ========================================================================= */
/*  命令解析                                                                  */
/* ========================================================================= */
/* 固定步骤表 CLI；与 can_cli.c 共用已有的严格参数解析和输出函数。 */
static void cli_pick_result(int rc)
{
    if(rc==PICK_OK) { cli_sendl("OK pick"); return; }
    cli_str("ERR pick rc="); cli_i32(rc); cli_str(" ");
    switch(rc) {
    case PICK_ERR_PARAM: cli_sendl("invalid row/config; fill table first"); break;
    case PICK_ERR_BUSY: cli_sendl("task or motion busy"); break;
    case PICK_ERR_ZERO: cli_sendl("zero missing; use pick zero at suction height for XYZ; R uses encoder zero"); break;
    case PICK_ERR_MAGNET: cli_sendl("magnet output mapping not ready"); break;
    case PICK_ERR_STATE: cli_sendl("stop/recover, then pick reset"); break;
    default: cli_sendl("nodes/config/feedback not ready"); break;
    }
}
static void cli_pick_row(uint16_t i,const PickRow *r)
{
    cli_dec((uint32_t)i+1u); cli_str("  ");
    cli_float((float)r->x_mm); cli_str("  ");
    cli_float((float)r->y_mm); cli_str("  ");
    cli_float((float)r->deg); cli_str("  ");
    cli_float((float)r->place_x_mm); cli_str("  ");
    cli_float((float)r->place_y_mm); cli_sendl("");
}
static void cli_pick(char *arg)
{
    char *p=arg,*sub=tok(&p),*t;
    uint32_t i;
    if(!sub || !strcmp(sub,"status")) {
        PickStatus st;
        if(tok(&p)) { cli_sendl("usage: pick status"); return; }
        Pick_GetStatus(&st,CanPort_TickMs());
        cli_str("pick state="); cli_str(Pick_StateName(st.state));
        cli_str(" job="); cli_dec(st.job_id);
        cli_str(" row="); cli_dec((uint32_t)st.row+1u);
        cli_str(" count="); cli_dec(st.row_count);
        cli_str(" step="); cli_str(Pick_StepName(st.step));
        cli_str(" completed="); cli_dec(st.completed_rows);
        cli_str(" zeroXYZ="); cli_dec(st.zero_ready);
        cli_str(" zeroZ="); cli_dec(st.z_zero_ready);
        cli_str(" magnet_ready="); cli_dec(st.magnet_ready);
        cli_str(" fault="); cli_i32(st.fault);
        cli_str(" elapsed="); cli_dec(st.elapsed_ms); cli_sendl("ms");
        return;
    }
    if(!strcmp(sub,"table")) {
        if(tok(&p)) { cli_sendl("usage: pick table"); return; }
        cli_sendl("row  grab_x_mm  grab_y_mm  absolute_deg  place_x_mm  place_y_mm");
        for(i=0u;i<Pick_RowCount();i++) {
            PickRow r;
            if(Pick_GetRow((uint16_t)i,&r)==PICK_OK) cli_pick_row((uint16_t)i,&r);
        }
        cli_str("rows="); cli_dec(Pick_RowCount()); cli_str(" capacity="); cli_dec(PICK_MAX_ROWS); cli_sendl("");
        return;
    }
    if(!strcmp(sub,"plan")) {
        if(tok(&p)) { cli_sendl("usage: pick plan"); return; }
        cli_sendl("PREVIEW ONLY: first-row template; later rows start at XY_GRAB");
        for(i=0u;i<Pick_StepCount();i++) {
            cli_dec(i+1u); cli_str(" "); cli_sendl(Pick_StepName((uint8_t)i));
        }
        cli_sendl("Z work=0mm (pick zero); travel=6mm; rows stay raised; batch end=0mm");
        cli_sendl("R uses encoder zero; targets +/-180deg; final XY_HOME then Z_ZERO_END run once after all rows");
        return;
    }
    if(!strcmp(sub,"row")) {
        float v[5]; PickRow r;
        t=tok(&p);
        if(!t || !parse_u32(t,10,1u,PICK_MAX_ROWS,&i)) {
            cli_sendl("usage: pick row <1..16> <x_mm> <y_mm> <deg> <place_x_mm> <place_y_mm>"); return;
        }
        {
            uint8_t k;
            for(k=0u;k<5u;k++) {
                t=tok(&p);
                if(!t || !parse_float_strict(t,&v[k])) { cli_sendl("ERR: five finite row values required"); return; }
            }
        }
        if(tok(&p)) { cli_sendl("ERR: too many row values"); return; }
        r.x_mm=v[0]; r.y_mm=v[1]; r.deg=v[2]; r.place_x_mm=v[3]; r.place_y_mm=v[4];
        cli_pick_result(Pick_SetRow((uint16_t)(i-1u),&r));
        return;
    }
    if(tok(&p)) { cli_sendl("ERR: unexpected argument"); return; }
    if(!strcmp(sub,"zero")) cli_pick_result(Pick_Zero());
    else if(!strcmp(sub,"start")) cli_pick_result(Pick_Start(CanPort_TickMs()));
    else if(!strcmp(sub,"stop")) { Pick_Stop(CanPort_TickMs()); cli_sendl("OK pick stop requested"); }
    else if(!strcmp(sub,"reset")) cli_pick_result(Pick_Clear());
    else if(!strcmp(sub,"clearrows")) cli_pick_result(Pick_ClearRows());
    else cli_sendl("usage: pick status|table|plan|row|zero|start|stop|reset|clearrows");
}

static void cli_vision(char *arg)
{
    char *p=arg,*sub=tok(&p),*value;
    uint32_t session;
    int rc;
    if(!sub || !strcmp(sub,"status")) {
        VisionStatus vs; TrajectoryStatus ts;
        if(tok(&p)) {cli_sendl("usage: vision status"); return;}
        Vision_GetStatus(&vs); Trajectory_GetStatus(&ts);
        cli_str("vision="); cli_str(Vision_StateName(vs.state));
        cli_str(" session="); cli_dec(vs.session); cli_str(" seq="); cli_dec(vs.seq);
        cli_str(" mode="); cli_str(vs.execute_requested?"RUN":"PREVIEW");
        cli_str(" have_result="); cli_dec(vs.have_result);
        cli_str(" ack="); cli_dec(vs.acknowledged); cli_str(" retries="); cli_dec(vs.retries);
        cli_str(" error="); cli_i32(vs.error); cli_str(" results="); cli_dec(vs.accepted_results);
        cli_str(" rejected="); cli_dec(vs.rejected_frames);
        cli_str(" duplicates="); cli_dec(vs.duplicate_results);
        cli_str(" tx_errors="); cli_dec(vs.tx_errors);
        cli_str(" crc_errors="); cli_dec(vs.crc_errors);
        cli_str(" format_errors="); cli_dec(vs.format_errors);
        cli_str(" frame_timeouts="); cli_dec(vs.frame_timeouts); cli_sendl("");
        cli_str("trajectory="); cli_str(Trajectory_StateName(ts.state));
        cli_str(" count="); cli_dec(ts.count); cli_str(" error="); cli_i32(ts.error);
        cli_str(" motion="); cli_dec(ts.motion_id); cli_sendl("");
        return;
    }
    if(!strcmp(sub,"result")) {
        VisionResult result; VisionStatus vs; uint8_t i;
        if(tok(&p)) {cli_sendl("usage: vision result"); return;}
        if(!Vision_GetResult(&result)) {cli_sendl("No validated result for current request"); return;}
        Vision_GetStatus(&vs);
        cli_str("validated=1 mode="); cli_str(vs.execute_requested?"RUN":"PREVIEW");
        cli_str(" session="); cli_dec(vs.session); cli_str(" seq="); cli_dec(vs.seq);
        cli_str(" result_status="); cli_dec(result.status); cli_str(" count="); cli_dec(result.count); cli_sendl("");
        cli_sendl("row start_x_mm start_y_mm end_x_mm end_y_mm absolute_deg");
        for(i=0u;i<result.count;i++) {
            const VisionTarget *t=&result.targets[i];
            cli_dec(i+1u); cli_str(" "); cli_float(t->start_x/100.0f);
            cli_str(" "); cli_float(t->start_y/100.0f);
            cli_str(" "); cli_float(t->end_x/100.0f);
            cli_str(" "); cli_float(t->end_y/100.0f);
            cli_str(" "); cli_float(t->deg/100.0f); cli_sendl("");
        }
        return;
    }
    if(!strcmp(sub,"stop")) {
        if(tok(&p)) {cli_sendl("usage: vision stop"); return;}
        Vision_Cancel(); Trajectory_Stop(CanPort_TickMs()); Pick_Stop(CanPort_TickMs());
        cli_sendl("OK vision cancelled; trajectory stopping"); return;
    }
    if(Trajectory_IsActive() || Pick_IsActive() || Motion_IsActive()) {
        cli_sendl("ERR: motion/trajectory busy"); return;
    }
    if(!strcmp(sub,"hello")) {
        value=tok(&p);
        if(!value || tok(&p) || !parse_u32(value,0,1u,UINT32_MAX,&session)) {
            cli_sendl("usage: vision hello <fresh_nonzero_session_u32>"); return;
        }
        rc=Vision_Handshake(session,CanPort_TickMs());
    } else if(!strcmp(sub,"preview")) {
        if(tok(&p)) {cli_sendl("usage: vision preview"); return;}
        rc=Vision_Preview(CanPort_TickMs());
    } else if(!strcmp(sub,"detect")) {
        if(tok(&p)) {cli_sendl("usage: vision detect"); return;}
        rc=Trajectory_Ready();
        if(rc) {cli_str("ERR: trajectory not ready rc="); cli_i32(rc); cli_sendl(""); return;}
        rc=Vision_Detect(CanPort_TickMs());
    } else {cli_sendl("usage: vision hello <session>|preview|detect|result|status|stop"); return;}
    if(rc) {cli_str("ERR vision rc="); cli_i32(rc); cli_sendl("");}
    else cli_sendl("OK vision request queued; use vision status");
}

static void cli_job(char *arg)
{
    int rc;
    if(!strcmp(arg,"status")) {
        JobStatus js;Job_GetStatus(&js,CanPort_TickMs());
        cli_str("job=");cli_str(Job_StateName(js.state));
        cli_str(" cached=");cli_dec(js.have_result);cli_str(" count=");cli_dec(js.count);
        cli_str(" auto=");cli_dec(js.automatic);cli_str(" session=");cli_dec(js.session);
        cli_str(" consumed=");cli_dec(js.consumed);cli_str(" result_id=");cli_dec(js.result_id);
        cli_str(" error=");cli_i32(js.error);cli_str(" stop_error=");cli_i32(js.stop_error);
        cli_str(" elapsed=");cli_dec(js.elapsed_ms);cli_sendl("ms");
        if(js.fault.valid) {
            cli_str("  first_fault phase=");cli_str(Job_StateName(js.fault.phase));
            cli_str(" source=");cli_str(Job_SourceName(js.fault.source));cli_str(" node=");cli_dec(js.fault.node);
            cli_str(" code=");cli_hex16(js.fault.code);cli_str(" reg=");cli_hex16(js.fault.reg);
            cli_str(" status=");cli_hex16(js.fault.status);cli_str(" detail=");cli_hex16(js.fault.detail);
            cli_str(" pick_step=");cli_str(js.fault.pick_step==255u?"NONE":Pick_StepName(js.fault.pick_step));
            cli_str(" at=");cli_dec(js.fault.at_ms);cli_sendl("ms");
        }
        return;
    }
    if(!strcmp(arg,"stop")) {Job_Stop(CanPort_TickMs());cli_sendl("OK job stopping");return;}
    if(!strcmp(arg,"start")) rc=Job_Capture(CanPort_TickMs(),1u);
    else if(!strcmp(arg,"capture")) rc=Job_Capture(CanPort_TickMs(),0u);
    else if(!strcmp(arg,"execute")) rc=Job_Execute(CanPort_TickMs());
    else if(!strcmp(arg,"clear")) rc=Job_Clear();
    else {cli_sendl("usage: job start|capture|execute|status|stop|clear");return;}
    if(rc) {cli_str("ERR job rc=");cli_i32(rc);cli_sendl("");}
    else cli_sendl("OK job; use job status");
}

static void cli_init_session(char *arg)
{
    if(!strcmp(arg,"status")) {
        cli_str("init=");cli_str(CanMaster_SessionStateName(s_m));
        cli_str(" session=");cli_dec(s_m->session.session);
        cli_str(" cookie=");cli_dec(s_m->session.cookie);
        cli_str(" ack=");cli_dec(s_m->session.ack_mask);
        cli_str(" verified=");cli_dec(s_m->session.verified_mask);
        cli_str(" node=");cli_dec(s_m->session.fault_node);
        cli_str(" error=");cli_i32(s_m->session.error);cli_sendl("");
        if(s_m->session.state==CAN_SESSION_FAILED) {
            cli_str("  first_failure from=");cli_str(CanMaster_SessionFailureStateName(s_m));
            cli_str(" code=");cli_hex16(s_m->session.failed_code);cli_str(" reg=");cli_hex16(s_m->session.failed_reg);
            cli_str(" status=");cli_hex16(s_m->session.failed_status);cli_str(" at=");cli_dec(s_m->session.failed_at);cli_sendl("ms");
        }
        return;
    }
    if(*arg) {cli_sendl("usage: init [status]");return;}
    if(Pick_IsActive() || Motion_IsActive() || Trajectory_IsActive() ||
       Vision_IsWaiting() || CanMaster_IsGroupActive(s_m)) {
        cli_sendl("ERR: stop active task before init");return;
    }
    if(CanMaster_RequestInit(s_m,CanPort_TickMs())!=0) {
        cli_sendl("ERR: init busy; wait stationary axes and SDO completion");return;
    }
    cli_sendl("OK init requested; use init status; motion waits for READY");
}

static void cli_process(char *line)
{
    char *cmd = line;
    char *arg;
    char *p, *t1, *t2, *t3;


    while (*cmd == ' ' || *cmd == '\t') cmd++;
    arg = cmd;
    while (*arg && *arg != ' ' && *arg != '\t') arg++;
    if (*arg) { *arg = '\0'; arg++; }
    while (*arg == ' ' || *arg == '\t') arg++;

    if (cmd[0] == '\0') return;
    if (!strcmp(cmd,"job")) {cli_job(arg);return;}
    if (Job_IsActive()) {
        if (!strcmp(cmd,"stop") || (!strcmp(cmd,"pick") && !strcmp(arg,"stop")) ||
            (!strcmp(cmd,"vision") && !strcmp(arg,"stop")) || (!strcmp(cmd,"group") && !strcmp(arg,"stop"))) {
            Job_Stop(CanPort_TickMs());cli_sendl("OK job stopping");return;
        }
        if (strcmp(cmd,"help") && strcmp(cmd,"?") && strcmp(cmd,"can") && strcmp(cmd,"nodes") && strcmp(cmd,"node") &&
            !(!strcmp(cmd,"job") && !strcmp(arg,"status")) &&
            !(!strcmp(cmd,"init") && !strcmp(arg,"status")) &&
            !(!strcmp(cmd,"vision") && (!strcmp(arg,"status") || !strcmp(arg,"result"))) &&
            !(!strcmp(cmd,"pick") && (!strcmp(arg,"status") || !strcmp(arg,"table") || !strcmp(arg,"plan"))) &&
            !(!strcmp(cmd,"axis") && !strcmp(arg,"status")) && !(!strcmp(cmd,"group") && !strcmp(arg,"status"))) {
            cli_sendl("ERR: job owns motion/vision; use job stop");return;
        }
    }
    if (!strcmp(cmd,"init")) {cli_init_session(arg);return;}
    if (!strcmp(cmd,"vision")) { cli_vision(arg); return; }
    if (Trajectory_IsActive() || Vision_IsWaiting()) {
        if (!strcmp(cmd,"stop") || (!strcmp(cmd,"group") && !strcmp(arg,"stop")) ||
            (!strcmp(cmd,"pick") && !strcmp(arg,"stop"))) {
            Vision_Cancel(); Trajectory_Stop(CanPort_TickMs()); Pick_Stop(CanPort_TickMs());
            cli_sendl("OK vision cancelled; trajectory stopping"); return;
        }
        if (strcmp(cmd,"help") && strcmp(cmd,"?") && strcmp(cmd,"can") &&
            strcmp(cmd,"nodes") && strcmp(cmd,"node") &&
            !(!strcmp(cmd,"pick") && (!strcmp(arg,"status") || !strcmp(arg,"table") || !strcmp(arg,"plan"))) &&
            !(!strcmp(cmd,"axis") && !strcmp(arg,"status")) &&
            !(!strcmp(cmd,"group") && !strcmp(arg,"status"))) {
            cli_sendl("ERR: vision/trajectory owns axes; use vision stop"); return;
        }
    }
    if (!strcmp(cmd,"pick")) { cli_pick(arg); return; }
    if (Pick_IsActive()) {
        if (!strcmp(cmd,"stop") || (!strcmp(cmd,"group") && !strcmp(arg,"stop"))) {
            Pick_Stop(CanPort_TickMs()); cli_sendl("OK pick stopping all participating axes"); return;
        }
        if (strcmp(cmd,"help") && strcmp(cmd,"?") && strcmp(cmd,"can") &&
            strcmp(cmd,"nodes") && strcmp(cmd,"node") &&
            !(!strcmp(cmd,"axis") && !strcmp(arg,"status")) &&
            !(!strcmp(cmd,"group") && !strcmp(arg,"status"))) {
            cli_sendl("ERR: pick task owns axes; use pick stop before manual commands"); return;
        }
    }

    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) { cli_help(); return; }
    if (!strcmp(cmd, "can"))   { cli_can();   return; }
    if (!strcmp(cmd, "nodes")) { cli_nodes(); return; }
    if (!strcmp(cmd, "scan"))  { cli_scan();  return; }
    if (!strcmp(cmd, "clear")) {
        cli_motion_clear();
        return;
    }
    if (!strcmp(cmd, "group")) { cli_group(arg); return; }

    if (!strcmp(cmd, "node")) {
        uint8_t nid;
        p = arg; t1 = tok(&p);
        if (t1 && parse_node_id(t1, &nid) && !tok(&p)) cli_node_detail(nid);
        else cli_sendl("usage: node <id 1..127>");
        return;
    }
    if (!strcmp(cmd, "speed")) {
        uint8_t nid;
        float dps;
        int rc;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_float_strict(t2, &dps)) {
            cli_sendl("usage: speed <id> <max_deg/s>");
            return;
        }
        rc = CanMaster_UpdateSpeed(s_m, nid, dps);
        if (rc) { cli_sendl("ERR: speed requires a running v1.5 single-axis move"); return; }
        cli_sendl("OK speed updated");
        return;
    }
    if (!strcmp(cmd, "pos")) {
        uint8_t nid;
        float deg;
        int32_t mdeg;
        int rc;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p)) { cli_sendl("usage: pos <id> <deg>"); return; }
        if (!parse_node_id(t1, &nid)) { cli_sendl("ERR: node id must be 1..127"); return; }
        if (!parse_float_strict(t2, &deg)) { cli_sendl("ERR: deg must be finite"); return; }
        if (!cli_deg_to_mdeg_checked(deg, &mdeg)) {
            cli_sendl("ERR: deg out of int32 mdeg range"); return;
        }
        if (!Motion_ManualMotionAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; stop/clear first"); return;
        }
        if (group_motion_locked() || node_in_busy_group(nid)) {
            cli_sendl("ERR: group locked; use stop or group reset"); return;
        }
        rc = CanMaster_SendTarget(s_m, nid, mdeg);
        if (rc != 0) { cli_str("ERR: pos rejected rc="); cli_i32(rc); cli_sendl(""); return; }
        cli_str("OK pos "); cli_dec(nid); cli_str(" "); cli_float(deg); cli_sendl("");
        return;
    }
    if (!strcmp(cmd, "cw") || !strcmp(cmd, "ccw")) {
        uint8_t nid;
        float turns, rpm = 0.0f;
        int rc;
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (!t1 || !t2 || tok(&p)) { cli_sendl("usage: cw|ccw <id> <turns> [rpm]"); return; }
        if (!parse_node_id(t1, &nid)) { cli_sendl("ERR: node id must be 1..127"); return; }
        if (!parse_float_strict(t2, &turns)) { cli_sendl("ERR: turns must be finite"); return; }
        if (t3 && !parse_float_strict(t3, &rpm)) { cli_sendl("ERR: rpm must be finite"); return; }
        if (!Motion_ManualMotionAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; stop/clear first"); return;
        }
        if (group_motion_locked() || node_in_busy_group(nid)) {
            cli_sendl("ERR: group locked; use stop or group reset"); return;
        }
        if (!strcmp(cmd, "cw")) turns = -turns;
        rc = CanMaster_MoveTurnsRpm(s_m, nid, turns, rpm);
        if (rc != 0) { cli_str("ERR: move rejected rc="); cli_i32(rc); cli_sendl(""); return; }
        cli_str("OK "); cli_str(cmd); cli_str(" "); cli_dec(nid);
        cli_str(" "); cli_float(turns); cli_str(" turns");
        if (rpm > 0.0f) { cli_str(" @"); cli_float(rpm); cli_str(" rpm"); }
        else            { cli_str(" (speed unlimited)"); }
        cli_sendl("");
        return;
    }
    if (!strcmp(cmd, "move")) {
        uint8_t nid;
        float turns, rpm = 0.0f;
        int rc;
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (!t1 || !t2 || tok(&p)) {
            cli_sendl("usage: move <id> <signed_turns> [rpm]  (+=ccw, -=cw)"); return;
        }
        if (!parse_node_id(t1, &nid)) { cli_sendl("ERR: node id must be 1..127"); return; }
        if (!parse_float_strict(t2, &turns)) { cli_sendl("ERR: turns must be finite"); return; }
        if (t3 && !parse_float_strict(t3, &rpm)) { cli_sendl("ERR: rpm must be finite"); return; }
        if (!Motion_ManualMotionAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; stop/clear first"); return;
        }
        if (group_motion_locked() || node_in_busy_group(nid)) {
            cli_sendl("ERR: group locked; use stop or group reset"); return;
        }
        rc = CanMaster_MoveTurnsRpm(s_m, nid, turns, rpm);
        if (rc != 0) { cli_str("ERR: move rejected rc="); cli_i32(rc); cli_sendl(""); return; }
        cli_str("OK move "); cli_dec(nid);
        cli_str(" "); cli_float(turns); cli_str(" turns");
        if (rpm > 0.0f) { cli_str(" @"); cli_float(rpm); cli_str(" rpm"); }
        cli_sendl("");
        return;
    }
    if (!strcmp(cmd, "ol")) {
        uint8_t nid;
        float dps;
        int rc;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p)) {
            cli_sendl("usage: ol <id> <deg/s>  (0=stop, PID off)"); return;
        }
        if (!parse_node_id(t1, &nid)) { cli_sendl("ERR: node id must be 1..127"); return; }
        if (!parse_float_strict(t2, &dps)) { cli_sendl("ERR: deg/s must be finite"); return; }
        if (!Motion_ManualMotionAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; stop/clear first"); return;
        }
        if (group_motion_locked() || node_in_busy_group(nid)) {
            cli_sendl("ERR: group locked; use stop or group reset"); return;
        }
        rc = CanMaster_SetOpenLoopDps(s_m, nid, dps);
        if (rc != 0) { cli_str("ERR: ol rejected rc="); cli_i32(rc); cli_sendl(""); return; }
        cli_str("OK ol "); cli_dec(nid); cli_str(" "); cli_float(dps); cli_sendl(" deg/s (PID off)");
        return;
    }
    if (!strcmp(cmd, "axis")) {
        cli_axis(arg);
        return;
    }
    if (!strcmp(cmd, "roll")) {
        cli_sendl("ERR: roll axis (motor5) not implemented");
        return;
    }
    if (!strcmp(cmd, "stop")) {
        uint32_t nid;
        p = arg; t1 = tok(&p);
        if (!t1 || tok(&p) || !parse_u32(t1, 0, 0u, 127u, &nid)) {
            cli_sendl("usage: stop <id 1..127>  (0=ALL via NMT)"); return;
        }
        if (nid == 0u) Motion_ManualStopAll();
        else           Motion_ManualStopNode((uint8_t)nid);
        if (nid == 0u) {
            int rc;
            if (s_g && (CanMaster_IsGroupActive(s_m) || s_g->reset_pending))
                CanGroup_Stop(s_g, CAN_GROUP_STOP_USER, CanPort_TickMs());
            rc = CanMaster_BroadcastStop(s_m);
            if (rc == 0) cli_sendl("OK stop ALL (NMT)");
            else cli_sendl("WARN: stop ALL pending retry (local motion invalidated)");
        } else if (node_in_busy_group((uint8_t)nid)) {
            CanGroup_Stop(s_g, CAN_GROUP_STOP_USER, CanPort_TickMs());
            cli_str("OK group stop (linked node "); cli_dec(nid); cli_sendl(")");
        } else {
            int rc = CanMaster_Stop(s_m, (uint8_t)nid);
            if (rc != 0) { cli_str("ERR: stop rc="); cli_i32(rc); cli_sendl(""); return; }
            cli_sendl("OK stop");
        }
        return;
    }
    if (!strcmp(cmd, "enable")) {
        uint32_t nid;
        p = arg; t1 = tok(&p);
        if (!t1 || tok(&p) || !parse_u32(t1, 0, 0u, 127u, &nid)) {
            cli_sendl("usage: enable <id 1..127>  (0=ALL via NMT)"); return;
        }
        if (nid == 0u) {
            if (Motion_IsActive()) {
                cli_sendl("ERR: automatic motion active; NMT enable ALL rejected");
                return;
            }
            if (CanMaster_IsGroupActive(s_m) ||
                (s_g && s_g->reset_pending)) {
                cli_sendl("ERR: group active; NMT enable ALL rejected");
                return;
            }
            if (CanMaster_SendNmt(s_m, CAN_NMT_START, 0) != 0) {
                cli_sendl("ERR: NMT enable ALL queue full");
                return;
            }
            cli_sendl("OK enable ALL (NMT)");
        } else {
            int rc;
            if (!Motion_ManualMotionAllowed((uint8_t)nid)) {
                cli_sendl("ERR: automatic motion active for this node; enable rejected");
                return;
            }
            rc = CanMaster_Enable(s_m, (uint8_t)nid);
            if (rc != 0) { cli_str("ERR: enable rc="); cli_i32(rc); cli_sendl(""); return; }
            cli_sendl("OK enable");
        }
        return;
    }
    if (!strcmp(cmd, "start") || !strcmp(cmd, "preop")) {
        uint8_t nid;
        uint8_t nmt = (cmd[0] == 's') ? CAN_NMT_START : CAN_NMT_PREOP;
        p = arg; t1 = tok(&p);
        if (!t1 || tok(&p) || !parse_node_id(t1, &nid)) {
            cli_sendl("usage: start|preop <id 1..127>"); return;
        }
        if (node_in_busy_group(nid)) {
            cli_sendl("ERR: group active; NMT start/preop for member rejected");
            return;
        }
        if (nmt == CAN_NMT_PREOP) {
            Motion_ManualStopNode(nid);
        } else if (Motion_NodeIsParticipating(nid)) {
            cli_sendl("ERR: automatic motion active for this node; start rejected");
            return;
        }
        if (CanMaster_SendNmt(s_m, nmt, nid) != 0) {
            cli_sendl("ERR: NMT queue full"); return;
        }
        cli_sendl((nmt == CAN_NMT_START) ? "OK NMT start" : "OK NMT preop");
        return;
    }
    if (!strcmp(cmd, "pkp") || !strcmp(cmd, "pki") || !strcmp(cmd, "pkd")) {
        uint8_t nid; float v;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_float_strict(t2, &v)) {
            cli_sendl("usage: pkp|pki|pkd <id 1..127> <finite v>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        {
            uint16_t ix = !strcmp(cmd, "pkp") ? MOTOR_OD_PID_KP :
                          !strcmp(cmd, "pki") ? MOTOR_OD_PID_KI : MOTOR_OD_PID_KD;
            sdo_write_float(nid, ix, v);
        }
        return;
    }
    if (!strcmp(cmd, "vmax")) {
        uint8_t nid; float v;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_float_strict(t2, &v)) {
            cli_sendl("usage: vmax <id 1..127> <finite deg/s>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        sdo_write_float(nid, MOTOR_OD_MAX_SPEED, v);
        return;
    }
    if (!strcmp(cmd, "ms")) {
        uint8_t nid; uint32_t v;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 0, 8u, 64u, &v) ||
            (v != 8u && v != 16u && v != 32u && v != 64u)) {
            cli_sendl("usage: ms <id 1..127> <8|16|32|64>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        sdo_write_byte(nid, MOTOR_OD_MICROSTEP, (uint8_t)v);
        return;
    }
    if (!strcmp(cmd, "mode")) {
        uint8_t nid; uint32_t v; CanNode *n;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 0, 0u, 1u, &v)) {
            cli_sendl("usage: mode <id 1..127> <0|1>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        n = CanMaster_Find(s_m, nid);
        if (!n || n->sdo_inflight) { cli_sendl("ERR: SDO busy/no node"); return; }
        s_mode_value[nid] = (uint8_t)v;
        if (CanMaster_SdoWrite(s_m, nid, MOTOR_OD_POS_MODE, 0, &s_mode_value[nid], 1,
                               cli_mode_write_done, &s_mode_value[nid]) != 0) {
            cli_sendl("ERR: SDO busy/no node"); return;
        }
        /* 未 ACK 前锁定相对运动; 不提前清旧 pos_mode/have_pos */
        n->mode_pending = 1u;
        cli_sendl("MODE write pending; relative motion blocked until ACK");
        return;
    }
    if (!strcmp(cmd, "profile")) {
        uint8_t nid; uint32_t v; CanNode *n;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 0, 0u, 1u, &v)) {
            cli_sendl("usage: profile <id 1..127> <0=gimbal|1=gantry>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        n = CanMaster_Find(s_m, nid);
        if (!n || n->sdo_inflight) { cli_sendl("ERR: SDO busy/no node"); return; }
        s_profile_value[nid] = (uint8_t)v;
        n->profile_manual = 1u;   /* 用户显式配置, 自动 profile 不得覆盖 */
        if (CanMaster_SdoWrite(s_m, nid, MOTOR_OD_PROFILE, 0, &s_profile_value[nid], 1,
                               cli_profile_write_done, &s_profile_value[nid]) != 0) {
            cli_sendl("ERR: SDO busy/no node"); return;
        }
        cli_sendl("PROFILE write pending; success commits only after ACK");
        return;
    }
    if (!strcmp(cmd, "cmdmode")) {
        uint8_t nid; uint32_t v;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 0, 0u, 1u, &v)) {
            cli_sendl("usage: cmdmode <id 1..127> <0=PTP|1=TRACKING>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        sdo_write_byte(nid, MOTOR_OD_CMD_MODE, (uint8_t)v);
        return;
    }
    if (!strcmp(cmd, "softmin") || !strcmp(cmd, "softmax")) {
        uint8_t nid; float v; int32_t mdeg;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_float_strict(t2, &v)) {
            cli_sendl("usage: softmin|softmax <id 1..127> <finite deg>"); return;
        }
        if (!cli_deg_to_mdeg_checked(v, &mdeg)) {
            cli_sendl("ERR: deg out of int32 mdeg range"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        {
            uint16_t ix = !strcmp(cmd, "softmin") ? MOTOR_OD_SOFT_MIN : MOTOR_OD_SOFT_MAX;
            sdo_write_i32(nid, ix, mdeg);
        }
        return;
    }
    if (!strcmp(cmd, "soften")) {
        uint8_t nid; uint32_t v;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 0, 0u, 1u, &v)) {
            cli_sendl("usage: soften <id 1..127> <0|1>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        sdo_write_byte(nid, MOTOR_OD_SOFT_EN, (uint8_t)v);
        return;
    }
    if (!strcmp(cmd, "linkto")) {
        uint8_t nid; uint32_t v;
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 0, 0u, 65535u, &v)) {
            cli_sendl("usage: linkto <id 1..127> <ms 0..65535>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        if (v == 0u)
            cli_sendl("WARN: user disables 0x2305 link watchdog (0) - no local comms stop guard");
        sdo_write_u16(nid, MOTOR_OD_LINK_TIMEOUT, (uint16_t)v);
        return;
    }
    if (!strcmp(cmd, "output")) {
        uint8_t nid;
        uint32_t channel, on;
        NodeOutput output;
        int rc;
        p=arg; t1=tok(&p); t2=tok(&p); t3=tok(&p);
        if (!t1 || !t2 || !t3 || tok(&p) || !parse_node_id(t1,&nid) ||
            !parse_u32(t2,0,0u,1u,&channel) || !parse_u32(t3,0,0u,1u,&on)) {
            cli_sendl("usage: output <id 1..127> <channel 0|1> <on 0|1>"); return;
        }
        if (!Motion_ManualSdoAllowed(nid) || node_in_busy_group(nid)) {
            cli_sendl("ERR: automatic motion/group owns this node"); return;
        }
        output.node_id=nid; output.channel=(uint8_t)channel;
        rc=NodeOutput_Set(s_m,&output,(uint8_t)on,cli_sdo_done,0);
        if (rc) { cli_str("ERR: output rejected rc="); cli_i32(rc); cli_sendl(""); }
        else cli_sendl("OK output queued; waiting for SDO ACK");
        return;
    }
    if (!strcmp(cmd, "rd") || !strcmp(cmd, "rf")) {
        uint8_t nid, sub = 0;
        uint32_t ixv;
        uint16_t ix;
        uint32_t sv;
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (!t1 || !t2 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 16, 0u, 0xFFFFu, &ixv)) {
            cli_sendl("usage: rd|rf <id 1..127> <index_hex> [sub]"); return;
        }
        ix = (uint16_t)ixv;
        if (t3 && (!parse_u32(t3, 0, 0u, 255u, &sv))) {
            cli_sendl("ERR: sub must be 0..255"); return;
        }
        if (t3) sub = (uint8_t)sv;
        if (CanMaster_SdoRead(s_m, nid, ix, sub,
                              (cmd[1] == 'f') ? cli_sdo_float_done : cli_sdo_done,
                              0) != 0)
            cli_sendl("ERR: SDO busy/no node");
        return;
    }
    if (!strcmp(cmd, "wr")) {
        uint8_t nid; uint32_t ixv; uint16_t ix; int32_t v;
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (!t1 || !t2 || !t3 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 16, 0u, 0xFFFFu, &ixv) || !parse_i32(t3, 0, &v)) {
            cli_sendl("usage: wr <id 1..127> <index_hex> <int32>"); return;
        }
        if (cli_reserved_od((uint16_t)ixv)) { cli_sendl("ERR: use mode/profile command"); return; }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        ix = (uint16_t)ixv;
        sdo_write_i32(nid, ix, v);
        return;
    }
    if (!strcmp(cmd, "wf")) {
        uint8_t nid; uint32_t ixv; uint16_t ix; float v;
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (!t1 || !t2 || !t3 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 16, 0u, 0xFFFFu, &ixv) || !parse_float_strict(t3, &v)) {
            cli_sendl("usage: wf <id 1..127> <index_hex> <finite float>"); return;
        }
        if (cli_reserved_od((uint16_t)ixv)) { cli_sendl("ERR: use mode/profile command"); return; }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        ix = (uint16_t)ixv;
        sdo_write_float(nid, ix, v);
        return;
    }
    if (!strcmp(cmd, "wb")) {
        uint8_t nid; uint32_t ixv; uint16_t ix; uint32_t v;
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (!t1 || !t2 || !t3 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 16, 0u, 0xFFFFu, &ixv) || !parse_u32(t3, 0, 0u, 255u, &v)) {
            cli_sendl("usage: wb <id 1..127> <index_hex> <byte 0..255>"); return;
        }
        if (cli_reserved_od((uint16_t)ixv)) { cli_sendl("ERR: use mode/profile command"); return; }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        ix = (uint16_t)ixv;
        sdo_write_byte(nid, ix, (uint8_t)v);
        return;
    }
    if (!strcmp(cmd, "w16")) {
        uint8_t nid; uint32_t ixv; uint16_t ix; uint32_t v;
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (!t1 || !t2 || !t3 || tok(&p) || !parse_node_id(t1, &nid) ||
            !parse_u32(t2, 16, 0u, 0xFFFFu, &ixv) || !parse_u32(t3, 0, 0u, 65535u, &v)) {
            cli_sendl("usage: w16 <id 1..127> <index_hex> <u16>"); return;
        }
        if (cli_reserved_od((uint16_t)ixv)) { cli_sendl("ERR: use mode/profile command"); return; }
        if (!Motion_ManualSdoAllowed(nid)) {
            cli_sendl("ERR: automatic motion active for this node; SDO write rejected");
            return;
        }
        if (node_in_busy_group(nid)) { cli_sendl("ERR: group locked"); return; }
        ix = (uint16_t)ixv;
        sdo_write_u16(nid, ix, (uint16_t)v);
        return;
    }

    cli_sendl("ERR: unknown command (help)");
}

/* ========================================================================= */
/*  公开 API                                                                  */
/* ========================================================================= */
/* 逐字节帧回调 (在 UART_Task() 中执行): 组行 → 解析 → 提示符 */
static void cli_rx_cb(UART_Port port, uint8_t *data, uint16_t len)
{
    (void)port;
    while (len--) {
        char c = (char)*data++;
        if (c == '\r' || c == '\n') {
            if (s_line_overflow) {
                s_line_overflow = 0u;
                s_len = 0u;
                cli_sendl("ERR: line too long (>127), discarded");
                cli_prompt();
            } else if (s_len > 0) {
                s_line[s_len] = '\0';
                s_len = 0;
                cli_process(s_line);
                cli_prompt();
            }
        } else if (c == '\b' || c == 127) {
            if (!s_line_overflow && s_len > 0) s_len--;
        } else if (s_len < CLI_LINE_MAX - 1) {
            s_line[s_len++] = c;
        } else {
            /* 不能截断后当有效运动命令执行 */
            s_line_overflow = 1u;
        }
    }
}

void CanCli_Init(CanMaster *m, CanGroup *g)
{
    s_m = m;
    s_g = g;
    s_len = 0;
    s_line_overflow = 0u;

    /* X 组绑定、自动配置、零点与完成判断由 Motion_Manager 统一负责 */

    /* 注册逐字节接收帧: 由 UART_Task() 调用 cli_rx_cb, 避免与裸读竞争 RX 缓冲 */
    memset(&s_cli_frame, 0, sizeof(s_cli_frame));
    s_cli_frame.header_len = 0;
    s_cli_frame.callback   = cli_rx_cb;
    s_cli_frame.timeout_ms = 100;
    UART_RegisterFrame(CLI_PORT, &s_cli_frame);

    cli_sendl("");
    cli_sendl("=== CAN UPPER MACHINE (F407) ===");
    cli_sendl("axis: cm, X/Y>=0; run 'axis zero' before motion; pitch shown in axis status");
    cli_sendl("axis motion is accepted asynchronously; use 'axis status'");
    cli_sendl("auto cfg in manager: 0x200C=2000, 0x2005=1440 (ACK required)");
    cli_sendl("NOTE: 0x2305 link timeout is NOT auto-disabled; use 'linkto' explicitly");
    cli_sendl("type 'help' or '?'");
    cli_prompt();
}
