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
#include "motor_profile.h"
#include "uart.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define CLI_PORT      UART_P1
#define CLI_LINE_MAX  64

static CanMaster *s_m;
static char       s_line[CLI_LINE_MAX];
static uint16_t   s_len;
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
    if (v < 0.0f) { neg = 1; v = -v; }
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

/* ========================================================================= */
/*  查询                                                                      */
/* ========================================================================= */
static void cli_help(void)
{
    cli_sendl("cmds (参数最前为节点 id):");
    cli_sendl("  pos <id> <deg>          set target angle (deg)");
    cli_sendl("  cw <id> <n> | ccw <id> <n>   relative turns");
    cli_sendl("  stop <id> | enable <id>");
    cli_sendl("  start <id> | preop <id>      NMT start / preop");
    cli_sendl("  pkp <id> <v> | pki <id> <v> | pkd <id> <v>   SDO tune gains");
    cli_sendl("  vmax <id> <steps/s> | ms <id> <8|16|32|64> | mode <id> <0|1>");
    cli_sendl("  rd <id> <index_hex> [sub] | wr <id> <index_hex> <int32>");
    cli_sendl("  nodes | node <id> | scan | can | help");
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
    cli_str(" hb=");     cli_dec(n->hb_state);
    cli_str(" mode=");   cli_str(mode_str(n->pos_mode));
    cli_str(" probed="); cli_dec(n->mode_probed);
    cli_sendl("");
    cli_str("  pos_cont="); cli_i32(n->pos_cont_mdeg);
    cli_str(" pos_raw=");   cli_i32(n->pos_mdeg);
    cli_str(" vel=");       cli_i32(n->vel_01dps);
    cli_str(" status=");    cli_hex16(n->status_word);
    cli_sendl("");
    cli_str("  fault="); cli_hex16(n->fault_code);
    cli_str(" reg=");    cli_hex16(n->fault_reg);
    cli_str(" emcy=");   cli_dec(n->emcy_count);
    cli_str(" tpdo1=");  cli_dec(n->tpdo1_count);
    cli_str(" sdo_ok="); cli_dec(n->sdo_ok);
    cli_str(" sdo_err="); cli_dec(n->sdo_err);
    cli_sendl("");
}

static void cli_can(void)
{
    const CanPortStats *ps = CanPort_GetStats(&s_m->port);
    cli_str("rx=");  cli_dec(s_m->rx_frames);
    cli_str(" txq_drop="); cli_dec(s_m->tx_dropped);
    cli_str(" tx_busy=");  cli_dec(s_m->tx_busy);
    cli_str(" unknown=");  cli_dec(s_m->rx_unknown);
    cli_str(" busoff=");   cli_dec(s_m->busoff_count);
    cli_sendl("");
    if (ps) {
        cli_str("  frames rx="); cli_dec(ps->rx_frames);
        cli_str(" tx=");         cli_dec(ps->tx_frames);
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

/* ========================================================================= */
/*  命令解析                                                                  */
/* ========================================================================= */
static void cli_process(char *line)
{
    char *cmd = line;
    char *arg;
    char *p, *t1, *t2, *t3;
    uint32_t id;

    while (*cmd == ' ' || *cmd == '\t') cmd++;
    arg = cmd;
    while (*arg && *arg != ' ' && *arg != '\t') arg++;
    if (*arg) { *arg = '\0'; arg++; }
    while (*arg == ' ' || *arg == '\t') arg++;

    if (cmd[0] == '\0') return;
    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) { cli_help(); return; }
    if (!strcmp(cmd, "can"))   { cli_can();   return; }
    if (!strcmp(cmd, "nodes")) { cli_nodes(); return; }
    if (!strcmp(cmd, "scan"))  { cli_scan();  return; }

    if (!strcmp(cmd, "node")) {
        p = arg; t1 = tok(&p);
        if (t1) cli_node_detail((uint32_t)strtoul(t1, 0, 0));
        else cli_sendl("usage: node <id>");
        return;
    }
    if (!strcmp(cmd, "pos")) {
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (t1 && t2) {
            float deg = strtof(t2, 0);
            id = (uint32_t)strtoul(t1, 0, 0);
            CanMaster_SendTarget(s_m, (uint8_t)id, Motor_DegToMdeg(deg));
            cli_str("OK pos "); cli_dec(id); cli_str(" "); cli_float(deg); cli_sendl("");
        } else cli_sendl("usage: pos <id> <deg>");
        return;
    }
    if (!strcmp(cmd, "cw") || !strcmp(cmd, "ccw")) {
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (t1 && t2) {
            float turns = strtof(t2, 0);
            if (!strcmp(cmd, "cw")) turns = -turns;
            id = (uint32_t)strtoul(t1, 0, 0);
            CanMaster_MoveTurns(s_m, (uint8_t)id, turns);
            cli_str("OK "); cli_str(cmd); cli_str(" "); cli_dec(id);
            cli_str(" "); cli_float(turns); cli_sendl(" turns");
        } else cli_sendl("usage: cw|ccw <id> <turns>");
        return;
    }
    if (!strcmp(cmd, "stop")) {
        p = arg; t1 = tok(&p);
        if (t1) {
            uint32_t nid = (uint32_t)strtoul(t1, 0, 0);
            if (nid == 0u) { CanMaster_SendNmt(s_m, CAN_NMT_STOP, 0); cli_sendl("OK stop ALL (NMT)"); }
            else           { CanMaster_Stop(s_m, (uint8_t)nid); cli_sendl("OK stop"); }
        } else cli_sendl("usage: stop <id>  (0=ALL via NMT)");
        return;
    }
    if (!strcmp(cmd, "enable")) {
        p = arg; t1 = tok(&p);
        if (t1) {
            uint32_t nid = (uint32_t)strtoul(t1, 0, 0);
            if (nid == 0u) { CanMaster_SendNmt(s_m, CAN_NMT_START, 0); cli_sendl("OK enable ALL (NMT)"); }
            else           { CanMaster_Enable(s_m, (uint8_t)nid); cli_sendl("OK enable"); }
        } else cli_sendl("usage: enable <id>  (0=ALL via NMT)");
        return;
    }
    if (!strcmp(cmd, "start")) {
        p = arg; t1 = tok(&p);
        if (t1) { CanMaster_SendNmt(s_m, CAN_NMT_START, (uint8_t)strtoul(t1, 0, 0)); cli_sendl("OK NMT start"); }
        else cli_sendl("usage: start <id>");
        return;
    }
    if (!strcmp(cmd, "preop")) {
        p = arg; t1 = tok(&p);
        if (t1) { CanMaster_SendNmt(s_m, CAN_NMT_PREOP, (uint8_t)strtoul(t1, 0, 0)); cli_sendl("OK NMT preop"); }
        else cli_sendl("usage: preop <id>");
        return;
    }
    if (!strcmp(cmd, "pkp") || !strcmp(cmd, "pki") || !strcmp(cmd, "pkd")) {
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (t1 && t2) {
            uint16_t ix = !strcmp(cmd, "pkp") ? MOTOR_OD_PID_KP :
                          !strcmp(cmd, "pki") ? MOTOR_OD_PID_KI : MOTOR_OD_PID_KD;
            sdo_write_float((uint32_t)strtoul(t1, 0, 0), ix, strtof(t2, 0));
        } else cli_sendl("usage: pkp|pki|pkd <id> <v>");
        return;
    }
    if (!strcmp(cmd, "vmax")) {
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (t1 && t2) sdo_write_float((uint32_t)strtoul(t1, 0, 0), MOTOR_OD_MAX_SPEED, strtof(t2, 0));
        else cli_sendl("usage: vmax <id> <steps/s>");
        return;
    }
    if (!strcmp(cmd, "ms")) {
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (t1 && t2) sdo_write_byte((uint32_t)strtoul(t1, 0, 0), MOTOR_OD_MICROSTEP, (uint8_t)strtoul(t2, 0, 0));
        else cli_sendl("usage: ms <id> <8|16|32|64>");
        return;
    }
    if (!strcmp(cmd, "mode")) {
        p = arg; t1 = tok(&p); t2 = tok(&p);
        if (t1 && t2) sdo_write_byte((uint32_t)strtoul(t1, 0, 0), MOTOR_OD_POS_MODE, (uint8_t)strtoul(t2, 0, 0));
        else cli_sendl("usage: mode <id> <0|1>");
        return;
    }
    if (!strcmp(cmd, "rd")) {
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (t1 && t2) {
            uint8_t sub = t3 ? (uint8_t)strtoul(t3, 0, 0) : 0;
            if (CanMaster_SdoRead(s_m, (uint8_t)strtoul(t1, 0, 0),
                                  (uint16_t)strtoul(t2, 0, 16), sub, cli_sdo_done, 0) != 0)
                cli_sendl("ERR: SDO busy/no node");
        } else cli_sendl("usage: rd <id> <index_hex> [sub]");
        return;
    }
    if (!strcmp(cmd, "wr")) {
        p = arg; t1 = tok(&p); t2 = tok(&p); t3 = tok(&p);
        if (t1 && t2 && t3)
            sdo_write_i32((uint32_t)strtoul(t1, 0, 0),
                          (uint16_t)strtoul(t2, 0, 16),
                          (int32_t)strtol(t3, 0, 0));
        else cli_sendl("usage: wr <id> <index_hex> <int32>");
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
            if (s_len > 0) {
                s_line[s_len] = '\0';
                s_len = 0;
                cli_process(s_line);
                cli_prompt();
            }
        } else if (c == '\b' || c == 127) {
            if (s_len > 0) s_len--;
        } else if (s_len < CLI_LINE_MAX - 1) {
            s_line[s_len++] = c;
        }
    }
}

void CanCli_Init(CanMaster *m)
{
    s_m = m;
    s_len = 0;

    /* 注册逐字节接收帧: 由 UART_Task() 调用 cli_rx_cb, 避免与裸读竞争 RX 缓冲 */
    memset(&s_cli_frame, 0, sizeof(s_cli_frame));
    s_cli_frame.header_len = 0;
    s_cli_frame.callback   = cli_rx_cb;
    s_cli_frame.timeout_ms = 100;
    UART_RegisterFrame(CLI_PORT, &s_cli_frame);

    cli_sendl("");
    cli_sendl("=== CAN UPPER MACHINE (F407) ===");
    cli_sendl("type 'help' or '?'");
    cli_prompt();
}
