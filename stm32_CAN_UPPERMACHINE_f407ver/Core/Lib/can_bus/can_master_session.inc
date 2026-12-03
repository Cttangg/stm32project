/* 会话屏障与can_master共用队列、取消和SDO语义；不在中断中执行。 */
static void session_read_done(void *ctx,uint8_t id,uint16_t index,uint8_t sub,
                              CanSdoResult res,const uint8_t *data,uint8_t len);
uint8_t CanMaster_SessionReady(const CanMaster *m)
{
    return (uint8_t)(m && (!m->session.required || m->session.state==CAN_SESSION_READY));
}
uint8_t CanMaster_SessionBusy(const CanMaster *m)
{
    return (uint8_t)(m && m->session.required && m->session.state>CAN_SESSION_OFF &&
                     m->session.state<CAN_SESSION_READY);
}
uint8_t CanMaster_StoppedByInitAfter(const CanMaster *m,uint32_t since_ms)
{
    uint32_t now=CanPort_TickMs();
    if(!m || !m->session.required || !m->node_count || m->session.state!=CAN_SESSION_READY ||
       m->group_active || m->stop_pending_mask || m->nmt_stop_pending || m->nmt_node_pending_mask ||
       m->session.verified_mask!=(uint8_t)((1u<<m->node_count)-1u) ||
       (int32_t)(m->session.started-since_ms)<0)return 0u;
    for(uint8_t i=0;i<m->node_count;i++) {
        const CanNode *n=&m->nodes[i];
        if(n->position_epoch!=m->session.epoch[i] || n->nmt_state!=CAN_NODE_OP || n->hb_stale || !n->last_fb_valid || n->fb_stale ||
           (int32_t)(n->last_fb_ms-m->session.ack_ms[i])<=0 || (int32_t)(now-n->last_fb_ms)>100 ||
           n->fault_code || n->fault_reg || !(n->status_word&MOTOR_ST_ENC_OK) ||
           (n->status_word&(MOTOR_ST_FAULT|MOTOR_ST_BUSOFF|MOTOR_ST_GROUP_FAULT|MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE)) ||
           fabsf(n->vel_dps)>2.0f || n->ctrl_active || n->ctrl_pending || n->ctrl_repeat || n->pending_target || n->stop_pending)return 0u;
    }
    return 1u;
}
static const char *session_state_name(uint8_t state)
{
    static const char *const names[]={"OFF","STOPPING","CONFIG","READ_SESSION","WAIT_ACK","VERIFY","READY","FAILED"};
    return state<8u?names[state]:"UNKNOWN";
}
const char *CanMaster_SessionStateName(const CanMaster *m)
{
    return m?session_state_name(m->session.state):"UNKNOWN";
}
const char *CanMaster_SessionFailureStateName(const CanMaster *m)
{
    return m && m->session.state==CAN_SESSION_FAILED?session_state_name(m->session.failed_from):"NONE";
}
static int session_nmt(CanMaster *m,uint8_t cmd)
{
    uint8_t b[2]={cmd,0u};
    return tx_enqueue_ex(m,CAN_COB_NMT,b,2,CAN_TX_PRIO_STOP,1u,0u,0u);
}
static void session_fail(CanMaster *m,int error,uint8_t node)
{
    if(!m || !m->session.required || m->session.state==CAN_SESSION_FAILED)return;
    CanNode *n=find_node(m,node);
    m->session.failed_from=m->session.state;m->session.failed_at=CanPort_TickMs();
    m->session.failed_code=m->session.failed_reg=m->session.failed_status=0u;
    if(n) {
        m->session.failed_status=n->status_word;
        if(error==-3) {
            m->session.failed_code=n->fault_code;m->session.failed_reg=n->fault_reg;
            if(n->first_emcy_valid && (int32_t)(n->first_emcy_ms-m->session.started)>=0) {
                m->session.failed_code=n->first_emcy_code;m->session.failed_reg=n->first_emcy_reg;
            }
        }
    } else if(error==-4) {
        m->session.failed_code=MOTOR_FAULT_CAN_BUSOFF;m->session.failed_reg=MOTOR_FR_CAN;
        m->session.failed_status=MOTOR_ST_BUSOFF;
    }
    m->session.state=CAN_SESSION_FAILED;m->session.error=(int8_t)error;
    m->session.fault_node=node;m->session.pending=0u;
    /* 先关闭状态，再取消SDO，避免其回调重新推进初始化。 */
    (void)CanMaster_BroadcastStop(m);
    /* INIT用tag=0；取消尚未提交的旧广播，再中止其在途邮箱。 */
    for(uint8_t k=0;k<m->tx_count;) {
        CanTxItem *q=tx_at(m,k);
        if(q->id==CAN_COB_NMT && q->len==8u && q->data[0]==MOTOR_NMT_INIT)tx_remove_at(m,k);
        else k++;
    }
    CanPort_AbortTag(&m->port,0u);
}
int CanMaster_RequestInit(CanMaster *m,uint32_t now)
{
    uint8_t i;
    if(!m || !m->node_count)return -1;
    if(CanMaster_SessionBusy(m))return 0;
    if(m->group_active || m->sdo_count)return -2;
    for(i=0;i<m->node_count;i++) {
        CanNode *n=&m->nodes[i];
        uint8_t st=(uint8_t)((n->status_word>>MOTOR_ST_STATE_SHIFT)&MOTOR_ST_STATE_MASK);
        if(n->ctrl_pending || n->ctrl_repeat || n->pending_target ||
           (n->nmt_state==CAN_NODE_OP && n->last_fb_valid &&
            (uint32_t)(now-n->last_fb_ms)<=100u && (fabsf(n->vel_dps)>2.0f ||
            ((n->status_word&MOTOR_ST_PID_ACTIVE) && st!=4u))))return -2;
    }
    m->session.required=1u;m->session.state=CAN_SESSION_STOPPING;
    m->session.error=0;m->session.fault_node=0u;
    m->session.failed_from=0u;m->session.failed_code=m->session.failed_reg=m->session.failed_status=0u;m->session.failed_at=0u;
    m->session.cursor=m->session.field=m->session.pending=0u;
    m->session.ack_mask=m->session.verified_mask=m->session.retries=0u;
    if(++m->session.cookie==0u)m->session.cookie=1u;
    m->session.session=0u;m->session.started=now;m->session.deadline=now+15000u;
    m->session.last_tx=now-500u;
    memset(m->session.old_session,0,sizeof(m->session.old_session));
    for(i=0;i<m->node_count;i++) {
        m->nodes[i].first_emcy_valid=0u;
        m->nodes[i].first_emcy_code=m->nodes[i].first_emcy_reg=0u;m->nodes[i].first_emcy_ms=0u;
        node_local_cancel(m,&m->nodes[i]);
    }
    CanPort_AbortTx(&m->port);
    m->nmt_stop_pending=m->nmt_node_pending_mask=0u;
    return 0;
}
static void session_ack(CanMaster *m,CanNode *n,const CanFrame *f)
{
    uint8_t idx=node_index(m,n->cfg.id),status;
    if(f->dlc!=8u || m->session.state!=CAN_SESSION_ACK || f->data[0]!=0u ||
       can_get_u16(&f->data[1])!=m->session.cookie ||
       can_get_u32(&f->data[4])!=m->session.session || idx>=m->node_count)return;
    status=f->data[3];
    if(status!=MOTOR_SYNC_ACK_INIT_READY) {session_fail(m,-3,n->cfg.id);return;}
    if(!(m->session.ack_mask&(1u<<idx))) {
        m->session.ack_mask|=(uint8_t)(1u<<idx);m->session.ack_ms[idx]=f->tick_ms;
    }
}
static void session_task(CanMaster *m,uint32_t now)
{
    uint8_t i,all=(uint8_t)((1u<<m->node_count)-1u);
    static const uint16_t verify_od[]={MOTOR_OD_INIT_SESSION,MOTOR_OD_FAULT_CODE,MOTOR_OD_FAULT_REG};
    if(!m->session.required || m->session.state==CAN_SESSION_FAILED)return;
    if(m->session.state==CAN_SESSION_READY) {
        for(i=0;i<m->node_count;i++)if(m->nodes[i].position_epoch!=m->session.epoch[i]) {
            session_fail(m,-5,m->nodes[i].cfg.id);return;
        }
        for(i=0;i<m->node_count;i++) {
            CanNode *n=&m->nodes[i];
            if(n->nmt_state!=CAN_NODE_OP || n->hb_stale || n->fb_stale ||
               !n->last_fb_valid || (uint32_t)(now-n->last_fb_ms)>100u ||
               !(n->status_word&MOTOR_ST_ENC_OK) ||
               (n->status_word&(MOTOR_ST_FAULT|MOTOR_ST_BUSOFF|MOTOR_ST_GROUP_FAULT))) {
                session_fail(m,-3,n->cfg.id);return;
            }
        }
        return;
    }
    if((int32_t)(now-m->session.deadline)>=0) {session_fail(m,-2,0u);return;}
    if(m->session.state==CAN_SESSION_STOPPING) {
        uint8_t stopped=1u;
        for(i=0;i<m->node_count;i++) {
            CanNode *n=&m->nodes[i];
            if(!n->last_hb_valid || n->nmt_state!=CAN_NODE_PREOP ||
               (int32_t)(n->last_hb_ms-m->session.started)<0)stopped=0u;
        }
        if(stopped) {
            if(session_nmt(m,CAN_NMT_START)!=0)return;
            m->session.state=CAN_SESSION_CONFIG;m->session.last_tx=now;
        }else if((uint32_t)(now-m->session.last_tx)>=500u && session_nmt(m,CAN_NMT_PREOP)==0)
            m->session.last_tx=now;
        return;
    }
    if(m->session.state==CAN_SESSION_CONFIG) {
        uint8_t ready=(uint8_t)(m->sdo_count==0u);
        for(i=0;i<m->node_count;i++) {
            CanNode *n=&m->nodes[i];
            uint8_t preop=(uint8_t)(n->nmt_state==CAN_NODE_PREOP && n->last_hb_valid &&
                !n->hb_stale && (int32_t)(n->last_hb_ms-m->session.started)>=0);
            if(!CanMaster_ConfigReady(n) || !n->mode_probed || !n->ver_probed || !n->sync_cap_probed ||
               (!preop && (n->nmt_state!=CAN_NODE_OP || !n->have_pos || !n->last_fb_valid ||
                n->fb_stale || (uint32_t)(now-n->last_fb_ms)>100u)))ready=0u;
            if(n->sync_cap_probed && !(n->sync_cap&MOTOR_SYNC_CAP_SESSION_INIT)) {
                session_fail(m,-1,n->cfg.id);return;
            }
        }
        if(!ready) {
            if((uint32_t)(now-m->session.last_tx)>=500u && session_nmt(m,CAN_NMT_START)==0)
                m->session.last_tx=now;
            return;
        }
        for(i=0;i<m->node_count;i++)m->session.epoch[i]=m->nodes[i].position_epoch;
        m->session.cursor=0u;m->session.state=CAN_SESSION_READ;
    }
    for(i=0;i<m->node_count;i++)if(m->nodes[i].position_epoch!=m->session.epoch[i]) {
        session_fail(m,-5,m->nodes[i].cfg.id);return;
    }
    if(m->session.state==CAN_SESSION_READ && m->session.cursor==m->node_count) {
        uint32_t latest=0u,candidate;
        for(i=0;i<m->node_count;i++) {
            uint32_t old=m->session.old_session[i];
            if(old && (!latest || (int32_t)(old-latest)>0))latest=old;
        }
        candidate=latest+1u;if(!candidate)candidate=1u;
        for(i=0;i<m->node_count;i++)if(m->session.old_session[i] &&
            (int32_t)(candidate-m->session.old_session[i])<=0) {
            session_fail(m,-9,m->nodes[i].cfg.id);return;
        }
        m->session.session=candidate;m->session.state=CAN_SESSION_ACK;
        m->session.deadline=now+4000u;m->session.last_tx=now-500u;
    }
    if(m->session.state==CAN_SESSION_ACK) {
        if(m->session.ack_mask==all) {
            m->session.state=CAN_SESSION_VERIFY;m->session.cursor=m->session.field=0u;
            m->session.deadline=now+5000u;
        }else {
            if((uint32_t)(now-m->session.last_tx)>=500u && m->session.retries<4u) {
                uint8_t b[8]={MOTOR_NMT_INIT,0u};
                can_put_u32(&b[2],m->session.session);can_put_u16(&b[6],m->session.cookie);
                if(tx_enqueue_ex(m,CAN_COB_NMT,b,8,CAN_TX_PRIO_NMT,1u,0u,0u)==0) {
                    m->session.last_tx=now;m->session.retries++;
                }
            }
            return;
        }
    }
    if(m->session.state==CAN_SESSION_VERIFY && m->session.cursor==m->node_count) {
        if(m->session.verified_mask!=all)return;
        for(i=0;i<m->node_count;i++) {
            CanNode *n=&m->nodes[i];
            if(n->nmt_state!=CAN_NODE_OP || n->hb_stale || !n->last_fb_valid || n->fb_stale ||
               (int32_t)(n->last_fb_ms-m->session.ack_ms[i])<=0 ||
               (uint32_t)(now-n->last_fb_ms)>100u || fabsf(n->vel_dps)>2.0f ||
               !(n->status_word&MOTOR_ST_ENC_OK) ||
               (n->status_word&(MOTOR_ST_FAULT|MOTOR_ST_BUSOFF|MOTOR_ST_GROUP_FAULT|
                                MOTOR_ST_ENABLED|MOTOR_ST_PID_ACTIVE)))return;
        }
        for(i=0;i<m->node_count;i++) {
            CanNode *n=&m->nodes[i];
            n->ctrl_seq=n->motion_seq=0u;n->motion_ack_valid=0u;
            n->last_setangle_submit_valid=0u;n->fault_code=n->fault_reg=0u;
        }
        m->session.state=CAN_SESSION_READY;return;
    }
    if(!m->session.pending && m->session.cursor<m->node_count &&
       (m->session.state==CAN_SESSION_READ || m->session.state==CAN_SESSION_VERIFY)) {
        uint16_t index=m->session.state==CAN_SESSION_READ ? MOTOR_OD_INIT_SESSION:verify_od[m->session.field];
        m->session.pending=1u;
        if(CanMaster_SdoRead(m,m->nodes[m->session.cursor].cfg.id,index,0u,session_read_done,m)!=0)
            m->session.pending=0u;
    }
}
static void session_read_done(void *ctx,uint8_t id,uint16_t index,uint8_t sub,
                              CanSdoResult res,const uint8_t *data,uint8_t len)
{
    CanMaster *m=(CanMaster*)ctx;uint32_t value=0u;uint8_t k;
    static const uint16_t verify_od[]={MOTOR_OD_INIT_SESSION,MOTOR_OD_FAULT_CODE,MOTOR_OD_FAULT_REG};
    if(!m || !m->session.pending || m->session.cursor>=m->node_count ||
       (m->session.state!=CAN_SESSION_READ && m->session.state!=CAN_SESSION_VERIFY))return;
    if(id!=m->nodes[m->session.cursor].cfg.id || sub ||
       index!=(m->session.state==CAN_SESSION_READ ? MOTOR_OD_INIT_SESSION:verify_od[m->session.field]))return;
    m->session.pending=0u;
    if(res!=CAN_SDO_OK || !data || (len!=1u && len!=2u && len!=4u) ||
       (index==MOTOR_OD_INIT_SESSION && len!=4u)) {session_fail(m,-8,id);return;}
    for(k=0;k<len;k++)value|=(uint32_t)data[k]<<(8u*k);
    if(m->session.state==CAN_SESSION_READ) {
        m->session.old_session[m->session.cursor++]=value;
    }else {
        if((m->session.field==0u && value!=m->session.session) ||
           (m->session.field!=0u && value!=0u)) {
            CanNode *n=find_node(m,id);
            if(n && m->session.field==1u)n->fault_code=(uint16_t)value;
            if(n && m->session.field==2u)n->fault_reg=(uint16_t)value;
            session_fail(m,-3,id);return;
        }
        if(++m->session.field==3u) {
            m->session.field=0u;
            m->session.verified_mask|=(uint8_t)(1u<<m->session.cursor++);
        }
    }
}
