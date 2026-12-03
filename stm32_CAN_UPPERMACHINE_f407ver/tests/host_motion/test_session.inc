/* 使用真实CanMaster/CanGroup/MotionManager，仅模拟从机线上应答。 */
static uint32_t session_old_values[4];
static uint8_t session_ack_nodes,session_reply_status,session_feedback_after_ack;
static uint8_t session_wrong_cookie,session_wrong_nonce,session_short_ack;
static uint8_t session_bad_readback;
static void session_setup(void)
{
    setup_all();configure_all();
    memset(session_old_values,0,sizeof(session_old_values));
    session_ack_nodes=15u;session_reply_status=MOTOR_SYNC_ACK_INIT_READY;
    session_feedback_after_ack=1u;
    session_wrong_cookie=session_wrong_nonce=session_short_ack=0u;
    session_bad_readback=0u;
    for(uint8_t i=0;i<4u;i++) {
        CanNode *n=&m.nodes[i];n->proto_ver=MOTOR_PROTO_V15;
        n->sync_cap=7u;n->sync_cap_probed=1u;
        n->status_word=HEALTHY_STATUS|(4u<<MOTOR_ST_STATE_SHIFT);
        n->ctrl_active=n->ctrl_pending=n->ctrl_repeat=n->pending_target=0u;
    }
    CHECK(CanMaster_RequestInit(&m,stub_now())==0);
}
static void session_peer_tick(void)
{
    uint32_t k;stub_advance(20u);
    for(uint8_t i=0;i<4u;i++) {
        CanNode *n=&m.nodes[i];
        push_hb(n->cfg.id,m.session.state==CAN_SESSION_STOPPING?CAN_ST_PREOP:CAN_ST_OPERATIONAL,stub_now());
        if(session_feedback_after_ack || m.session.state<CAN_SESSION_ACK)
            push_tpdo(n->cfg.id,MOTOR_ST_ENC_OK|MOTOR_ST_CAN_ONLINE,n->pos_cont_mdeg,0,stub_now());
    }
    CanMaster_Task(&m,stub_now());
    for(k=0;k<stub_tx_count();k++) {
        const CanFrame *f=stub_tx_at(k);
        if(f->id==CAN_COB_NMT && f->dlc==8u && f->data[0]==MOTOR_NMT_INIT) {
            for(uint8_t i=0;i<4u;i++)if(session_ack_nodes&(1u<<i)) {
                uint8_t b[8]={0u};can_put_u16(&b[1],m.session.cookie+(session_wrong_cookie?1u:0u));
                b[3]=session_reply_status;can_put_u32(&b[4],m.session.session+(session_wrong_nonce?1u:0u));
                stub_rx_push(CAN_COB(CAN_FUNC_SYNC_ACK,m.nodes[i].cfg.id),b,session_short_ack?4u:8u,stub_now());
            }
        }
        if(CAN_COB_FUNC(f->id)==CAN_FUNC_RPDO1 && f->dlc==8u)
            CHECK(f->data[0]!=MOTOR_CMD_MOVE && f->data[0]!=MOTOR_CMD_ENABLE && f->data[0]!=MOTOR_CMD_SET_ANGLE);
    }
    stub_tx_clear();
    for(uint8_t i=0;i<CAN_MASTER_SDO_DEPTH;i++) {
        CanSdoReq *r=&m.sdo[i];uint8_t b[8]={CAN_SDO_READ_RESP_4};uint32_t value=0u;
        if(!r->in_use || !r->sent)continue;
        if(r->index==MOTOR_OD_INIT_SESSION)value=m.session.state==CAN_SESSION_READ?session_old_values[r->node-1u]:m.session.session;
        if(m.session.state==CAN_SESSION_VERIFY && r->node==3u) {
            if(session_bad_readback==1u && r->index==MOTOR_OD_INIT_SESSION)value++;
            if(session_bad_readback==2u && r->index==MOTOR_OD_FAULT_CODE)value=MOTOR_FAULT_POS_ERR;
            if(session_bad_readback==3u && r->index==MOTOR_OD_FAULT_REG)value=1u;
        }
        can_put_u16(&b[1],r->index);b[3]=r->sub;can_put_u32(&b[4],value);
        stub_rx_push(CAN_COB(CAN_FUNC_TSDO,r->node),b,8u,stub_now());
    }
    CanMaster_Task(&m,stub_now());
}
static void session_drive(void)
{
    for(unsigned i=0;i<800u && CanMaster_SessionBusy(&m);i++)session_peer_tick();
}
static void test_session_success_and_gates(void)
{
    MotionRequest req={0};int32_t targets[2]={0,0};
    session_setup();session_old_values[0]=20u;session_old_values[1]=25u;
    CHECK(!CanMaster_SessionReady(&m));
    CHECK(CanMaster_SendTarget(&m,3u,360000)==-5);
    CHECK(CanMaster_MoveTurns(&m,3u,1.0f)==-5);
    CHECK(CanMaster_SetOpenLoopDps(&m,3u,10.0f)==-5);
    CHECK(!CanGroup_MovePTP(&g,targets,stub_now()));
    req.axis_mask=MOTION_AXIS_Y;req.y_mm=1;
    CHECK(Motion_Submit(&req,0)==MOTION_ERR_NOT_READY);
    session_drive();CHECK(m.session.state==CAN_SESSION_READY);
    CHECK(m.session.session==26u && m.session.ack_mask==15u && m.session.verified_mask==15u);
    CHECK(CanMaster_SendTarget(&m,3u,360000)==0);
    CHECK(m.nodes[2].motion_seq==1u);
}
static void test_session_bad_or_missing_ack(void)
{
    for(unsigned fault=0;fault<5;fault++) {
        session_setup();
        if(fault==0)session_ack_nodes=7u;
        if(fault==1)session_wrong_cookie=1u;
        if(fault==2)session_wrong_nonce=1u;
        if(fault==3)session_short_ack=1u;
        if(fault==4)session_reply_status=MOTOR_SYNC_ACK_INIT_REJECTED;
        session_drive();CHECK(m.session.state==CAN_SESSION_FAILED);
        CHECK(!CanMaster_SessionReady(&m) && CanMaster_SendTarget(&m,3u,1)==-5);
        CHECK(!m.nodes[2].ctrl_active);
    }
}
static void test_session_feedback_stop_epoch_and_wrap(void)
{
    session_setup();session_feedback_after_ack=0u;session_drive();
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.error==-2);
    session_setup();
    for(unsigned i=0;i<200 && m.session.state!=CAN_SESSION_ACK;i++)session_peer_tick();
    CHECK(m.session.state==CAN_SESSION_ACK);
    CHECK(CanMaster_SendNmt(&m,CAN_NMT_STOP,0u)==0);
    CHECK(m.session.state==CAN_SESSION_FAILED);session_peer_tick();
    CHECK(!CanMaster_SessionReady(&m));
    session_setup();session_drive();CHECK(CanMaster_SessionReady(&m));
    m.nodes[1].position_epoch++;CanMaster_Task(&m,stub_now());
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.error==-5);
    session_setup();session_old_values[0]=0xFFFFFFFFu;session_drive();
    CHECK(CanMaster_SessionReady(&m) && m.session.session==1u);
    session_setup();session_old_values[0]=0x7FFFFFFFu;session_old_values[1]=0xFFFFFFFFu;session_drive();
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.error==-9);
    session_setup();m.nodes[0].sync_cap=3u;session_drive();
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.error==-1 && m.session.fault_node==1u);
}
static void test_session_readback_and_busy_transport(void)
{
    for(uint8_t bad=1u;bad<=3u;bad++) {
        session_setup();session_bad_readback=bad;session_drive();
        CHECK(m.session.state==CAN_SESSION_FAILED && m.session.error==-3 && m.session.fault_node==3u);
        CHECK(CanMaster_StageTarget(&m,1u,1,1u)==-5);
        CHECK(CanMaster_SendSync(&m,1u,1u,MOTOR_SYNC_COMMIT)==-5);
    }
    session_setup();m.nodes[2].fault_code=MOTOR_FAULT_CAN_BUSOFF;m.nodes[2].fault_reg=0x10u;
    session_drive();CHECK(CanMaster_SessionReady(&m));
    CHECK(m.nodes[2].fault_code==0u && m.nodes[2].fault_reg==0u);
    session_setup();stub_set_send_busy(1);
    for(unsigned i=0;i<10;i++)session_peer_tick();
    CHECK(!CanMaster_SessionReady(&m) && CanMaster_SendTarget(&m,3u,1)==-5);
    stub_set_send_busy(0);session_drive();CHECK(CanMaster_SessionReady(&m));
    session_setup();
    for(unsigned i=0;i<200 && m.session.state!=CAN_SESSION_ACK;i++)session_peer_tick();
    m.nodes[1].position_epoch++;session_peer_tick();
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.error==-5);
    session_setup();stub_set_bus_off(1u);CanMaster_Task(&m,stub_now());
    CHECK(m.session.state==CAN_SESSION_FAILED && m.session.error==-4);
    session_setup();session_drive();CHECK(CanMaster_SessionReady(&m));
    stub_advance(101u);CanMaster_Task(&m,stub_now());
    CHECK(m.session.state==CAN_SESSION_FAILED && !CanMaster_SessionReady(&m));
}
