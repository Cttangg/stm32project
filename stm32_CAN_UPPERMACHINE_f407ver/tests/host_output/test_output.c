#include "node_output.h"
#include "pick_task.h"
#include <assert.h>
#include <stdio.h>
static CanSdoDone callback;
static void *context;
static int enqueue_error;
static uint8_t channel;
static uint8_t expected_on;
uint8_t CanMaster_SessionReady(const CanMaster *m) { (void)m; return 1; }
int CanMaster_SdoWrite(CanMaster *m,uint8_t node,uint16_t index,uint8_t sub,
                       const void *data,uint8_t len,CanSdoDone done,void *ctx)
{
    (void)m;
    assert(node==PICK_MAGNET_NODE_ID && index==NODE_OUTPUT_OD && sub>=1u && sub<=2u);
    assert(len==1 && *(const uint8_t *)data<=1);
    assert(*(const uint8_t *)data==expected_on);
    callback=done;context=ctx;channel=sub;return enqueue_error;
}
int CanMaster_SdoRead(CanMaster *m,uint8_t n,uint16_t i,uint8_t s,CanSdoDone d,void *c)
{ (void)m;(void)n;(void)i;(void)s;(void)d;(void)c;return 0; }
int main(void)
{
    CanMaster master={0};CanSdoDone old_callback;void *old_context;
    Pick_MagnetReset();assert(Pick_MagnetReady());
    expected_on=1;
    assert(Pick_MagnetNotify(&master,PICK_MAGNET_NODE_ID,1)==0);
    assert(Pick_MagnetPoll()==0);
    assert(Pick_MagnetNotify(&master,PICK_MAGNET_NODE_ID,0)==PICK_ERR_BUSY);
    old_callback=callback;old_context=context;
    callback(context,PICK_MAGNET_NODE_ID,NODE_OUTPUT_OD,1u,CAN_SDO_OK,0,0);
    assert(Pick_MagnetPoll()==0 && channel==2u);
    callback(context,PICK_MAGNET_NODE_ID,NODE_OUTPUT_OD,2u,CAN_SDO_OK,0,0);
    assert(Pick_MagnetPoll()==1);
    Pick_MagnetReset();
    expected_on=0;
    assert(Pick_MagnetNotify(&master,PICK_MAGNET_NODE_ID,0)==0);
    old_callback(old_context,PICK_MAGNET_NODE_ID,NODE_OUTPUT_OD,1u,CAN_SDO_OK,0,0);
    assert(Pick_MagnetPoll()==0);
    assert(channel==1u);
    callback(context,PICK_MAGNET_NODE_ID,NODE_OUTPUT_OD,1u,CAN_SDO_OK,0,0);
    assert(Pick_MagnetPoll()==0 && channel==2u);
    callback(context,PICK_MAGNET_NODE_ID,NODE_OUTPUT_OD,2u,CAN_SDO_OK,0,0);
    assert(Pick_MagnetPoll()==1);
    expected_on=1;
    assert(Pick_MagnetNotify(&master,PICK_MAGNET_NODE_ID,1)==0);
    callback(context,PICK_MAGNET_NODE_ID,NODE_OUTPUT_OD,1u,CAN_SDO_OK,0,0);
    assert(Pick_MagnetPoll()==0 && channel==2u);
    callback(context,PICK_MAGNET_NODE_ID,NODE_OUTPUT_OD,2u,CAN_SDO_TIMEOUT,0,0);
    assert(Pick_MagnetPoll()==PICK_ERR_MAGNET);
    enqueue_error=-3;
    assert(Pick_MagnetNotify(&master,PICK_MAGNET_NODE_ID,1)==PICK_ERR_MAGNET);
    puts("output adapter ACK/error/stale callback: PASS");return 0;
}
