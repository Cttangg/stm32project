#include "pick_task.h"
#include "node_output.h"
#include <stdint.h>

static uintptr_t generation;
static CanMaster *owner;
static int result;
static uint8_t pending, remaining, channel, requested_on;
static int submit_next(void);

int Pick_MagnetReady(void)
{
    return PICK_MAGNET_NODE_ID >= 1u && PICK_MAGNET_NODE_ID <= 127u &&
           PICK_MAGNET_OUTPUT_MASK >= 1u && PICK_MAGNET_OUTPUT_MASK <= 3u;
}
void Pick_MagnetReset(void)
{
    generation++; if (!generation) generation++;
    pending=remaining=0u;owner=0;result=PICK_ERR_STATE;
}
static void output_done(void *ctx,uint8_t node,uint16_t index,uint8_t sub,
                         CanSdoResult res,const uint8_t *data,uint8_t len)
{
    (void)data;(void)len;
    if (!pending || (uintptr_t)ctx!=generation || node!=PICK_MAGNET_NODE_ID ||
        index!=NODE_OUTPUT_OD || sub!=channel+1u) return;
    if (res!=CAN_SDO_OK) {pending=0u;result=PICK_ERR_MAGNET;return;}
    remaining &= (uint8_t)~(1u<<channel);
    (void)submit_next();
}
static int submit_next(void)
{
    NodeOutput output={PICK_MAGNET_NODE_ID,0u};
    if (!remaining) {pending=0u;result=1;return PICK_OK;}
    channel=(remaining&1u)?0u:1u;output.channel=channel;
    if (NodeOutput_Set(owner,&output,requested_on,output_done,(void *)generation)) {
        pending=0u;result=PICK_ERR_MAGNET;return PICK_ERR_MAGNET;
    }
    return PICK_OK;
}
int Pick_MagnetNotify(CanMaster *master,uint8_t node_id,uint8_t on)
{
    if (pending) return PICK_ERR_BUSY;
    if (!Pick_MagnetReady() || node_id!=PICK_MAGNET_NODE_ID || on>1u) return PICK_ERR_PARAM;
    Pick_MagnetReset();owner=master;requested_on=on;
    remaining=PICK_MAGNET_OUTPUT_MASK;pending=1u;result=0;
    return submit_next();
}
int Pick_MagnetPoll(void) {return result;}
