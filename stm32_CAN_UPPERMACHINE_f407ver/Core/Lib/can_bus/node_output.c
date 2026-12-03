#include "node_output.h"

static int valid(CanMaster *master, const NodeOutput *output)
{
    return master && output && output->node_id >= 1u && output->node_id <= 127u &&
           output->channel <= 1u;
}

int NodeOutput_Set(CanMaster *master, const NodeOutput *output, uint8_t on,
                   CanSdoDone done, void *ctx)
{
    if (!valid(master, output) || on > 1u) return -1;
    if (on && !CanMaster_SessionReady(master)) return -5;
    return CanMaster_SdoWrite(master, output->node_id, NODE_OUTPUT_OD,
                              (uint8_t)(output->channel + 1u), &on, 1u, done, ctx);
}

int NodeOutput_Read(CanMaster *master, const NodeOutput *output,
                    CanSdoDone done, void *ctx)
{
    if (!valid(master, output)) return -1;
    return CanMaster_SdoRead(master, output->node_id, NODE_OUTPUT_OD,
                             (uint8_t)(output->channel + 1u), done, ctx);
}
