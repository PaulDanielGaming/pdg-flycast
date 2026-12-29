#pragma once
#include "ta_ctx.h"
#include <atomic>

extern bool SH4FastEnough;
// The machine's time against real time over the last second, in hundredths; -1: not known (config::SpeedReadout)
extern std::atomic<int> machineSpeed;

bool spg_Init();
void spg_Term();
void spg_Reset(bool Manual);
void spg_Serialize(Serializer& ser);
void spg_Deserialize(Deserializer& deser);

void CalculateSync();
void read_lightgun_position(int x, int y);
void scheduleRenderDone(TA_context *cntx);
// With console timing: SH4 clocks from the ISP's end to the end of the render under way
int renderTimeAfterIsp();
void spg_UpdateStatus();
void rescheduleSPG();
