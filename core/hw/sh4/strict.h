// Console timing: the interpreter with the time of the SH4's pipeline, its two caches and the bus, and the checks a console makes on DMA addresses.
#pragma once
#include "types.h"

namespace strict
{
// True while a program runs with console timing. Follows config::StrictTiming each time emulation starts or resumes.
extern bool on;
// True with it on the interpreter, with the whole model (config::StrictCore 0)
extern bool exact;
// True with it on the recompiler, a trial (config::StrictCore 1): a block's clocks by the pipeline's rules, data accesses through the data cache's
// and the bus's model. No instruction cache, no exceptions of the model
extern bool recompiled;
// The recompiler's memory accesses while recompiled is true: through the data cache's and the bus's model, as the interpreter's
// Set by the recompiled code before an instruction that may reach memory: clocks of the block already counted that come after that instruction issues
extern u32 ahead;
u8 read8(u32 address);
u16 read16(u32 address);
u32 read32(u32 address);
u64 read64(u32 address);
void write8(u32 address, u8 data);
void write16(u32 address, u16 data);
void write32(u32 address, u32 data);
void write64(u32 address, u64 data);
void update();
}
