// Console timing: the interpreter with the time of the SH4's pipeline, its two caches and the bus, and the checks a console makes on DMA addresses.
#pragma once

namespace strict
{
// True while a program runs with console timing. Follows config::StrictTiming each time emulation starts or resumes.
extern bool on;
// True with it on the interpreter, with the whole model (config::StrictCore 0)
extern bool exact;
// True with it on the recompiler, a trial (config::StrictCore 1): a block's clocks by the pipeline's rules and the devices' times, nothing else of the model
extern bool recompiled;
// For the recompiler: clocks a read (0) or write (1) of a device holds the processor, by address >> 8 below H'20000000. Main memory: 0.
// All 0 unless console timing runs on the recompiler
extern const u16 *deviceClocks[2];
void update();
}
