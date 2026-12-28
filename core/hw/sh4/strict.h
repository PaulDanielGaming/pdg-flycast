// Console timing: the interpreter with the time of the SH4's pipeline, its two caches and the bus, and the checks a console makes on DMA addresses.
#pragma once

namespace strict
{
// True while a program runs with console timing. Follows config::StrictTiming each time emulation starts or resumes.
extern bool on;
void update();
}
