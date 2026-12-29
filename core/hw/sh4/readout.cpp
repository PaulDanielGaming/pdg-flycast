#include "readout.h"
#include "strict.h"
#include "cfg/option.h"
#include "stdclass.h"
#include <algorithm>

Readout readout;

void Readout::update()
{
	const bool was = on;
	on = strict::on && config::TimingReadout;
	if (on != was)
		reset();
}

void Readout::reset()
{
	idle = 0;
	loopPc = 0;
	lastPicture = 0;
	blanks = 0;
	std::fill(std::begin(usual), std::end(usual), 0);
	at = filled = 0;
	work = draw = late = 0;
	any = false;
}

void Readout::loop(u32 pc, u64 clock, const u32 *regs, bool t)
{
	u64 state = t ? 1 : 2;
	for (int i = 0; i < 16; i++)
		state = (state ^ regs[i]) * 0x100000001b3ull;
	if (pc == loopPc && state == loopState && clock > loopClock)
		idle += clock - loopClock;
	loopPc = pc;
	loopState = state;
	loopClock = clock;
}

void Readout::picture(u64 clock, int drawing)
{
	if (lastPicture != 0 && clock > lastPicture)
	{
		const u64 whole = clock - lastPicture;
		work = (int)(whole - std::min(idle, whole));
		draw = drawing;
		any = true;

		// Late: more screens than most of the last 64 pictures took
		const int screens = std::min(blanks, 7);
		if (filled == 64)
		{
			const int most = (int)(std::max_element(std::begin(usual), std::end(usual)) - std::begin(usual));
			if (screens > most)
				late++;
			usual[taken[at]]--;
		}
		else
			filled++;
		taken[at] = screens;
		usual[screens]++;
		at = (at + 1) % 64;
	}
	lastPicture = clock;
	idle = 0;
	blanks = 0;
}

std::string Readout::text() const
{
	if (!on || !any)
		return {};
	return strprintf("SH4 %.1f ms  PVR %.1f ms  late %d", work / 200000.0, draw / 200000.0, late.load());
}
