// What the on-screen readout shows with console timing: for each picture the time the SH4 worked and the video chip drew, and how many pictures came late.
// The SH4's time leaves out what it spent waiting: asleep, or in a short loop that goes round with no register changed.
#pragma once
#include "types.h"
#include <atomic>
#include <string>

class Readout
{
public:
	bool on = false;			// follows the setting each time emulation starts or resumes

	void update();
	void reset();
	// A branch back over a few instructions, taken at this clock
	void loop(u32 pc, u64 clock, const u32 *regs, bool t);
	void waited(u64 clocks) { idle += clocks; }
	void verticalBlank() { blanks++; }
	// A render to the screen starts, and what the video chip takes for it
	void picture(u64 clock, int drawing);

	std::string text() const;

private:
	u64 idle = 0;
	u32 loopPc = 0;
	u64 loopClock = 0, loopState = 0;
	u64 lastPicture = 0;
	int blanks = 0;
	int usual[8] = {};			// how many of the last pictures took this many screens
	u8 taken[64] = {};
	int at = 0, filled = 0;
	// read by the thread that draws the text
	std::atomic<int> work{}, draw{}, late{};
	std::atomic<bool> any{};
};

extern Readout readout;
