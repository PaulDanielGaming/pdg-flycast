// When a drive has the data of a read, with console timing. A drive hands over pieces of four sectors.
//   Gdemu     measured on a console with a GDEMU (accucast, docs/gdrom-timing.md): no seek, the first piece after 0.7 to 2 ms, then 65,000 clocks a sector.
//   GdRom     a GD-ROM drive by its published figures, not measured: 4x in the inner area, 6x to 12x outside, a seek of up to 250 ms over a third of the disc.
#pragma once
#include "types.h"
#include "cfg/option.h"
#include "hw/sh4/bus.h"
#include "hw/sh4/strict.h"
#include <algorithm>
#include <cmath>

class DriveTime
{
public:
	enum { Fixed, Gdemu, GdRom };

	static bool on() { return strict::on && config::DriveTiming != Fixed; }

	// A read command has come
	void start(u32 fad, u32 sectors, u32 sectorSize)
	{
		this->sectors = sectors;
		this->sectorSize = sectorSize;
		this->fad = fad;
		pos = 0;
		const u32 first = std::min(sectors, 4u);
		const bool goesOn = fad == lastEnd;
		const u64 now = bus.now();
		if (config::DriveTiming == Gdemu)
		{
			static constexpr int wait[] = { 133'000, 194'300, 262'000, 322'100, 370'000, 408'900 };
			ready = now + wait[std::min(std::max(sectors, 1u), 6u) - 1] - (goesOn ? 62'700 : 0);
		}
		else
		{
			u64 seek = 0;
			if (!goesOn && !(fad > lastEnd && fad - lastEnd <= 45))
			{
				const double part = std::min(1.0, std::abs((double)fad - lastEnd) / LastSector);
				seek = (u64)((0.015 + 0.407 * std::sqrt(part)) * SH4_MAIN_CLOCK);
			}
			ready = now + seek + first * sectorTime(fad);
		}
		lastEnd = fad + sectors;
	}

	// Bytes left in the piece the drive hands over now
	u32 piece() const {
		return std::max(PieceSectors * sectorSize - pos % (PieceSectors * sectorSize), 1u);
	}
	// Clocks until the drive has it
	int wait() const {
		const u64 now = bus.now();
		return ready > now ? (int)std::min<u64>(ready - now, SH4_MAIN_CLOCK) : 0;
	}
	// Clocks for the G1 DMA to move them
	static int transfer(u32 bytes) { return (int)((u64)bytes * 398 / 25); }

	// The program has taken bytes of it
	void taken(u32 bytes)
	{
		pos += bytes;
		if (sectorSize == 0 || pos % (PieceSectors * sectorSize) != 0)
			return;
		const u32 done = pos / sectorSize;
		if (done >= sectors)
			return;
		const u32 next = std::min(sectors - done, PieceSectors);
		if (config::DriveTiming == Gdemu)
			ready = std::max(ready + next * 65'000 - (done + next == sectors ? 43'500 : 0), bus.now() + next * 21'750);
		else
			ready += next * sectorTime(fad + done);
	}

private:
	static constexpr u32 PieceSectors = 4;
	static constexpr u32 LastSector = 549'511;
	static constexpr u32 OuterArea = 44'850;

	static u32 sectorTime(u32 fad)
	{
		double speed = 300;
		if (fad >= OuterArea)
			speed = 450 + 450.0 * std::min(1.0, (double)(fad - OuterArea) / (LastSector - OuterArea));
		return (u32)(SH4_MAIN_CLOCK / speed);
	}

	u32 fad = 0, sectors = 0, sectorSize = 2048;
	u32 pos = 0;
	u32 lastEnd = 0;
	u64 ready = 0;
};
