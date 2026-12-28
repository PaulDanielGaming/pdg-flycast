// The SH4's two performance counters, for elapsed time (event 0x23), the one that programs time themselves with. Other events count nothing.
#pragma once
#include "types.h"
#include "hw/sh4/bus.h"

class PerfCounters
{
	struct Counter
	{
		u16 control = 0;
		u64 count = 0;
		u64 since = 0;

		bool running() const { return (control & 0xc000) == 0xc000 && (control & 0x3f) == 0x23; }
		u64 value() const {
			// bit 8 of the control register: 12 counts a clock
			return (count + (running() ? (bus.now() - since) * ((control & 0x100) ? 12 : 1) : 0)) & 0xffffffffffffull;
		}
		void write(u16 v)
		{
			count = (v & 0x2000) ? 0 : value();
			since = bus.now();
			control = v & ~0x2000;
		}
	} counters[2];

public:
	// Control registers at FF000084 and FF000088, counts at FF100004 (high) and FF100008 (low), FF10000C and FF100010
	static bool mine(u32 addr) {
		addr &= 0x1fffffff;
		return addr == 0x1f000084 || addr == 0x1f000088 || (addr >= 0x1f100004 && addr <= 0x1f100010);
	}
	u32 read(u32 addr) const
	{
		addr &= 0x1fffffff;
		if (addr < 0x1f100000)
			return counters[(addr >> 3) & 1].control;
		const u64 v = counters[(addr - 0x1f100004) >> 3].value();
		return ((addr - 0x1f100004) & 4) ? (u32)v : (u32)(v >> 32);
	}
	void write(u32 addr, u32 data)
	{
		addr &= 0x1fffffff;
		if (addr < 0x1f100000)
			counters[(addr >> 3) & 1].write((u16)data);
	}
};
