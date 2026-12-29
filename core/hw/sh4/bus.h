// The bus with console timing: what each access costs and who waits for whom. One access at a time has the bus; a read holds the program until its data is back,
// a write only until it is under way. Main memory is four banks with one open row of 2 KB each. A DMA has the bus in windows and lets one access in between two.
// The figures are measured on a console and come from accucast (docs/sh4-timing.md, MIT licence, https://github.com/beigeceleron/accucast).
// Two extras for main memory are a setting (config::MemoryTiming; ROWX and LINEX, bus.cpp); without them the measured times alone count.
// Times are SH4 clocks from power on. BUS=0 in the environment: the fixed times of sh4_cycles.cpp instead.
#pragma once
#include "types.h"
#include "sh4_if.h"
#include "sh4_sched.h"
#include <deque>
#include <utility>

// (sh4_sched.cpp)
extern u64 sh4_sched_ffb;

class Sh4Bus
{
public:
	enum Miss { Load, Store, Prefetch };

	bool on = false;		// console timing with this model

	void init(Sh4Context *ctx) { this->ctx = ctx; }
	// The clock has been set back or forward (a reset, a loaded state): start again at the next instruction
	void restart() { stale = true; }
	// (sh4_sched_now64() written out: this is read several times for each instruction)
	u64 now() const { return sh4_sched_ffb - ctx->sh4_sched_next + SH4_TIMESLICE - ctx->cycle_counter; }
	// The instruction that issues in this clock makes the accesses that follow
	// For the recompiler, around a tas.b: its accesses must not begin anew
	bool hasLock() const { return locked; }
	void unlock() { locked = false; }
	// The same for the recompiler: the instruction issued this many clocks before the clock counted up to
	void beginBefore(u32 clocks) {
		begin();
		issue -= std::min<u64>(clocks, issue);
	}
	void begin() {
		if (stale)
			reset();
		issue = now();
		held = 0;
		locked = false;
	}
	// How long the instruction has been held since begin()
	int waited() const { return held; }

	void read(u32 addr, u32 size);
	void write(u32 addr, u32 size);
	// A line written back by OCBWB or OCBP (hold 0) or put out by movca.l (hold 2)
	void writeBack(u32 addr, int hold);
	// The data cache reads a line; victim: the address of the dirty line it replaces, or ~0
	void fill(Miss why, u32 addr, u32 victim);
	// An access to a line that is in the data cache
	void hit(u32 addr, bool store) {
		if (settle > issue + 2 && !locked)
			waitHit(addr, store);
	}
	// OCBI, OCBP and OCBWB
	void cacheOp(u32 addr, bool present, int own);
	void cacheOpClean() { opBusy = at() + 2; }
	void tas(u32 addr);
	void queueStore(int queue) { holdUntil(queueDone[queue] + 2); }
	void queueFlush(int queue, u32 addr);
	void onChip(u32 addr, u32 size, bool write);
	// The access an instruction makes next is put back
	void delay(int clocks) { hold(clocks); }
	// An access to one of the SH4's own registers has held the program
	bool takeChipHeld() { bool h = chipHeld; chipHeld = false; return h; }

	// The next fetch: the clock it begins in, the one its instruction could issue in, and if it is for the target of a branch
	void setFetch(s64 began, s64 due, bool target) { fetchBegan = began; fetchDue = due; fetchTarget = target; }
	// The instruction cache reads a line. wanted: false for one the fetch only ran on into behind a branch. Returns the clock its first words come in
	s64 fetchLine(u32 addr, bool wanted = true);
	// Code is read without the cache
	void fetchWord(u32 addr);
	// Code comes from the cache: nothing is read ahead
	void fetchCached() { codeWord = ~0u; codeAhead[0] = codeAhead[1] = 0; }
	// When the code last fetched came, if it was not in the cache
	bool takeFetched(s64& data, bool& uncached) {
		data = fetched;
		uncached = codeWord != ~0u;
		fetched = 0;
		return data != 0;
	}

	// A DMA has the bus from first to second in each window. turn: clocks until it is back after an access between two windows, -1: its windows stay where they are
	void dmaBegin(std::deque<std::pair<u64, u64>>&& windows, int turn);
	// How far accesses have put the DMA back since the last call
	int dmaPutBack() { int d = dmaShift; dmaShift = 0; return d; }

private:
	void reset();
	u64 at() const { return issue + 2 + held; }
	void hold(int clocks) { held += clocks; ctx->cycle_counter -= clocks; }
	void holdUntil(u64 t) {
		if (t > at())
			hold((int)(t - at()));
	}
	u64 freeFrom(u64 t, bool ram);
	u64 dmaWait(u64 t);
	bool otherRow(u32 addr);
	u64 readAt(u64 t, u32 addr, u32 size, u64& start);
	s64 readCode(u32 addr, s64 from);
	int nextAhead(s64& from) const;
	void readAhead(s64 t);
	u64 freeNow(u64 t, bool ram);
	void waitHit(u32 addr, bool store);

	Sh4Context *ctx = nullptr;
	u64 issue = 0;
	int held = 0;
	bool stale = true;
	bool locked = false;		// a tas.b has the bus: its read and write are paid
	u64 busy = 0;				// the bus is free from here
	u64 refresh = 0;
	u32 rows[4] = { ~0u, ~0u, ~0u, ~0u };
	// The line the data cache read last
	u32 line = ~0u, word = 0;
	u64 first = 0;				// its first pair of words came
	u64 usable = 0;				// the line can be used
	u64 gate = 0, missGate = 0;	// a store waits until here, one that misses
	u64 settle = 0;				// nothing waits for the line from here
	u64 opBusy = 0;
	u64 queueDone[2] = {};
	u64 posted = 0;
	u64 fetchEnd = 0;			// the instruction cache has its last line in
	s64 fetchBegan = 0, fetchDue = 0;
	bool fetchTarget = false;
	s64 fetched = 0;
	// Code without the cache: the word in use, when it came, when its first instruction could issue, and when the two behind it came (0: not read)
	u32 codeWord = ~0u;
	s64 codeData = 0, codeDue = 0;
	bool codeSecond = false;	// the word's second instruction has been fetched
	s64 codeAhead[2] = {};
	bool chipHeld = false;
	std::deque<std::pair<u64, u64>> dma;
	int dmaTurn = -1;
	bool dmaUsed = false;
	int dmaShift = 0;
};

extern Sh4Bus bus;
