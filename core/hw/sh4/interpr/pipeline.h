// The SH4's pipeline with console timing: the clock each instruction issues in.
// Two instructions issue in one clock when their groups allow it and neither waits for a result. The rules and figures are measured on a console and come from accucast
// (docs/sh4-timing.md, MIT licence, https://github.com/beigeceleron/accucast).
// Times here are the pipeline's own: clocks in which it moved. What the bus held it for is added up beside them, so a hold moves all that is under way together.
#pragma once
#include <cstring>
#include <vector>
#include "types.h"
#include "../bus.h"
#include <algorithm>
#include <memory>

class Pipeline
{
	enum : u8 { T = 16, S, Gbr, Pr, Mach, Macl, Fpul, FpControl, FpFlags, Sr, Vbr, Ssr, Spc, Sgr, Dbr, Bank, Fp = 32 };
	enum Group : u8 { MT, EX, BR, LS, FE, CO };
	enum Kind : u8 { Plain, Branch, Skip, Return };

	static constexpr u64 bit(int r) { return 1ull << r; }
	static constexpr u64 Mac = 1ull << Mach | 1ull << Macl;

	// Clocks after issue until the result can be used: forwarded, read from the register file, stored
	struct Result { u64 regs; u8 use, file, store; };

	struct Shape
	{
		u64 in = 0;						// registers read, forwarded
		u64 file = 0;					// read from the register file
		u64 store = 0;					// a store's data
		u64 late = 0;					// read two stages late
		u64 writes = 0;					// FPU registers written: another write of them waits writeAfter clocks
		Result results[4] = {};
		Group group = MT;
		Kind kind = Plain;
		u8 slots = 1;					// issue clocks it takes
		u8 lockFrom = 0, lockTo = 0;	// clocks it keeps the FPU's first stage from others
		u8 divider = 0;					// clocks until the divider is free
		u8 writeAfter = 0;
		u8 redirect = 0;				// a taken branch: clocks to its target
		bool always = false, onTrue = false, slot = false;
		bool fpu = false;				// needs the FPU's first stage the clock after it issues
		bool refetch = false;			// writes SR: what follows is fetched again
		bool access = false;			// reads or writes memory
		bool known = false;

		Shape() = default;
		Shape(Group g, int slots = 1) : group(g), slots(slots), fpu(g == FE) {}
		Shape& reads(u64 r) { in |= r; return *this; }
		Shape& gives(u64 r, int use, int file, int store) {
			int i = 0;
			while (results[i].regs != 0)
				i++;
			results[i] = { r, (u8)use, (u8)file, (u8)store };
			return *this;
		}
		Shape& gives(u64 r, int use) { return gives(r, use, use, use); }
		Shape& locks(int from, int to) { lockFrom = from; lockTo = to; return *this; }
		Shape& rewrite(int clocks) { writeAfter = clocks; return *this; }
		Shape& branch(int clocks, bool always, bool slot, bool onTrue = false) {
			kind = Branch; redirect = clocks; this->always = always; this->slot = slot; this->onTrue = onTrue;
			return *this;
		}
		Shape& memory() { access = true; return *this; }
	};

	static constexpr int Queue = 5;			// the fetch is this many instructions ahead of the issue
	static constexpr int TargetLate = 8;	// a target that is not in the cache, of a branch that issued beside an instruction that had waited
	static constexpr int EarlyWindow = 3;	// instructions after an access to one of the SH4's own registers in which a branch has its target fetched early
	static constexpr int FillRest = 6;

public:
	// The instruction at pc is about to be fetched. hits: it is in the instruction cache
	void fetch(u32 pc, bool hits)
	{
		follow();
		s64 began, due;
		const bool target = toTarget();
		if (target)
		{
			due = std::max(next, redirect) + held;
			// While a line is being read the cache answers for no other
			if (due < fillEnd + 3 + (hits ? 1 : 0))
			{
				due = fillEnd + 4;
				redirect = due - held;
			}
			dataLate = targetLate ? TargetLate : 0;
			targetLate = false;
			targetEarly = fetchEarly && hits;
			fetchEarly = false;
			began = due - 1;
			fetchFromClock = began;
			fetchFromWord = pc & ~3;
		}
		else
		{
			due = (open ? cyc : next) + held;
			const s64 reach = fetchFromClock + (s64)((pc - fetchFromWord) / 4);
			began = std::min(std::max(reach, room()), due - 1);
		}
		bus.setFetch(began, due, target);
	}

	// It issues. Returns the clock
	u64 issue(u16 code, u32 pc, bool tBit, u32 fpscr, bool blocked)
	{
		const Shape& s = shape(code, fpscr);
		last = &s;
		delayed = 0;
		if (heldAgo < 255)
			heldAgo++;
		s64 data;
		bool uncached;
		if (bus.takeFetched(data, uncached))
		{
			if (uncached)
			{
				// Code without the cache comes a word at a time; what is already in goes on
				const s64 ready = data + 1 - held;
				if (ready > cyc)
				{
					open = false;
					next = std::max(next, ready);
				}
				place(s, pc, true);
				fetchFromClock = data;
			}
			else
			{
				place(s, pc, true);
				held += std::max<s64>(data + 1 + dataLate - clock(), 0);
				fillEnd = data + FillRest;
				fetchFromClock = data + dataLate;
			}
			fetchFromWord = pc & ~3;
		}
		else
			place(s, pc, true);
		dataLate = 0;
		recent[recentAt] = clock();
		recentAt = (recentAt + 1) % 8;
		if (s.access)
		{
			accessAt = cyc;
			accessSecond = second;
		}
		if (s.kind != Plain)
		{
			results(s);
			if (s.always || tBit == s.onTrue)
				take(s, pc, blocked);
		}
		return clock();
	}

	// Clocks an access waits that comes too soon after the return from an exception
	int accessWait()
	{
		if (!replay || !last->access)
			return 0;
		replay = false;
		delayed = cyc < exceptionReady ? 2 : 0;
		return delayed;
	}

	// The instruction has been carried out. (A branch has carried out its delay slot too, and left its results when it issued.)
	void finish()
	{
		if (last->kind != Plain)
			return;
		follow();
		if (bus.takeChipHeld())
			heldAgo = 0;
		results(*last);
	}

	// The instruction just carried out was a BT or BF over one instruction, and taken: that one is dropped
	bool skips()
	{
		const bool s = skipping;
		skipping = false;
		return s;
	}
	u64 drop(u16 code, u32 pc)
	{
		follow();
		place(shape(code, 0), pc, false);
		return clock();
	}

	// The line the fetch had run on into when the branch turned it, or 0
	u32 ahead()
	{
		const u32 l = aheadLine;
		aheadLine = 0;
		return l;
	}
	void aheadFilled(s64 data) { fillEnd = data + FillRest; }

	// The instruction just issued raised an exception. slow: TRAPA and address errors. Returns the clock before the handler's first instruction
	u64 exception(bool slow)
	{
		follow();
		// (an access that raises one has not been made: it has not waited)
		held -= delayed;
		const s64 start = slow ? std::max(cyc, exceptionReady) : cyc;
		replay = false;
		return enter(start + (slow ? 7 : 5));
	}

	u64 interrupt(bool asleep)
	{
		follow();
		const s64 c = std::max(next, redirected ? redirect : 0) + (asleep ? 16 : 0);
		return enter(std::max(c + 6, accessAt + 11 - (accessSecond ? 1 : 0)));
	}

	// ---- a block of code by the rules alone, for the recompiler: everything in the caches, no wait on the bus

	// left: what the block before it leaves (blockLeaves), or nullptr for a block that begins with nothing under way
	void blockBegin(const u8 *left = nullptr)
	{
		cyc = 0;
		clear();
		inSlot = false;
		blockEnd = blockTaken = 0;
		if (left == nullptr)
			return;
		Left l;
		memcpy(&l, left, sizeof(l));
		memcpy(ready, l.ready, sizeof(ready));
		memcpy(locks, l.locks, sizeof(locks));
		lockEnd = l.lockEnd;
		dividerFree = l.dividerFree;
		open = l.open;
		openGroup = l.openGroup;
		openPc = l.openPc;
		if (l.target)
		{
			// the block's first instruction is the target of a taken branch
			redirected = true;
			redirect = 1;
			targetEarly = false;
		}
	}
	// What the entry into an exception or interrupt handler leaves to the handler's first block: SSR, SPC and SGR can be used two
	// clocks after its first
	void entryLeaves(std::vector<u8>& out) const
	{
		Left l;
		memset(&l, 0, sizeof(l));
		for (int r : { Ssr, Spc, Sgr })
			l.ready[r].use = 3;
		out.assign((const u8 *)&l, (const u8 *)&l + sizeof(l));
	}
	// What the block given so far leaves to the one that follows it: results and FPU stages still under way, the divider, an instruction
	// that can take a partner, and if the next is the target of a taken branch. Clock 1 is the next block's first. taken: by its
	// conditional branch. False, and out empty: nothing that the next block could notice
	bool blockLeaves(bool taken, std::vector<u8>& out) const
	{
		const s64 end = taken ? std::max(std::max(next, blockEnd), blockTaken) : std::max(next, blockEnd);
		const s64 shift = end - 1;
		Left l;
		memset(&l, 0, sizeof(l));
		bool any = false;
		const auto rel = [&](s64 t) { const s64 r = std::max<s64>(t - shift, 0); any = any || r > 1; return r; };
		for (int r = 0; r < 64; r++)
			l.ready[r] = { rel(ready[r].use), rel(ready[r].file), rel(ready[r].store), rel(ready[r].write) };
		for (int i = 0; i < 4; i++)
		{
			l.locks[i].to = rel(locks[i].to);
			l.locks[i].from = l.locks[i].to == 0 ? 0 : std::max<s64>(locks[i].from - shift, 0);
		}
		l.lockEnd = rel(lockEnd);
		l.dividerFree = rel(dividerFree);
		l.target = taken || blockEnd != 0;
		l.open = !l.target && open && next == end;
		if (l.open)
		{
			l.openGroup = openGroup;
			l.openPc = openPc;
		}
		any = any || l.open || l.target;
		out.clear();
		if (any)
			out.assign((const u8 *)&l, (const u8 *)&l + sizeof(l));
		return any;
	}
	// One instruction of the block, in order (a delay slot after its branch)
	void blockOp(u16 code, u32 pc, u32 fpscr)
	{
		const Shape& s = shape(code, fpscr);
		place(s, pc, true);
		results(s);
		redirected = false;
		// a branch that is always taken: its target issues no sooner than this
		if (s.kind != Plain && s.kind != Skip)
			(s.always ? blockEnd : blockTaken) = cyc + s.redirect;
	}
	// More when the conditional branch the block ends in is taken
	u32 blockTakenClocks() const { return (u32)std::max<s64>(blockTaken - std::max(next, blockEnd), 0); }
	// The clock, from the block's first, in which the instruction given last issues
	u32 blockAt() const { return (u32)std::max<s64>(cyc - 1, 0); }
	// Clocks from the block's first instruction to the first one after it
	u32 blockClocks() const { return (u32)std::max<s64>(std::max(next, blockEnd) - 1, 1); }

private:
	s64 clock() const { return cyc + held; }
	bool toTarget() const { return redirected && !inSlot; }
	s64 room() const { return recent[(recentAt + 8 - Queue) % 8] + 1; }

	// Time that has passed on the bus's clock since: a hold
	void follow()
	{
		const s64 passed = (s64)bus.now() - clock();
		if (passed < 0 || passed > 100000000)
		{
			// a reset or a loaded state
			clear();
			held = (s64)bus.now() - cyc;
			fillEnd = accessAt = exceptionReady = 0;
			replay = false;
			std::fill(std::begin(recent), std::end(recent), 0);
			fetchFromClock = 0;
		}
		else
			held += passed;
	}

	void clear()
	{
		next = cyc + 1;
		open = redirected = inSlot = second = targetLate = skipping = fetchEarly = targetEarly = false;
		aheadLine = 0;
		dataLate = 0;
		for (Ready& r : ready)
			r = {};
		for (Lock& l : locks)
			l = {};
		lockEnd = 0;
		dividerFree = 0;
	}

	u64 enter(s64 first)
	{
		redirected = inSlot = targetLate = fetchEarly = open = skipping = false;
		aheadLine = 0;
		heldAgo = 255;
		cyc = first - 1;
		next = first;
		for (int r : { Ssr, Spc, Sgr })
			ready[r].use = first + 2;
		return clock();
	}

	void take(const Shape& s, u32 pc, bool blocked)
	{
		if (s.kind == Skip)
		{
			skipping = true;
			return;
		}
		if (s.kind == Return && blocked)
		{
			exceptionReady = cyc + s.redirect + 2;
			replay = true;
		}
		redirect = cyc + s.redirect;
		redirected = true;
		inSlot = s.slot;
		targetLate = second && waited;
		fetchEarly = heldAgo <= EarlyWindow;

		// The fetch runs on past the branch until it is turned. If it has got to the next line by then and that is not in the cache, it is read
		const u32 at = pc & 0x1f;
		if (at < 20 || (s.slot && at == 30))
			return;
		const u32 line = (pc & ~0x1f) + 0x20;
		const s64 reach = fetchFromClock + (s64)((line - fetchFromWord) / 4);
		s64 from;
		if (at >= 24)
			from = room();
		else
		{
			const int between = (line - pc) / 2;
			if (between <= Queue)
				from = recent[(recentAt + 8 - 1 - (Queue - between)) % 8] + 1;
			else if (s.slot && between == Queue + 1)
				from = clock() + 1;
			else
				return;
			if (reach > clock() + 1)
				return;
		}
		aheadLine = line;
		bus.setFetch(std::max(reach, from), 0, false);
	}

	template<typename F>
	static void each(u64 regs, F f)
	{
		for (; regs != 0; regs &= regs - 1)
			f(ctz(regs));
	}
	static int ctz(u64 v)
	{
#ifdef _MSC_VER
		unsigned long i;
		_BitScanForward64(&i, v);
		return i;
#else
		return __builtin_ctzll(v);
#endif
	}

	s64 need(const Shape& s) const
	{
		s64 t = 0;
		each(s.in, [&](int r) { t = std::max(t, ready[r].use); });
		each(s.file, [&](int r) { t = std::max(t, ready[r].file); });
		each(s.store, [&](int r) { t = std::max(t, ready[r].store); });
		each(s.late, [&](int r) { t = std::max(t, ready[r].use - 2); });
		each(s.writes, [&](int r) { t = std::max(t, ready[r].write); });
		if (s.divider != 0)
			t = std::max(t, dividerFree);
		return t;
	}

	// The first clock from c on in which an FPU operation finds the first stage free the clock after
	s64 stageFree(s64 c) const
	{
		if (lockEnd <= c)
			return c;
		for (bool again = true; again; )
		{
			again = false;
			for (const Lock& l : locks)
				if (l.from <= c + 1 && c + 1 <= l.to)
				{
					c = l.to;
					again = true;
				}
		}
		return c;
	}

	static bool pairs(Group a, Group b) {
		return a == MT && b == MT ? true : a != CO && b != CO && a != b;
	}

	void place(const Shape& s, u32 pc, bool real)
	{
		bool target = false;
		if (inSlot)
			inSlot = false;
		else if (redirected)
		{
			target = true;
			redirected = false;
			open = false;
			targetLate = false;
		}
		const s64 ready = real ? need(s) : 0;
		// (an instruction at the end of a 1 KB page does not issue with the next)
		second = open && pairs(openGroup, s.group) && ready <= cyc && (openPc & 0x3fe) != 0x3fe
				&& (!s.fpu || stageFree(cyc) == cyc);
		if (second)
		{
			open = false;
			return;
		}
		const s64 from = target ? std::max(next, redirect) : next;
		s64 c = std::max(from, ready);
		if (s.fpu && real)
			c = stageFree(c);
		cyc = c;
		next = c + s.slots;
		waited = c > from;
		// a target in the second half of a 32-bit word issues alone, unless it was fetched early
		const bool alone = target && (pc & 2) != 0 && !targetEarly;
		if (target)
			targetEarly = false;
		open = s.slots == 1 && s.group != CO && !alone;
		openGroup = s.group;
		openPc = pc;
	}

	void results(const Shape& s)
	{
		for (const Result& d : s.results)
		{
			if (d.regs == 0)
				break;
			// A slow result can land after a later instruction has written the register: readers wait for all writes under way
			each(d.regs, [&](int r) {
				ready[r].use = std::max(ready[r].use, cyc + d.use);
				ready[r].file = std::max(ready[r].file, cyc + d.file);
				ready[r].store = std::max(ready[r].store, cyc + d.store);
			});
		}
		if (s.writeAfter != 0)
			each(s.writes, [&](int r) { ready[r].write = std::max(ready[r].write, cyc + s.writeAfter); });
		if (s.lockTo != 0)
		{
			Lock *l = &locks[0];
			for (Lock& o : locks)
				if (o.to < l->to)
					l = &o;
			*l = { cyc + s.lockFrom, cyc + s.lockTo };
			lockEnd = std::max(lockEnd, l->to);
		}
		if (s.divider != 0)
			dividerFree = cyc + s.divider;
		if (s.refetch)
		{
			redirect = next;
			redirected = true;
			inSlot = false;
		}
	}

	// ---- what each instruction is

	const Shape& shape(u16 code, u32 fpscr)
	{
		if (!shapes)
			shapes = std::make_unique<Shape[]>(0xf000 + 0x1000 * 8);
		Shape& s = shapes[code < 0xf000 ? code : 0xf000 + (code & 0xfff) * 8 + ((fpscr >> 19) & 7)];
		if (!s.known)
		{
			s = code < 0xf000 ? integer(code) : fpu(code, fpscr);
			for (const Result& d : s.results)
				s.writes |= d.regs;
			s.writes &= ~0ull << Fp | bit(Fpul);
			s.known = true;
		}
		return s;
	}

	static u64 control(int m)
	{
		static constexpr u8 regs[] = { Sr, Gbr, Vbr, Ssr, Spc };
		return bit(m >= 8 ? (int)Bank : m < 5 ? (int)regs[m] : (int)Sr);
	}

	// LDS, LDC and their forms from memory
	static Shape loadControl(u64 rm, u64 own, int m, bool system)
	{
		const auto co = [&](int slots) { Shape s(CO, slots); s.reads(rm); if (own) s.gives(own, 1).memory(); return s; };
		if (system)
		{
			if (m == 5)
				return own ? co(1).gives(bit(Fpul), 2, 3, 2) : Shape(LS).reads(rm).gives(bit(Fpul), 1, 3, 1);
			if (m == 6)
				return co(1).reads(bit(FpControl)).gives(bit(FpControl) | bit(FpFlags), 4).locks(2, 4);
			if (m == 2)
				return co(2).gives(bit(Pr), 3);
			if (m == 15)
				return co(1).gives(bit(Dbr), 3);
			return co(1).gives(bit(m == 0 ? Mach : Macl), 3).locks(2, 3);
		}
		if (m == 0)
		{
			Shape s = co(5).gives(bit(Sr) | bit(T) | bit(S), 5);
			s.refetch = true;
			return s;
		}
		return co(m == 1 ? 3 : 1).gives(control(m), 3);
	}

	// STS, STC and their forms to memory
	static Shape storeControl(u64 rn, bool memory, int m, bool system)
	{
		const auto co = [&](int slots, u64 regs, int clocks) {
			Shape s(CO, slots);
			s.reads(regs);
			if (memory)
				s.reads(rn).gives(rn, 1).memory();
			else
				s.gives(rn, clocks);
			return s;
		};
		if (system)
			switch (m)
			{
			case 0: return co(1, bit(Mach), 3);
			case 1: return co(1, bit(Macl), 3);
			case 2: return co(2, bit(Pr), 2);
			case 3: return co(3, bit(Sgr), 3);
			case 5:
				if (memory)
					return co(1, bit(Fpul), 1);
				else
				{
					Shape s(LS);
					s.late = bit(Fpul);
					return s.gives(rn, 3);
				}
			case 6: return co(1, bit(FpControl) | bit(FpFlags), 3);
			default: return co(2, bit(Dbr), 2);
			}
		return co(2, m == 0 ? bit(Sr) | bit(T) | bit(S) : control(m), 2);
	}

	static Shape integer(u16 code)
	{
		const int m = (code >> 4) & 15, l = code & 15, low = code & 0xff;
		const u64 rn = bit((code >> 8) & 15), rm = bit(m), r0 = bit(0), t = bit(T);
		const auto load = [&](u64 regs, u64 to) { return Shape(LS).reads(regs).gives(to, 2).memory(); };
		const auto store = [&](u64 regs) { return Shape(LS).reads(regs).memory(); };
		const auto alu = [&](u64 regs, u64 to) { return Shape(EX).reads(regs).gives(to, 1); };
		const auto test = [&](u64 regs) { return Shape(MT).reads(regs).gives(t, 1); };
		const auto multiply = [&](u64 to) { return Shape(CO, 2).reads(rn | rm).gives(to, 4).locks(3, 4); };
		const auto accumulate = [&]() {
			return Shape(CO, 2).reads(rn | rm | Mac | bit(S)).gives(rn | rm, 2).gives(Mac, 4).locks(3, 4).memory();
		};
		const auto jump = [&](u64 regs, bool call) {
			Shape s(CO, 2);
			s.reads(regs);
			if (call)
				s.gives(bit(Pr), 3);
			return s.branch(3, true, true);
		};
		switch (code >> 12)
		{
		case 0:
			switch (l)
			{
			case 2: return storeControl(rn, false, m, false);
			case 3:
				if (m == 0 || m == 2)
					return jump(rn, m == 0);
				return store(m == 12 ? rn | r0 : rn);						// PREF, OCBI, OCBP, OCBWB, MOVCA.L
			case 4: case 5: case 6: return store(rn | rm | r0);
			case 7: return multiply(bit(Macl));
			case 8:
				switch (m)
				{
				case 0: case 1: return Shape(MT).gives(t, 1);
				case 2: return Shape(CO).gives(Mac, 3).locks(2, 3);
				case 3: return Shape(CO, 3);
				default: return Shape(CO).reads(bit(S)).gives(bit(S), 3);
				}
			case 9:
				if (m == 1) return Shape(EX).gives(t, 1);
				if (m == 2) return alu(t, rn);
				return Shape(MT);
			case 10: return storeControl(rn, false, m, true);
			case 11:
				if (m == 0) return jump(bit(Pr), false);
				if (m == 1) return Shape(CO, 4);
				if (m == 2)
				{
					Shape s = Shape(CO, 5).reads(bit(Ssr) | bit(Spc)).branch(7, true, true);
					s.kind = Return;
					return s;
				}
				return Shape(MT);
			case 12: case 13: case 14: return load(rm | r0, rn);
			case 15: return accumulate();
			default: return Shape(MT);
			}
		case 1: return store(rn | rm);
		case 2:
			switch (l)
			{
			case 0: case 1: case 2: return store(rn | rm);
			case 4: case 5: case 6: return store(rn | rm).gives(rn, 1);
			case 7: return alu(rn | rm, t);
			case 8: case 12: return test(rn | rm);
			case 14: case 15: return multiply(bit(Macl));
			case 3: return Shape(MT);
			default: return alu(rn | rm, rn);
			}
		case 3:
			switch (l)
			{
			case 0: case 2: case 3: case 6: case 7: return test(rn | rm);
			case 5: case 13: return multiply(Mac);
			case 4: case 10: case 14: return alu(rn | rm | t, rn | t);
			case 11: case 15: return alu(rn | rm, rn | t);
			case 8: case 12: return alu(rn | rm, rn);
			default: return Shape(MT);
			}
		case 4:
			switch (l)
			{
			case 0: return alu(rn, rn | t);
			case 1: case 5: return m == 1 ? test(rn) : alu(l == 5 && m == 2 ? rn | t : rn, rn | t);
			case 4: return alu(m == 2 ? rn | t : rn, rn | t);
			case 8: case 9: return alu(rn, rn);
			case 2: return storeControl(rn, true, m, true);
			case 3: return storeControl(rn, true, m, false);
			case 6: return loadControl(rn, rn, m, true);
			case 7: return loadControl(rn, rn, m, false);
			case 10: return loadControl(rn, 0, m, true);
			case 14: return loadControl(rn, 0, m, false);
			case 11: return m == 1 ? Shape(CO, 5).reads(rn).gives(t, 5).memory() : jump(rn, m == 0);
			case 12: case 13: return alu(rn | rm, rn);
			case 15: return accumulate();
			default: return Shape(MT);
			}
		case 5: return load(rm, rn);
		case 6:
			if (l < 3) return load(rm, rn);
			if (l == 3) return Shape(MT).reads(rm).gives(rn, 0);
			if (l < 7) return Shape(LS).reads(rm).gives(rm, 1).gives(rn, 2).memory();
			if (l == 10) return alu(rm | t, rn | t);
			return alu(rm, rn);
		case 7: return alu(rn, rn);
		case 8:
			switch ((code >> 8) & 15)
			{
			case 0: case 1: return store(rm | r0);
			case 4: case 5: return load(rm, r0);
			case 8: return test(r0);
			case 9: case 11: case 13: case 15:
			{
				const int n = (code >> 8) & 15;
				Shape s = Shape(BR).reads(t).branch(2, false, n >= 13, n == 9 || n == 13);
				if (n < 13 && low == 0)
					s.kind = Skip;
				return s;
			}
			default: return Shape(MT);
			}
		case 9: case 13: return load(0, rn);
		case 10: return Shape(BR).branch(2, true, true);
		case 11: return Shape(BR).gives(bit(Pr), 3).branch(2, true, true);
		case 12:
			switch ((code >> 8) & 15)
			{
			case 0: case 1: case 2: return store(bit(Gbr) | r0);
			case 3: return Shape(CO);										// TRAPA: its entry is exception()'s
			case 4: case 5: case 6: return load(bit(Gbr), r0);
			case 7: return Shape(EX).gives(r0, 1);
			case 8: return test(r0);
			case 12: return Shape(CO, 3).reads(r0 | bit(Gbr)).gives(t, 3).memory();
			case 13: case 14: case 15: return Shape(CO, 4).reads(r0 | bit(Gbr)).memory();
			default: return alu(r0, r0);
			}
		default: return Shape(EX).gives(rn, 1);								// MOV #imm,Rn
		}
	}

	static Shape fpu(u16 code, u32 fpscr)
	{
		const bool dbl = (fpscr >> 19) & 1, pairMoves = (fpscr >> 20) & 1, bank = (fpscr >> 21) & 1;
		const int n = (code >> 8) & 15, m = (code >> 4) & 15, l = code & 15;
		const auto fr = [bank](int r, bool other = false) { return bit(Fp + (bank != other ? 16 : 0) + (r & 15)); };
		const auto dr = [&](int r) { return fr(r & 14) | fr(r | 1); };
		const auto moved = [&](int r) { return !pairMoves ? fr(r) : fr(r & 14, r & 1) | fr(r | 1, r & 1); };
		const u64 rn = bit(n), rm = bit(m), r0 = bit(0), fpul = bit(Fpul), flags = bit(FpFlags);
		// moves are of the load and store group: at once to a reader, in the register file three clocks on
		const auto move = [](Shape s, u64 to, int clocks) { return s.gives(to, clocks, 3, clocks); };
		const auto stored = [&](Shape s) { s.store = moved(m); return s.memory(); };
		const auto op = [](u64 regs) { return Shape(FE).reads(regs | bit(FpControl)); };
		const auto opFile = [](u64 regs) { Shape s = Shape(FE).reads(bit(FpControl)); s.file = regs; return s; };
		// the low word of a double comes first, the high one a clock later
		const auto pairOut = [&](Shape s, int clocks) { return s.gives(fr(n & 14), clocks + 1, clocks + 1, clocks).gives(fr(n | 1), clocks); };
		const u64 fn = fr(n), fm = fr(m);
		switch (l)
		{
		case 0: case 1: case 2:												// FADD, FSUB, FMUL
			if (dbl) return pairOut(opFile(dr(n) | dr(m)), 7).gives(flags, 9).locks(1, 6).rewrite(6);
			return op(fn | fm).gives(fn, 3, 3, 2).gives(flags, 4).rewrite(1);
		case 3:																// FDIV
			if (dbl)
			{
				Shape s = pairOut(opFile(dr(n) | dr(m)), 24).gives(flags, 26).locks(22, 24).rewrite(24);
				s.divider = 21;
				return s;
			}
			else
			{
				Shape s = op(fn | fm).gives(fn, 12, 12, 11).gives(flags, 13).locks(10, 10).rewrite(11);
				s.divider = 10;
				return s;
			}
		case 4: case 5:														// FCMP
			if (dbl)
			{
				Shape s = Shape(CO, 2).reads(bit(FpControl)).gives(bit(T), 3).gives(flags, 5).locks(1, 2);
				s.file = dr(n) | dr(m);
				s.fpu = true;
				return s;
			}
			return op(fn | fm).gives(bit(T), 2).gives(flags, 4);
		case 6: return move(Shape(LS).reads(rm | r0).memory(), moved(n), 2);
		case 7: return stored(Shape(LS).reads(rn | r0));
		case 8: return move(Shape(LS).reads(rm).memory(), moved(n), 2);
		case 9: return move(Shape(LS).reads(rm).gives(rm, 1).memory(), moved(n), 2);
		case 10: return stored(Shape(LS).reads(rn));
		case 11: return stored(Shape(LS).reads(rn).gives(rn, 1));
		case 12: return move(Shape(LS).reads(moved(m)), moved(n), 0);
		case 14:															// FMAC
			if (dbl) return op(0);
			return op(fn | fm | fr(0)).gives(fn, 3, 3, 2).gives(flags, 4).rewrite(1);
		case 13:
			switch (m)
			{
			case 0: return move(Shape(LS).reads(fpul), fn, 0);				// FSTS
			case 1: return move(Shape(LS).reads(fn), fpul, 0);				// FLDS
			case 2:															// FLOAT
				if (dbl) return pairOut(opFile(fpul), 3).gives(flags, 5).locks(1, 2).rewrite(2);
				return op(fpul).gives(fn, 3, 3, 2).gives(flags, 4).rewrite(1);
			case 3:															// FTRC
				if (dbl) return opFile(dr(n)).gives(fpul, 4).gives(flags, 5).locks(1, 2).rewrite(2);
				return op(fn).gives(fpul, 3).gives(flags, 4).rewrite(1);
			case 4: case 5: return move(Shape(LS).reads(fn), fn, 0);
			case 6:															// FSQRT
				if (dbl)
				{
					Shape s = pairOut(opFile(dr(n)), 23).gives(flags, 25).locks(21, 23).rewrite(23);
					s.divider = 20;
					return s;
				}
				else
				{
					Shape s = op(fn).gives(fn, 11, 11, 10).gives(flags, 12).locks(9, 9).rewrite(10);
					s.divider = 9;
					return s;
				}
			case 7:															// FSRRA
				if (dbl) return op(0);
				return opFile(fn).gives(fn, 6, 6, 5).gives(flags, 7).locks(2, 4).rewrite(4);
			case 8: case 9: return move(Shape(LS), fn, 0);
			case 10:														// FCNVSD
				if (dbl) return pairOut(opFile(fpul), 3).gives(flags, 5).locks(1, 2).rewrite(2);
				return op(fpul).gives(fn, 3).gives(flags, 4).rewrite(1);
			case 11:														// FCNVDS
				if (dbl) return opFile(dr(n)).gives(fpul, 4).gives(flags, 5).locks(1, 2).rewrite(2);
				return op(fn).gives(fpul, 3).gives(flags, 4).rewrite(1);
			case 14:														// FIPR
			{
				if (dbl) return op(0);
				const int a = n & 12, b = (n & 3) * 4;
				u64 v = 0;
				for (int i = 0; i < 4; i++)
					v |= fr(a + i) | fr(b + i);
				return opFile(v).gives(fr(a + 3), 4, 4, 3).gives(flags, 5).locks(2, 2).rewrite(2);
			}
			case 15:
				if ((n & 3) == 1)											// FTRV
				{
					if (dbl) return op(0);
					const int a = n & 12;
					u64 v = 0;
					for (int i = 0; i < 16; i++)
						v |= fr(i, true);
					for (int i = 0; i < 4; i++)
						v |= fr(a + i);
					return opFile(v).gives(fr(a) | fr(a + 1), 5).gives(fr(a + 2), 6, 6, 5).gives(fr(a + 3), 7, 7, 6).gives(flags, 8).locks(2, 5).rewrite(5);
				}
				if ((n & 1) == 0)											// FSCA
				{
					if (dbl) return op(0);
					return op(fpul).gives(fn, 6, 6, 5).gives(fr(n | 1), 7, 7, 6).locks(2, 5).rewrite(5);
				}
				return Shape(FE);											// FSCHG, FRCHG
			}
			return Shape(FE);
		default: return Shape(FE);
		}
	}

	struct Ready { s64 use, file, store, write; };
	struct Lock { s64 from, to; };
	struct Left
	{
		Ready ready[64];
		Lock locks[4];
		s64 lockEnd, dividerFree;
		u32 openPc;
		Group openGroup;
		bool open, target;
	};

	std::unique_ptr<Shape[]> shapes;
	const Shape *last = nullptr;
	s64 blockEnd = 0, blockTaken = 0;
	s64 cyc = 1000;						// the clock of the last issue
	s64 next = 1001;					// the first the next can be in
	s64 held = 0;						// clocks the bus has held the pipeline
	bool open = false;					// the instruction of that clock can take a partner
	Group openGroup = CO;
	u32 openPc = 0;
	bool second = false;				// the last one was a partner
	bool waited = false;
	bool redirected = false;			// a branch has been taken: its target can issue from redirect on
	bool inSlot = false;				// its delay slot comes first
	bool skipping = false;
	s64 redirect = 0;
	bool targetLate = false, fetchEarly = false, targetEarly = false;
	int heldAgo = 255;
	Ready ready[64] = {};
	Lock locks[4] = {};
	s64 lockEnd = 0;
	s64 dividerFree = 0;
	s64 exceptionReady = 0;				// after a return from an exception: when the next one can start
	bool replay = false;
	int delayed = 0;
	s64 accessAt = 0;
	bool accessSecond = false;
	s64 fillEnd = 0;					// the instruction cache has its last line in
	s64 fetchFromClock = 0;				// where the fetch last started afresh
	u32 fetchFromWord = 0;
	s64 dataLate = 0;
	u32 aheadLine = 0;
	s64 recent[8] = {};
	unsigned recentAt = 0;
};
