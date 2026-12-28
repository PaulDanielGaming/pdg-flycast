// The SH4's pipeline with console timing: the clock each instruction issues in.
// Two instructions issue in one clock when their groups allow it and neither waits for the other's result (SH7750 hardware manual, 8.3); the latencies are the ones measured on a
// console (accucast, docs/sh4-timing.md).  Times are the bus's clocks, so a result that is still under way goes on while the bus holds the program.  PIPE=0 in the environment: off.
#pragma once
#include "types.h"
#include "../sh4_opcode_list.h"
#include <algorithm>
#include <memory>

class Pipeline
{
	enum : u8 { Fp = 16, T = 48, Mac, Fpul, Pr, S, Fpscr, Count };
	enum : u8 { None, Branch, Vector, Divide };

	struct Op
	{
		u8 sources, dests;
		u8 source[10];
		u8 dest[6];
		u8 read[6], store[6], write[6];	// clocks until a use, a store of the result, another write of the register
		u8 issue;						// clocks the instruction keeps the next one back
		u8 unit;
		u8 fpu;							// clocks the FPU takes no other instruction
		u8 divide;						// and no other division
		u8 target;						// a branch: clocks to its target
		bool branch, slot, always, onTrue;
		bool isStore;					// its FP source is stored
		bool late;						// reads its FP sources a clock late: the vector instructions
		bool copiesFpul;
		bool usesFpu;
		bool done;

		void in(int r) { source[sources++] = r; }
		void out(int r, int clocks, int toStore = -1, int toWrite = -1) {
			dest[dests] = r;
			read[dests] = clocks;
			store[dests] = toStore < 0 ? clocks : toStore;
			write[dests++] = toWrite < 0 ? 0 : toWrite;
		}
	};
	struct Ready { u64 read, store, write; };

public:
	bool on = true;

	// The clock the instruction at pc issues in. now: the clock of the last one, moved on by what held it.
	u64 issue(u16 code, u32 pc, u64 now, bool tBit, bool doublePrecision)
	{
		if (!ops)
			ops = std::make_unique<Op[]>(2 * 65536);
		Op& o = ops[code | (doublePrecision ? 0x10000 : 0)];
		if (!o.done)
			decode(code, doublePrecision, o);

		u64 t = now;
		bool pair, alone = false;
		if (toTarget())
		{
			pair = false;
			if (dropsOne)
				// BT or BF over one instruction: that one is dropped and nothing is fetched
				t = std::max(t, branchAt + 1);
			else
			{
				t = std::max(t + 1, targetAt);
				// a target in the second half of a 32-bit word issues alone
				alone = (pc & 2) != 0;
			}
			taken = false;
		}
		else
		{
			pair = !paired && now == last && unit != CO && o.unit != CO && (unit != o.unit || unit == MT);
			if (!pair)
				t++;
		}
		slotNext = false;
		const u64 first = t;
		for (int i = 0; i < o.sources; i++)
		{
			const Ready& r = ready[o.source[i]];
			const bool fp = o.source[i] >= Fp && o.source[i] < T;
			wait(t, o.isStore && fp ? r.store : o.late && fp && r.read > 0 ? r.read - 1 : r.read);
		}
		for (int i = 0; i < o.dests; i++)
			wait(t, ready[o.dest[i]].write);
		if (o.usesFpu)
			wait(t, fpuFree);
		if (o.divide != 0)
			wait(t, divideFree);
		pair = pair && t == first;
		paired = pair || alone;
		for (int i = 0; i < o.dests; i++)
			ready[o.dest[i]] = { t + o.read[i], t + o.store[i], t + o.write[i] };
		if (o.copiesFpul)
			ready[o.dest[0]].read = std::max(t + 1, ready[Fpul].read);
		if (o.fpu != 0)
			fpuFree = t + o.fpu;
		if (o.divide != 0)
			divideFree = t + o.divide;
		if (o.branch)
		{
			taken = o.always || tBit == o.onTrue;
			slotNext = o.slot;
			branchAt = t;
			targetAt = t + o.target;
			dropsOne = !o.slot && (code & 0xff) == 0;
		}
		unit = o.unit;
		current = &o;
		return t;
	}

	// The instruction has been carried out; the bus held it for waited clocks. Returns the clock the next one starts from.
	u64 finish(u64 t, int waited)
	{
		if (waited > 0)
			for (int i = 0; i < current->dests; i++)
				if (current->read[i] > 1)
				{
					Ready& r = ready[current->dest[i]];
					r.read += waited;
					r.store += waited;
				}
		last = t + waited + current->issue - 1;
		return last;
	}
	// Which instruction issue() was last asked about: a branch carries out its delay slot itself
	const void *instruction() const { return current; }
	// The next instruction is a taken branch's target, looked for since
	bool toTarget() const { return taken && !slotNext; }
	u64 branchClock() const { return branchAt; }

private:
	static void wait(u64& t, u64 until) {
		// (a time far ahead is from before a reset or a loaded state)
		if (until > t && until < t + 100)
			t = until;
	}

	static void decode(u16 code, bool dbl, Op& o)
	{
		const sh4_opcodelistentry *e = OpDesc[code];
		const int n = (code >> 8) & 15, m = (code >> 4) & 15, l = code & 15, low = code & 0xff;
		const int fn = Fp + n, fm = Fp + m;
		o = Op();
		o.done = true;
		o.issue = std::max<int>(e->IssueCycles, 1);
		o.unit = e->unit;
		auto in = [&o](int r) { o.in(r); };
		auto out = [&o](int r, int c) { o.out(r, c); };
		switch (code >> 12)
		{
		case 0:
			if (l >= 4 && l <= 6) { in(n); in(m); in(0); }
			else if (l >= 12 && l <= 14) { in(m); in(0); out(n, 2); }
			else if (l == 7) { in(n); in(m); out(Mac, 4); o.fpu = 4; }
			else if (low == 0x1a || low == 0x0a) { in(Mac); out(n, 3); }
			else if (low == 0x5a) { out(n, 1); o.copiesFpul = true; }
			else if (low == 0x6a) { in(Fpscr); out(n, 1); }
			else if (low == 0x2a) { in(Pr); out(n, 2); }
			else if (low == 0x29) { in(T); out(n, 1); }
			else if (low == 0xc3) { in(n); in(0); }
			else if (low == 0x23 || low == 0x03) { in(n); branch(o, 3, true); if (low == 0x03) out(Pr, 3); }
			else if (l == 3) in(n);
			else if (code == 0x000b) { in(Pr); branch(o, 3, true); }
			else if (code == 0x002b) branch(o, 6, true);
			else if (l == 2) out(n, 2);
			else if (code == 0x0008 || code == 0x0018) out(T, 1);
			else if (code == 0x0048 || code == 0x0058) { o.issue = 1; in(S); out(S, 3); }
			else if (code == 0x0028) { out(Mac, 1); o.fpu = 3; }
			break;
		case 1:
			in(n); in(m);
			break;
		case 2:
			in(n); in(m);
			if (l >= 4 && l <= 6) out(n, 1);
			else if (l == 7 || l == 8 || l == 12) out(T, 1);
			else if (l >= 14) { out(Mac, 4); o.fpu = 4; }
			else if (l > 2) out(n, 1);
			break;
		case 3:
			in(n); in(m);
			if (l == 0 || l == 2 || l == 3 || l == 6 || l == 7) out(T, 1);
			else if (l == 5 || l == 13) { out(Mac, 4); o.fpu = 4; }
			else
			{
				const bool carry = l == 4 || l == 10 || l == 14;
				if (carry) in(T);
				out(n, 1);
				if (carry || l == 11 || l == 15) out(T, 1);
			}
			break;
		case 4:
			in(n);
			if (l == 12 || l == 13) { in(m); out(n, 1); }
			else if (l == 0) { out(n, 1); out(T, 1); }
			else if (l == 1 || l == 5 || l == 4)
			{
				if (code & 0x20) in(T);
				if (m != 1 || l == 4) out(n, 1);
				out(T, 1);
			}
			else if (l == 8 || l == 9) out(n, 1);
			else if (l == 11 && m == 1) out(T, 1);						// TAS.B
			else if (l == 11) { branch(o, 3, true); if (m == 0) out(Pr, 3); }
			else if (l == 10 && m == 6) out(Fpscr, 6);
			else if (l == 10) out(m == 5 ? Fpul : m == 2 ? Pr : Mac, m == 5 ? 1 : 3);
			else if (l == 2) { in(m == 5 ? Fpul : m == 2 ? Pr : m == 6 ? Fpscr : Mac); out(n, 1); }
			else if (l == 6) { out(n, 1); if (m == 6) out(Fpscr, 6); else out(m == 5 ? Fpul : m == 2 ? Pr : Mac, 2); }
			else if (low == 0x0e) o.issue = 5;							// LDC Rm,SR
			break;
		case 5:
			in(m); out(n, 2);
			break;
		case 6:
			in(m);
			if (l <= 2) out(n, 2);
			else if (l >= 4 && l <= 6) { out(m, 1); out(n, 2); }
			else if (l == 3) out(n, 0);
			else
			{
				if (l == 10) { in(T); out(T, 1); }
				out(n, 1);
			}
			break;
		case 7:
			in(n); out(n, 1);
			break;
		case 8:
			if (n <= 1) { in(m); in(0); }
			else if (n == 4 || n == 5) { in(m); out(0, 2); }
			else if (n == 8) { in(0); out(T, 1); }
			else
			{
				in(T);
				branch(o, 2, false);
				o.slot = n >= 13;
				o.onTrue = n == 9 || n == 13;
			}
			break;
		case 9:
		case 13:
			out(n, 2);
			break;
		case 10:
			branch(o, 2, true);
			break;
		case 11:
			branch(o, 2, true); out(Pr, 3);
			break;
		case 12:
			if (n < 3) in(0);
			else if (n == 3) o.issue = 10;								// TRAPA: with the entry
			else if (n == 8) { in(0); out(T, 1); }
			else if (n >= 9 && n <= 11) { in(0); out(0, 1); }
			else if (n >= 4 && n <= 7) out(0, n == 7 ? 1 : 2);
			break;
		case 14:
			out(n, 1);
			break;
		case 15:
			fpu(code, dbl, o, n, m, l, fn, fm);
			break;
		}
	}

	static void branch(Op& o, int target, bool always)
	{
		o.branch = true;
		o.target = target;
		o.always = always;
		o.slot = always;
	}

	static void fpu(u16 code, bool dbl, Op& o, int n, int m, int l, int fn, int fm)
	{
		auto in = [&o](int r) { o.in(r); };
		o.usesFpu = o.unit == FE;
		if (o.usesFpu)
			o.in(Fpscr);
		// the result of a double: its high word a clock after its low one
		auto pairOut = [&o](int r, int c, int w) { o.out(r & ~1, c, c - 1, w); o.out(r | 1, c - 1, c - 1, w); };
		auto both = [&o, dbl](int r) { if (dbl) { o.in(r & ~1); o.in(r | 1); } else o.in(r); };
		switch (l)
		{
		case 0: case 1: case 2:											// FADD, FSUB, FMUL
			both(fn); both(fm);
			if (dbl) { pairOut(fn, 8, 6); o.fpu = 6; }
			else { o.out(fn, 3, 2, 1); o.fpu = 1; }
			break;
		case 3:															// FDIV
			both(fn); both(fm);
			if (dbl) { pairOut(fn, 25, 24); o.fpu = 2; o.divide = 23; }
			else { o.out(fn, 12, 11, 11); o.fpu = 1; o.divide = 10; }
			break;
		case 4: case 5:
			both(fn); both(fm);
			o.out(T, dbl ? 3 : 2);
			if (dbl) { o.issue = 2; o.unit = CO; }
			break;
		case 6: in(m); in(0); o.out(fn, 2); break;
		case 7: in(n); in(0); in(fm); o.isStore = true; break;
		case 8: in(m); o.out(fn, 2); break;
		case 9: in(m); o.out(m, 1); o.out(fn, 2); break;
		case 10: in(n); in(fm); o.isStore = true; break;
		case 11: in(n); in(fm); o.out(n, 1); o.isStore = true; break;
		case 12: in(fm); o.out(fn, 0); break;
		case 14: in(Fp); in(fm); in(fn); o.out(fn, 3, 2, 1); o.fpu = 1; break;
		case 13:
			switch (m)
			{
			case 0: in(Fpul); o.out(fn, 0); break;						// FSTS
			case 1: in(fn); o.out(Fpul, 0); break;						// FLDS
			case 2:														// FLOAT
				in(Fpul);
				if (dbl) { pairOut(fn, 4, 2); o.fpu = 2; }
				else { o.out(fn, 3, 2, 1); o.fpu = 1; }
				break;
			case 3:														// FTRC
				both(fn);
				o.out(Fpul, dbl ? 4 : 3, 2, dbl ? 2 : 1);
				o.fpu = dbl ? 2 : 1;
				break;
			case 4: case 5: in(fn); o.out(fn, 0); break;
			case 6:														// FSQRT
				both(fn);
				if (dbl) { pairOut(fn, 24, 23); o.fpu = 2; o.divide = 22; }
				else { o.out(fn, 11, 10, 10); o.fpu = 1; o.divide = 9; }
				break;
			case 7: in(fn); o.out(fn, 6, 5, 4); o.fpu = 3; break;		// FSRRA
			case 8: case 9: o.out(fn, 0); break;
			case 10: in(Fpul); pairOut(fn, 4, 2); o.fpu = 2; break;		// FCNVSD
			case 11: in(fn & ~1); in(fn | 1); o.out(Fpul, 4, 2, 2); o.fpu = 2; break;
			case 14:													// FIPR
			{
				const int a = Fp + (n & 12), b = Fp + (n & 3) * 4;
				for (int i = 0; i < 4; i++) { in(a + i); in(b + i); }
				o.out(a + 3, 5, 3, 2);
				o.fpu = 2;
				o.late = true;
				break;
			}
			case 15:
				if ((n & 3) == 1)										// FTRV
				{
					static constexpr int use[] = { 6, 7, 7, 8 }, store[] = { 5, 5, 5, 6 };
					const int a = Fp + (n & 12);
					for (int i = 0; i < 4; i++) { in(a + i); o.out(a + i, use[i], store[i], 5); }
					o.fpu = 3;
					o.late = true;
				}
				else if ((n & 1) == 0)									// FSCA
				{
					in(Fpul);
					o.out(fn, 6, 5, 5);
					o.out(fn + 1, 7, 6, 5);
					o.fpu = 3;
				}
				break;
			}
			break;
		}
	}

	std::unique_ptr<Op[]> ops;
	const Op *current = nullptr;
	Ready ready[Count] = {};
	u64 fpuFree = 0, divideFree = 0;
	u64 last = 0;						// the clock the last instruction left the next one
	int unit = CO;
	bool paired = false;
	bool taken = false, slotNext = false, dropsOne = false;
	u64 branchAt = 0, targetAt = 0;
};
