/*
	Highly inefficient and boring interpreter. Nothing special here
*/

#include <cstdlib>
#include <cstdio>
#include "types.h"

#include "../sh4_interpreter.h"
#include "../sh4_opcode_list.h"
#include "../sh4_core.h"
#include "../sh4_interrupts.h"
#include "hw/sh4/sh4_mem.h"
#include "../sh4_sched.h"
#include "../sh4_cache.h"
#include "debug/gdb_server.h"
#include "../sh4_cycles.h"

Sh4ICache icache;
Sh4OCache ocache;
Sh4Interpreter *Sh4Interpreter::Instance;

#include "pipeline.h"
#include "fpexc.h"
#include "../readout.h"

static Pipeline pipeline;

// With console timing: the instructions that raise "illegal instruction in a delay slot", taken from a console's answer to every opcode (accucast, hil/hw/exc_suite).
// Branches, TRAPA, what reads beside the program counter, and loads of SR
bool strict::illegalInSlot(u16 op)
{
	const int low = op & 0xff, next = (op >> 8) & 15;
	switch (op >> 12)
	{
	case 0: return low == 0x0b || low == 0x2b || (low < 0x80 && (low & 15) == 3);
	case 4: return low == 0x0b || low == 0x2b || low == 0x0e || low == 0x07;
	case 8: return next == 9 || next == 11 || next == 13 || next == 15;
	case 9: case 10: case 11: case 13: return true;
	case 12: return next == 3 || next == 7;
	default: return false;
	}
}

// LDC, STC, RTE, LDTLB and SLEEP are privileged, the forms of LDC and STC for GBR excepted: in user mode they are illegal instructions
// (SH7750 hardware manual, 5.6.2 (9) and (10))
bool strict::fpuChecked(u16 op)
{
	if ((op >> 12) != 15)
		return false;
	const int m = (op >> 4) & 15;
	switch (op & 15)
	{
	case 0: case 1: case 2: case 3: case 4: case 5: case 14:
		return true;
	case 13:
		return m == 2 || m == 3 || m == 6 || m == 7 || m == 10 || m == 11 || m == 14 || m == 15;
	default:
		return false;
	}
}

bool strict::fpuInline(u16 op, bool pr)
{
	if (pr || (op >> 12) != 15)
		return false;
	return (op & 15) <= 3 || (op & 15) == 14 || (op & 0xf0ff) == 0xf06d;
}

void strict::fpuFlags(u32 kind, u32 a, u32 b, u32 c)
{
	Sh4Context *ctx = &p_sh4rcb->cntx;
	const bool dn = ctx->fpscr.DN, rz = ctx->fpscr.RM == 1;
	const float x = reinterpret_cast<float&>(a), y = reinterpret_cast<float&>(b), z = reinterpret_cast<float&>(c);
	int sources;
	if (kind == 5)
		sources = fpexc::multiplyAdd(fpexc::operand(x, dn), fpexc::operand(y, dn), fpexc::operand(z, dn), rz, dn);
	else if (kind == 4)
		sources = fpexc::arithmetic(fpexc::Sqrt, fpexc::operand(x, dn), 0.f, rz, dn);
	else
		sources = fpexc::arithmetic((fpexc::Kind)kind, fpexc::operand(x, dn), fpexc::operand(y, dn), rz, dn);
	sources &= 31;
	ctx->fpscr.full = (ctx->fpscr.full & ~0x3f000u) | sources << 12 | sources << 2;
}

void strict::fpuCheck(Sh4Context *ctx, u32 op)
{
	if (fpexc::check(ctx, (u16)op))
		throw SH4ThrownException(0, Sh4Ex_FpuError);
}

bool strict::privileged(u16 op)
{
	const int low = op & 0xff, l = op & 15, m = (op >> 4) & 15;
	const bool control = m != 1 && (m <= 4 || m >= 8);
	switch (op >> 12)
	{
	case 0: return op == 0x002b || op == 0x001b || op == 0x0038 || (l == 2 && control) || low == 0x3a || low == 0xfa;
	case 4: return ((l == 3 || l == 7 || l == 14) && control) || low == 0x32 || low == 0xf2 || low == 0xf6 || low == 0xfa;
	default: return false;
	}
}

// Up to this clock
void Sh4Interpreter::pass(u64 clock)
{
	const u64 now = bus.now();
	if (clock > now)
		sh4cycles.addCycles((int)(clock - now));
}

template<bool Strict>
void Sh4Interpreter::execute(u16 op)
{
	if constexpr (Strict)
	{
		const u32 pc = ctx->pc - 2;
		if (pc == slotAt && strict::illegalInSlot(op))
		{
			// the slot of a BT/S or BF/S that was not taken
			slotAt = ~0u;
			throw SH4ThrownException(pc - 2, Sh4Ex_SlotIllegalInstr);
		}
		slotAt = (op & 0xfd00) == 0x8d00 ? pc + 2 : ~0u;
		if (ctx->sr.MD == 0 && strict::privileged(op))
			throw SH4ThrownException(pc, Sh4Ex_IllegalInstr);
		pass(pipeline.issue(op, pc, ctx->sr.T != 0, ctx->fpscr.full, ctx->sr.BL != 0));
		if (ctx->sr.FD == 1 && OpDesc[op]->IsFloatingPoint())
			throw SH4ThrownException(pc, Sh4Ex_FpuDisabled);
		if ((op >> 12) == 15 && fpexc::check(ctx, op))
			throw SH4ThrownException(pc, Sh4Ex_FpuError);
		if (const u32 line = pipeline.ahead())
		{
			s64 data;
			if (icache.readAhead(line, data))
				pipeline.aheadFilled(data);
		}
		bus.begin();
		if (const int clocks = pipeline.accessWait())
			bus.delay(clocks);
		const bool skips = pipeline.skips();
		OpPtr[op](ctx, op);
		if ((op & 0xff00) == 0xc300)
			// TRAPA has entered its handler
			pass(pipeline.exception(true));
		else if (skips)
			pass(pipeline.drop(IReadMem16(pc + 2), pc + 2));
		else
		{
			pipeline.finish();
			if (op == 0x001b && ctx->pc != pc)
				// SLEEP, ended by an interrupt
				pass(pipeline.interrupt(true));
		}
		return;
	}
	if (ctx->sr.FD == 1 && OpDesc[op]->IsFloatingPoint())
		throw SH4ThrownException(ctx->pc - 2, Sh4Ex_FpuDisabled);
	OpPtr[op](ctx, op);
	sh4cycles.executeCycles(op);
}

void Sh4Interpreter::ExecuteOpcode(u16 op)
{
	if (strict::exact)
		execute<true>(op);
	else
		execute<false>(op);
}

void Sh4Interpreter::setRatio()
{
	sh4cycles.setRatio(strict::exact ? 1 : CPU_RATIO);
}

u16 Sh4Interpreter::ReadNexOp()
{
	u32 addr = ctx->pc;
	// (in user mode code at H'80000000 and above is an address error too: SH7750 hardware manual, 5.6.2 (7))
	if ((!mmu_enabled() && (addr & 1)) || (strict::exact && (s32)addr < 0 && ctx->sr.MD == 0))
	{
		// address error
		if (strict::exact)
			CCN_TEA = addr;
		throw SH4ThrownException(addr, Sh4Ex_AddressErrorRead);
	}

	ctx->pc = addr + 2;

	return IReadMem16(addr);
}

// PROF=file: cycles of fetching and of executing, lines read and written back, by the instruction's address in main memory;
// from PROFSKIP seconds of the machine's time on, the file written again every two seconds of it
u32 *g_heat; u32 *g_trc, g_trcn, g_trcmax, g_trcall;
u32 g_prof_dread, g_prof_dwb, g_prof_dpref;
struct prof_t { u64 fetch, exec; u32 dread, dwb; };
static prof_t *prof; static u64 prof_cycles, prof_next, prof_skip; static const char *prof_name;
static inline void profile(u32 pc, int f, int e, u32 r, u32 w)
{
	static bool init;
	if (!init) { init = true; prof_name = getenv("PROF"); if (prof_name) { prof = (prof_t *)calloc(1 << 23, sizeof(prof_t)); prof_skip = (u64)(getenv("PROFSKIP") ? atoi(getenv("PROFSKIP")) : 0) * 200000000; prof_next = prof_skip + 400000000; } }
	if (prof_name == nullptr) return;
	prof_cycles += f + e;
	if (prof_cycles < prof_skip) return;
	if (!g_heat) g_heat = (u32 *)calloc(1 << 20, 4);
	static bool trc_asked; if (!trc_asked) { trc_asked = true; if (getenv("PROFTRACE")) { g_trcmax = atoi(getenv("PROFTRACE")) * 1000000u; g_trc = (u32 *)malloc((size_t)g_trcmax * 4); } }
	if (g_trc && g_trcn == g_trcmax) { char tn[512]; snprintf(tn, sizeof tn, "%s.trace", prof_name); FILE *to = fopen(tn, "wb"); if (to) { fwrite(g_trc, 4, g_trcn, to); fclose(to); } g_trcn++; }
	prof_t& p = prof[(pc & 0xffffff) >> 1]; p.fetch += f; p.exec += e; p.dread += r; p.dwb += w;
	if (prof_cycles >= prof_next) { prof_next += 400000000; { char hn[512]; snprintf(hn, sizeof hn, "%s.heat", prof_name); FILE *ho = fopen(hn, "wb"); if (ho) { fwrite(g_heat, 4, 1 << 20, ho); fclose(ho); } } FILE *o = fopen(prof_name, "wb"); if (o) { u64 n = prof_cycles - prof_skip; fwrite(&n, 8, 1, o); for (u32 i = 0; i < 1 << 23; i++) if (prof[i].exec || prof[i].fetch) { u32 a = i * 2; fwrite(&a, 4, 1, o); fwrite(&prof[i], sizeof(prof_t), 1, o); } fclose(o); } }
}

template<bool Strict>
void Sh4Interpreter::runLoop()
{
	try {
		do
		{
			try {
				do
				{
					if constexpr (Strict)
					{
						// (PROF in the environment: a profile by address; the readout: Settings, Advanced. Without them nothing is kept for them here)
						static const bool profiled = getenv("PROF") != nullptr;
						const u32 pc0 = ctx->pc;
						if (!profiled && !readout.on)
						{
							// An instruction that is in the cache is taken from its line with one look-up. (The rest is as ReadNexOp and
							// Sh4ICache::ReadMem do it: no odd address, and in user mode none from H'80000000 up.)
							const u8 *line = bus.on ? icache.held(pc0) : nullptr;
							if (line != nullptr && (pc0 & 1) == 0 && ((s32)pc0 >= 0 || ctx->sr.MD != 0))
							{
								pipeline.fetch(pc0, true);
								ctx->pc = pc0 + 2;
								bus.fetchCached();
								execute<Strict>(*(const u16 *)&line[pc0 & 0x1f]);
								continue;
							}
							pipeline.fetch(pc0, icache.holds(pc0));
							execute<Strict>(ReadNexOp());
							continue;
						}
						const int c0 = ctx->cycle_counter;
						const u64 before = bus.now();
						pipeline.fetch(pc0, icache.holds(pc0));
						u32 op = ReadNexOp();
						const int c1 = ctx->cycle_counter; const u32 r0 = g_prof_dread, w0 = g_prof_dwb;
						execute<Strict>(op);
						if (readout.on)
						{
							if (op == 0x001b)
								readout.waited(bus.now() - before);
							else if (ctx->pc < pc0 && pc0 - ctx->pc <= 64)
								readout.loop(pc0, bus.now(), ctx->r, ctx->sr.T != 0);
						}
						profile(pc0, c0 - c1, c1 - ctx->cycle_counter, g_prof_dread - r0, g_prof_dwb - w0);
					}
					else
					{
						u32 op = ReadNexOp();
						execute<Strict>(op);
					}
				} while (ctx->cycle_counter > 0);
				ctx->cycle_counter += SH4_TIMESLICE;
				if (UpdateSystem_INTC() && Strict)
					pass(pipeline.interrupt(false));
			} catch (const SH4ThrownException& ex) {
				Do_Exception(ex.epc, ex.expEvn);
				// an exception requires the instruction pipeline to drain, so approx 5 cycles
				if constexpr (Strict)
					pass(pipeline.exception(ex.expEvn == Sh4Ex_AddressErrorRead || ex.expEvn == Sh4Ex_AddressErrorWrite));
				else
					sh4cycles.addCycles(5 * sh4cycles.ratio());
			}
		} while (ctx->CpuRunning);
	} catch (const debugger::Stop&) {
	}
}

void Sh4Interpreter::Run()
{
	Instance = this;
	ctx->restoreHostRoundingMode();
	setRatio();

	if (strict::exact)
		runLoop<true>();
	else
		runLoop<false>();

	ctx->CpuRunning = false;
	Instance = nullptr;
}

void Sh4Interpreter::Start()
{
	ctx->CpuRunning = true;
}

void Sh4Interpreter::Stop()
{
	ctx->CpuRunning = false;
	ctx->cycle_counter = 0;
}

void Sh4Interpreter::Step()
{
	Instance = this;
	setRatio();

	ctx->restoreHostRoundingMode();
	try {
		if (strict::exact)
			pipeline.fetch(ctx->pc, icache.holds(ctx->pc));
		u32 op = ReadNexOp();
		ExecuteOpcode(op);
	} catch (const SH4ThrownException& ex) {
		Do_Exception(ex.epc, ex.expEvn);
		if (strict::exact)
			pass(pipeline.exception(ex.expEvn == Sh4Ex_AddressErrorRead || ex.expEvn == Sh4Ex_AddressErrorWrite));
		else
			// an exception requires the instruction pipeline to drain, so approx 5 cycles
			sh4cycles.addCycles(5 * sh4cycles.ratio());
	} catch (const debugger::Stop&) {
	}
	Instance = nullptr;
}

void Sh4Interpreter::Reset(bool hard)
{
	ctx = &p_sh4rcb->cntx;
	verify(!ctx->CpuRunning);

	if (hard)
	{
		// in case ram base has changed
		sh4cycles.init(ctx);
		icache.init(ctx);
		ocache.init(ctx);
		int schedNext = ctx->sh4_sched_next;
		memset(ctx, 0, sizeof(*ctx));
		ctx->sh4_sched_next = schedNext;
	}
	ctx->pc = 0xA0000000;

	memset(ctx->r, 0, sizeof(ctx->r));
	memset(ctx->r_bank, 0, sizeof(ctx->r_bank));

	ctx->gbr = ctx->ssr = ctx->spc = ctx->sgr = ctx->dbr = ctx->vbr = 0;
	ctx->mac.full = ctx->pr = ctx->fpul = 0;

	ctx->sr.setFull(0x700000F0);
	ctx->old_sr.status = ctx->sr.status;
	UpdateSR();

	ctx->fpscr.full = 0x00040001;
	ctx->old_fpscr = ctx->fpscr;

	bus.restart();
	icache.Reset(hard);
	ocache.Reset(hard);
	sh4cycles.reset();
	ctx->cycle_counter = SH4_TIMESLICE;

	INFO_LOG(INTERPRETER, "Sh4 Reset");
}

bool Sh4Interpreter::IsCpuRunning()
{
	return ctx->CpuRunning;
}

//TODO : Check for valid delayslot instruction
void Sh4Interpreter::ExecuteDelayslot()
{
	try {
		if (strict::exact)
			pipeline.fetch(ctx->pc, icache.holds(ctx->pc));
		u32 op = ReadNexOp();
		if (strict::exact)
		{
			slotAt = ~0u;
			if (strict::illegalInSlot(op))
				throw SH4ThrownException(ctx->pc - 2, Sh4Ex_IllegalInstr);
		}

		ExecuteOpcode(op);
	} catch (SH4ThrownException& ex) {
		AdjustDelaySlotException(ex);
		throw ex;
	} catch (const debugger::Stop& e) {
		ctx->pc -= 2;	// break on previous instruction
		throw e;
	}
}

void Sh4Interpreter::ExecuteDelayslot_RTE()
{
	try {
		// In an RTE delay slot, status register (SR) bits are referenced as follows.
		// In instruction access, the MD bit is used before modification, and in data access,
		// the MD bit is accessed after modification.
		// The other bits—S, T, M, Q, FD, BL, and RB—after modification are used for delay slot
		// instruction execution. The STC and STC.L SR instructions access all SR bits after modification.
		if (strict::exact)
			pipeline.fetch(ctx->pc, icache.holds(ctx->pc));
		u32 op = ReadNexOp();
		// Now restore all SR bits
		ctx->sr.setFull(ctx->ssr);
		if (strict::exact)
			// the register bank as well: the slot's instruction already works on the new one (a console's answer, accucast exc_suite sc_rte_rb)
			UpdateSR();
		// And execute
		ExecuteOpcode(op);
	} catch (const SH4ThrownException&) {
		throw FlycastException("Fatal: SH4 exception in RTE delay slot");
	} catch (const debugger::Stop& e) {
		ctx->pc -= 2;	// break on previous instruction
		throw e;
	}
}

// every SH4_TIMESLICE cycles
int UpdateSystem_INTC()
{
	Sh4cntx.sh4_sched_next -= SH4_TIMESLICE;
	if (Sh4cntx.sh4_sched_next < 0)
		sh4_sched_tick(SH4_TIMESLICE);
	if (Sh4cntx.interrupt_pend)
		return UpdateINTC();
	else
		return 0;
}

void Sh4Interpreter::Init()
{
	ctx = &p_sh4rcb->cntx;
	memset(ctx, 0, sizeof(*ctx));
	sh4cycles.init(ctx);
	icache.init(ctx);
	ocache.init(ctx);
}

void Sh4Interpreter::Term()
{
	Stop();
	INFO_LOG(INTERPRETER, "Sh4 Term");
}

Sh4Executor *Get_Sh4Interpreter()
{
	return new Sh4Interpreter();
}
