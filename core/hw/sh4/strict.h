// Console timing: the interpreter with the time of the SH4's pipeline, its two caches and the bus, and the checks a console makes on DMA addresses.
#pragma once
#include "types.h"

namespace strict
{
// True while a program runs with console timing. Follows config::StrictTiming each time emulation starts or resumes.
extern bool on;
// True with it on the interpreter, with the whole model (config::StrictCore 0)
extern bool exact;
// True with it on the recompiler (config::StrictCore 1, x64 only): a block's clocks by the pipeline's rules, its code through the instruction cache,
// data accesses through the data cache's and the bus's model. No exceptions of the model
extern bool recompiled;
// What the block just left leaves to the next one (RuntimeBlockInfo::leavesNext, leavesTaken): results still under way, an instruction
// that can take a partner, a branch taken. 0: nothing, also after an exception or an interrupt. A block entered with one takes the
// clocks it costs after it (carried)
extern u32 carry;
// The one for the first block of an exception or interrupt handler (0 until the first block has been made)
extern u32 carryEntry;
void carried(void *block);
// The recompiler's memory accesses while recompiled is true: through the data cache's and the bus's model, as the interpreter's
// The recompiled code at a block's start, for a line of code the instruction cache does not hold. began, issue: clocks of the block already counted
// that come after the line's fetch begins and after its first instruction issues
void codeMiss(u32 address, u32 began, u32 issue);
// The same for a block of code outside the cache (P2, or the cache switched off): each word is read over the bus
void codeUncached(const void *block, bool whole);
// The block's first count instructions are fetched, before an access one of them makes
void codeUpTo(u32 count);
void codeStop();
// Clocks a taken conditional branch has added at the end of the block whose code is being read
extern u32 codeTaken;
// Code from the instruction cache follows code read without it: the bus stops reading ahead
// The code a block was made from is the instruction cache's, where the cache holds the line, and main memory's otherwise (codeWord).
// When a block is entered and a line it lies in is not held, or has been filled or changed since the block last looked (its count), codeCheck
// fills it if need be (as codeMiss) and compares it with the block's instructions. True: they differ; the block is done away with and is
// to be left at once. A console runs what its instruction cache holds, also after main memory has changed.
u16 codeWord(u32 address);
bool codeCheck(void *blockInfo, u32 line, u32 began, u32 issue);
void codeCached(u32 cycles);
extern bool codeRunning;
// An instruction that is illegal in a delay slot, by a console's answers
bool illegalInSlot(u16 op);
// An instruction that is illegal in user mode
bool privileged(u16 op);
// Console timing on the recompiler, FPU exceptions. A block made while FPSCR has an enable bit set, or DN = 0 (where a denormalized operand
// is an FPU error), carries the check before each FPU instruction that has one: fpuCheck, as the interpreter's (interpr/fpexc.h). With
// neither, no FPU instruction can trap and the block is made without the checks (its cause and flag fields: below); such a
// block looks at FPSCR when it is entered and is made again with the checks if they are wanted by then. fpuChecked tells which instructions
// have a check, fpuChecks whether this FPSCR wants them
static inline bool fpuChecks(u32 fpscr) { return (fpscr & 0xf80) != 0 || (fpscr & 0x40000) == 0; }
// In a block made without those checks FPSCR's cause and flag fields are still set by every FPU instruction that has a check. FADD, FSUB,
// FMUL, FDIV, FSQRT and FMAC in single precision (fpuInline) are followed by a look at the host's own status: nothing raised, or inexact
// alone, is written at once; anything else goes to fpuFlags with the operands (kind 0 to 5 in that order; FMAC: FR0, FRm, FRn).
// The other instructions go through fpuCheck, which cannot trap there. hostMxcsr: the host's control register as FPSCR set it, flags clear
bool fpuInline(u16 op, bool pr);
void fpuFlags(u32 kind, u32 a, u32 b, u32 c);
extern u32 hostMxcsr;
bool fpuChecked(u16 op);
void fpuCheck(struct Sh4Context *ctx, u32 op);
// The pc of the access under way in recompiled code, odd (one less) in a delay slot; and where the recompiler takes up again after an exception
extern u32 accessPc;
extern void (*resume)();
// Console timing on the recompiler: an exception is being raised by the instruction strict::ahead was set for. The clock is put where the
// handler's first instruction issues: seven clocks after that instruction for TRAPA and address errors (slow), five for the others (interpr/pipeline.h, exception)
void exceptionClock(bool slow);
// An RTE has been carried out by a block that ends 'after' clocks after the RTE issued. The next TRAPA or address error starts no
// sooner than nine clocks after it, and the first access made after it waits two clocks if its instruction issues before that
void returned(u32 after);
extern bool replay;
// Set by the recompiled code before an instruction that may reach memory: clocks of the block already counted that come after that instruction issues
extern u32 ahead;
u8 read8(u32 address);
u16 read16(u32 address);
u32 read32(u32 address);
u64 read64(u32 address);
void write8(u32 address, u8 data);
void write16(u32 address, u16 data);
void write32(u32 address, u32 data);
void write64(u32 address, u64 data);
void update();
// At each vertical blank. With console timing on the recompiler and config::StrictAutoOff: when the machine has been slower than a console
// for three seconds in a row, console timing is switched off until another program is loaded, and a message says so
void watch();
// Set by watch: the run loop calls switchOff between two blocks (Emulator::runInternal)
extern bool switching;
void switchOff();
// A program is being loaded: console timing gets its chance again
void loaded();
}
