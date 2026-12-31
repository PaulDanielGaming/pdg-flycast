/*
	Mostly buggy, old, glue code that somehow still works
	Most of the work is now delegated on vtlb and only helpers are here
*/
#include "types.h"

#include "sh4_mem.h"
#include "hw/holly/sb_mem.h"
#include "sh4_mmr.h"
#include "hw/pvr/elan.h"
#include "hw/pvr/pvr_mem.h"
#include "hw/mem/addrspace.h"
#include "hw/sh4/modules/mmu.h"
#include "cfg/option.h"

#include "sh4_cache.h"
#include "sh4_core.h"
#include "strict.h"
#include "readout.h"
#include "bus.h"
#include "sh4_interrupts.h"
#include "hw/sh4/dyna/ngen.h"
#include "hw/sh4/sh4_sched.h"
#include "emulator.h"
#include "oslib/oslib.h"
#include <chrono>
#include <cstdlib>
#include <algorithm>

//main system mem
RamRegion mem_b;

// Memory handlers
ReadMem8Func ReadMem8;
ReadMem16Func ReadMem16;
ReadMem16Func IReadMem16;
ReadMem32Func ReadMem32;
ReadMem64Func ReadMem64;

WriteMem8Func WriteMem8;
WriteMem16Func WriteMem16;
WriteMem32Func WriteMem32;
WriteMem64Func WriteMem64;

//AREA 1
static addrspace::handler area1_32b;

static void map_area1_init()
{
	area1_32b = addrspaceRegisterHandlerTemplate(pvr_read32p, pvr_write32p);
}

static void map_area1(u32 base)
{
	// VRAM
	
	//Lower 32 mb map
	//64b interface
	addrspace::mapBlock(&vram[0], 0x04 | base, 0x04 | base, VRAM_MASK);
	//32b interface
	addrspace::mapHandler(area1_32b, 0x05 | base, 0x05 | base);
	
	//Upper 32 mb mirror
	//0x0600 to 0x07FF
	addrspace::mirrorMapping(0x06 | base, 0x04 | base, 0x02);
}

//AREA 2: Naomi2 elan

//AREA 3
static void map_area3_init()
{
}

static void map_area3(u32 base)
{
	// System RAM
	addrspace::mapBlockMirror(&mem_b[0], 0x0C | base,0x0F | base, RAM_SIZE);
}

//AREA 4
static addrspace::handler area4_handler_lower;
static addrspace::handler area4_handler_upper;

static void map_area4_init()
{
	area4_handler_lower = addrspace::registerHandler(pvr_read_area4<u8, false>, pvr_read_area4<u16, false>, pvr_read_area4<u32, false>,
									pvr_write_area4<u8, false>, pvr_write_area4<u16, false>, pvr_write_area4<u32, false>);
	area4_handler_upper = addrspace::registerHandler(pvr_read_area4<u8, true>, pvr_read_area4<u16, true>, pvr_read_area4<u32, true>,
									pvr_write_area4<u8, true>, pvr_write_area4<u16, true>, pvr_write_area4<u32, true>);
}

static void map_area4(u32 base)
{
	// VRAM 64b/32b interface
	addrspace::mapHandler(area4_handler_lower, 0x11 | base, 0x11 | base);
	// upper mirror
	addrspace::mapHandler(area4_handler_upper, 0x13 | base, 0x13 | base);
}


//AREA 5	--	Ext. Device
//Read Ext.Device
template <class T>
T DYNACALL ReadMem_extdev_T(u32 addr)
{
	INFO_LOG(SH4, "Read ext. device (Area 5) undefined @ %08x", addr);
	return (T)0;
}

//Write Ext.Device
template <class T>
void DYNACALL WriteMem_extdev_T(u32 addr,T data)
{
	INFO_LOG(SH4, "Write ext. device (Area 5) undefined @ %08x: %x", addr, (u32)data);
}

addrspace::handler area5_handler;
static void map_area5_init()
{
	area5_handler = addrspaceRegisterHandlerTemplate(ReadMem_extdev_T, WriteMem_extdev_T);
}

static void map_area5(u32 base)
{
	//map whole region to plugin handler
	addrspace::mapHandler(area5_handler, base | 0x14, base | 0x17);
}

//AREA 6	--	Unassigned 
static void map_area6_init()
{
}
static void map_area6(u32 base)
{
}

//set vmem to default values
void mem_map_default()
{
	addrspace::init();

	//U0/P0
	//0x0xxx xxxx	-> normal memmap
	//0x2xxx xxxx	-> normal memmap
	//0x4xxx xxxx	-> normal memmap
	//0x6xxx xxxx	-> normal memmap
	//-----------
	//P1
	//0x8xxx xxxx	-> normal memmap
	//-----------
	//P2
	//0xAxxx xxxx	-> normal memmap
	//-----------
	//P3
	//0xCxxx xxxx	-> normal memmap
	//-----------
	//P4
	//0xExxx xxxx	-> internal area

	//Init Memmaps (register handlers)
	map_area0_init();
	map_area1_init();
	elan::vmem_init();
	map_area3_init();
	map_area4_init();
	map_area5_init();
	map_area6_init();

	// 00-E0: 8 times the normal memmap mirrors
	for (int i = 0; i < 8; i++)
	{
		map_area0(i << 5); // Bios,Flahsrom,i/f regs,Ext. Device,Sound Ram
		map_area1(i << 5); // VRAM
		elan::vmem_map(i << 5); // Naomi2 Elan
		map_area3(i << 5); // RAM
		map_area4(i << 5); // TA
		map_area5(i << 5); // Ext. Device
		map_area6(i << 5); // Unassigned
	}
	map_area7(); // On Chip RAM

	// E0-FF: P4 region
	map_p4();
}
void mem_Init()
{
	//Allocate mem for memory/bios/flash

	sh4_area0_Init();
	sh4_mmr_init();
}

//Reset Sysmem/Regs -- Pvr is not changed , bios/flash are not zeroed out
void mem_Reset(bool hard)
{
	//mem is reset on hard restart (power on), not soft reset
	if (hard)
	{
		mem_b.zero();
		// Main memory holds something at power-on. What differs from console to console and from start to start; here it is the same each time.
		if (config::StrictTiming)
		{
			u32 x = 0x2545f491;
			for (u32 i = 0; i < RAM_SIZE; i += 4)
			{
				x ^= x << 13;
				x ^= x >> 17;
				x ^= x << 5;
				*(u32 *)&mem_b[i] = x;
			}
		}
	}

	//Reset registers
	sh4_area0_Reset(hard);
	sh4_mmr_reset(hard);
}

void mem_Term()
{
	sh4_mmr_term();
	sh4_area0_Term();

	addrspace::term();
}

void WriteMemBlock_nommu_dma(u32 dst, u32 src, u32 size)
{
	bool dst_ismem, src_ismem;
	void* dst_ptr = addrspace::writeConst(dst, dst_ismem, 4);
	void* src_ptr = addrspace::readConst(src, src_ismem, 4);

	if (dst_ismem && src_ismem)
	{
		memcpy(dst_ptr, src_ptr, size);
	}
	else if (src_ismem)
	{
		WriteMemBlock_nommu_ptr(dst, (u32*)src_ptr, size);
	}
	else
	{
		verify(size % 4 == 0);
		for (u32 i = 0; i < size; i += 4)
			WriteMem32_nommu(dst + i, ReadMem32_nommu(src + i));
	}
}

void WriteMemBlock_nommu_ptr(u32 dst, const u32 *src, u32 size)
{
	bool dst_ismem;

	void* dst_ptr = addrspace::writeConst(dst, dst_ismem, 4);

	if (dst_ismem)
	{
		memcpy(dst_ptr, src, size);
	}
	else
	{
		for (u32 i = 0; i < size;)
		{
			u32 left = size - i;
			if (left >= 4)
			{
				WriteMem32_nommu(dst + i, src[i >> 2]);
				i += 4;
			}
			else if (left >= 2)
			{
				WriteMem16_nommu(dst + i, ((u16 *)src)[i >> 1]);
				i += 2;
			}
			else
			{
				WriteMem8_nommu(dst + i, ((u8 *)src)[i]);
				i++;
			}
		}
	}
}

void WriteMemBlock_nommu_sq(u32 dst, const SQBuffer *src)
{
	// destination address is 32-byte aligned
	SQBuffer *pdst = (SQBuffer *)GetMemPtr(dst, sizeof(SQBuffer));
	if (pdst != nullptr)
	{
		*pdst = *src;
	}
	else
	{
		for (u32 i = 0; i < sizeof(SQBuffer); i += 4)
			WriteMem32_nommu(dst + i, *(const u32 *)&src->data[i]);
	}
}

//Get pointer to ram area , nullptr if error
//For debugger(gdb) - dynarec
u8* GetMemPtr(u32 addr, u32 size)
{
	if (((addr >> 29) & 7) == 7)
		// P4
		return nullptr;
	if (((addr >> 26) & 7) == 3)
	{
		// Area 3
		if ((addr & RAM_MASK) + size > RAM_SIZE)
			return nullptr;
		else
			return &mem_b[addr & RAM_MASK];
	}
	return nullptr;
}

bool strict::on;
u32 strict::carry;
u32 strict::carryEntry;
bool strict::exact;

u32 strict::accessPc;
void (*strict::resume)();

// Console timing on the recompiler: an exception in an access made by recompiled code itself. That code has put its registers back before the
// access and takes up again at the vector. (An access made by one of the interpreter's functions throws on to the recompiler's own handler.)
static s64 exceptionReady;	// after a return from an exception: the clock from which the next slow one can start
bool strict::replay;

void strict::returned(u32 after)
{
	exceptionReady = (s64)bus.now() - after + 9;
	strict::replay = true;
}

// The first access after a return from an exception, by an instruction that issues before exceptionReady: two clocks late
static void replayWait()
{
	strict::replay = false;
	if ((s64)bus.now() - (s64)strict::ahead < exceptionReady)
		p_sh4rcb->cntx.cycle_counter -= 2;
}

void strict::exceptionClock(bool slow)
{
	// The handler's first instruction issues seven clocks after the instruction that raised it (TRAPA, address errors), or five
	const s64 now = (s64)bus.now();
	const s64 issue = now - (s64)strict::ahead;
	const s64 start = slow ? std::max(issue, exceptionReady) : issue;
	p_sh4rcb->cntx.cycle_counter -= (int)(start + (slow ? 7 : 5) - now);
	strict::ahead = 0;
	strict::replay = false;
	// (a tas.b that raised it has the bus no longer: the accesses that follow begin anew)
	bus.unlock();
	strict::codeStop();
}

[[noreturn]] static void trialRaise(const SH4ThrownException& ex)
{
	strict::exceptionClock(ex.expEvn == Sh4Ex_AddressErrorRead || ex.expEvn == Sh4Ex_AddressErrorWrite);
	u32 pc = strict::accessPc;
	if (pc & 1)
		// in a delay slot: the branch's address
		pc--;
	Do_Exception(pc, ex.expEvn);
	strict::resume();
	die("strict::resume returned");
}

[[noreturn]] static void trialAddressError(u32 address, bool write)
{
	CCN_TEA = address;
	CCN_PTEH.VPN = address >> 10;
	throw SH4ThrownException(strict::accessPc & ~1u, write ? Sh4Ex_AddressErrorWrite : Sh4Ex_AddressErrorRead);
}

// Console timing on the recompiler. An address the MMU has translated goes straight to memory.
template<typename T>
static T trialRead(u32 address)
{
	if (mmu_enabled())
		return addrspace::readt<T>(address);
	if ((address & (sizeof(T) - 1)) != 0 || userDenied(address))
		trialAddressError(address, false);
	// (a store queue reads as 0: sh4_cache.h, ReadCachedMem)
	if ((address >> 26) == 0x38)
		return 0;
	if (strict::replay)
		replayWait();
	if (!bus.hasLock())
		bus.beginBefore(strict::ahead);
	return ocache.ReadMem<T>(address);
}

template<typename T>
static void trialWrite(u32 address, T data)
{
	if (mmu_enabled())
	{
		addrspace::writet<T>(address, data);
		return;
	}
	if ((address & (sizeof(T) - 1)) != 0 || userDenied(address))
		trialAddressError(address, true);
	if (strict::replay)
		replayWait();
	if (!bus.hasLock())
		bus.beginBefore(strict::ahead);
	ocache.WriteMem<T>(address, data);
}

void strict::codeMiss(u32 address, u32 began, u32 issue)
{
	const s64 now = (s64)bus.now();
	bus.setFetch(now - began, now - issue, false);
	const s64 data = icache.fill(address);
	// The instruction waits for its line as in the pipeline of the interpreter: until the clock after the first words
	if (data != 0 && data + 1 > now - (s64)issue)
		p_sh4rcb->cntx.cycle_counter -= (int)(data + 1 - (now - (s64)issue));
}

u16 strict::codeWord(u32 address)
{
	if (const u8 *line = icache.held(address))
		return *(const u16 *)&line[address & 0x1e];
	return IReadMem16(address);
}

bool strict::codeCheck(void *blockInfo, u32 line, u32 began, u32 issue)
{
	RuntimeBlockInfo& block = *(RuntimeBlockInfo *)blockInfo;
	if (!icache.holds(line))
		codeMiss(line, began, issue);
	const u32 first = block.vaddr & ~0x1fu;
	const u8 *data = icache.held(line);
	if (data != nullptr)
	{
		const u32 from = std::max(block.vaddr, line), to = std::min(block.vaddr + (u32)block.codeWords.size() * 2, line + 32);
		for (u32 address = from; address < to; address += 2)
			if (block.codeWords[(address - block.vaddr) / 2] != *(const u16 *)&data[address & 0x1e])
			{
				bm_DiscardBlock(&block);
				return true;
			}
	}
	const size_t slot = (line - first) / 32;
	if (slot < block.lineGens.size())
		block.lineGens[slot] = *icache.genOf(line);
	return false;
}

// Code read without the instruction cache (P2, or the cache switched off). The words come over the bus one at a time and the bus reads
// on behind the word in use. That goes on from one block to the next: a block that follows another at once finds the words read ahead
// still on the bus, and its own first word waits for them when it is the target of a branch.
static s64 codeEndClock = -1;	// the clock at which the last block of such code ended
static u32 codeEndAddr;			// the instruction after it
static bool codeEndFalls;		// it ended in a conditional branch, which falls through to that instruction when not taken
static s64 codeFromClock;
static u32 codeFromWord;

// The block whose code is being read: its instructions are fetched as far as the one that makes an access before that access is made, so
// that code and data come over the bus in the order they do on a console. What is left is fetched when the next block begins.
static std::vector<std::pair<u32, u16>> codeList;
static bool codePending;
static bool codeSlot;		// the block ends in a conditional branch with a delay slot
static s64 codeSlotWait;	// how long that slot waited for its code
u32 strict::codeTaken;
static size_t codeIdx;
static s64 codeStart;
static u32 codeCycles;
static bool codeSequel;
static u32 codeNextAddr;
static bool codeFalls;

// extra: clocks of a later block already counted
static void codeAdvance(size_t upto, u32 extra)
{
	const auto& list = codeList;
	upto = std::min(upto, list.size());
	if (codeIdx >= upto)
		return;
	const s64 start = codeStart;
	// (what accesses and earlier fetches have held the block so far)
	s64 shift = (s64)bus.now() - extra - start - codeCycles;
	const s64 before = shift;
	for (size_t i = codeIdx; i < upto; i++)
	{
		const s64 issue = start + list[i].second + shift;
		s64 began = issue - 1;
		if (i != 0 || codeSequel)
		{
			// the fetch is five instructions ahead of the issue and reads on from the word it has
			const s64 room = i >= 5 ? start + list[i - 5].second + shift + 1 : start;
			const s64 reach = codeFromClock + (s64)((list[i].first - codeFromWord) / 4);
			began = std::min(std::max(reach, room), issue - 1);
		}
		bus.setFetch(began, issue, i == 0 && !codeSequel);
		bus.fetchWord(list[i].first & 0x1fffffff);
		s64 data;
		bool uncached;
		if (bus.takeFetched(data, uncached))
		{
			if (data + 1 > issue)
			{
				shift += data + 1 - issue;
				if (codeSlot && i + 1 == list.size())
					codeSlotWait = data + 1 - issue;
			}
			codeFromClock = data;
			codeFromWord = list[i].first & ~3;
		}
	}
	p_sh4rcb->cntx.cycle_counter -= (int)(shift - before);
	codeIdx = upto;
}

static void codeFinish(u32 extra)
{
	const u32 taken = strict::codeTaken;
	strict::codeTaken = 0;
	if (!codePending)
		return;
	codeAdvance(codeList.size(), extra + taken);
	// The branch was on its way to its target while its delay slot waited for its code: that much less is left of the clocks it adds
	if (taken != 0 && codeSlotWait != 0)
		p_sh4rcb->cntx.cycle_counter += (int)std::min<s64>(taken, codeSlotWait);
	codePending = false;
	codeEndClock = (s64)bus.now() - extra;
	codeEndAddr = codeNextAddr;
	codeEndFalls = codeFalls;
}

void strict::codeUncached(const void *blockInfo, bool whole)
{
	const RuntimeBlockInfo& block = *(const RuntimeBlockInfo *)blockInfo;
	codeFinish(block.guest_cycles);
	const s64 start = (s64)bus.now() - block.guest_cycles;
	const bool follows = codeEndClock >= 0 && start >= codeEndClock && start <= codeEndClock + 4;
	if (!follows)
		bus.fetchCached();
	codeSequel = follows && codeEndFalls && block.vaddr == codeEndAddr;
	if (!codeSequel)
	{
		codeFromClock = start - 1;
		codeFromWord = block.vaddr & ~3;
	}
	codeList = block.issueList;
	codeIdx = 0;
	codeStart = start;
	codeCycles = block.guest_cycles;
	codeNextAddr = block.vaddr + block.sh4_code_size;
	codeFalls = block.BlockType == BET_Cond_0 || block.BlockType == BET_Cond_1;
	codeSlot = false;
	if (codeFalls && codeList.size() >= 2)
	{
		const size_t at = (codeList[codeList.size() - 2].first - block.vaddr) / 2;
		// (bt.s, bf.s)
		codeSlot = at < block.codeWords.size() && (block.codeWords[at] & 0xfd00) == 0x8d00;
	}
	codeSlotWait = 0;
	codePending = true;
	codeRunning = true;
	if (whole)
		codeFinish(0);
}

void strict::codeUpTo(u32 count)
{
	if (codePending)
		codeAdvance(count, 0);
}

bool strict::codeRunning;

// An exception has left the block: the rest of its code is not fetched
void strict::codeStop()
{
	if (codePending)
	{
		codePending = false;
		codeEndClock = -1;
	}
}

void strict::codeCached(u32 cycles)
{
	codeFinish(cycles);
	bus.fetchCached();
	codeEndClock = -1;
	codeRunning = false;
}

u8 strict::read8(u32 address) { try { return trialRead<u8>(address); } catch (const SH4ThrownException& ex) { trialRaise(ex); } }
u16 strict::read16(u32 address) { try { return trialRead<u16>(address); } catch (const SH4ThrownException& ex) { trialRaise(ex); } }
u32 strict::read32(u32 address) { try { return trialRead<u32>(address); } catch (const SH4ThrownException& ex) { trialRaise(ex); } }
u64 strict::read64(u32 address) { try { return trialRead<u64>(address); } catch (const SH4ThrownException& ex) { trialRaise(ex); } }
void strict::write8(u32 address, u8 data) { try { trialWrite<u8>(address, data); } catch (const SH4ThrownException& ex) { trialRaise(ex); } }
void strict::write16(u32 address, u16 data) { try { trialWrite<u16>(address, data); } catch (const SH4ThrownException& ex) { trialRaise(ex); } }
void strict::write32(u32 address, u32 data) { try { trialWrite<u32>(address, data); } catch (const SH4ThrownException& ex) { trialRaise(ex); } }
void strict::write64(u32 address, u64 data) { try { trialWrite<u64>(address, data); } catch (const SH4ThrownException& ex) { trialRaise(ex); } }

bool strict::recompiled;
u32 strict::hostMxcsr = 0x1f80;
u32 strict::ahead;

void addressError(u32 address, u32 size, bool write)
{
	const u32 pc = p_sh4rcb->cntx.pc - 2;
	WARN_LOG(SH4, "Address error: %s of %u bytes at %08x, pc %08x pr %08x", write ? "write" : "read", size, address, pc, p_sh4rcb->cntx.pr);
	CCN_TEA = address;
	CCN_PTEH.VPN = address >> 10;
	throw SH4ThrownException(pc, write ? Sh4Ex_AddressErrorWrite : Sh4Ex_AddressErrorRead);
}

bool strict::switching;
static bool tooSlow;	// the PC did not keep up with console timing on this program

void strict::watch()
{
	static u64 clock0;
	static double real0;
	static int slow;
	if (!recompiled || !config::StrictAutoOff || switching)
	{
		real0 = 0;
		return;
	}
	const double real = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
	const u64 clock = sh4_sched_now64();
	if (real0 == 0 || clock < clock0 || real - real0 >= 3)
	{
		// the start, a reset or a loaded state, or a pause
		real0 = real; clock0 = clock;
		slow = 0;
	}
	else if (real - real0 >= 1)
	{
		const double speed = (clock - clock0) / 200000000.0 / (real - real0);
		slow = speed < 0.97 ? slow + 1 : 0;
		real0 = real; clock0 = clock;
		if (slow >= 3)
		{
			slow = 0;
			switching = true;
			WARN_LOG(SH4, "Console timing: speed %.2f for three seconds, switched off", speed);
			emu.getSh4Executor()->Stop();
		}
	}
}

void strict::switchOff()
{
	switching = false;
	tooSlow = true;
	update();
	SetMemoryHandlers();
	os_notify("Console Timing switched off: this PC is too slow for it here", 8000, "Flycast's own timing is used until another game is loaded. Settings, Advanced: Switch Off When Too Slow");
}

void strict::loaded()
{
	tooSlow = false;
	switching = false;
}

void strict::update()
{
	const bool wasOn = on;
	on = config::StrictTiming && !(tooSlow && config::StrictAutoOff && config::StrictCore == 1);
	const bool wasRecompiled = recompiled;
#if HOST_CPU == CPU_X64
	recompiled = on && config::StrictCore == 1 && config::DynarecEnabled;
#else
	// (only the x64 recompiler has the calls into the model)
	recompiled = false;
#endif
	exact = on && !recompiled;
#if FEAT_SHREC != DYNAREC_NONE
	// The recompiler's blocks and its memory handlers are made for one way of counting
	if (recompiled != wasRecompiled && Sh4Recompiler::Instance != nullptr)
		Sh4Recompiler::Instance->ResetCache();
#endif
	static const bool model = getenv("BUS") == nullptr || atoi(getenv("BUS")) != 0;
	bus.init(&p_sh4rcb->cntx);
	bus.on = on && model;
	if (bus.on && !wasOn)
		bus.restart();
	readout.update();
}

void SetMemoryHandlers()
{
	static bool cachesInUse;

	if (cachesInUse && !strict::on)
	{
		// Console timing has been switched off: main memory gets what the caches hold
		ocache.WriteBackAll();
		icache.Invalidate();
	}

	cachesInUse = strict::on;
	if (strict::recompiled)
	{
		// (the recompiler reads its code straight from memory)
		IReadMem16 = &addrspace::read16;
		// (for the interpreter's functions: these throw, and the recompiler's call of the function catches)
		ReadMem8 = &trialRead<u8>;
		ReadMem16 = &trialRead<u16>;
		ReadMem32 = &trialRead<u32>;
		ReadMem64 = &trialRead<u64>;

		WriteMem8 = &trialWrite<u8>;
		WriteMem16 = &trialWrite<u16>;
		WriteMem32 = &trialWrite<u32>;
		WriteMem64 = &trialWrite<u64>;

		return;
	}
	if (strict::exact)
	{
		IReadMem16 = &IReadCachedMem;
		ReadMem8 = &ReadCachedMem<u8>;
		ReadMem16 = &ReadCachedMem<u16>;
		ReadMem32 = &ReadCachedMem<u32>;
		ReadMem64 = &ReadCachedMem<u64>;

		WriteMem8 = &WriteCachedMem<u8>;
		WriteMem16 = &WriteCachedMem<u16>;
		WriteMem32 = &WriteCachedMem<u32>;
		WriteMem64 = &WriteCachedMem<u64>;

		return;
	}
	if (mmu_enabled())
	{
		IReadMem16 = &mmu_IReadMem16;
		ReadMem8 = &mmu_ReadMem<u8>;
		ReadMem16 = &mmu_ReadMem<u16>;
		ReadMem32 = &mmu_ReadMem<u32>;
		ReadMem64 = &mmu_ReadMem<u64>;

		WriteMem8 = &mmu_WriteMem<u8>;
		WriteMem16 = &mmu_WriteMem<u16>;
		WriteMem32 = &mmu_WriteMem<u32>;
		WriteMem64 = &mmu_WriteMem<u64>;
	}
	else
	{
		ReadMem8 = &addrspace::read8;
		ReadMem16 = &addrspace::read16;
		IReadMem16 = &addrspace::read16;
		ReadMem32 = &addrspace::read32;
		ReadMem64 = &addrspace::read64;

		WriteMem8 = &addrspace::write8;
		WriteMem16 = &addrspace::write16;
		WriteMem32 = &addrspace::write32;
		WriteMem64 = &addrspace::write64;
	}
}
