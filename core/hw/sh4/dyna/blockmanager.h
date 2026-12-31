#pragma once

#include "types.h"
#include "decoder.h"
#include "shil.h"
#include "stdclass.h"

#include <memory>
#include <unordered_map>
#include <vector>
#include <utility>

typedef void (*DynarecCodeEntryPtr)();
struct RuntimeBlockInfo;
typedef std::shared_ptr<RuntimeBlockInfo> RuntimeBlockInfoPtr;

struct RuntimeBlockInfo
{
	bool Setup(u32 pc,fpscr_t fpu_cfg);

	u32 addr;
	u32 vaddr;
	DynarecCodeEntryPtr code;

	u32 host_code_size;	//in bytes
	u32 sh4_code_size; //in bytes

	fpscr_t fpu_cfg;
	u32 guest_cycles;
	u32 taken_cycles = 0;
	// console timing on the recompiler: what the block leaves to the one after it (strict::carry; 0: nothing), by falling through or by
	// an unconditional branch, and by its conditional branch taken; the clocks and FPSCR it was timed with; and for the last blocks it
	// followed, how many clocks more it takes after them
	u32 leavesNext = 0, leavesTaken = 0;
	u32 plainClocks = 0;
	u32 timedFpscr = 0;
	u32 carryId = 0;
	s32 carryExtra = 0;
	u32 carryIds[4] = {};
	s32 carryExtras[4] = {};
	u32 carryAt = 0;
	// the clocks its conditional branch adds when taken, as the block was entered this time, and after the blocks above
	u32 takenNow = 0;
	u32 carryTaken = 0;
	u32 carryTakens[4] = {};
	// console timing on the recompiler: the clock, from the block's first, in which the instruction at each guest_offs issues
	std::unordered_map<u32, u16> issueClock;
	// the same in the order the instructions are carried out: address, clock
	std::vector<u16> codeWords;	// console timing: the instructions it was made from, from vaddr on
	std::vector<u32> lineGens;	// console timing: for each line of the instruction cache it lies in, the line's count when last looked at
	std::vector<std::pair<u32, u16>> issueList;	// console timing: more when the block ends in a conditional branch that is taken
	u32 guest_opcodes;
	u32 host_opcodes;	// set by host code generator, optional
	bool has_fpu_op;
	bool fpu_unchecked;	// console timing: it has FPU instructions and was made without the checks for FPU exceptions
	bool has_privileged;	// console timing: it has an instruction that is illegal in user mode
	bool temp_block;
	u32 blockcheck_failures;

	u32 BranchBlock; //if not 0xFFFFFFFF then jump target
	u32 NextBlock;   //if not 0xFFFFFFFF then next block (by position)

	//0 if not available
	RuntimeBlockInfo* pBranchBlock;
	RuntimeBlockInfo* pNextBlock; 

	u32 relink_offset;
	u32 relink_data;

	BlockEndType BlockType;
	bool has_jcond;
	bool read_only;

	std::vector<shil_opcode> oplist;
	//predecessors references
	std::vector<RuntimeBlockInfoPtr> pre_refs;

	bool containsCode(const void *ptr)
	{
		return (u32)((const u8 *)ptr - (const u8 *)code) < host_code_size;
	}

	virtual ~RuntimeBlockInfo();

	virtual u32 Relink() {
		return 0;
	}
	
	void AddRef(const RuntimeBlockInfoPtr& other);
	void RemRef(const RuntimeBlockInfoPtr& other);

	void Discard();
	void SetProtectedFlags();
};

void bm_WriteBlockMap(const std::string& file);

DynarecCodeEntryPtr DYNACALL bm_GetCodeByVAddr(u32 addr);
RuntimeBlockInfoPtr bm_GetBlock(void* dynarec_code);
RuntimeBlockInfoPtr bm_GetStaleBlock(void* dynarec_code);
RuntimeBlockInfoPtr DYNACALL bm_GetBlock(u32 addr);

void bm_AddBlock(RuntimeBlockInfo* blk);
void bm_DiscardBlock(RuntimeBlockInfo* block);
void bm_Reset();
void bm_ResetCache();
void bm_ResetTempCache(bool full);
void bm_Periodical_1s();

void bm_Init();
void bm_Term();

void bm_vmem_pagefill(void** ptr,u32 size_bytes);
static inline bool bm_IsRamPageProtected(u32 addr)
{
	extern bool *unprotected_pages;
	addr &= RAM_MASK;
	return !unprotected_pages[addr / PAGE_SIZE];
}

#if FEAT_SHREC != DYNAREC_NONE

bool bm_RamWriteAccess(void *p);
void bm_RamWriteAccess(u32 addr);
void bm_LockPage(u32 addr, u32 size = PAGE_SIZE);
void bm_UnlockPage(u32 addr, u32 size = PAGE_SIZE);
u32 bm_getRamOffset(void *p);

#else

inline static bool bm_RamWriteAccess(void *p) {
	return false;
}
inline static void bm_RamWriteAccess(u32 addr) {}
inline static void bm_LockPage(u32 addr, u32 size = PAGE_SIZE) {}
inline static void bm_UnlockPage(u32 addr, u32 size = PAGE_SIZE) {}
inline static u32 bm_getRamOffset(void *p) {
	return 0;
}

#endif
