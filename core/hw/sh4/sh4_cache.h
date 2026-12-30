/*
	Copyright 2020 flyinghead

	This file is part of Flycast.

    Flycast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    Flycast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Flycast.  If not, see <https://www.gnu.org/licenses/>.
*/
#pragma once
#include <array>
#include "types.h"
#include "sh4_mem.h"
#include "strict.h"
#include "modules/mmu.h"
#include "hw/sh4/sh4_if.h"
#include "serialize.h"
#include "sh4_cycles.h"
#include "bus.h"

static bool cachedArea(u32 area)
{
	static const bool cached_areas[8] = {
			true, true, true, true,	// P0/U0
			true,					// P1
			false,					// P2
			true,					// P3
			false					// P4
	};
	return cached_areas[area];
}

static bool translatedArea(u32 area)
{
	static const bool translated_areas[8] = {
			true, true, true, true,	// P0/U0
			false,					// P1
			false,					// P2
			true,					// P3
			false					// P4
	};
	return translated_areas[area];
}

extern bool g_movca;            // a movca.l is writing: its line is allocated without a read
extern u32 g_prof_dread, g_prof_dwb, g_prof_dpref;
extern u32 *g_trc; extern u32 g_trcn, g_trcmax, g_trcall;   // PROF with PROFTRACE=millions: the data cache's uses in order (4 M of every 36 M)
static inline void trc_(u32 a, u32 k) { if (g_trc && (a & 0x1c000000) == 0x0c000000 && (g_trcall++ % 36000000) < 4000000 && g_trcn < g_trcmax) g_trc[g_trcn++] = ((a & 0xffffff) >> 5) | (k << 24); }
extern u32 *g_heat;             // PROF: for each line of main memory how often it was used through the data cache, and how often it had to be read (interpreter.cpp)
#define PROF_COUNT(x) (x)++
//
// SH4 instruction cache
//
class Sh4ICache
{
public:
	void init(Sh4Context *ctx) {
		this->ctx = ctx;
		sh4cycles.init(ctx);
	}

	static u32 lineIndex(u32 address) {
		return CCN_CCR.IIX ? ((address >> 5) & 0x7f) | ((address >> (25 - 7)) & 0x80) : (address >> 5) & 0xff;
	}

	u16 ReadMem(u32 address)
	{
		bool cacheOn = false;
		u32 physAddr;
		MmuError err = translateAddress(address, physAddr, cacheOn);
		if (err != MmuError::NONE)
			mmu_raise_exception(err, address, MMU_TT_IREAD);
		if (!cacheOn) {
			if (bus.on)
				bus.fetchWord(physAddr);
			else
				sh4cycles.addReadAccessCycles(physAddr, 2);
			return addrspace::readt<u16>(physAddr);
		}

		cache_line& line = lines[lineIndex(address)];
		const u32 tag = (physAddr >> 10) & 0x7ffff;
		if (!line.valid || tag != line.address)
		{
			// miss
			line.valid = true;
			line.address = tag;
			gens[lineIndex(address)]++;
			const u32 line_addr = physAddr & ~0x1f;
			u8* const memPtr = GetMemPtr(line_addr, sizeof(line.data));
			if (memPtr != nullptr)
				memcpy(line.data, memPtr, sizeof(line.data));
			else
			{
				u32 *p = (u32 *)line.data;
				for (int i = 0; i < 32; i += 4)
					*p++ = addrspace::read32(line_addr + i);
			}
			if (bus.on)
			{
				bus.fetchLine(physAddr);
				bus.fetchCached();
			}
			else
				sh4cycles.addReadAccessCycles(physAddr, 32);
		}

		else if (bus.on)
			bus.fetchCached();

		return *(u16*)&line.data[physAddr & 0x1f];
	}

	// The instruction at address is in the cache
	bool holds(u32 address) const
	{
		if (!CCN_CCR.ICE || mmu_enabled() || (address >> 29) == 5 || (address >> 29) == 7)
			return true;
		const cache_line& line = lines[lineIndex(address)];
		return line.valid && line.address == ((address >> 10) & 0x7ffff);
	}

	// The line that holds the instruction at address, when ReadMem would find it there with nothing else to do: the cache is on, no address is
	// translated, and the address is one the cache serves. Otherwise null
	const u8 *held(u32 address) const
	{
		if (!CCN_CCR.ICE || mmu_enabled() || CCN_MMUCR.AT != 0 || (address >> 29) == 5 || (address >> 29) == 7)
			return nullptr;
		const cache_line& line = lines[lineIndex(address)];
		return line.valid && line.address == ((address >> 10) & 0x7ffff) ? line.data : nullptr;
	}

	// For the recompiler: a count for each line that goes up whenever the line is filled, made invalid or written through the arrays. A block
	// keeps the count at which it last found the line to hold the code it was made from (strict.h, codeCheck)
	const u32 *genOf(u32 address) const { return &gens[lineIndex(address)]; }
	// For the recompiler's test in its own code: the line address would be in. Its valid flag is the first byte there, its tag the u32 at tagOffset
	const void *lineOf(u32 address) const { return &lines[lineIndex(address)]; }
	static constexpr int tagOffset = 4;
	static u32 tagOf(u32 address) { return (address >> 10) & 0x7ffff; }
	// For the recompiler: the line of address is read in if the cache is on and does not hold it. bus.setFetch() has been called.
	// Returns the clock its first words come in, 0 if nothing was read
	s64 fill(u32 address)
	{
		if (!CCN_CCR.ICE || mmu_enabled() || CCN_MMUCR.AT != 0 || (address >> 29) == 5 || (address >> 29) == 7 || holds(address))
			return 0;
		const u32 physAddr = address & 0x1fffffe0;
		cache_line& line = lines[lineIndex(address)];
		line.valid = true;
		line.address = tagOf(address);
		gens[lineIndex(address)]++;
		if (const u8 *memPtr = GetMemPtr(physAddr, sizeof(line.data)))
			memcpy(line.data, memPtr, sizeof(line.data));
		else
		{
			u32 *p = (u32 *)line.data;
			for (int i = 0; i < 32; i += 4)
				*p++ = addrspace::read32(physAddr + i);
		}
		const s64 data = bus.fetchLine(physAddr);
		bus.fetchCached();
		return data;
	}

	// The fetch has run on into this line, behind a branch: it is read for nothing. False: it is there already, or not in main memory
	bool readAhead(u32 address, s64& data)
	{
		if (!CCN_CCR.ICE || mmu_enabled() || (address >> 29) == 5 || (address >> 29) == 7 || (address & 0x1c000000) != 0x0c000000)
			return false;
		if (holds(address))
			return false;
		const u32 physAddr = address & 0x1fffffe0;
		const u8 *memPtr = GetMemPtr(physAddr, sizeof(cache_line::data));
		if (memPtr == nullptr)
			return false;
		cache_line& line = lines[lineIndex(address)];
		line.valid = true;
		line.address = (physAddr >> 10) & 0x7ffff;
		memcpy(line.data, memPtr, sizeof(line.data));
		gens[lineIndex(address)]++;
		data = bus.fetchLine(physAddr, false);
		return true;
	}

	void Invalidate()
	{
		for (auto& line : lines)
			line.valid = false;
		changed();
	}

	void Reset(bool hard)
	{
		if (hard)
			memset(&lines[0], 0, sizeof(lines));
		changed();
	}

	void Serialize(Serializer& ser) {
		ser << lines;
	}
	void Deserialize(Deserializer& deser) {
		deser >> lines;
		changed();
	}

	u32 ReadAddressArray(u32 addr)
	{
		u32 index = (addr >> 5) & 0xFF;
		return (u32)lines[index].valid | (lines[index].address << 10);
	}

	void WriteAddressArray(u32 addr, u32 data)
	{
		u32 index = (addr >> 5) & 0xFF;
		cache_line& line = lines[index];
		gens[index]++;
		bool associative = (addr & 8) != 0;
		if (!associative)
		{
			line.valid = data & 1;
			line.address = (data >> 10) & 0x7ffff;
		}
		else
		{
			const u32 vaddr = data & ~0x3ff;
			bool cached;
			u32 physAddr;
			MmuError err = translateAddress(vaddr, physAddr, cached);
			if (err == MmuError::TLB_MISS)
				// Ignore the write
				return;
			if (err != MmuError::NONE)
				mmu_raise_exception(err, vaddr, MMU_TT_IREAD);

			u32 tag = (physAddr >> 10) & 0x7ffff;

			if (!line.valid || tag != line.address)
				// Ignore the write
				return;
			line.valid = data & 1;
		}
	}

	u32 ReadDataArray(u32 addr)
	{
		u32 index = (addr >> 5) & 0xFF;
		cache_line& line = lines[index];
		return *(u32 *)&line.data[addr & 0x1C];
	}

	void WriteDataArray(u32 addr, u32 data)
	{
		u32 index = (addr >> 5) & 0xFF;
		cache_line& line = lines[index];
		gens[index]++;
		*(u32 *)&line.data[addr & 0x1C] = data;
	}

private:
	struct cache_line {
		bool valid;
		u32 address;
		u8 data[32];
	};
	u32 gens[256] {};
	void changed() { for (u32& gen : gens) gen++; }

	MmuError translateAddress(u32 address, u32& physAddr, bool& cached)
	{
		// Alignment errors
		if (address & 1)
			return MmuError::BADADDR;

		const u32 area = address >> 29;
		const bool userMode = ctx->sr.MD == 0;

		if (userMode)
		{
			// kernel mem protected in user mode
			if (address & 0x80000000)
				return MmuError::BADADDR;
		}
		else
		{
			// P4 not executable
			if (area == 7)
				return MmuError::BADADDR;
		}
		cached = CCN_CCR.ICE == 1 && cachedArea(area);

		if (CCN_MMUCR.AT == 0 || !translatedArea(area)
				// 7C000000 to 7FFFFFFF in P0/U0 not translated
				|| (address & 0xFC000000) == 0x7C000000)
		{
			physAddr = address;
		}
		else
		{
			const TLB_Entry *entry;
			MmuError err = mmu_instruction_lookup(address, &entry, physAddr);

			if (err != MmuError::NONE)
				return err;

			//0X  & User mode-> protection violation
			//Priv mode protection
			if (userMode)
			{
				u32 md = entry->Data.PR >> 1;
				if (md == 0)
					return MmuError::PROTECTED;
			}
			cached = cached && entry->Data.C == 1;
		}
		return MmuError::NONE;
	}

	std::array<cache_line, 256> lines;
	Sh4Cycles sh4cycles;
	Sh4Context *ctx = nullptr;
};

extern Sh4ICache icache;

//
// SH4 operand cache
//
class Sh4OCache
{
public:
	void init(Sh4Context *ctx) {
		this->ctx = ctx;
		sh4cycles.init(ctx);
	}

	// For the recompiler's test in its own code, for a read at an address known when the block is made: the line the address would be in.
	// Its valid flag is the first byte there, its tag the u32 at tagOffset, its 32 bytes from dataOffset on. A read that finds its line
	// there with the cache on is a hit, which takes nothing but the data
	const void *lineOf(u32 address) { return &lines[lineIndex(address)]; }
	static constexpr int tagOffset = 4;
	static constexpr int dataOffset = 8;
	static u32 tagOf(u32 address) { return (address >> 10) & 0x7ffff; }

	template<class T>
	T ReadMem(u32 address)
	{
		u32 physAddr;
		bool cacheOn = false;
		bool copyBack;
		MmuError err = translateAddress<T, MMU_TT_DREAD>(address, physAddr, cacheOn, copyBack);
		if (err != MmuError::NONE)
			mmu_raise_exception(err, address, MMU_TT_DREAD);

		if (!cacheOn) {
			if (bus.on)
				busAccess(physAddr, sizeof(T), false);
			else
				sh4cycles.addReadAccessCycles(physAddr, sizeof(T));
			return addrspace::readt<T>(physAddr);
		}

		const u32 index = lineIndex(address);
		cache_line& line = lines[index];
		// RAM mode: H'7C000000 to H'7FFFFFFF is the array's own memory, with no tag and no valid bit (CCR.OCI leaves it as it is)
		if (CCN_CCR.ORA && (address & 0xFC000000) == 0x7C000000)
			return *(T*)&line.data[address & 0x1f];
		const u32 tag = (physAddr >> 10) & 0x7ffff;
		if (g_trc) trc_(physAddr, 0);
		if (g_heat && (physAddr & 0x1c000000) == 0x0c000000) { u32 *h_ = g_heat + ((physAddr & 0xffffff) >> 5) * 2; h_[0]++; if (!line.valid || tag != line.address) h_[1]++; }
		if (!line.valid || tag != line.address)
		{
			// miss
			if (bus.on)
				bus.fill(Sh4Bus::Load, physAddr, victim(index, line));
			fillLine(index, line, tag, physAddr);
		}
		else if (bus.on)
			bus.hit(physAddr, false);
		else if (index == pfIndex)
			pfWait();

		return *(T*)&line.data[physAddr & 0x1f];
	}

	template<class T>
	void WriteMem(u32 address, T data)
	{
		u32 physAddr = 0;
		bool cacheOn = false;
		bool copyBack = false;
		MmuError err = translateAddress<T, MMU_TT_DWRITE>(address, physAddr, cacheOn, copyBack);
		if (err != MmuError::NONE)
			mmu_raise_exception(err, address, MMU_TT_DWRITE);

		if (!cacheOn)
		{
			if (bus.on)
				busAccess(physAddr, sizeof(T), true);
			else
				addWriteThroughCycles(physAddr, sizeof(T));
			addrspace::writet<T>(physAddr, data);
			return;
		}

		const u32 index = lineIndex(address);
		cache_line& line = lines[index];
		if (CCN_CCR.ORA && (address & 0xFC000000) == 0x7C000000)
		{
			*(T*)&line.data[address & 0x1f] = data;
			return;
		}
		const u32 tag = (physAddr >> 10) & 0x7ffff;
		if (g_trc) trc_(physAddr, g_movca ? 6 : copyBack ? 1 : 7);
		if (g_heat && (physAddr & 0x1c000000) == 0x0c000000) { u32 *h_ = g_heat + ((physAddr & 0xffffff) >> 5) * 2; h_[0]++; if (!line.valid || tag != line.address) h_[1]++; }
		if (!line.valid || tag != line.address)
		{
			// miss and copy-back => read cache line
			if (copyBack)
			{
				if (bus.on)
				{
					const u32 v = victim(index, line);
					if (!g_movca)
						bus.fill(Sh4Bus::Store, physAddr, v);
					else if (v != ~0u)
						bus.writeBack(v, 2);
				}
				if (!g_movca)
					fillLine(index, line, tag, physAddr);
				else
				{
					if (line.dirty && line.valid)
						// write-back needed
						doWriteBack(index, line);
					line.address = tag;
					// allocated, not read: the line keeps what it held, except the 8 bytes the store lies in, whose other word reads as 0
					// (a console's answer: accucast, hil/hw/cache_suite.txt, movca)
					line.valid = true;
					line.dirty = false;
					memset(&line.data[physAddr & 0x18], 0, 8);
				}
			}
		}
		else
		{
			if (bus.on)
			{
				if (copyBack)
					bus.hit(physAddr, true);
			}
			else if (index == pfIndex)
				pfWait();
			if (!copyBack)
				// hit and write-through => update cache
				*(T*)&line.data[physAddr & 0x1f] = data;
		}
		if (copyBack)
		{
			// copy-back => update cache and mark line as dirty
			line.dirty = true;
			*(T*)&line.data[physAddr & 0x1f] = data;
		}
		else
		{
			// write-through => update main ram
			addrspace::writet<T>(physAddr, data);
			if (bus.on)
				bus.write(physAddr, sizeof(T));
			else
				addWriteThroughCycles(physAddr, sizeof(T));
		}
	}

	void WriteBack(u32 address, bool write_back, bool invalidate)
	{
		u32 physAddr;
		bool cached = false;
		bool copyBack;
		MmuError err = translateAddress<u8, MMU_TT_DWRITE>(address, physAddr, cached, copyBack);
		if (err != MmuError::NONE)
			mmu_raise_exception(err, address, MMU_TT_DWRITE);

		if (!cached)
			return;

		if (g_trc) trc_(physAddr, write_back ? (invalidate ? 4 : 3) : 5);
		const u32 index = lineIndex(address);
		cache_line& line = lines[index];
		const u32 tag = (physAddr >> 10) & 0x7ffff;
		if (!line.valid || tag != line.address)
		{
			if (bus.on)
				bus.cacheOp(physAddr, false, 2);
			return;
		}
		const bool out = write_back && line.dirty;
		if (bus.on)
		{
			bus.cacheOp(physAddr, true, write_back ? 0 : 1);
			if (out)
				bus.writeBack(victim(index, line), 0);
			else if (write_back)
				bus.cacheOpClean();
		}
		if (out)
			doWriteBack(index, line);
		line.valid = !invalidate;
		line.dirty = false;
	}

	void Prefetch(u32 address)
	{
		address &= ~0x1F;
		u32 physAddr;
		bool cached;
		bool copyBack;
		MmuError err = translateAddress<u8, MMU_TT_DREAD>(address, physAddr, cached, copyBack);
		if (err != MmuError::NONE)
			// ignore address translation errors
			return;
		if (!cached)
		{
			// a read like any other
			if (bus.on && (address >> 29) != 7)
				bus.read(physAddr, 4);
			return;
		}

		if (g_trc) trc_(physAddr, 2);
		const u32 index = lineIndex(address);
		cache_line& line = lines[index];
		const u32 tag = (physAddr >> 10) & 0x7ffff;
		if (line.valid && tag == line.address)
			return;
		if (bus.on)
			bus.fill(Sh4Bus::Prefetch, physAddr, victim(index, line));
		pfWait(); pfOn = true; fillLine(index, line, tag, physAddr); pfOn = false; pfIndex = index;
	}

	void Invalidate()
	{
		for (auto& line : lines)
		{
			line.dirty = false;
			line.valid = false;
		}
	}

	void Reset(bool hard)
	{
		if (hard)
			memset(&lines[0], 0, sizeof(lines));
	}

	void Serialize(Serializer& ser)
	{
		ser << lines;
		ser << writeBackBufferCycles;
		ser << writeThroughBufferCycles;
	}
	void Deserialize(Deserializer& deser)
	{
		deser >> lines;
		if (deser.version() >= Serializer::V55) {
			deser >> writeBackBufferCycles;
			deser >> writeThroughBufferCycles;
		}
	}

	u32 ReadAddressArray(u32 addr)
	{
		u32 index = (addr >> 5) & 0x1FF;
		return (u32)lines[index].valid | ((u32)lines[index].dirty << 1) | (lines[index].address << 10);
	}

	void WriteAddressArray(u32 addr, u32 data)
	{
		u32 index = (addr >> 5) & 0x1FF;
		cache_line& line = lines[index];
		bool associative = (addr & 8) != 0;
		if (!associative)
		{
			if (line.valid && line.dirty)
				doWriteBack(index, line);
			line.address = (data >> 10) & 0x7ffff;
		}
		else
		{
			u32 physAddr;
			bool cached = false;
			bool copyBack;
			MmuError err = translateAddress<u8, MMU_TT_DREAD>(data & ~0x3ff, physAddr, cached, copyBack);
			if (err == MmuError::TLB_MISS)
				// Ignore the write
				return;
			if (err != MmuError::NONE)
				mmu_raise_exception(err, data & ~0x3ff, MMU_TT_DREAD);

			u32 tag = (physAddr >> 10) & 0x7ffff;

			if (!line.valid || tag != line.address)
				// Ignore the write
				return;
			// a hit that clears U writes the dirty line back first; one that leaves U set writes nothing
			// (a console's answer: accucast, hil/hw/cache_suite.txt, assoc_write)
			if ((data & 2) == 0 && line.dirty)
				doWriteBack(index, line);
		}
		line.valid = data & 1;
		line.dirty = (data >> 1) & 1;
	}

	u32 ReadDataArray(u32 addr)
	{
		u32 index = (addr >> 5) & 0x1FF;
		cache_line& line = lines[index];
		return *(u32 *)&line.data[addr & 0x1C];
	}

	void WriteDataArray(u32 addr, u32 data)
	{
		u32 index = (addr >> 5) & 0x1FF;
		cache_line& line = lines[index];
		*(u32 *)&line.data[addr & 0x1C] = data;
	}

	void WriteBackAll()
	{
		for (cache_line& line : lines)
		{
			if (line.valid && line.dirty)
				doWriteBack((u32)(&line - &lines[0]), line);
			line.valid = false;
			line.dirty = false;
		}
	}

private:
	struct cache_line {
		bool valid;
		bool dirty;
		u32 address;
		u8 data[32];
	};

	u32 lineIndex(u32 address)
	{
		u32 index = CCN_CCR.OIX ?
				((address >> (25 - 8)) & 0x100) | ((address >> 5) & (CCN_CCR.ORA ? 0x7f : 0xff))
				: (address >> 5) & (CCN_CCR.ORA ? 0x17f : 0x1ff);
		if (CCN_CCR.ORA && (address >> 29) == 3)
			index |= 0x80;
		return index;
	}

	// A miss: the line is read from memory before the line it replaces is written back, so a read of another address of the same
	// memory gets what memory held (a console's answer: accucast, hil/hw/cache_suite.txt, alias_16k_and_oix)
	void fillLine(u32 index, cache_line& line, u32 tag, u32 physAddr)
	{
		cache_line old = line;
		line.address = tag;
		readCacheLine(physAddr, line);
		if (old.dirty && old.valid)
			doWriteBack(index, old);
	}

	void readCacheLine(u32 address, cache_line& line)
	{
		line.valid = true;
		line.dirty = false;
		const u32 line_addr = address & ~0x1f;
		u8* memPtr = GetMemPtr(line_addr, sizeof(line.data));
		if (memPtr != nullptr)
			memcpy(line.data, memPtr, sizeof(line.data));
		else
		{
			u32 *p = (u32 *)line.data;
			for (int i = 0; i < 32; i += 4)
				*p++ = addrspace::read32(line_addr + i);
		}
		if (bus.on) PROF_COUNT(*(pfOn ? &g_prof_dpref : &g_prof_dread));
		else if (pfOn) { pfReady = sh4cycles.now() + sh4cycles.readAccessCycles(address, 32); PROF_COUNT(g_prof_dpref); }
		else { pfWait(); sh4cycles.addReadAccessCycles(address, 32); PROF_COUNT(g_prof_dread); }
	}

	void doWriteBack(u32 index, cache_line& line)
	{
		if (CCN_CCR.ORA && (index & 0x80))
			return;
		u32 line_addr = (line.address << 10) | ((index & 0x1F) << 5);
		u8* memPtr = GetMemPtr(line_addr, sizeof(line.data));
		if (memPtr != nullptr)
			memcpy(memPtr, line.data, sizeof(line.data));
		else
		{
			u32 *p = (u32 *)line.data;
			for (int i = 0; i < 32; i += 4)
				addrspace::write32(line_addr + i, *p++);
		}
		if (!bus.on)
			addWriteBackCycles(line_addr);
		PROF_COUNT(g_prof_dwb);
	}

	template<class T, u32 ACCESS>
	MmuError translateAddress(u32 address, u32& physAddr, bool& cached, bool& copyBack)
	{
		// Alignment errors
		if (address & (sizeof(T) - 1))
			return MmuError::BADADDR;
		if (ACCESS == MMU_TT_DWRITE && (address & 0xFC000000) == 0xE0000000)
		{
			// Store queues
			u32 rv;
			MmuError lookup = mmu_full_SQ<MMU_TT_DWRITE>(address, rv);

			physAddr = address;
			return lookup;
		}
		const u32 area = address >> 29;
		const bool userMode = ctx->sr.MD == 0;

		// kernel mem protected in user mode
		if (userMode && (address & 0x80000000))
			return MmuError::BADADDR;

		cached = CCN_CCR.OCE == 1 && cachedArea(area);
		if (ACCESS == MMU_TT_DWRITE)
			// Use CCR.CB if P1 otherwise use !CCR.WT
			copyBack = area == 4 ? CCN_CCR.CB : !CCN_CCR.WT;

		if (CCN_MMUCR.AT == 0 || !translatedArea(area)
				// 7C000000 to 7FFFFFFF in P0/U0 not translated
				|| (address & 0xFC000000) == 0x7C000000)
		{
			physAddr = address;
		}
		else
		{
			const TLB_Entry *entry;
			MmuError lookup = mmu_full_lookup(address, &entry, physAddr);

			if (lookup != MmuError::NONE)
				return lookup;

			//0X  & User mode-> protection violation
			//Priv mode protection
			if (userMode)
			{
				u32 md = entry->Data.PR >> 1;
				if (md == 0)
					return MmuError::PROTECTED;
			}
			//X0 -> read only
			//X1 -> read/write , can be FW
			if (ACCESS == MMU_TT_DWRITE)
			{
				if ((entry->Data.PR & 1) == 0)
					return MmuError::PROTECTED;
				if (entry->Data.D == 0)
					return MmuError::FIRSTWRITE;
				copyBack = copyBack && entry->Data.WT == 0;
			}
			cached = cached && entry->Data.C == 1;
			if ((physAddr & 0x1C000000) == 0x1C000000)
				// map 1C000000-1FFFFFFF to P4 memory-mapped registers
				physAddr |= 0xF0000000;

		}
		return MmuError::NONE;
	}

	// The address of the dirty line that a miss puts out, ~0: none
	static u32 victim(u32 index, const cache_line& line) {
		return line.valid && line.dirty ? (line.address << 10) | ((index & 0x1f) << 5) : ~0u;
	}

	// An access without the cache, with the bus model
	static void busAccess(u32 addr, u32 size, bool write)
	{
		if ((addr >> 29) != 7)
		{
			if (write)
				bus.write(addr, size);
			else
				bus.read(addr, size);
		}
		else if ((addr & 0xfc000000) == 0xe0000000)
		{
			if (write)
				bus.queueStore((addr >> 5) & 1);
		}
		else
			bus.onChip(addr, size, write);
	}

	bool pfOn = false; u64 pfReady = 0; u32 pfIndex = ~0u;
	void pfWait() { u64 now = sh4cycles.now(); if (pfReady > now) sh4cycles.addCycles(pfReady - now); pfReady = 0; pfIndex = ~0u; }
	void addWriteBackCycles(u32 addr)
	{
		u64 now = sh4cycles.now();
		if (writeBackBufferCycles > now)
			sh4cycles.addCycles(writeBackBufferCycles - now);
		writeBackBufferCycles = now + sh4cycles.writeAccessCycles(addr, 32);
	}

	void addWriteThroughCycles(u32 addr, int size)
	{
		u64 now = sh4cycles.now();
		if (writeThroughBufferCycles > now)
			sh4cycles.addCycles(writeThroughBufferCycles - now);
		int cycles = sh4cycles.writeAccessCycles(addr, std::min(size, 8));
		if (size == 32)
			sh4cycles.addCycles(cycles * 3);
		writeThroughBufferCycles = now + cycles;
	}

	std::array<cache_line, 512> lines;
	u64 writeBackBufferCycles = 0;
	u64 writeThroughBufferCycles = 0;
	Sh4Cycles sh4cycles;
	Sh4Context *ctx = nullptr;
};

extern Sh4OCache ocache;

// A word read or written at an address that is not a multiple of its size is an address error: a console leaves the program for its exception handler.
[[noreturn]] void addressError(u32 address, u32 size, bool write);

// In user mode an access to H'80000000 and above is an address error, the store queues excepted unless MMUCR.SQMD is set
// (SH7750 hardware manual, 3.3.1, 3.2 and 5.6.2 (6))
static inline bool userDenied(u32 address) {
	return (s32)address < 0 && p_sh4rcb->cntx.sr.MD == 0 && ((address >> 26) != 0x38 || CCN_MMUCR.SQMD == 1);
}

template<class T>
T ReadCachedMem(u32 address)
{
	if ((address & (sizeof(T) - 1)) || userDenied(address)) addressError(address, sizeof(T), false);
	// A store queue reads as 0, also where it has just been written (a console's answer, accucast exc_suite sc_sq_readback; the manual gives no value)
	if ((address >> 26) == 0x38 && strict::exact) return 0;
	return ocache.ReadMem<T>(address);
}

template<class T>
void WriteCachedMem(u32 address, T data)
{
	if ((address & (sizeof(T) - 1)) || userDenied(address)) addressError(address, sizeof(T), true);
	ocache.WriteMem<T>(address, data);
}

static inline u16 IReadCachedMem(u32 address)
{
	return icache.ReadMem(address);
}
