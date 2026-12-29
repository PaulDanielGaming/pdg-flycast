#include <vector>
#include "bus.h"
#include "strict.h"
#include <algorithm>
#include <cstdlib>

Sh4Bus bus;

// Main memory
static constexpr int ReadTime = 14, ReadRow = 10;					// from the start of a read to its data; for a row that is not open
static constexpr int WriteWord = 10, WriteLine = 12, WriteRow = 8;	// how long a write has the bus
static constexpr int WriteHold = 2;
static constexpr int RefreshEvery = 3008, RefreshTime = 16;			// RTCOR 94 x 16 bus clocks
static constexpr int FillRest = 6;									// a line comes as four pairs of words, two clocks apart

// ROWX, LINEX in the environment: bus clocks more for an access to a row that is not open and for each line of 32 bytes. They are fitted to a whole program recorded
// from a console, which ran slower than the measured times above alone make it. 0 and 0: the measured times.
static int extra(const char *name, int fitted) { return 2 * (getenv(name) != nullptr ? atoi(getenv(name)) : fitted); }
static int rowExtra() { static const int c = extra("ROWX", 10); return c; }
static int lineExtra() { static const int c = extra("LINEX", 3); return c; }

struct Device { int read, writeHold, writeBusy; };

static bool isRam(u32 addr) { return (addr & 0x1c000000) == 0x0c000000; }

static Device device(u32 addr)
{
	addr &= 0x1fffffff;
	switch (addr >> 24)
	{
	case 0x00:
		if (addr < 0x00200000)
			return { 204, 8, 24 };		// boot ROM
		if (addr < 0x00400000)
			return { 172, 8, 24 };		// flash
		if (addr >= 0x005f7000 && addr < 0x005f7100)
			return { 105, 11, 69 };		// the drive
		if ((addr >= 0x005f7400 && addr < 0x005f7500))
			return { 57, 11, 12 };		// G1's registers
		if (addr >= 0x005f7c00 && addr < 0x005f7d00)
			return { 57, 11, 24 };		// PVR DMA
		if (addr >= 0x005f6000 && addr < 0x005f8000)
			return { 17, 11, 12 };		// system bus
		if (addr >= 0x005f8000 && addr < 0x005fa000)
			return { 75, 8, 24 };		// PVR registers
		return { 249, 8, 24 };			// G2: sound chip and its memory, clock
	case 0x01:
		return { 249, 8, 24 };
	case 0x04:
	case 0x06:
		return { 97, 8, 24 };			// video memory, 64 bit
	case 0x05:
	case 0x07:
		return { 92, 8, 24 };			// video memory, 32 bit
	case 0x10:
	case 0x11:
	case 0x12:
	case 0x13:
		return { 92, 1, 8 };			// TA inputs
	default:
		return { 17, 11, 12 };
	}
}

void Sh4Bus::deviceTables(bool on)
{
	constexpr u32 Entries = 0x20000000 >> 8;
	static std::vector<u16> clocks[2], none;
	if (none.empty())
	{
		none.assign(Entries, 0);
		for (std::vector<u16>& c : clocks)
			c.assign(Entries, 0);
		for (u32 i = 0; i < Entries; i++)
		{
			const u32 addr = i << 8;
			if (isRam(addr))
				continue;
			const Device d = device(addr);
			clocks[0][i] = d.read;
			clocks[1][i] = d.writeHold;
		}
	}
	for (int w = 0; w < 2; w++)
		strict::deviceClocks[w] = on ? clocks[w].data() : none.data();
}

static u64 even(u64 t) { return (t + 1) & ~1ull; }

void Sh4Bus::reset()
{
	Sh4Context *c = ctx;
	const bool o = on;
	*this = Sh4Bus();
	ctx = c;
	on = o;
	stale = false;
	refresh = now() + RefreshEvery;
}

// The first clock from t on that the bus is free, after any refresh due by then. A refresh closes all rows and has main memory for a while.
u64 Sh4Bus::freeFrom(u64 t, bool ram)
{
	if (codeWord != ~0u)
		readAhead(t);
	return freeNow(t, ram);
}

u64 Sh4Bus::freeNow(u64 t, bool ram)
{
	const u64 latest = std::max(t, busy);
	if (refresh <= latest)
	{
		// only the last of several that are due can still be in the way
		refresh += (latest - refresh) / RefreshEvery * RefreshEvery;
		if (ram)
			busy = std::max(refresh, busy) + RefreshTime;
		std::fill(std::begin(rows), std::end(rows), ~0u);
		refresh += RefreshEvery;
	}
	t = std::max(t, busy);
	return dma.empty() ? t : dmaWait(t);
}

void Sh4Bus::dmaBegin(std::deque<std::pair<u64, u64>>&& windows, int turn)
{
	dma = std::move(windows);
	dmaTurn = turn;
	dmaUsed = false;
	dmaShift = 0;
}

// The first clock from t on outside the DMA's windows, with one access only between two of them
u64 Sh4Bus::dmaWait(u64 t)
{
	if (dmaUsed)
	{
		dmaUsed = false;
		if (dmaTurn >= 0 && busy + dmaTurn > dma.front().first)
		{
			const u64 d = busy + dmaTurn - dma.front().first;
			for (auto& w : dma)
			{
				w.first += d;
				w.second += d;
			}
			dmaShift += (int)d;
		}
		t = std::max(t, dma.front().second);
	}
	while (!dma.empty())
	{
		if (dma.front().second <= t)
			dma.pop_front();
		else if (dma.front().first < t)
			t = dma.front().second;
		else
		{
			dmaUsed = true;
			break;
		}
	}
	return t;
}

bool Sh4Bus::otherRow(u32 addr)
{
	u32& open = rows[(addr >> 22) & 3];
	const u32 row = (addr >> 11) & 0x7ff;
	const bool other = open != row;
	open = row;
	return other;
}

u64 Sh4Bus::readAt(u64 t, u32 addr, u32 size, u64& start)
{
	if (isRam(addr))
	{
		start = even(freeFrom(t, true));
		busy = start + ReadTime + (otherRow(addr) ? ReadRow + rowExtra() : 0) + (size == 32 ? lineExtra() : 0);
	}
	else
	{
		start = freeFrom(t, false);
		busy = start + device(addr).read * (size == 32 ? 8 : 1);
	}
	return busy;
}

void Sh4Bus::read(u32 addr, u32 size)
{
	if (locked)
		return;
	u64 start;
	holdUntil(readAt(at(), addr, size, start));
}

void Sh4Bus::write(u32 addr, u32 size)
{
	if (locked)
		return;
	holdUntil(gate);
	if (isRam(addr))
	{
		const u64 start = even(freeFrom(at(), true));
		busy = start + WriteWord + (otherRow(addr) ? WriteRow + rowExtra() : 0);
		holdUntil(start + WriteHold);
	}
	else
	{
		const Device d = device(addr);
		const u64 start = freeFrom(at(), false);
		busy = start + d.writeBusy;
		holdUntil(start + d.writeHold);
	}
}

void Sh4Bus::writeBack(u32 addr, int own)
{
	const u64 start = freeFrom(at(), isRam(addr));
	busy = even(start) + WriteLine;
	if (isRam(addr))
		busy += (otherRow(addr) ? WriteRow + rowExtra() : 0) + lineExtra();
	holdUntil(start + own);
}

void Sh4Bus::fill(Miss why, u32 addr, u32 victim)
{
	if (locked)
		return;
	const bool dirty = victim != ~0u;
	if (why == Store)
		holdUntil(missGate);
	const u64 t = at();
	u64 start;
	first = readAt(t, addr, 32, start);
	line = addr & 0x1fffffe0;
	word = (addr >> 2) & 7;
	usable = first;
	settle = first + 9;
	gate = missGate = first + 8;
	if (dirty)
	{
		// The dirty line goes out behind the last pair of the new one
		busy = first + FillRest + WriteLine;
		if (isRam(victim))
			busy += (otherRow(victim) ? rowExtra() : 0) + lineExtra();
		usable = first + (why == Store ? 14 : 16);
		gate = first + 16;
		missGate = why == Store ? first + 17 : gate;
		settle = missGate;
	}
	switch (why)
	{
	case Load:
		holdUntil(first);
		break;
	case Store:
		holdUntil(t + (dirty ? 8 : 2));
		break;
	case Prefetch:
		holdUntil(start + WriteHold);
		break;
	}
}

void Sh4Bus::waitHit(u32 addr, bool store)
{
	const u64 t = at();
	if (settle <= t)
		return;
	if (store)
		holdUntil(gate);
	else if ((addr & 0x1fffffe0) == line)
	{
		// The pairs come in order from the one that missed
		const int pair = ((((addr >> 3) & 3) + 4) - (word >> 1)) & 3;
		holdUntil(std::max(first + 2 * pair + (pair == 0 ? 2 : 3), usable));
	}
	else if (t == first + 1)
		hold(1);
}

void Sh4Bus::cacheOp(u32 addr, bool present, int own)
{
	holdUntil(opBusy);
	if (present && (addr & 0x1fffffe0) == line)
	{
		if (at() == first + 7)
			hold(2);
		holdUntil(first + 8);
	}
	hold(own);
}

void Sh4Bus::tas(u32 addr)
{
	const u64 start = even(freeFrom(at(), true));
	const int row = isRam(addr) && otherRow(addr) ? ReadRow : 0;
	busy = start + 30 + row;
	holdUntil(start + 24 + row);
	locked = true;
}

void Sh4Bus::queueFlush(int queue, u32 addr)
{
	const u64 t = at();
	const u64 start = even(freeFrom(t, true));
	busy = start + WriteLine;
	if (isRam(addr))
		busy += (otherRow(addr) ? WriteRow + rowExtra() : 0) + lineExtra();
	queueDone[queue] = busy;
	holdUntil((start > t + 1 ? start : t) + WriteHold);
}

// Registers in the SH4, by the bus they are on
void Sh4Bus::onChip(u32 addr, u32 size, bool write)
{
	const u64 t = at() - 2;
	const int before = held;
	const u32 module = (addr >> 16) & 0xff;
	if (module >= 0x80 && module < 0xc0)
	{
		// Bus controller and DMA: the bus clock
		const u64 start = even(freeFrom(t + 1, false));
		busy = start + (write ? 4 : 6);
		holdUntil(start + (write ? 3 : 8));
	}
	else if (module >= 0xc0 && module < 0xf0)
	{
		// Clock, timers, interrupts, serial port: a quarter of the SH4's clock
		if (write)
		{
			const u64 d = std::max(t, posted);
			posted = (std::max(d + 2, busy) + 3) & ~3ull;
			busy = posted + (size == 4 ? 12 : 8);
			holdUntil(d + 4);
		}
		else
		{
			const u64 start = (freeFrom(t, false) + 3) & ~3ull;
			busy = start + (size == 4 ? 16 : 12);
			holdUntil(busy + 2);
		}
	}
	else
		hold(2);
	chipHeld |= held > before;
}

// The cache answers for no other line until this one is in: a fetch that came for one meanwhile starts over the clock after.
s64 Sh4Bus::fetchLine(u32 addr, bool wanted)
{
	u64 from = fetchBegan;
	if (from < fetchEnd + 2)
		from = fetchEnd + 3;
	u64 start;
	const s64 data = readAt(from, addr, 32, start);
	fetchEnd = data + FillRest;
	if (wanted)
		fetched = data;
	return data;
}

s64 Sh4Bus::readCode(u32 addr, s64 from)
{
	const bool ram = isRam(addr);
	from = freeNow(from, ram);
	busy = ram ? even(from) + ReadTime + (otherRow(addr) ? ReadRow + rowExtra() : 0) : from + device(addr).read;
	return busy;
}

// Which of the two words behind the one in use is read next and from when on; -1: there is no room. The first is read two clocks after the one in use came and not before
// that one's first instruction issued, the second once its last instruction has.
int Sh4Bus::nextAhead(s64& from) const
{
	if (codeAhead[0] == 0)
	{
		from = std::max(codeData + 2, codeDue + 1);
		return 0;
	}
	if (codeAhead[1] == 0 && codeSecond)
	{
		from = std::max(codeAhead[0] + 2, (s64)issue);
		return 1;
	}
	return -1;
}

// Before an access takes the bus at t: the reads of code that go first
void Sh4Bus::readAhead(s64 t)
{
	s64 from;
	for (int i; (i = nextAhead(from)) >= 0; )
	{
		if (i == 0 ? from > t : (s64)even(std::max(from, (s64)busy)) >= t)
			break;
		codeAhead[i] = readCode(codeWord + 4 * (i + 1), from);
	}
}

// Each 32 bits of code are a read, and the words behind the one in use are read ahead. A taken branch throws those away and reads its target, even when that is one of them.
void Sh4Bus::fetchWord(u32 addr)
{
	const u32 word = addr & ~3;
	const bool target = fetchTarget;
	fetchTarget = false;
	if (word == codeWord && !target)
	{
		codeSecond = (addr & 2) != 0;
		return;
	}
	const bool running = codeWord != ~0u;
	s64 data;
	if (running && !target && word == codeWord + 4)
	{
		if (codeAhead[0] != 0)
		{
			data = codeAhead[0];
			codeAhead[0] = codeAhead[1];
			codeAhead[1] = 0;
		}
		else
			data = readCode(word, std::max(codeData + 2, codeDue + 1));
	}
	else
	{
		s64 from = fetchBegan;
		if (running)
		{
			s64 next;
			for (int i; (i = nextAhead(next)) >= 0 && next <= fetchBegan; )
				codeAhead[i] = readCode(codeWord + 4 * (i + 1), next);
			if (codeAhead[0] != 0)
				from = std::max(from, std::max(codeAhead[0], codeAhead[1]) + 2);
			codeAhead[0] = codeAhead[1] = 0;
		}
		data = readCode(word, from);
	}
	codeWord = word;
	codeData = data;
	codeDue = std::max(fetchDue, data + 1);
	codeSecond = (addr & 2) != 0;
	fetched = data;
}
