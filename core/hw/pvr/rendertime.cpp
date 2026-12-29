#include "rendertime.h"
#include "pvr_regs.h"
#include "pvr_mem.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <climits>
#include <cmath>
#include <cstring>
#include <deque>
#include <future>
#include <memory>
#include <thread>
#include <unordered_map>
#include <vector>

namespace rendertime
{

// ---------------------------------------------------------------- The tile accelerator: which polygons are in which tile

enum { Opaque, OpaqueMod, Trans, TransMod, PunchThrough, Lists };

struct Vertex { float x, y, z, u, v; };

// Polygons with one set of parameters, as the TA stores them: up to six triangles of a strip, a triangle or a quad
struct Record
{
	u32 addr;
	u32 size;			// in bytes
	u32 isp, tsp, tcw;
	u32 form;			// entries merge only when their skip counts and shadow flags are the same
	bool quad;
	u8 tris;
	std::array<Vertex, 8> verts;
};

struct Entry
{
	u32 record;
	u8 mask;			// a strip's triangles, bit k its kth; 0: count records from this one on
	u8 count;
};

struct TileList
{
	std::vector<Entry> entries;
	u32 used = 0;		// words of the current block
};

struct Rect { int x0, y0, x1, y1; };

// The object lists of one pass, by the registers at TA_LIST_INIT or TA_LIST_CONT
struct Layout
{
	int maxX, maxY;
	u32 start[Lists];
	u32 words[Lists];
	std::vector<TileList> tiles[Lists];

	int count() const { return (maxX + 1) * (maxY + 1); }
	const TileList *find(u32 addr) const
	{
		for (int l = 0; l < Lists; l++)
			if (!tiles[l].empty() && addr >= start[l] && (addr - start[l]) % (words[l] * 4) == 0) {
				const u32 t = (addr - start[l]) / (words[l] * 4);
				if (t < tiles[l].size())
					return &tiles[l][t];
			}
		return nullptr;
	}
};

// What a list init begins
struct Store
{
	u32 olBase;
	std::vector<Record> records;
	std::deque<Layout> layouts;
};

class Binner
{
public:
	std::deque<std::shared_ptr<Store>> stores;		// the newest last

	void reset() {
		stores.clear();
		cur = nullptr;
		have = 0;
	}

	void init(bool continuation)
	{
		if (!continuation || cur == nullptr)
		{
			const u32 olBase = TA_OL_BASE;
			stores.erase(std::remove_if(stores.begin(), stores.end(), [olBase](const auto& s) { return s->olBase == olBase; }), stores.end());
			if (stores.size() >= 8)
				stores.pop_front();
			stores.push_back(std::make_shared<Store>());
			cur = stores.back().get();
			cur->olBase = olBase;
			addr = TA_ISP_BASE & 0x7ffffc;
		}
		cur->layouts.emplace_back();
		layout = &cur->layouts.back();
		layout->maxX = TA_GLOB_TILE_CLIP.tile_x_num;
		layout->maxY = TA_GLOB_TILE_CLIP.tile_y_num;
		u32 at = TA_OL_BASE & 0x7fffff;
		for (int l = 0; l < Lists; l++)
		{
			const u32 code = (TA_ALLOC_CTRL >> (l * 4)) & 3;
			const u32 words = code == 0 ? 0 : 4 << code;
			layout->start[l] = at;
			layout->words[l] = words == 0 ? 8 : words;
			at += words * 4 * layout->count();
		}
		list = -1;
		have = 0;
		hdr = {};
		user = 0;
		stripLen = 1;
		volume = false;
		drop();
	}

	void data(const u32 *words)
	{
		if (cur == nullptr)
			return;
		memcpy(&buf[have], words, 32);
		have += 8;
		if (have == 8 && paramWords(buf[0]) == 16)
			return;
		have = 0;
		param(buf);
	}

private:
	enum Kind { Poly, Sprite, Modifier };
	struct Header
	{
		Kind kind = Poly;
		u32 isp = 0, tsp = 0, tcw = 0;
		bool valid = false, texture = false, uv16 = false, volume = false, shadow = false;
		u32 colour = 0, skip = 0;
		u32 words() const { return volume ? 5 : 3; }
		u32 vertexWords() const { return 3 + skip * (volume ? 2 : 1); }
	};

	int paramWords(u32 w) const
	{
		switch (w >> 29)
		{
		case 4:
			{
				const u32 l = (w >> 24) & 7;
				const bool mod = l == OpaqueMod || l == TransMod || list == OpaqueMod || list == TransMod;
				return ((w >> 4) & 3) == 2 && (w & 0x44) != 0 && !mod ? 16 : 8;
			}
		case 7:
			if (hdr.kind != Poly)
				return 16;
			return hdr.texture && (hdr.colour == 1 || hdr.volume) ? 16 : 8;
		default:
			return 8;
		}
	}

	void param(const u32 *p)
	{
		switch (p[0] >> 29)
		{
		case 0:
			list = -1;
			drop();
			break;
		case 1:
			drop();
			userRect = { (int)(p[4] & 0x3f), (int)(p[5] & 0xf), (int)(p[6] & 0x3f), (int)(p[7] & 0xf) };
			break;
		case 4:
		case 5:
			global(p);
			break;
		case 7:
			if (list >= 0 && hdr.valid)
			{
				if (hdr.kind == Poly)
					vertex(p);
				else if (hdr.kind == Sprite)
					sprite(p);
				else
					modifier(p);
			}
			break;
		default:
			break;
		}
	}

	void global(const u32 *p)
	{
		const u32 w = p[0];
		if (list < 0)
		{
			const int l = (w >> 24) & 7;
			if (l >= Lists)
				return;
			list = l;
			layout->tiles[l].assign(layout->count(), {});
		}
		if (w & (1 << 23))
		{
			static const int lengths[] = { 1, 2, 4, 6 };
			stripLen = lengths[(w >> 18) & 3];
			user = (w >> 16) & 3;
		}
		drop();
		hdr = {};
		hdr.valid = true;
		hdr.volume = (w & 0x40) != 0;
		if (w >> 29 != 5 && (list == OpaqueMod || list == TransMod))
		{
			hdr.kind = Modifier;
			hdr.isp = p[1];
			return;
		}
		hdr.kind = w >> 29 == 5 ? Sprite : Poly;
		hdr.texture = (w & 8) != 0;
		hdr.uv16 = (w & 1) != 0;
		hdr.shadow = (w & 0x80) != 0;
		hdr.colour = (w >> 4) & 3;
		const bool offset = hdr.texture && (w & 4) != 0;
		hdr.isp = (p[1] & ~(0xf << 22)) | (hdr.texture ? w & 0xf : w & 0xb) << 22;
		hdr.tsp = p[2];
		hdr.tcw = hdr.texture ? p[3] : 0;
		if (hdr.kind == Sprite)
			hdr.volume = false;
		else if (hdr.colour == 1 && hdr.volume)
			hdr.colour = 3;
		hdr.skip = !hdr.texture ? 1 : (hdr.uv16 ? 2 : 3) + offset;
	}

	void vertex(const u32 *p)
	{
		Vertex v;
		memcpy(&v.x, &p[1], 12);
		v.u = v.v = 0;
		if (hdr.texture)
			uv(v, p[4], p[5], hdr.uv16);
		strip.push_back(v);
		const int tris = (int)strip.size() - 2;
		if (p[0] & (1 << 28))
		{
			if (tris > 0)
				storeStrip(tris);
			drop();
		}
		else if (tris - stripDone == stripLen)
			storeStrip(tris);
	}

	static void uv(Vertex& v, u32 a, u32 b, bool half)
	{
		if (half) {
			b = a << 16;
			a &= 0xffff0000;
		}
		memcpy(&v.u, &a, 4);
		memcpy(&v.v, &b, 4);
	}

	Record& record(u32 vertices)
	{
		cur->records.emplace_back();
		Record& r = cur->records.back();
		r.addr = addr;
		r.isp = hdr.isp;
		r.tsp = hdr.tsp;
		r.tcw = hdr.tcw;
		r.form = hdr.skip | (u32)hdr.shadow << 3 | (u32)hdr.kind << 4;
		r.quad = false;
		r.tris = 1;
		r.size = (hdr.words() + vertices * hdr.vertexWords()) * 4;
		addr += r.size;
		return r;
	}

	// Stores the strip up to triangle tris in parts of stripLen triangles
	void storeStrip(int tris)
	{
		for (int start = stripDone; start < tris; start += stripLen)
		{
			const int n = std::min(stripLen, tris - start);
			Rect rects[6];
			u32 on = 0;
			Rect all { INT_MAX, INT_MAX, 0, 0 };
			for (int t = 0; t < n; t++)
				if (tileRect(&strip[start + t], 3, rects[t])) {
					on |= 1 << t;
					all = unite(all, rects[t]);
				}
			if (on == 0)
				continue;
			Record& r = record(n + 2);
			r.tris = n;
			std::copy_n(strip.begin() + start, n + 2, r.verts.begin());
			if (stripLen == 1 && (start & 1))
				std::swap(r.verts[0], r.verts[1]);
			if (oneTile(all) && ((on & (on - 1)) == 0 || valid(all.x0, all.y0)))
				r.isp |= Bypass;
			if (n == 1) {
				addArray(all);
				continue;
			}
			const u32 index = (u32)cur->records.size() - 1;
			for (int y = all.y0; y <= all.y1; y++)
				for (int x = all.x0; x <= all.x1; x++)
				{
					if (!valid(x, y))
						continue;
					u8 mask = 0;
					for (int t = 0; t < n; t++)
						if ((on >> t & 1) && x >= rects[t].x0 && x <= rects[t].x1 && y >= rects[t].y0 && y <= rects[t].y1)
							mask |= 1 << t;
					if (mask != 0)
						push(tile(x, y), { index, mask, 1 });
				}
		}
		stripDone = tris;
	}

	void sprite(const u32 *p)
	{
		Vertex v[4] {};
		for (int i = 0; i < 4; i++)
			memcpy(&v[i].x, &p[1 + 3 * i], i < 3 ? 12 : 8);
		// The chip works the last corner's depth out itself
		v[3].z = v[0].z + v[2].z - v[1].z;
		if (hdr.texture)
			for (int i = 0; i < 3; i++)
				uv(v[i], p[13 + i], 0, true);
		Rect rect;
		if (!tileRect(v, 4, rect))
			return;
		Record& r = record(4);
		r.quad = true;
		std::copy_n(v, 4, r.verts.begin());
		if (oneTile(rect))
			r.isp |= Bypass;
		addArray(rect);
	}

	void modifier(const u32 *p)
	{
		const bool last = hdr.volume;
		Vertex v[3] {};
		for (int i = 0; i < 3; i++)
			memcpy(&v[i].x, &p[1 + 3 * i], 12);
		Rect rect;
		const bool on = tileRect(v, 3, rect);
		if (!on && !last)
			return;
		Record& r = record(0);
		r.size = 48;
		addr = r.addr + r.size;
		std::copy_n(v, 3, r.verts.begin());
		if (on) {
			volumeRect = volume ? unite(volumeRect, rect) : rect;
			volume = true;
		}
		// The last triangle of a volume goes into every tile that one of them touches
		if (last) {
			if (volume)
				addArray(volumeRect);
			volume = false;
		}
		else
			addArray(rect);
	}

	// The newest record into each tile of the rectangle
	void addArray(const Rect& r)
	{
		const u32 index = (u32)cur->records.size() - 1;
		const Record& rec = cur->records.back();
		for (int y = r.y0; y <= r.y1; y++)
			for (int x = r.x0; x <= r.x1; x++)
			{
				if (!valid(x, y))
					continue;
				TileList& t = tile(x, y);
				if (t.used > 0)
				{
					Entry& e = t.entries.back();
					if (e.mask == 0 && e.count < 16 && e.record + e.count == index)
					{
						const Record& before = cur->records[index - 1];
						if (before.form == rec.form && before.addr + before.size == rec.addr) {
							e.count++;
							continue;
						}
					}
				}
				push(t, { index, 0, 1 });
			}
	}

	void push(TileList& t, const Entry& e)
	{
		// The last word of a block links to the next
		if (t.used == layout->words[list] - 1)
			t.used = 0;
		t.entries.push_back(e);
		t.used++;
	}

	TileList& tile(int x, int y) { return layout->tiles[list][y * (layout->maxX + 1) + x]; }

	bool valid(int x, int y) const
	{
		if (user < 2)
			return true;
		const bool inside = x >= userRect.x0 && x <= userRect.x1 && y >= userRect.y0 && y <= userRect.y1;
		return inside == (user == 2);
	}

	static int tileOf(float f)
	{
		if (std::isnan(f))
			return 0;
		return (int)std::floor(std::clamp(f, -1e9f, 1e9f)) >> 5;
	}

	bool tileRect(const Vertex *v, int n, Rect& r) const
	{
		r = { INT_MAX, INT_MAX, INT_MIN, INT_MIN };
		for (int i = 0; i < n; i++)
		{
			const int x = tileOf(v[i].x), y = tileOf(v[i].y);
			r = { std::min(r.x0, x), std::min(r.y0, y), std::max(r.x1, x), std::max(r.y1, y) };
		}
		if (r.x1 < 0 || r.y1 < 0 || r.x0 > layout->maxX || r.y0 > layout->maxY)
			return false;
		r = { std::max(r.x0, 0), std::max(r.y0, 0), std::min(r.x1, layout->maxX), std::min(r.y1, layout->maxY) };
		return true;
	}

	static Rect unite(const Rect& a, const Rect& b) {
		return { std::min(a.x0, b.x0), std::min(a.y0, b.y0), std::max(a.x1, b.x1), std::max(a.y1, b.y1) };
	}
	static bool oneTile(const Rect& r) { return r.x0 == r.x1 && r.y0 == r.y1; }

	void drop() {
		strip.clear();
		stripDone = 0;
	}

public:
	// ISP word: the parameters are used in one tile only and do not go through the TSP's cache
	static constexpr u32 Bypass = 1 << 21;

private:
	Store *cur = nullptr;
	Layout *layout = nullptr;
	u32 addr = 0;
	int list = -1;
	u32 buf[16];
	int have = 0;
	Header hdr;
	std::vector<Vertex> strip;
	int stripDone = 0;
	int stripLen = 1;
	int user = 0;
	Rect userRect {};
	bool volume = false;
	Rect volumeRect {};
};

static Binner binner;

void listInit(bool continuation) { binner.init(continuation); }
void data(const u32 *words) { binner.data(words); }
void reset() { binner.reset(); }

// ---------------------------------------------------------------- What a render's tiles cost. All times in SH4 clocks

constexpr double Fixed = 5137.0;
constexpr double TspOpaque = 2082.0;			// a tile's 1024 pixels
constexpr double IspTile = 185.9428;
constexpr double IspFetch = 33.3959;			// a primitive
constexpr double IspFetchFree = 201.5825;
constexpr double IspEntry = 1.122;
constexpr double IspEdge = 19.0953;				// a primitive that only touches the tile's edge
constexpr double IspRow = 1.9638;				// a row of the tile that a primitive reaches
constexpr double IspSpan = 3.1857;				// a span that shows, past a tile's 32
constexpr double IspPunchThrough = 4579.1778;
constexpr double IspModEntry = 13.1115;			// opaque modifier volumes
constexpr double IspModTri = 10.1431;
constexpr double IspModRow = 1.2029;
constexpr double IspSortMod = 34.1638;
constexpr double TspTransMod = 19.3656;
constexpr double TransBase = 19.7555;
constexpr double TransPass = 277.5634;			// each two layers that show, past the first two
constexpr double TransSlack = 3514.2055;
constexpr double TransPoly = 7.4673;
constexpr double TransRow = 0.4167;
constexpr double TransPixel = 1.9397;
constexpr double TransRun = 1.0185;
constexpr double SetUp[2] = { 78.0, 96.0 };		// a primitive that shows, without and with a texture
constexpr double RunCost[7] = { 6.6364, 3.9859, 1.3667, 0.8396, 0.0, 1.0451, 1.954 };	// a span of 1, 2, 3, 4-5, 6-8, 9-16, 17-31 pixels
constexpr double RunSlack = 116.205;
constexpr double MixedPair = 0.6174;
constexpr double Crowd = 3.7533;				// a span in a row of 32 primitives
constexpr double Group = 0.3255;
constexpr double GroupCrowd = 34.7522;
constexpr double PtLayers[4] = { 0.0, 2980.0, 5067.0, 5245.0 };
constexpr double PtMemory[4] = { 0.0, 2249.0, 3933.0, 4048.0 };
constexpr double Write16 = 1705.0;
constexpr double Write32 = 2711.0;
constexpr double MemTexEntry = 73.1;
constexpr double DisplaySlow = 0.371;
constexpr int IspBeforePt = 6450;
constexpr int IspBeforeBound = 4480;
constexpr double SuperSample[2] = { 5.1262, 13.2123 };
constexpr double Palette32 = 1.9463;
// Texture reads. Classes: 16 bits twiddled, 16 bits not twiddled, 8 bit palette, 4 bit palette, VQ; each point sampled and filtered
constexpr double TexRound[10] = { 3.0167, 3.1283, 2.3795, 0.3672, 3.2304, 1.8422, 1.2282, 2.4787, 3.4419, 2.0554 };
constexpr double TexRow = 17.3987;
constexpr double TexPrim = 29.1368;
constexpr double TexPort = 1.8987;
constexpr double TexMemory[5] = { 0.787, 0.858, 0.604, 0.994, 0.840 };
constexpr double TexMemoryFiltered = 0.827;
// The parameters on the framebuffer's memory chip
constexpr double BusIsp = 8.5605;
constexpr double BusShown[12] = { 8.0073, 0.0, 0.0, 2.365, 5.8687, 6.8977, 9.253, 6.2389, 7.4877, 0.0, 0.0, 0.0 };
constexpr double BusFree = 228.7189;
constexpr double BusOtherHalf = 0.6729;

constexpr u32 IspCache = 176;		// translucent primitives of a tile that the ISP keeps from pass to pass
constexpr u32 BackgroundKey = 0x0fffffff;

static double pow2(int n) { return std::ldexp(1.0, n); }
static int expo(double x) {
	u64 b;
	memcpy(&b, &x, 8);
	return (int)((b >> 52) & 0x7ff) - 1023;
}
// Rounding as the TSP's own unit does it
static double rz(double x)
{
	float f = (float)x;
	if (f != 0.f && std::abs((double)f) > std::abs(x)) {
		u32 b;
		memcpy(&b, &f, 4);
		b--;
		memcpy(&f, &b, 4);
	}
	return f;
}
static double floor24(double x)
{
	if (x == 0.0 || !std::isfinite(x))
		return x;
	const double s = pow2(23 - expo(x));
	return std::floor(x * s) / s;
}
static double t15(double x)
{
	float f = (float)x;
	u32 b;
	memcpy(&b, &f, 4);
	b &= ~0xffu;
	memcpy(&f, &b, 4);
	return f;
}

struct Plane
{
	double a = 0, b = 0, c = 0;
	double at(double x, double y) const { return a * x + b * y + c; }
};

struct PlaneSetup
{
	double e[3], dx[3], dy[3], inv;

	PlaneSetup(const Vertex *v)
	{
		const double x1 = v[0].x, y1 = v[0].y, x2 = v[1].x, y2 = v[1].y, x3 = v[2].x, y3 = v[2].y;
		e[0] = rz(rz(x2 * y3) - rz(x3 * y2));
		e[1] = rz(rz(x3 * y1) - rz(x1 * y3));
		e[2] = rz(rz(x1 * y2) - rz(x2 * y1));
		inv = rz(1.0 / rz(rz(e[0] + e[1]) + e[2]));
		dy[0] = rz(y2 - y3); dy[1] = rz(y3 - y1); dy[2] = rz(y1 - y2);
		dx[0] = rz(x3 - x2); dx[1] = rz(x1 - x3); dx[2] = rz(x2 - x1);
	}
	Plane plane(double f1, double f2, double f3, bool depth) const
	{
		const double a[3] = { floor24(f1), floor24(f2), floor24(f3) };
		auto sum = [](double p, double q, double s) { return rz(rz(p + q) + s); };
		const double c1 = rz(e[0] * a[0]), c2 = rz(e[1] * a[1]), c3 = rz(e[2] * a[2]);
		auto scale = [this](double v) { return t15(rz(v * inv)); };
		return { scale(sum(rz(dy[0] * a[0]), rz(dy[1] * a[1]), rz(dy[2] * a[2]))),
				 scale(sum(rz(dx[0] * a[0]), rz(dx[1] * a[1]), rz(dx[2] * a[2]))),
				 scale(depth ? sum(c1, c3, c2) : sum(c1, c2, c3)) };
	}
};

// The registers and settings a count goes by
struct Scene
{
	double half;			// where a pixel's centre is in it
	bool texelCentre, presort, twoVolumes;
	float cullValue;
	bool palette32;
	double write;
	int memClass;
	u32 stride;
};

// How a polygon reads its texture
struct Sampler
{
	u32 tsp, tcw, addr;
	u32 w, h;
	int cls;				// see TexRound
	int kind;				// 0: 16 bits a texel, 1: 8, 2: 4, 3: VQ
	u32 filter, maxLevel;
	bool mips, twiddled, superSample;
	Plane hz, hu, hv;
	double k = 0;

	int cost() const { return cls << 1 | (filter != 0); }

	static bool make(const Record& r, const Vertex *v, Sampler& s)
	{
		if (!(r.isp & (1 << 25)))
			return false;
		const u32 fmt = (r.tcw >> 27) & 7;
		const bool paletted = fmt == 5 || fmt == 6;
		const bool vq = (r.tcw & (1 << 30)) != 0;
		s.tsp = r.tsp;
		s.tcw = r.tcw;
		s.addr = (r.tcw & 0x1fffff) << 3;
		s.w = 8 << ((r.tsp >> 3) & 7);
		s.h = 8 << (r.tsp & 7);
		s.superSample = (r.tsp & (1 << 12)) != 0;
		// Small textures cost nothing that can be measured
		if (s.w * s.h <= 256 && !s.superSample)
			return false;
		s.twiddled = paletted || !(r.tcw & (1 << 26));
		s.mips = (r.tcw & (1u << 31)) != 0 && s.twiddled;
		s.cls = vq ? 4 : fmt == 5 ? 3 : fmt == 6 ? 2 : !s.twiddled ? 1 : 0;
		s.kind = vq ? 3 : fmt == 5 ? 2 : fmt == 6 ? 1 : 0;
		s.filter = (r.tsp >> 13) & 3;
		s.maxLevel = log2(s.w);

		const PlaneSetup p(v);
		s.hz = p.plane(v[0].z, v[1].z, v[2].z, true);
		s.hu = p.plane((double)v[0].u * v[0].z, (double)v[1].u * v[1].z, (double)v[2].u * v[2].z, false);
		s.hv = p.plane((double)v[0].v * v[0].z, (double)v[1].v * v[1].z, (double)v[2].v * v[2].z, false);
		if (s.mips)
		{
			double zc = s.hz.c, uc = s.hu.c, vc = s.hv.c;
			if (r.isp & (1 << 20)) {
				zc = s.hz.at(v[0].x, v[0].y);
				uc = s.hu.at(v[0].x, v[0].y);
				vc = s.hv.at(v[0].x, v[0].y);
			}
			auto len = [](double p, double q) {
				p = std::abs(p);
				q = std::abs(q);
				return std::max(p, q) + 1697.0 / 4096.0 * std::min(p, q);
			};
			const double x = len((s.hu.a * zc - s.hz.a * uc) * s.w, (s.hv.a * zc - s.hz.a * vc) * s.h);
			const double y = len((s.hu.b * zc - s.hz.b * uc) * s.w, (s.hv.b * zc - s.hz.b * vc) * s.h);
			const double k = std::max(x, y) * ((r.tsp >> 8) & 15) / 4.0;
			s.k = k > 0.0 && std::isfinite(k) ? k : 0.0;
		}
		return true;
	}

	static u32 log2(u32 n) {
		u32 l = 0;
		while (n >>= 1)
			l++;
		return l;
	}

	// The mipmap level read at a pixel, 0 the largest
	u32 level(double x, double y) const
	{
		const double z = hz.at(x, y);
		if (!(std::abs(z) > 1e-30) || !std::isfinite(z))
			return 0;
		u32 drop = 0;
		if (k > 0.0)
			drop = std::min(levelDrop(1.0 / std::abs(z)) + (filter == 3), maxLevel);
		return superSample && drop > 0 ? drop - 1 : drop;
	}

private:
	u32 levelDrop(double w) const
	{
		if (!(w > 0.0 && std::isfinite(w)))
			return 0;
		auto mantissa = [](double x) { return (u32)(x / pow2(expo(x) - 7)); };
		auto norm = [](u32 p, int& e) {
			if (p & 0x8000)
				return p >> 8;
			e--;
			return p >> 7;
		};
		const u32 mw = mantissa(w);
		int e = 2 * (expo(w) + 1);
		const u32 m = norm(mw * mw, e);
		e += expo(k) + 1;
		norm(m * mantissa(k), e);
		return e - 1 < 0 ? 0 : std::min<u32>(e - 1, maxLevel);
	}
};

// A triangle or quad as the count sees it
struct Shape
{
	Vertex v[4];
	int n;
	bool culled, textured;
	Sampler samp;
	u32 isp;

	u32 depthMode() const { return isp >> 29; }
	bool writesDepth() const { return !(isp & (1 << 26)); }
	bool bypass() const { return (isp & Binner::Bypass) != 0; }

	void make(const Record& r, int tri, const Scene& scene)
	{
		n = r.quad ? 4 : 3;
		isp = r.isp;
		for (int i = 0; i < n; i++)
			v[i] = r.verts[(r.quad ? 0 : tri) + i];
		if (tri & 1)
			std::swap(v[0], v[1]);
		const double area = ((double)v[1].x - v[0].x) * ((double)v[2].y - v[0].y) - ((double)v[2].x - v[0].x) * ((double)v[1].y - v[0].y);
		const bool small = !(std::abs(area) > scene.cullValue);
		const u32 mode = (isp >> 27) & 3;
		culled = area == 0.0 || (mode != 0 && small) || (mode == 2 && area < 0.0) || (mode == 3 && area > 0.0);
		textured = Sampler::make(r, v, samp);
	}
	void bounds(double& x0, double& y0, double& x1, double& y1) const
	{
		x0 = x1 = v[0].x;
		y0 = y1 = v[0].y;
		for (int i = 1; i < n; i++) {
			x0 = std::min<double>(x0, v[i].x);
			x1 = std::max<double>(x1, v[i].x);
			y0 = std::min<double>(y0, v[i].y);
			y1 = std::max<double>(y1, v[i].y);
		}
	}
	bool inside(double bx, double by) const
	{
		double x0, y0, x1, y1;
		bounds(x0, y0, x1, y1);
		return x1 > bx && x0 < bx + 32.0 && y1 > by && y0 < by + 32.0;
	}
	// The rows of the tile that its box reaches
	u32 rows(double bx, double by, double h) const
	{
		double x0, y0, x1, y1;
		bounds(x0, y0, x1, y1);
		const double r0 = std::max(std::ceil(y0 - by - h), 0.0), r1 = std::min(std::floor(y1 - by - h), 31.0);
		return x1 - bx > 0.0 && x0 - bx < 32.0 && r1 >= r0 ? (u32)(r1 - r0 + 1.0) : 0;
	}
};

// The pixels of a tile inside a triangle: each row's first and last column, and 1/w
struct Rows
{
	int r0 = 0, r1 = -1;
	int lo[32], hi[32];
	double za, zb, zd;

	double z(int c, int r) const { return za * c + zb * r + zd; }

	Rows(const Vertex& a, const Vertex& b, const Vertex& c, double bx, double by, double h)
	{
		const double x[3] = { a.x, b.x, c.x }, y[3] = { a.y, b.y, c.y }, zv[3] = { a.z, b.z, c.z };
		const double area = (x[1] - x[0]) * (y[2] - y[0]) - (x[2] - x[0]) * (y[1] - y[0]);
		if (area == 0.0 || !std::isfinite(area))
			return;
		const double xmin = std::min({ x[0], x[1], x[2] }) - bx - h, xmax = std::max({ x[0], x[1], x[2] }) - bx - h;
		const double ymin = std::min({ y[0], y[1], y[2] }) - by - h, ymax = std::max({ y[0], y[1], y[2] }) - by - h;
		if (xmax < 0.0 || ymax < 0.0 || xmin > 31.0 || ymin > 31.0)
			return;
		const int c0 = std::max(up(xmin), 0), c1 = std::min(down(xmax), 31);
		const int first = std::max(up(ymin), 0), last = std::min(down(ymax), 31);
		if (c1 < c0 || last < first)
			return;
		// The weights at (column, row): a c + b r + d, at least 0 inside
		const double inv = 1.0 / area;
		double w[3][3];
		for (int k = 0; k < 3; k++)
		{
			const int p = (k + 1) % 3, q = (k + 2) % 3;
			const double dx = (x[q] - x[p]) * inv, dy = (y[q] - y[p]) * inv;
			w[k][0] = -dy;
			w[k][1] = dx;
			w[k][2] = dx * (by + h - y[p]) - dy * (bx + h - x[p]);
		}
		za = w[0][0] * zv[0] + w[1][0] * zv[1] + w[2][0] * zv[2];
		zb = w[0][1] * zv[0] + w[1][1] * zv[1] + w[2][1] * zv[2];
		zd = w[0][2] * zv[0] + w[1][2] * zv[1] + w[2][2] * zv[2];
		r0 = first;
		r1 = last;
		for (int r = r0; r <= r1; r++)
		{
			int l = c0, u = c1;
			for (int k = 0; k < 3; k++)
			{
				const double base = w[k][1] * r + w[k][2];
				if (w[k][0] == 0.0) {
					if (base < 0.0)
						u = -2;
				}
				else {
					const double at = -base * (1.0 / w[k][0]);
					if (w[k][0] > 0.0)
						l = std::max(l, up(at));
					else
						u = std::min(u, down(at));
				}
			}
			auto in = [&](int c) {
				for (int k = 0; k < 3; k++)
					if (!(w[k][0] * c + w[k][1] * r + w[k][2] >= 0.0))
						return false;
				return true;
			};
			while (l <= u && !in(l))
				l++;
			while (u >= l && !in(u))
				u--;
			if (l <= u) {
				while (l > c0 && in(l - 1))
					l--;
				while (u < c1 && in(u + 1))
					u++;
			}
			lo[r] = l;
			hi[r] = u;
		}
	}

private:
	static double held(double x) { return std::isnan(x) ? 0.0 : std::clamp(x, -1.0, 32.0); }
	static int up(double x) { return (int)std::ceil(held(x)); }
	static int down(double x) { return (int)std::floor(held(x)); }
};

static bool depthPasses(u32 mode, double z, double old)
{
	switch (mode)
	{
	case 0: return false;
	case 1: return z < old;
	case 2: return z == old;
	case 3: return z <= old;
	case 4: return z > old;
	case 5: return z != old;
	case 6: return z >= old;
	default: return true;
	}
}

// An entry that shows in a tile
struct Shown
{
	u32 prims = 0, px = 0;
	u32 verts = 0;
	u32 key = 0;
	u32 mask = 0;				// which of its primitives show, the 16th on in one bit
	bool bypass = false, tex = false;
	u32 runs[7] {};
	float crowd = 0;
	int cost = 0;				// index in TexRound
	float reads[3] {};			// rounds of texture reads, changes of row, second words of a chip

	double spanWork(const double *run, double scale) const
	{
		double sum = 0;
		for (int i = 0; i < 7; i++)
			sum += runs[i] * (run[i] * scale);
		return sum + Crowd * crowd;
	}
	double texWork() const { return TexRound[cost] * reads[0] + TexRow * reads[1] + TexPort * reads[2]; }
};

// What the units have to do in a tile
struct TileWork
{
	double op = TspOpaque;		// the TSP's pixels, opaque
	double mem = 0;
	u32 ptLayers = 0;
	u32 transShown = 0;
	u32 transRows = 0;
	double transPx = 0;
	u32 opPrims = 0, opEntries = 0, opEdgePrims = 0, opRows = 0, opVerts = 0;
	u32 trPrims = 0, trRows = 0, trLaterRows = 0, trUncached = 0, trUncachedRows = 0;
	u32 modEntries[2] {}, modTris[2] {}, modRows = 0;
	u32 spans = 0, mix2 = 0, runs[7] {};
	u32 layers = 0;
	u32 texEntries = 0;
	double superSampled[2] {}, paletted[2] {};		// in cycles: opaque, translucent
	bool presort = false;
	std::vector<Shown> shownOp, shownTr;
};

static int runClass(u32 len)
{
	return len <= 1 ? 0 : len == 2 ? 1 : len == 3 ? 2 : len <= 5 ? 3 : len <= 8 ? 4 : len <= 16 ? 5 : 6;
}

static float crowding(u32 m)
{
	static const std::array<float, 33> table = []() {
		std::array<float, 33> t;
		for (int i = 0; i <= 32; i++)
			t[i] = std::pow(i / 32.f, 2.5f);
		return t;
	}();
	return table[std::min(m, 32u)];
}

// A run of one primitive's pixels in a row, for the texture reads
struct TexSpan
{
	u32 order;
	u16 entry;
	const Sampler *samp;
	u8 row, c0, c1;
};

// The TSP's texture cache. Video memory is four chips, 16 bits of a 64 bit word each; the last 64 words read from each are kept, from tile to tile.
// A VQ texture's codebook has a cache of its own.
class TexCache
{
public:
	TexCache() : held(Words) {
		clearRings();
	}
	void clear()
	{
		for (auto& kind : rings)
			for (Ring& r : kind)
				for (u32 w : r.words)
					if (w != ~0u)
						held[w] = 0;
		clearRings();
	}
	void quiet() { changed = 0; }
	bool hasAt(bool code, u32 a) const { return has(code, (a >> 1) & 3, (a >> 3) & (Words - 1)); }

	struct Taps
	{
		int n = 0;
		u8 chip[4];
		u32 word[4];
		void add(u32 a)
		{
			const u8 c = (a >> 1) & 3;
			const u32 w = (a >> 3) & (Words - 1);
			for (int i = 0; i < n; i++)
				if (chip[i] == c && word[i] == w)
					return;
			chip[n] = c;
			word[n++] = w;
		}
	};

	// The reads of a sample. counts: rounds, changes of row, words of a chip past its first. Returns whether anything was read
	bool fetch(const Taps& taps, bool code, u32 *counts)
	{
		Taps missing;
		u32 present = 0;
		int ofChip[4] {};
		int most = 1;
		for (int i = 0; i < taps.n; i++)
		{
			const int c = taps.chip[i];
			most = std::max(most, ++ofChip[c]);
			present |= 1 << c;
			if (!has(code, c, taps.word[i])) {
				missing.chip[missing.n] = c;
				missing.word[missing.n++] = taps.word[i];
			}
		}
		counts[2] += most - 1;
		if (missing.n == 0)
			return false;
		while (missing.n > 0)
		{
			u32 need[4] = { ~0u, ~0u, ~0u, ~0u };
			int left = 0;
			for (int i = 0; i < missing.n; i++)
			{
				const int c = missing.chip[i];
				if (need[c] == ~0u)
					need[c] = missing.word[i];
				else {
					missing.chip[left] = c;
					missing.word[left++] = missing.word[i];
				}
			}
			missing.n = left;
			u32 any = ~0u;
			for (int c = 3; c >= 0; c--)
				if (need[c] != ~0u)
					any = need[c];
			u32 now = 0;
			for (int c = 0; c < 4; c++)
			{
				const u32 w = need[c] != ~0u ? need[c] : need[c ^ 2] != ~0u || (present >> c & 1) ? need[c ^ 2] : any;
				if (w == ~0u)
					continue;
				put(code, c, w);
				if (row[code][c] != w >> 8) {
					row[code][c] = w >> 8;
					now |= 1 << c;
				}
			}
			counts[0]++;
			const bool withLast = changed != 0 && (changed & now) == 0;
			if (now != 0 && !withLast)
				counts[1]++;
			changed = withLast ? changed | now : now;
		}
		return true;
	}

private:
	static constexpr u32 Words = 1 << 20;
	struct Ring {
		u32 words[64];
		u32 next;
	};

	void clearRings()
	{
		for (auto& kind : rings)
			for (Ring& r : kind) {
				std::fill(std::begin(r.words), std::end(r.words), ~0u);
				r.next = 0;
			}
		for (auto& kind : row)
			std::fill(std::begin(kind), std::end(kind), ~0u);
		changed = 0;
	}
	bool has(bool code, int c, u32 w) const { return held[w] >> (code * 4 + c) & 1; }
	void put(bool code, int c, u32 w)
	{
		if (has(code, c, w))
			return;
		const u8 bit = 1 << (code * 4 + c);
		Ring& r = rings[code][c];
		const u32 old = r.words[r.next];
		r.words[r.next] = w;
		r.next = (r.next + 1) % 64;
		if (old != ~0u)
			held[old] &= ~bit;
		held[w] |= bit;
	}

	Ring rings[2][4];
	std::vector<u8> held;		// which of the rings hold a word: bit kind * 4 + chip
	u32 row[2][4];
	u32 changed;
};

// A texture's level: where its texels are
struct Level
{
	u32 lw, lh, side, base, addr;
	bool wide, twiddled, filtered;
	int kind;
	bool clampU, clampV, flipU, flipV;
	double halfU, halfV;

	Level(const Sampler& s, u32 drop, bool texelCentre)
	{
		lw = std::max(s.w >> drop, 1u);
		lh = std::max(s.h >> drop, 1u);
		const bool vq = s.kind == 3;
		const u32 iw = vq ? std::max(lw / 2, 1u) : lw, ih = vq ? std::max(lh / 2, 1u) : lh;
		const u32 l = s.maxLevel - std::min(drop, s.maxLevel);
		if (vq)
			base = 2048 + (s.mips && l > 0 ? 1 + ((1u << (2 * (l - 1))) - 1) / 3 : 0);
		else
			base = s.mips ? 3 + ((1u << (2 * l)) - 1) / 3 : 0;
		side = Sampler::log2(std::min(iw, ih));
		wide = iw > ih;
		twiddled = s.twiddled;
		kind = s.kind;
		addr = s.addr;
		filtered = s.filter != 0;
		clampU = (s.tsp & (1 << 16)) != 0;
		clampV = (s.tsp & (1 << 15)) != 0;
		flipU = (s.tsp & (1 << 18)) != 0;
		flipV = (s.tsp & (1 << 17)) != 0;
		const double h = texelCentre && filtered ? 0.5 : 0.0;
		halfU = h * lw / s.w;
		halfV = h * lh / s.h;
	}

	static u32 wrap(s64 c, u32 size, bool clamp, bool flip)
	{
		if (clamp)
			return (u32)std::clamp<s64>(c, 0, size - 1);
		const s64 m = c & (size - 1);
		return flip && (c >> Sampler::log2(size) & 1) ? (u32)(size - 1 - m) : (u32)m;
	}
	u32 u(s64 c) const { return wrap(c, lw, clampU, flipU); }
	u32 v(s64 c) const { return wrap(c, lh, clampV, flipV); }

	static u32 spread(u32 x)
	{
		x &= 0x3ff;
		x = (x | x << 8) & 0x00ff00ff;
		x = (x | x << 4) & 0x0f0f0f0f;
		x = (x | x << 2) & 0x33333333;
		return (x | x << 1) & 0x55555555;
	}
	u32 place(u32 x, u32 y) const
	{
		const u32 m = (1u << side) - 1;
		return ((wide ? x >> side : y >> side) << (2 * side)) + (spread(y & m) | spread(x & m) << 1);
	}
	// Where a texel is read; second: its codebook entry with VQ
	void texel(u32 x, u32 y, u32& first, u32& second) const
	{
		if (kind == 3)
		{
			u32 at, sub;
			if (twiddled) {
				at = place(x / 2, y / 2);
				sub = lw == 1 ? 0 : (x & 1) << 1 | (y & 1);
			}
			else {
				const u32 lin = y * lw + x;
				at = lin >> 2;
				sub = lin & 3;
			}
			first = addr + base + at;
			second = addr + (vram[first & VRAM_MASK] * 4 + sub) * 2;
			return;
		}
		const u32 t = base + (twiddled ? place(x, y) : y * lw + x);
		first = addr + (kind == 2 ? t / 2 : kind == 1 ? t : t * 2);
		second = ~0u;
	}
};

// The texture reads of spans in the order they are shaded. A translucent pixel takes two clocks, and its reads hold it up only past the second (slack)
static void countReads(const std::vector<TexSpan>& spans, TexCache& cache, bool texelCentre, double ox, double oy, float slack, std::vector<Shown>& shown)
{
	constexpr float Nominal[3] = { 2.2f, 17.f, 2.f };
	constexpr float SlackKept = 20.f;
	constexpr float RowAhead = 0.1f;
	float credit = 0, ahead = 0;
	for (const TexSpan& sp : spans)
	{
		const Sampler& s = *sp.samp;
		const double y = oy + sp.row;
		const double x0 = ox + sp.c0;
		const u32 top = s.mips ? s.level(ox + (sp.c0 + sp.c1) / 2.0, y) : 0;
		const u32 passes = s.mips && s.filter >= 2 && top < s.maxLevel ? 2 : 1;
		float *total = shown[sp.entry].reads;
		for (u32 drop = top; drop < top + passes; drop++)
		{
			const Level lv(s, drop, texelCentre);
			double z = s.hz.at(x0, y), u = s.hu.at(x0, y) * lv.lw, v = s.hv.at(x0, y) * lv.lh;
			bool any = false;
			s64 lastU = 0, lastV = 0;
			u32 lastPort = 0;
			u32 first[4], second[4];
			const int n = lv.filtered ? 4 : 1;
			for (int c = sp.c0; c <= sp.c1; c++, z += s.hz.a, u += s.hu.a * lv.lw, v += s.hv.a * lv.lh)
			{
				u32 d[3] {};
				credit = std::min(credit + slack, SlackKept);
				const double fu = u * (1.0 / z), fv = v * (1.0 / z);
				if (std::isfinite(fu) && std::isfinite(fv))
				{
					const s64 cu = (s64)std::floor(std::clamp(fu - lv.halfU, -1e15, 1e15)), cv = (s64)std::floor(std::clamp(fv - lv.halfV, -1e15, 1e15));
					if (any && cu == lastU && cv == lastV) {
						d[2] = lastPort;
						cache.quiet();
					}
					else
					{
						const u32 tu = lv.u(cu), tv = lv.v(cv);
						lv.texel(tu, tv, first[0], second[0]);
						if (lv.filtered)
						{
							const u32 tu1 = lv.u(cu + 1), tv1 = lv.v(cv + 1);
							lv.texel(tu1, tv, first[1], second[1]);
							lv.texel(tu, tv1, first[2], second[2]);
							lv.texel(tu1, tv1, first[3], second[3]);
						}
						any = true;
						lastU = cu;
						lastV = cv;
						bool all = lv.twiddled;
						for (int i = 0; i < n && all; i++)
							all = cache.hasAt(false, first[i]) && (second[i] == ~0u || cache.hasAt(true, second[i]));
						if (all) {
							cache.quiet();
							lastPort = 0;
							ahead = std::min(ahead + RowAhead, 1.f);
							continue;
						}
						TexCache::Taps a, b;
						for (int i = 0; i < n; i++) {
							a.add(first[i]);
							if (second[i] != ~0u)
								b.add(second[i]);
						}
						const bool ra = cache.fetch(a, false, d);
						const bool rb = b.n > 0 && cache.fetch(b, true, d);
						if (!ra && !rb)
							cache.quiet();
						lastPort = d[2];
					}
				}
				if (d[0] != 0 || d[1] != 0 || d[2] != 0)
				{
					float f[3] = { (float)d[0], (float)d[1], (float)d[2] };
					if (d[1] > 0)
						f[1] -= ahead;
					if (slack > 0)
					{
						const float m = Nominal[0] * f[0] + Nominal[1] * f[1] + Nominal[2] * f[2];
						const float hidden = std::min(m, credit);
						credit -= hidden;
						for (float& x : f)
							x *= 1.f - hidden / std::max(m, 1e-6f);
					}
					for (int i = 0; i < 3; i++)
						total[i] += f[i];
				}
				ahead = d[0] > 0 ? 0.f : std::min(ahead + RowAhead, 1.f);
			}
		}
	}
}

struct Region
{
	int x, y;
	bool presort;
	u32 lists[Lists];		// ~0: none
};

// An entry of a tile's list: a strip's triangles, or one primitive of an array
struct Item
{
	u32 key;
	const Record *record;
	const Shape *shapes[6];
	int n;
};

// Counts a run of tiles, one after the other
class Counter
{
public:
	Counter(const Scene& scene) : scene(scene) {}

	void begin(const Shape& background) {
		this->background = &background;
		cache.clear();
		shapes.clear();
		index.clear();
	}

	TileWork tile(const Region& reg)
	{
		TileWork w;
		const double h = scene.half;
		const double bx = reg.x * 32.0, by = reg.y * 32.0;
		w.mem = scene.write;
		w.presort = scene.presort || reg.presort;
		spans.clear();
		trSpans.clear();

		for (int k = 0; k < 2; k++)
			for (const Item& e : items(reg.lists[k == 0 ? OpaqueMod : TransMod]))
			{
				w.modEntries[k]++;
				w.modTris[k]++;
				w.modRows += e.shapes[0]->rows(bx, by, h);
			}

		std::fill(std::begin(zb), std::end(zb), (double)background->v[0].z);
		memset(owner, 0, sizeof(owner));
		prims.assign(1, { 0, nullptr });
		entries.assign(1, { BackgroundKey, false, 0, background->textured, background->textured ? background->samp.cost() : 0, 3 });
		double ptCover = 0;

		for (int l : { Opaque, PunchThrough })
			for (const Item& e : items(reg.lists[l]))
			{
				const Shape& first = *e.shapes[0];
				const u32 verts = first.n == 4 ? 4 : e.n + 2;
				const u16 me = (u16)entries.size();
				const u32 firstPrim = (u32)prims.size();
				entries.push_back({ e.key, first.bypass(), firstPrim, first.textured, first.textured ? first.samp.cost() : 0, verts });
				if (reaches(e, bx, by)) {
					w.opEntries++;
					w.opPrims += e.n;
					w.opVerts += verts;
				}
				else
					w.opEdgePrims += e.n;
				u32 covered = 0;
				for (int t = 0; t < e.n; t++)
				{
					const Shape& p = *e.shapes[t];
					const u32 tag = (u32)prims.size();
					prims.push_back({ me, l != PunchThrough && p.textured ? &p.samp : nullptr });
					if (p.culled)
						continue;
					w.opRows += p.rows(bx, by, h);
					const u32 mode = p.depthMode();
					const bool write = p.writesDepth();
					for (int k = 0; k < p.n - 2; k++)
					{
						const Rows rows(p.v[0], p.v[k + 1], p.v[k + 2], bx, by, h);
						for (int r = rows.r0; r <= rows.r1; r++)
							for (int c = rows.lo[r]; c <= rows.hi[r]; c++)
							{
								const double z = rows.z(c, r);
								if (!depthPasses(mode, z, zb[r * 32 + c]))
									continue;
								if (write)
									zb[r * 32 + c] = z;
								covered += owner[r][c] < firstPrim;
								owner[r][c] = tag;
							}
					}
				}
				if (l == PunchThrough) {
					w.ptLayers++;
					ptCover = std::max(ptCover, std::min(covered, 1024u) / 1024.0);
				}
			}

		u8 layers[1024] {};
		u32 rowSpans[32] {};
		u32 seen = 0;
		trRows.clear();
		for (const Item& e : items(reg.lists[Trans]))
			translucent(e, w, bx, by, layers, rowSpans, seen);
		for (u8 n : layers)
			w.layers = std::max<u32>(w.layers, n);
		opaque(w);
		// A translucent span's row is as crowded as one layer of it
		const u32 deep = std::max(w.layers, 1u);
		for (const auto& [entry, rows] : trRows)
			for (int r = 0; r < 32; r++)
				if (rows >> r & 1) {
					w.shownTr[entry].crowd += crowding((rowSpans[r] + deep - 1) / deep + 1);
					w.spans++;
				}
		w.op += PtLayers[std::min(w.ptLayers, 3u)] * ptCover;
		w.mem += PtMemory[std::min(w.ptLayers, 3u)] * ptCover;

		countReads(spans, cache, scene.texelCentre, bx + h, by + h, 0.f, w.shownOp);
		countReads(trSpans, cache, scene.texelCentre, bx + h, by + h, 2.f, w.shownTr);
		return w;
	}

private:
	struct Prim { u16 entry; const Sampler *samp; };
	struct OpEntry { u32 key; bool bypass; u32 firstPrim; bool tex; int cost; u32 verts; };

	static bool reaches(const Item& e, double bx, double by)
	{
		for (int t = 0; t < e.n; t++)
			if (e.shapes[t]->inside(bx, by))
				return true;
		return false;
	}

	const std::vector<Item>& items(u32 pointer)
	{
		list.clear();
		if (pointer == ~0u)
			return list;
		for (auto s = binner.stores.rbegin(); s != binner.stores.rend(); ++s)
			for (auto lay = (*s)->layouts.rbegin(); lay != (*s)->layouts.rend(); ++lay)
				if (const TileList *t = lay->find(pointer))
				{
					for (const Entry& e : t->entries)
					{
						if (e.mask == 0)
						{
							for (u32 i = 0; i < e.count; i++) {
								const Record& r = (*s)->records[e.record + i];
								list.push_back({ r.addr, &r, { shape(r, 0) }, 1 });
							}
							continue;
						}
						const Record& r = (*s)->records[e.record];
						Item item { r.addr, &r, {}, 0 };
						for (int k = 0; k < r.tris; k++)
							if (e.mask >> k & 1)
								item.shapes[item.n++] = shape(r, k);
						list.push_back(item);
					}
					return list;
				}
		return list;
	}

	const Shape *shape(const Record& r, int tri)
	{
		auto& at = index[(uintptr_t)&r * 8 + tri];
		if (at == nullptr) {
			shapes.emplace_back();
			shapes.back().make(r, tri, scene);
			at = &shapes.back();
		}
		return at;
	}

	void extra(TileWork& w, const Sampler& s, double px, bool trans)
	{
		if (s.superSample)
			w.superSampled[trans] += SuperSample[s.filter != 0] * px;
		if (scene.palette32 && (s.cls == 2 || s.cls == 3))
			w.paletted[trans] += Palette32 * px;
	}

	void translucent(const Item& e, TileWork& w, double bx, double by, u8 *layers, u32 *rowSpans, u32& seen)
	{
		const double h = scene.half;
		const bool in = reaches(e, bx, by);
		u32 vis[32] {};
		Shown s;
		const size_t rowsFrom = trRows.size();
		for (int t = 0; t < e.n; t++)
		{
			const Shape& p = *e.shapes[t];
			u32 span[32] {};
			u32 spanRows = 0;
			for (int k = 0; !p.culled && k < p.n - 2; k++)
			{
				const Rows rows(p.v[0], p.v[k + 1], p.v[k + 2], bx, by, h);
				for (int r = rows.r0; r <= rows.r1; r++)
					for (int c = rows.lo[r]; c <= rows.hi[r]; c++)
					{
						const double z = rows.z(c, r);
						if (!depthPasses(p.depthMode(), z, zb[r * 32 + c]))
							continue;
						// Sorted by the program, one that writes its depth hides what comes behind it
						if (w.presort && p.writesDepth())
							zb[r * 32 + c] = z;
						if (vis[r] >> c & 1)
							continue;
						vis[r] |= 1u << c;
						span[r]++;
						spanRows |= 1u << r;
					}
			}
			if (spanRows != 0) {
				s.prims++;
				s.mask |= 1 << std::min(t, 15);
			}
			if (in)
			{
				const u32 rows = p.culled ? 0 : p.rows(bx, by, h);
				w.trPrims++;
				w.trRows += rows;
				if (seen >= IspCache) {
					w.trUncached++;
					w.trUncachedRows += rows;
				}
				else if (spanRows != 0)
					w.trLaterRows += rows;
				seen++;
			}
			trRows.emplace_back(0, spanRows);
			for (int r = 0; r < 32; r++)
				if (spanRows >> r & 1) {
					s.runs[runClass(span[r])]++;
					rowSpans[r]++;
				}
		}
		const u16 entry = (u16)w.shownTr.size();
		const Shape& first = *e.shapes[0];
		for (int r = 0; r < 32; r++)
		{
			if (vis[r] == 0)
				continue;
			w.transRows++;
			for (int c = 0; c < 32; c++)
			{
				if (!(vis[r] >> c & 1))
					continue;
				const int c0 = c;
				for (; c < 32 && (vis[r] >> c & 1); c++) {
					layers[r * 32 + c] = std::min(layers[r * 32 + c] + 1, 255);
					s.px++;
				}
				if (first.textured)
					trSpans.push_back({ entry, entry, &first.samp, (u8)r, (u8)c0, (u8)(c - 1) });
			}
		}
		if (s.px == 0) {
			trRows.resize(rowsFrom);
			return;
		}
		for (size_t i = rowsFrom; i < trRows.size(); i++)
			trRows[i].first = entry;
		w.transShown++;
		w.transPx += s.px;
		s.verts = first.n == 4 ? 4 : e.n + 2;
		s.key = e.key;
		s.bypass = first.bypass();
		s.tex = first.textured;
		if (first.textured) {
			s.cost = first.samp.cost();
			w.texEntries++;
			extra(w, first.samp, s.px, true);
		}
		w.shownTr.push_back(s);
	}

	// The opaque surfaces: which show and their spans
	void opaque(TileWork& w)
	{
		if (prims.size() == 1)
		{
			Shown s;
			s.prims = 1;
			s.px = 1024;
			s.verts = 3;
			s.key = BackgroundKey;
			s.mask = 1;
			s.tex = background->textured;
			s.cost = entries[0].cost;
			w.shownOp.push_back(s);
			w.spans += 32;
			if (background->textured) {
				for (int r = 0; r < 32; r++)
					spans.push_back({ 0, 0, &background->samp, (u8)r, 0, 31 });
				w.texEntries++;
				extra(w, background->samp, 1024, false);
			}
			return;
		}
		px.assign(prims.size(), 0);
		order.clear();
		of.assign(entries.size(), {});
		for (int r = 0; r < 32; r++)
		{
			u8 starts[33];
			int runs = 0;
			u32 bgRuns = 0;
			for (int c = 0; c < 32; c++)
			{
				const u32 o = owner[r][c];
				if (px[o]++ == 0)
					order.push_back(o);
				if (c == 0 || owner[r][c - 1] != o) {
					starts[runs++] = c;
					bgRuns += o == 0;
					w.mix2 += c & 1;
				}
			}
			starts[runs] = 32;
			w.spans += runs;
			const float crowd = crowding(std::min<u32>(runs - (bgRuns > 0 ? bgRuns - 1 : 0), 32));
			for (int k = 0; k < runs; k++)
			{
				const u32 o = owner[r][starts[k]];
				const Sampler *samp = o == 0 ? (background->textured ? &background->samp : nullptr) : prims[o].samp;
				if (samp != nullptr)
					spans.push_back({ o, 0, samp, (u8)r, starts[k], (u8)(starts[k + 1] - 1) });
				if (runs == 1)
					continue;
				const int cls = runClass(starts[k + 1] - starts[k]);
				w.runs[cls]++;
				Shown& e = of[prims[o].entry];
				e.runs[cls]++;
				e.crowd += crowd;
			}
		}
		for (u32 o : order)
		{
			Shown& e = of[prims[o].entry];
			e.prims++;
			e.px += px[o];
			e.mask |= 1 << std::min(o - entries[prims[o].entry].firstPrim, 15u);
		}
		rank.assign(prims.size(), 0);
		place.assign(entries.size(), 0);
		for (size_t i = 0; i < order.size(); i++)
		{
			rank[order[i]] = (u32)i;
			const u16 n = prims[order[i]].entry;
			Shown& s = of[n];
			if (s.prims == 0)
				continue;
			const OpEntry& e = entries[n];
			s.verts = e.verts;
			s.key = e.key;
			s.bypass = e.bypass;
			s.tex = e.tex;
			s.cost = e.cost;
			place[n] = (u16)w.shownOp.size();
			w.shownOp.push_back(s);
			const Sampler *samp = n == 0 ? (background->textured ? &background->samp : nullptr) : prims[order[i]].samp;
			if (samp != nullptr) {
				w.texEntries++;
				extra(w, *samp, s.px, false);
			}
			s.prims = 0;
		}
		for (TexSpan& sp : spans) {
			const u32 o = sp.order;
			sp.entry = place[prims[o].entry];
			sp.order = (u32)sp.entry << 16 | rank[o];
		}
		std::stable_sort(spans.begin(), spans.end(), [](const TexSpan& a, const TexSpan& b) { return a.order < b.order; });
	}

	const Scene& scene;
	const Shape *background = nullptr;
	TexCache cache;
	std::deque<Shape> shapes;
	std::unordered_map<uintptr_t, const Shape *> index;
	std::vector<Item> list;
	std::vector<Prim> prims;
	std::vector<OpEntry> entries;
	std::vector<Shown> of;
	std::vector<u32> px, order, rank;
	std::vector<u16> place;
	std::vector<std::pair<u32, u32>> trRows;
	std::vector<TexSpan> spans, trSpans;
	double zb[1024];
	u32 owner[32][32];
};

// The TSP keeps the parameters of the last 16 primitives it set up
class ParamCache
{
public:
	bool touch(u32 key)
	{
		int i = 0;
		while (i < n && keys[i] != key)
			i++;
		const bool hit = i < n;
		if (!hit && n < 16)
			n++;
		for (int k = std::min(i, n - 1); k > 0; k--)
			keys[k] = keys[k - 1];
		keys[0] = key;
		return hit;
	}
private:
	u32 keys[16];
	int n = 0;
};

struct Pass
{
	const std::vector<Shown> *shown;
	double work;
	double runScale;
};

// The time of a tile's passes in the TSP: primitives are set up ahead of the pixels, by 16 at most, 8 where they bypass the cache
static double tspTime(const Pass (&passes)[2], ParamCache& cache)
{
	u32 prims = 0;
	double loose = 0, rate[2];
	for (int i = 0; i < 2; i++)
	{
		u32 n = 0;
		double px = 0;
		for (const Shown& e : *passes[i].shown) {
			n += e.prims;
			px += e.px;
		}
		rate[i] = passes[i].work / std::max(px, 1.0);
		if (n == 0)
			loose += passes[i].work;
		prims += n;
	}
	if (prims == 0)
		return loose;
	double started[16] {}, ready = 0, end = 0, ends[2];
	u32 setups = 0;
	const ParamCache before = cache;
	// The second round has the pipeline as full as a tile before it leaves it
	for (int round = 0; round < 2; round++)
	{
		cache = before;
		for (int i = 0; i < 2; i++)
			for (const Shown& e : *passes[i].shown)
			{
				double group = 0;
				if (e.key != BackgroundKey)
				{
					group = Group;
					if (e.crowd != 0) {
						u32 spans = 0;
						for (u32 k : e.runs)
							spans += k;
						group += GroupCrowd * e.crowd / std::max(spans, 1u);
					}
				}
				const double work = (rate[i] * e.px + e.spanWork(RunCost, passes[i].runScale) + e.texWork()) / std::max(e.prims, 1u) + group;
				const double reads = e.reads[0] >= 0.5f ? TexPrim : 0.0;
				u32 bits = 0;
				for (u32 m = e.mask; m != 0; m &= m - 1)
					bits++;
				u32 mask = e.mask;
				for (u32 k = 0; k < e.prims; k++)
				{
					u32 at = std::min(k, 15u);
					if (bits == e.prims) {
						at = 0;
						while (!(mask >> at & 1))
							at++;
						mask &= mask - 1;
					}
					double start = end;
					if (e.bypass || !cache.touch(e.key * 16 + at))
					{
						const u32 ahead = e.bypass ? 8 : 16;
						const double gate = setups >= ahead ? started[(setups - ahead) % 16] : 0.0;
						ready = std::max(ready, gate) + SetUp[e.tex];
						start = std::max(ready, end);
						started[setups % 16] = start;
						setups++;
						start += reads;
					}
					end = start + work;
				}
			}
		end += loose;
		ends[round] = end;
	}
	return ends[1] - ends[0];
}

struct TileTime { double isp, tsp, mem; u32 trans, pt; };

static TileTime price(const TileWork& w, int memClass, ParamCache& cache)
{
	TileTime t {};
	t.trans = w.transShown;
	t.pt = w.ptLayers;
	t.mem = w.mem + MemTexEntry * w.texEntries;
	const double fetch = IspFetch * w.opPrims + IspEntry * w.opEntries + IspEdge * w.opEdgePrims - IspFetchFree;
	t.isp = IspTile + std::max(fetch, IspRow * w.opRows) + IspSpan * (w.spans > 32 ? w.spans - 32 : 0);
	const double passes = w.presort ? 1.0 : std::max(std::ceil(w.layers / 2.0), 1.0);
	double waits = 0;
	if (w.trPrims > 0)
	{
		const double first = std::max(IspFetch * w.trPrims, IspRow * w.trRows);
		const double later = TransPass + IspRow * w.trLaterRows + std::max(IspFetch * w.trUncached, IspRow * w.trUncachedRows);
		t.isp += TransBase + first + (passes - 1.0) * later;
		waits = (passes - 1.0) * std::max(later - TransSlack, 0.0);
	}
	t.isp += IspModEntry * w.modEntries[0] + IspModTri * w.modTris[0] + IspModRow * w.modRows + IspSortMod * w.modEntries[1] * passes;
	if (w.ptLayers > 0)
		t.isp += IspPunchThrough;

	double bus = 0;
	if (memClass > 0)
	{
		static const u32 edges[] = { 2, 4, 8, 12, 16, 24, 32, 48, 64, 96, 128 };
		bus = BusIsp * w.opVerts - BusFree;
		for (const Shown& e : w.shownOp) {
			int bin = 0;
			for (u32 edge : edges)
				bin += e.px / std::max(e.prims, 1u) >= edge;
			bus += e.verts * BusShown[bin];
		}
		bus = std::max(bus, 0.0) * (memClass == 1 ? BusOtherHalf : 1.0);
	}
	double runs = 0;
	for (int i = 0; i < 7; i++)
		runs += w.runs[i] * RunCost[i];
	const Pass pass[2] = {
		{ &w.shownOp, w.op + MixedPair * w.mix2 + bus + w.superSampled[0] + w.paletted[0], runs > 0 ? std::max(runs - RunSlack, 0.0) / runs : 0.0 },
		{ &w.shownTr, TransPoly * w.transShown + TransRow * w.transRows + TransPixel * w.transPx + TspTransMod * w.modEntries[1] + w.superSampled[1] + w.paletted[1], TransRun },
	};
	for (const auto *shown : { &w.shownOp, &w.shownTr })
		for (const Shown& e : *shown)
			t.mem += (e.cost & 1 ? TexMemoryFiltered : TexMemory[e.cost >> 1]) * e.texWork();
	t.tsp = tspTime(pass, cache) + waits;
	return t;
}

static std::vector<Region> readRegions()
{
	std::vector<Region> regions;
	const bool type2 = (FPU_PARAM_CFG >> 21) & 1;
	u32 addr = REGION_BASE & 0x7ffffc;
	for (int i = 0; i < 4096; i++, addr += type2 ? 24 : 20)
	{
		const u32 ctrl = pvr_read32p<u32>(addr);
		Region r { (int)(ctrl >> 2 & 0x3f), (int)(ctrl >> 8 & 0x3f), (ctrl >> 29 & 1) != 0, { ~0u, ~0u, ~0u, ~0u, ~0u } };
		bool some = !(ctrl >> 28 & 1);
		for (int l = 0; l < (type2 ? 5 : 4); l++)
		{
			const u32 p = pvr_read32p<u32>(addr + 4 + l * 4);
			if (!(p >> 31)) {
				r.lists[l] = p & 0x7ffffc;
				some = true;
			}
		}
		// KallistiOS's first region has nothing in it and writes nothing
		if (some)
			regions.push_back(r);
		if (ctrl >> 31)
			break;
	}
	return regions;
}

static void readBackground(Record& r, const Scene& scene)
{
	const u32 tag = ISP_BACKGND_T.full;
	const u32 addr = (PARAM_BASE & 0xf00000) + (tag >> 3 & 0x1fffff) * 4;
	const u32 skip = tag >> 24 & 7;
	const bool two = (tag >> 27 & 1) && scene.twoVolumes;
	r = {};
	r.tris = 1;
	r.isp = pvr_read32p<u32>(addr);
	r.tsp = pvr_read32p<u32>(addr + 4);
	r.tcw = pvr_read32p<u32>(addr + 8);
	const u32 depth = ISP_BACKGND_D.i & ~0xf;
	for (int i = 0; i < 3; i++)
	{
		u32 a = addr + (two ? 20 : 12) + i * (3 + skip * (two ? 2 : 1)) * 4;
		Vertex& v = r.verts[i];
		v.x = pvr_read32p<f32>(a);
		v.y = pvr_read32p<f32>(a + 4);
		memcpy(&v.z, &depth, 4);
		u32 u = pvr_read32p<u32>(a + 12), t = pvr_read32p<u32>(a + 16);
		if (r.isp >> 22 & 1) {
			t = u << 16;
			u &= 0xffff0000;
		}
		memcpy(&v.u, &u, 4);
		memcpy(&v.v, &t, 4);
	}
}

Done count(const std::function<bool(double)>& reading, double rate)
{
	Scene scene;
	scene.half = (HALF_OFFSET & 1) ? 0.5 : 0.0;
	scene.texelCentre = (HALF_OFFSET & 4) != 0;
	scene.presort = (ISP_FEED_CFG & 1) != 0;
	scene.twoVolumes = !(FPU_SHAD_SCALE.full & 0x100);
	scene.cullValue = std::abs((float)FPU_CULL_VAL);
	scene.palette32 = (PAL_RAM_CTRL & 3) == 3;
	scene.write = (FB_W_CTRL.full & 7) <= 3 ? Write16 : Write32;
	const u32 params = PARAM_BASE & 0x7fffff, fb = FB_W_SOF1 & 0x7fffff;
	scene.memClass = params >> 22 != fb >> 22 ? 0 : params >> 21 != fb >> 21 ? 1 : 2;

	const std::vector<Region> regions = readRegions();
	Record bgRecord;
	readBackground(bgRecord, scene);
	Shape background;
	background.make(bgRecord, 0, scene);

	// The tiles in runs of 16: each begins with an empty texture cache, so how many threads there are changes nothing
	constexpr size_t Run = 16;
	const size_t runs = (regions.size() + Run - 1) / Run;
	std::vector<TileWork> work(regions.size());
	std::atomic<size_t> next { 0 };
	auto worker = [&]() {
		Counter counter(scene);
		for (size_t i = next++; i < runs; i = next++) {
			counter.begin(background);
			for (size_t k = i * Run; k < std::min((i + 1) * Run, regions.size()); k++)
				work[k] = counter.tile(regions[k]);
		}
	};
	static const size_t cores = std::clamp<size_t>(std::thread::hardware_concurrency(), 1, 8);
	std::vector<std::future<void>> others;
	for (size_t i = 1; i < std::min(cores, runs); i++)
		others.push_back(std::async(std::launch::async, worker));
	worker();
	for (auto& f : others)
		f.get();

	// While the display reads the framebuffer the memory is slower
	const double line = ((FB_R_SIZE.full & 0x3ff) + 1) * 4;
	const double slow = 1.0 + DisplaySlow * (0.5 + 0.5 * std::min(line / 1280.0, 1.0));
	ParamCache cache;
	std::vector<double> ends;
	ends.reserve(work.size());
	double now = Fixed;
	bool ispLast = false;
	TileTime t {};
	for (const TileWork& w : work)
	{
		t = price(w, scene.memClass, cache);
		const bool on = reading(now);
		const double off = std::max({ t.isp, t.tsp, t.mem });
		double time = off;
		if (on) {
			time = std::max({ t.isp, t.tsp, t.mem * slow });
			if (rate != 1.0)
				time = off / std::max(1.0 - (1.0 - off / time) * rate, 0.05);
		}
		ispLast = t.isp >= std::max({ t.isp, t.tsp, t.mem * (on ? slow : 1.0) });
		now += time;
		ends.push_back(now);
	}
	double isp = now;
	if (ispLast)
		isp -= IspBeforeBound;
	else if (t.pt > 0)
		isp -= IspBeforePt;
	else if (!ends.empty())
	{
		// The ISP is done when the TSP has some 15 tiles left, fewer with translucent passes
		const double k = std::max(ends.size() - std::max(15.4 / (1.0 + t.trans) - 0.7, 0.0), 0.0);
		auto at = [&](size_t i) { return i < 1 ? Fixed : ends[std::min(i, ends.size()) - 1]; };
		const size_t whole = (size_t)k;
		isp = at(whole) + (at(whole + 1) - at(whole)) * (k - whole);
	}
	Done done;
	done.all = (int)std::min(now, (double)SH4_MAIN_CLOCK / 2);
	done.isp = std::clamp((int)std::min(isp, (double)SH4_MAIN_CLOCK / 2), 1, done.all);
	done.tiles = (int)regions.size();
	return done;
}

}
