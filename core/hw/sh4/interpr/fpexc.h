// FPU exceptions, with console timing only.
// SH7750 hardware manual 6.3.2 and 6.5: an FPU operation first clears FPSCR's cause field; a source that occurs sets its cause bit and its flag bit. Where its enable bit is
// set the instruction traps (EXPEVT H'120) and leaves its destination alone. For overflow, underflow and inexact the trap comes with the possibility of the source, not only
// with the source itself. A denormalized operand with DN = 0 is an FPU error, which has no enable bit.
// Which instructions trap on the possibility, which take the FPU error and what wins over it are a console's answers (accucast, docs/sh4-core.md "FPU exceptions" and
// hil/hw/exc_suite). Not measured there: double precision, and FIPR, FTRV and the conversions under the enable bits.
#pragma once
#include "types.h"
#include "hw/sh4/sh4_if.h"
#include <cfenv>
#include <cmath>
#include <cstring>
#include <limits>
#if defined(__x86_64__) || defined(_M_X64)
#include <xmmintrin.h>
#endif

namespace fpexc
{
enum { I = 1, U = 2, O = 4, Z = 8, V = 16, E = 32 };

// (the SH4's signalling NaNs have the bit set that quiet ones have elsewhere)
static inline bool snan(float x) { u32 b; memcpy(&b, &x, 4); return std::isnan(x) && (b & 0x00400000) != 0; }
static inline bool snan(double x) { u64 b; memcpy(&b, &x, 8); return std::isnan(x) && (b & 0x0008000000000000ull) != 0; }
template<typename T> static inline bool denormal(T x) { return std::fpclassify(x) == FP_SUBNORMAL; }
// With DN = 1 a denormalized operand counts as zero
template<typename T> static inline T operand(T x, bool dn) { return dn && denormal(x) ? std::copysign((T)0, x) : x; }
template<typename T> static inline bool tiny(T r) { return std::fabs(r) < std::numeric_limits<T>::min(); }

enum Kind { Add, Sub, Mul, Div, Sqrt };

// The host carries the operation out once more, rounding as the SH4 would, and tells whether it was inexact or overflowed
class HostOperation
{
public:
	explicit HostOperation(bool towardZero)
	{
#if defined(__x86_64__) || defined(_M_X64)
		// (the SSE control and status register alone: no call into the C library. Flush to zero and denormals as zero are off, so that a
		// result in the denormalized range is seen as one)
		saved = _mm_getcsr();
		_mm_setcsr((saved & ~0xe07fu) | (towardZero ? 0x6000u : 0));
#else
		mode = fegetround();
		fesetround(towardZero ? FE_TOWARDZERO : FE_TONEAREST);
		feclearexcept(FE_ALL_EXCEPT);
#endif
	}
	// FE_INEXACT, FE_OVERFLOW; the host's own state is put back
	int done()
	{
#if defined(__x86_64__) || defined(_M_X64)
		const unsigned now = _mm_getcsr();
		_mm_setcsr(saved);
		return ((now & 0x20) ? FE_INEXACT : 0) | ((now & 0x08) ? FE_OVERFLOW : 0);
#else
		const int host = fetestexcept(FE_INEXACT | FE_OVERFLOW);
		fesetround(mode);
		return host;
#endif
	}
private:
#if defined(__x86_64__) || defined(_M_X64)
	unsigned saved;
#else
	int mode;
#endif
};

// The sources of a + b, a - b, a * b, a / b or the square root of a
template<typename T>
static int arithmetic(Kind kind, T a, T b, bool towardZero, bool dn)
{
	if (snan(a) || snan(b))
		return V;
	if (std::isnan(a) || std::isnan(b))
		return 0;
	switch (kind)
	{
	case Add:
	case Sub:
		if (std::isinf(a) && std::isinf(b) && (std::signbit(a) != std::signbit(b)) == (kind == Add))
			return V;
		break;
	case Mul:
		if ((a == 0 && std::isinf(b)) || (std::isinf(a) && b == 0))
			return V;
		break;
	case Div:
		if ((a == 0 && b == 0) || (std::isinf(a) && std::isinf(b)))
			return V;
		if (b == 0 && std::isfinite(a))
			return Z;
		break;
	case Sqrt:
		if (a < 0)
			return V;
		break;
	}
	if (!std::isfinite(a) || !std::isfinite(b))
		return 0;
	volatile T x = a, y = b, r;
	HostOperation operation(towardZero);
	switch (kind)
	{
	case Add: r = x + y; break;
	case Sub: r = x - y; break;
	case Mul: r = x * y; break;
	case Div: r = x / y; break;
	default: r = std::sqrt(x); break;
	}
	const int host = operation.done();
	const T result = r;
	if (host & FE_OVERFLOW)
		return O | I;
	// With DN = 1 a result in the denormalized range becomes zero: underflow and inexact, also where the denormalized number was exact
	if (dn && result != 0 && tiny(result))
		return U | I;
	if (host & FE_INEXACT)
		return I | (tiny(result) ? U : 0);
	return 0;
}

static int multiplyAdd(float a, float b, float c, bool towardZero, bool dn)
{
	if (snan(a) || snan(b) || snan(c))
		return V;
	if (std::isnan(a) || std::isnan(b) || std::isnan(c))
		return 0;
	if ((a == 0 && std::isinf(b)) || (std::isinf(a) && b == 0))
		return V;
	const bool infinite = std::isinf(a) || std::isinf(b);
	if (infinite && std::isinf(c) && (std::signbit(a) == std::signbit(b)) == std::signbit(c))
		return V;
	if (infinite || std::isinf(c))
		return 0;
	volatile float x = a, y = b, z = c, r;
	HostOperation operation(towardZero);
	r = std::fma(x, y, z);
	const int host = operation.done();
	const float result = r;
	if (host & FE_OVERFLOW)
		return O | I;
	if (dn && result != 0 && tiny(result))
		return U | I;
	if (host & FE_INEXACT)
		return I | (tiny(result) ? U : 0);
	return 0;
}

// The instruction is about to be carried out. Sets FPSCR's cause and flag fields. True: it traps instead
static bool check(Sh4Context *ctx, u16 op)
{
	const int n = (op >> 8) & 15, m = (op >> 4) & 15;
	const bool pr = ctx->fpscr.PR, dn = ctx->fpscr.DN, rz = ctx->fpscr.RM == 1;
	int sources;
	bool possible = false;		// traps where overflow, underflow or inexact is enabled, whatever the result
	bool always = false;		// traps where inexact is enabled
	bool error = false;			// a denormalized operand with DN = 0
	bool nan = false;
	const auto d = [&](int r) { return ctx->getDR(r >> 1); };
	switch (op & 15)
	{
	case 0: case 1: case 2: case 3:
		{
			const Kind kind = (Kind)(op & 3);
			if (pr) {
				const double a = d(n), b = d(m);
				error = !dn && (denormal(a) || denormal(b));
				nan = std::isnan(a) || std::isnan(b);
				sources = arithmetic(kind, operand(a, dn), operand(b, dn), rz, dn);
			}
			else {
				const float a = ctx->fr[n], b = ctx->fr[m];
				error = !dn && (denormal(a) || denormal(b));
				nan = std::isnan(a) || std::isnan(b);
				sources = arithmetic(kind, operand(a, dn), operand(b, dn), rz, dn);
			}
			possible = true;
		}
		break;
	case 4: case 5:
		{
			bool isNan, signalling;
			if (pr) {
				const double a = d(n), b = d(m);
				isNan = std::isnan(a) || std::isnan(b); signalling = snan(a) || snan(b);
			}
			else {
				const float a = ctx->fr[n], b = ctx->fr[m];
				isNan = std::isnan(a) || std::isnan(b); signalling = snan(a) || snan(b);
			}
			sources = ((op & 15) == 5 && isNan) || signalling ? V : 0;
		}
		break;
	case 14:
		if (pr)
			return false;
		{
			const float a = ctx->fr[0], b = ctx->fr[m], c = ctx->fr[n];
			error = !dn && (denormal(a) || denormal(b) || denormal(c));
			nan = std::isnan(a) || std::isnan(b) || std::isnan(c);
			sources = multiplyAdd(operand(a, dn), operand(b, dn), operand(c, dn), rz, dn);
			possible = true;
		}
		break;
	case 13:
		switch (m)
		{
		case 2:		// FLOAT
			{
				const s32 v = (s32)ctx->fpul;
				sources = !pr && (double)(float)v != (double)v ? I : 0;
				always = true;
			}
			break;
		case 3:		// FTRC
			{
				const double x = pr ? d(n) : (double)ctx->fr[n];
				sources = std::isnan(x) || x >= 2147483648.0 || x <= -2147483649.0 ? V : 0;
			}
			break;
		case 6:		// FSQRT
			if (pr) {
				const double a = d(n);
				error = !dn && denormal(a); nan = std::isnan(a);
				sources = arithmetic(Sqrt, operand(a, dn), 0.0, rz, dn);
			}
			else {
				const float a = ctx->fr[n];
				error = !dn && denormal(a); nan = std::isnan(a);
				sources = arithmetic(Sqrt, operand(a, dn), 0.f, rz, dn);
			}
			always = true;
			break;
		case 7:		// FSRRA
			if (pr)
				return false;
			{
				const float raw = ctx->fr[n], a = operand(raw, dn);
				error = !dn && denormal(raw); nan = std::isnan(raw);
				// (never exact, not for a power of four either)
				sources = snan(a) || a < 0 ? V : std::isnan(a) || std::isinf(a) ? 0 : a == 0 ? Z : I;
			}
			break;
		case 10:	// FCNVSD
			if (!pr)
				return false;
			{
				float raw;
				memcpy(&raw, &ctx->fpul, 4);
				error = !dn && denormal(raw); nan = std::isnan(raw);
				sources = snan(operand(raw, dn)) ? V : 0;
			}
			break;
		case 11:	// FCNVDS
			if (!pr)
				return false;
			{
				const double raw = d(n), a = operand(raw, dn);
				error = !dn && denormal(raw); nan = std::isnan(raw);
				if (snan(a))
					sources = V;
				else if (std::isnan(a) || std::isinf(a))
					sources = 0;
				else {
					volatile double x = a;
					volatile float r = (float)x;
					const float result = r;
					sources = std::isinf(result) ? O | I : (double)result != a ? I | (tiny(result) ? U : 0) : 0;
				}
			}
			break;
		case 14:	// FIPR: never exact (manual, 6.6.1)
			if (pr)
				return false;
			sources = I;
			break;
		case 15:
			if (pr || (n & 3) == 3)
				return false;
			// FTRV (never exact; traps where invalid operation is enabled: manual, 6.5), FSCA
			sources = I;
			if ((n & 3) == 1 && ctx->fpscr.einvalidop)
				always = possible = false, sources |= 0x100;
			break;
		default:
			return false;
		}
		break;
	default:
		return false;
	}

	u32 fpscr = ctx->fpscr.full & ~0x3f000u;
	// An invalid operation, a division by zero or a NaN among the operands comes before the FPU error
	if (error && !(sources & (V | Z)) && !nan)
	{
		ctx->fpscr.full = fpscr | 0x20000;
		return true;
	}
	const bool forced = (sources & 0x100) != 0;
	sources &= 31;
	fpscr |= sources << 12 | sources << 2;
	ctx->fpscr.full = fpscr;
	const int enabled = (fpscr >> 7) & 31;
	return forced || (sources & enabled) != 0 || (possible && (enabled & (I | U | O)) != 0) || (always && (enabled & I) != 0);
}
}
