#pragma once
#include "types.h"
#include "sh4_if.h"
#include "strict.h"
#include <cmath>

int UpdateSystem_INTC();
bool UpdateSR();
void setDefaultRoundingMode();

struct SH4ThrownException
{
	SH4ThrownException(u32 epc, Sh4ExceptionCode expEvn) : epc(epc), expEvn(expEvn) { }

	u32 epc;
	Sh4ExceptionCode expEvn;
};

static inline void AdjustDelaySlotException(SH4ThrownException& ex)
{
	ex.epc -= 2;
	if (ex.expEvn == Sh4Ex_FpuDisabled)
		ex.expEvn = Sh4Ex_SlotFpuDisabled;
	else if (ex.expEvn == Sh4Ex_IllegalInstr)
		ex.expEvn = Sh4Ex_SlotIllegalInstr;
}

// The SH4 sets the signaling bit to 0 for qNaN (unlike all recent CPUs).
static inline f32 fixNaN(f32 f)
{
	u32& hex = *(u32 *)&f;
	if (strict::on && std::isnan(f))
		hex = 0x7fbfffff;
	return f;
}

static inline f64 fixNaN64(f64 f)
{
	u64& hex = *(u64 *)&f;
	if (strict::on && std::isnan(f))
		hex = 0x7ff7ffffffffffffll;
	return f;
}
