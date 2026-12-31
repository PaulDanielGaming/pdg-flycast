#include "spg.h"
#include "hw/sh4/readout.h"
#include "hw/holly/holly_intc.h"
#include "hw/holly/sb.h"
#include "hw/sh4/sh4_sched.h"
#include "hw/maple/maple_if.h"
#include "serialize.h"
#include "network/ggpo.h"
#include "hw/pvr/Renderer_if.h"
#include "hw/sh4/strict.h"
#include "rendertime.h"
#include "cfg/option.h"
#include "stdclass.h"
#include <algorithm>
#include <chrono>
#include <array>
#include <cmath>

#ifdef TEST_AUTOMATION
#include "input/gamepad_device.h"
#endif

std::atomic<int> machineSpeed{ -1 };

// At each vertical blank: the figure for the speed readout
static void speedReadout()
{
	static u64 clock0;
	static double real0;
	if (!config::SpeedReadout)
	{
		if (real0 != 0)
		{
			real0 = 0;
			machineSpeed = -1;
		}
		return;
	}
	const double real = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
	const u64 clock = sh4_sched_now64();
	if (real0 == 0 || clock < clock0 || real - real0 >= 3)
	{
		// the start, a reset or a loaded state, or a pause
		real0 = real; clock0 = clock;
		machineSpeed = -1;
	}
	else if (real - real0 >= 1)
	{
		machineSpeed = (int)std::lround((clock - clock0) / 2000000.0 / (real - real0));
		real0 = real; clock0 = clock;
	}
}

// SPEEDLOG in the environment: every five seconds the machine's time against real time, on standard output
static void speedLog()
{
	speedReadout();
	static const bool on = getenv("SPEEDLOG") != nullptr;
	if (!on)
		return;
	static u64 clock0;
	static double real0;
	const double real = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
	const u64 clock = sh4_sched_now64();
	if (real0 == 0 || clock < clock0) {
		real0 = real; clock0 = clock;
	}
	else if (real - real0 >= 5) {
		printf("SPEED %.3f\n", (clock - clock0) / 200000000.0 / (real - real0));
		fflush(stdout);
		real0 = real; clock0 = clock;
	}
}

//SPG emulation; Scanline/Raster beam registers & interrupts

static u32 clc_pvr_scanline;
static u32 pvr_numscanlines = 512;
static u32 prv_cur_scanline = -1;
static u64 scanline_start;		// when prv_cur_scanline began, in SH4 clocks from power on

#if !defined(NDEBUG) || defined(DEBUGFAST)
static u32 vblk_cnt;
static u64 last_fps;
#endif

// 27 mhz pixel clock
constexpr int PIXEL_CLOCK = 27 * 1000 * 1000;
static u32 Line_Cycles;
static u32 Frame_Cycles;
int render_end_schid;
int vblank_schid;

static std::array<double, 4> real_times;
static std::array<u64, 4> cpu_cycles;
static u32 cpu_time_idx;
bool SH4FastEnough;
u32 fskip;

static u32 lightgun_line = 0xffff;
static u32 lightgun_hpos;
static bool maple_int_pending;

#ifdef LIBRETRO
extern void retro_setfps(double fps);
#endif

void CalculateSync()
{
	u32 pixel_clock = PIXEL_CLOCK / (FB_R_CTRL.vclk_div ? 1 : 2);

	// We need to calculate the pixel clock

	pvr_numscanlines = SPG_LOAD.vcount + 1;

	Line_Cycles = (u32)((u64)SH4_MAIN_CLOCK * (u64)(SPG_LOAD.hcount + 1) / (u64)pixel_clock);
	if (SPG_CONTROL.interlace)
		Line_Cycles /= 2;

	Frame_Cycles = pvr_numscanlines * Line_Cycles;
	prv_cur_scanline = 0;
	clc_pvr_scanline = 0;
	scanline_start = sh4_sched_now64();

	sh4_sched_request(vblank_schid, Line_Cycles);

#ifdef LIBRETRO
	retro_setfps((double)SH4_MAIN_CLOCK / ((double)Line_Cycles * (double)pvr_numscanlines));
#endif
}

static int getNextSpgInterrupt()
{
	if (SPG_HBLANK_INT.hblank_int_mode == 2)
		return Line_Cycles;

	u32 min_scanline = prv_cur_scanline + 1;
	u32 min_active = pvr_numscanlines;

	if (min_scanline <= SPG_VBLANK_INT.vblank_in_interrupt_line_number)
		min_active = std::min(min_active, SPG_VBLANK_INT.vblank_in_interrupt_line_number);

	if (min_scanline <= SPG_VBLANK_INT.vblank_out_interrupt_line_number)
		min_active = std::min(min_active, SPG_VBLANK_INT.vblank_out_interrupt_line_number);

	if (min_scanline <= SPG_VBLANK.vstart)
		min_active = std::min(min_active, SPG_VBLANK.vstart);

	if (min_scanline <= SPG_VBLANK.vbend)
		min_active = std::min(min_active, SPG_VBLANK.vbend);

	if (lightgun_line != 0xffff && min_scanline <= lightgun_line)
		min_active = std::min(min_active, lightgun_line);

	if (SPG_HBLANK_INT.hblank_int_mode == 0 && min_scanline <= SPG_HBLANK_INT.line_comp_val)
		min_active = std::min(min_active, SPG_HBLANK_INT.line_comp_val);

	min_active = std::max(min_active, min_scanline);

	return (min_active - prv_cur_scanline) * Line_Cycles;
}

void rescheduleSPG()
{
	sh4_sched_request(vblank_schid, getNextSpgInterrupt());
}

static int spg_line_sched(int tag, int cycles, int jitter, void *arg)
{
	clc_pvr_scanline += cycles + jitter;
	const u64 now = sh4_sched_now64();

	while (clc_pvr_scanline >= Line_Cycles)
	{
		prv_cur_scanline = (prv_cur_scanline + 1) % pvr_numscanlines;
		clc_pvr_scanline -= Line_Cycles;
		scanline_start = now - clc_pvr_scanline;
		
		if (SPG_VBLANK_INT.vblank_in_interrupt_line_number == prv_cur_scanline)
		{
			if (maple_int_pending)
			{
				maple_int_pending = false;
				SB_MDST = 0;
			}
			asic_RaiseInterrupt(holly_SCANINT1);
		}

		if (SPG_VBLANK_INT.vblank_out_interrupt_line_number == prv_cur_scanline)
		{
			maple_vblank();
			asic_RaiseInterrupt(holly_SCANINT2);
		}

		if (SPG_VBLANK.vstart == prv_cur_scanline)
		{
			SPG_STATUS.vsync = 1;
			readout.verticalBlank();
			speedLog();
			strict::watch();
		}

		if (SPG_VBLANK.vbend == prv_cur_scanline)
			SPG_STATUS.vsync = 0;

		SPG_STATUS.scanline = prv_cur_scanline;
		
		switch (SPG_HBLANK_INT.hblank_int_mode)
		{
		case 0:
			if (prv_cur_scanline == SPG_HBLANK_INT.line_comp_val)
				asic_RaiseInterrupt(holly_HBLank);
			break;
		case 2:
			asic_RaiseInterrupt(holly_HBLank);
			break;
		case 1:
			WARN_LOG(PVR, "Unimplemented HBLANK INT mode");
			break;
		default:
			INFO_LOG(PVR, "Invalid HBLANK INT mode");
			break;
		}

		// Vblank
		if (prv_cur_scanline == 0)
		{
			if (SPG_CONTROL.interlace)
				SPG_STATUS.fieldnum = ~SPG_STATUS.fieldnum;
			else
				SPG_STATUS.fieldnum = 0;

			rend_vblank();

			u64 now = getTimeMs();
			cpu_time_idx = (cpu_time_idx + 1) % cpu_cycles.size();
			if (cpu_cycles[cpu_time_idx] != 0)
			{
				u32 cycle_span = (u32)(sh4_sched_now64() - cpu_cycles[cpu_time_idx]);
				u64 time_span = now - real_times[cpu_time_idx];
				float cpu_speed = ((float)cycle_span / time_span) / (SH4_MAIN_CLOCK / 100000);
				SH4FastEnough = cpu_speed >= 85.f;
			}
			else {
				SH4FastEnough = false;
			}
			cpu_cycles[cpu_time_idx] = sh4_sched_now64();
			real_times[cpu_time_idx] = now;

#ifdef TEST_AUTOMATION
			replay_input();
#endif

#if !defined(NDEBUG) || defined(DEBUGFAST)
			vblk_cnt++;
			if (getTimeMs() - last_fps >= 2000)
			{
				static int Last_FC;
				double ts = ((double)getTimeMs() - last_fps) / 1000.0;
				double spd_fps = (FrameCount - Last_FC) / ts;
				double spd_vbs = vblk_cnt / ts;
				double spd_cpu = spd_vbs * Frame_Cycles;
				spd_cpu /= 1000000.0;	//mrhz kthx
				double fullvbs = (spd_vbs / spd_cpu) * 200.0;

				Last_FC=FrameCount;

				vblk_cnt=0;

				const char* mode=0;
				const char* res=0;

				res = SPG_CONTROL.interlace ? "480i" : "240p";

				if (SPG_CONTROL.isPAL())
					mode = "PAL";
				else if (SPG_CONTROL.isNTSC())
					mode = "NTSC";
				else
				{
					res = SPG_CONTROL.interlace ? "480i" : "480p";
					mode = "VGA";
				}

				double frames_done=spd_cpu/2;
				double mspdf=1/frames_done*1000;

				double full_rps = spd_fps + fskip / ts;

				INFO_LOG(COMMON, "SPG - %4.2f - %4.2f - V: %4.2f (%.2f, %s%s%4.2f) R: %4.2f+%4.2f",
					mspdf, spd_cpu * 100 / 200, spd_vbs,
					spd_vbs / full_rps, mode, res, fullvbs,
					spd_fps, fskip / ts);
				
				fskip = 0;
				last_fps = getTimeMs();
			}
#endif
		}
		if (lightgun_line != 0xffff && lightgun_line == prv_cur_scanline)
		{
			maple_int_pending = false;
			SPG_TRIGGER_POS = ((lightgun_line & 0x3FF) << 16) | (lightgun_hpos & 0x3FF);
			SB_MDST = 0;
			lightgun_line = 0xffff;
		}
	}

	return getNextSpgInterrupt();
}

void read_lightgun_position(int x, int y)
{
	static u32 flip;
	maple_int_pending = true;
	if (y < 0 || y >= 480 || x < 0 || x >= 640)
	{
		// Off screen
		lightgun_line = 0xffff;
	}
	else
	{
		lightgun_line = y / (SPG_CONTROL.interlace ? 2 : 1) + SPG_VBLANK_INT.vblank_out_interrupt_line_number;
		// For some reason returning the same position twice makes it register off screen.
		// Atomiswave Clay Challenge wants more wiggle than others for shots to register.
		lightgun_line ^= (flip >> 1) & 1;
		lightgun_hpos = (x + 286) ^ (flip & 1);
		flip++;
	}
}

bool spg_Init()
{
	render_end_schid = sh4_sched_register(0, &rend_end_render);
	vblank_schid = sh4_sched_register(0, &spg_line_sched);

	return true;
}

void spg_Term()
{
	sh4_sched_unregister(render_end_schid);
	render_end_schid = -1;
	sh4_sched_unregister(vblank_schid);
	vblank_schid = -1;
}

void spg_Reset(bool hard)
{
	CalculateSync();

	SH4FastEnough = false;
	cpu_time_idx = 0;
	cpu_cycles.fill(0);
	real_times.fill(0.0);
	maple_int_pending = false;
	lightgun_line = 0xffff;
	lightgun_hpos = 0;
}

// The time of the last render with console timing, in SH4 clocks from its start: the ISP's and the whole
static rendertime::Done lastRender;

// Where the beam is a number of clocks from now, by SPG_STATUS's count
static u32 scanlineIn(double clocks)
{
	const double lines = prv_cur_scanline + (clocks + (double)(sh4_sched_now64() - scanline_start)) / Line_Cycles;
	return (u32)std::fmod(lines, (double)pvr_numscanlines);
}

// The lines between two interrupts are not scheduled: SPG_STATUS is brought up to date when it is read
void spg_UpdateStatus()
{
	SPG_STATUS.scanline = scanlineIn(0);
}

static void countRender()
{
	// The display reads a line of the framebuffer on each line of the picture
	const bool second = SPG_CONTROL.interlace && SPG_STATUS.fieldnum == 0;
	const int first = second ? VO_STARTY.VStart_field2 : VO_STARTY.VStart_field1;
	const int lines = (FB_R_SIZE.fb_y_size + 1) << FB_R_CTRL.fb_line_double;
	auto reading = [=](double t) {
		const int line = scanlineIn(t) >> (SPG_CONTROL.interlace ? 1 : 0);
		return FB_R_CTRL.fb_enable && line >= first && line < first + lines;
	};
	const double vgaLine = (double)SH4_MAIN_CLOCK * 858 / PIXEL_CLOCK;
	lastRender = rendertime::count(reading, vgaLine / (Line_Cycles * (SPG_CONTROL.interlace ? 2 : 1)));
}

int renderTimeAfterIsp()
{
	return lastRender.all - lastRender.isp;
}

void scheduleRenderDone(TA_context *cntx)
{
	int cycles = 4096;
	if (strict::on && !settings.platform.isNaomi2())
	{
		countRender();
		cycles = lastRender.isp;
		if (readout.on && !(FB_W_SOF1 & 0x1000000))
			readout.picture(sh4_sched_now64(), lastRender.all);
	}
	else if (cntx != nullptr)
	{
		if (settings.platform.isNaomi2()) {
			cycles = 1500000;
		}
		else
		{
			int size = 0;
			for (TA_context *c = cntx; c != nullptr; c = c->nextContext)
				size += c->tad.thd_data - c->tad.thd_root;
			cycles = std::min(450000 + size * 100, 1500000);
		}
	}
	sh4_sched_request(render_end_schid, cycles);
}

void spg_Serialize(Serializer& ser)
{
	ser << clc_pvr_scanline;
	ser << maple_int_pending;
	ser << pvr_numscanlines;
	ser << prv_cur_scanline;
	ser << Line_Cycles;
	ser << Frame_Cycles;
	ser << lightgun_line;
	ser << lightgun_hpos;
}
void spg_Deserialize(Deserializer& deser)
{
	if (deser.version() < Deserializer::V30)
		deser.skip<u32>(); // in_vblank
	deser >> clc_pvr_scanline;
	deser >> maple_int_pending;
	deser >> pvr_numscanlines;
	deser >> prv_cur_scanline;
	deser >> Line_Cycles;
	deser >> Frame_Cycles;
	deser >> lightgun_line;
	deser >> lightgun_hpos;
	scanline_start = sh4_sched_now64() - clc_pvr_scanline;
}
