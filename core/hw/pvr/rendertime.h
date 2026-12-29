// How long the video chip takes to draw a scene, with console timing. The polygons are sorted into the chip's tiles as they are sent, and at the start of a render
// each tile is drawn pixel by pixel to count what the chip's units do for it: the primitives and rows the ISP takes, those that show, their spans and their texture reads.
// The costs are measured on a console. The model and its figures come from accucast (crates/accucast-pvr, MIT licence, https://github.com/beigeceleron/accucast).
#pragma once
#include "types.h"
#include <functional>

namespace rendertime
{
// TA_LIST_INIT, or TA_LIST_CONT with continuation
void listInit(bool continuation);
// 32 bytes sent to the tile accelerator
void data(const u32 *words);
void reset();

struct Done
{
	int isp;		// SH4 clocks from STARTRENDER to the ISP's interrupt
	int all;		// and to the TSP's and the video interrupt
	int tiles;
};
// The render that the registers describe. reading: whether the display reads the framebuffer so many clocks from now. rate: how often its lines come, 1 on VGA
Done count(const std::function<bool(double)>& reading, double rate);
}
