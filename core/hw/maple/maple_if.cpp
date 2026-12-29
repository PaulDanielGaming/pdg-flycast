#include "maple_if.h"
#include "maple_cfg.h"
#include "maple_helper.h"
#include "hw/holly/holly_intc.h"
#include "hw/holly/sb.h"
#include "hw/sh4/sh4_mem.h"
#include "hw/sh4/sh4_sched.h"
#include "hw/sh4/strict.h"
#include "network/ggpo.h"
#include "hw/naomi/card_reader.h"

#include <memory>

enum MaplePattern
{
	MP_Start,
	MP_SDCKBOccupy = 2,
	MP_Reset,
	MP_SDCKBOccupyCancel,
	MP_NOP = 7
};

std::shared_ptr<maple_device> MapleDevices[MAPLE_PORTS][6];

int maple_schid;

/*
	Maple host controller
	Direct processing, async interrupt handling
	Device code is on maple_devs.cpp/h, config&management is on maple_cfg.cpp/h

	This code is missing many of the hardware details, like proper trigger handling,
	DMA continuation on suspect, etc ...
*/

static void maple_DoDma();
static void maple_handle_reconnect();
static int maple_schd(int tag, int cycles, int jitter, void *arg);

//really hackish
//misses delay , and stop/start implementation
//ddt/etc are just hacked for wince to work
//now with proper maple delayed DMA maybe its time to look into it ?
bool maple_ddt_pending_reset;
// pending DMA xfers
std::vector<std::pair<u32, std::vector<u32>>> mapleDmaOut;
bool SDCKBOccupied;

void maple_vblank()
{
	if (SB_MDEN & 1)
	{
		if (SB_MDTSEL == 1)
		{
			// Hardware trigger on vblank
			if (maple_ddt_pending_reset) {
				DEBUG_LOG(MAPLE, "DDT vblank ; reset pending");
			}
			else
			{
				//DEBUG_LOG(MAPLE, "DDT vblank");
				SB_MDST = 1;
				maple_DoDma();
				// if trigger reset is manual, mark it as pending
				if ((SB_MSYS >> 12) & 1)
					maple_ddt_pending_reset = true;
			}
		}
		else
		{
			maple_ddt_pending_reset = false;
			if (SDCKBOccupied)
				maple_schd(0, 0, 0, nullptr);
		}
		SDCKBOccupied = false;
	}
	if (settings.platform.isConsole())
		maple_handle_reconnect();
}

static void maple_SB_MSHTCL_Write(u32 addr, u32 data)
{
	if (data & 1)
		maple_ddt_pending_reset = false;
}

static void maple_SB_MDST_Write(u32 addr, u32 data)
{
	if (data & 1)
	{
		if (SB_MDEN & 1)
		{
			SB_MDST = 1;
			maple_DoDma();
		}
	}
}

static void maple_SB_MDEN_Write(u32 addr, u32 data)
{
	SB_MDEN = data & 1;

	if ((data & 1) == 0 && SB_MDST)
	{
		INFO_LOG(MAPLE, "Maple DMA abort ?");
		if (strict::on && !sh4_sched_is_scheduled(maple_schid))
		{
			// A transfer that waited without a time-out
			SB_MDST = 0;
			mapleDmaOut.clear();
		}
	}
}

// The address checks a console makes, with console timing only
static bool check_mdapro(u32 addr)
{
	if (!strict::on)
		return true;
	u32 area = (addr >> 26) & 7;
	u32 bottom = ((((SB_MDAPRO >> 8) & 0x7f) << 20) | 0x08000000);
	u32 top = (((SB_MDAPRO & 0x7f) << 20) | 0x080fffe0);

	if (area != 3 || addr < bottom || addr > top)
	{
		INFO_LOG(MAPLE, "MAPLE ERROR : Invalid address: %08x. SB_MDAPRO: %x %x", addr, (SB_MDAPRO >> 8) & 0x7f, SB_MDAPRO & 0x7f);
		return false;
	}
	return true;
}

static void maple_SB_MDSTAR_Write(u32 addr, u32 data)
{
	SB_MDSTAR = data & 0x1fffffe0;
	if (!check_mdapro(SB_MDSTAR))
		asic_RaiseInterrupt(holly_MAPLE_ILLADDR);
}

static u32 getPort(u32 addr)
{
	for (int i = 0; i < 6; i++)
		if ((1 << i) & addr)
			return i;
	return 5;
}

// The pace of the bus and of its devices, with console timing only. In SH4 clocks, measured on a console with a controller and a VMU
// (accucast, hil/tests/maple_time, MIT licence, https://github.com/beigeceleron/accucast).
namespace mapletime
{
constexpr u32 Start = 270;

static u32 send(u32 words)
{
	switch ((SB_MSYS >> 8) & 3)
	{
	case 0: return 1780 + 3074 * words;		// 2 Mb/s
	case 1: return 3370 + 6166 * words;		// 1 Mb/s
	case 2: return 890 + 1537 * words;
	default: return 445 + 768 * words;
	}
}

// From the end of the frame to the end of the answer. starts: the shortest time-out that does not lose the answer
static u32 answer(bool vmu, const u32 *frame, const u32 *reply, u32 words, u32& starts)
{
	const u32 command = frame[0] & 0xff;
	const u32 code = reply[0] & 0xff;
	if (!vmu)
	{
		u32 first;
		switch (code)
		{
		case MDRS_DeviceStatus: first = 2620; break;
		case MDRS_DeviceStatusAll: first = 3220; break;
		case MDRS_DataTransfer: first = 4100; break;
		case (u8)MDRE_TransmitAgain: first = command == MDCF_GetCondition ? 7450 : 6840; break;
		default: first = 8060; break;
		}
		starts = 11600;
		return first + 6645 * words + 1500;
	}
	const u32 function = ((frame[0] >> 24) & 0xff) != 0 ? frame[1] : 0;
	u32 total;
	switch (code)
	{
	case MDRS_DeviceStatus:
		starts = 10480 + 11227;
		return 10480 + 11227 * words + 5650;
	case MDRS_DeviceStatusAll:
		starts = 10930 + 11226;
		return 10930 + 11226 * words + 14850;
	case MDRS_DataTransfer:
		if (function == MFID_1_Storage && command == MDCF_BlockRead) {
			starts = 60350 + 8803;
			return 60350 + 8803 * words - 16230;
		}
		if (function == MFID_1_Storage && command == MDCF_GetMediaInfo) {
			starts = 47690 + 8803;
			return 47690 + 8803 * words + 1120;
		}
		total = command == MDCF_GetMediaInfo ? 53920 : command == MDCF_BlockRead ? 47990 : 41170;
		break;
	case MDRS_DeviceReply: total = 170330; break;
	case (u8)MDRE_FileError: total = 52600; break;
	case (u8)MDRE_UnknownFunction: total = command == MDCF_GetCondition ? 34380 : 31960; break;
	case (u8)MDRE_TransmitAgain: total = command == MDCF_GetCondition ? 27090 : 25180; break;
	default: total = 26330; break;
	}
	starts = total - 8803 * std::min(words - 1, 2u);
	return total;
}
}

static void maple_DoDma()
{
	verify(SB_MDEN & 1);
	verify(SB_MDST & 1);

	DEBUG_LOG(MAPLE, "Maple: DoMapleDma SB_MDSTAR=%x", SB_MDSTAR);
	u32 addr = SB_MDSTAR;
	if (!check_mdapro(addr))
	{
		asic_RaiseInterrupt(holly_MAPLE_ILLADDR);
		SB_MDST = 0;
		return;
	}

	ggpo::getInput(mapleInputState);
	// TODO put this elsewhere and let the card readers handle being called multiple times
	if (settings.platform.isNaomi())
	{
		static u32 last_kcode[std::size(mapleInputState)];
		for (size_t i = 0; i < std::size(mapleInputState); i++)
		{
			if ((mapleInputState[i].kcode & DC_BTN_INSERT_CARD) == 0
					&& (last_kcode[i] & DC_BTN_INSERT_CARD) != 0)
				card_reader::insertCard(i);
			last_kcode[i] = mapleInputState[i].kcode;
		}
	}

	const bool swap_msb = (SB_MMSEL == 0);
	u32 xferOut = 0;
	u32 xferIn = 0;
	u32 paced = mapletime::Start;	// with console timing: the clocks so far
	const u32 timeout = SB_MSYS >> 16;
	bool hangs = false;
	bool last = false;
	while (!last)
	{
		u32 header_1 = ReadMem32_nommu(addr);
		u32 header_2 = ReadMem32_nommu(addr + 4) & 0x1FFFFFE0;

		last = (header_1 >> 31) == 1;				// is last transfer ?
		u32 plen = (header_1 & 0xFF) + 1;			// transfer length (32-bit unit)
		const u32 maple_op = (header_1 >> 8) & 7;	// Pattern selection: 0 - START, 2 - SDCKB occupy permission, 3 - RESET, 4 - SDCKB occupy cancel, 7 - NOP
		const u32 bus = (header_1 >> 16) & 3;		// maple bus [0..3]

		//this is kinda wrong .. but meh
		//really need to properly process the commands at some point
		switch (maple_op)
		{
		case MP_Start:
		{
			if (strict::on ? !check_mdapro(header_2) || !check_mdapro(addr + (2 + plen) * sizeof(u32) - 1)
					: GetMemPtr(header_2, 1) == nullptr)
			{
				INFO_LOG(MAPLE, "DMA Error: destination not in system ram: %x", header_2);
				header_2 = 0;
			}

			u32* p_data = (u32 *)GetMemPtr(addr + 8, plen * sizeof(u32));
			if (p_data == nullptr)
			{
				WARN_LOG(MAPLE, "MAPLE ERROR : INVALID SB_MDSTAR value 0x%X", addr);
				SB_MDST = 0;
				mapleDmaOut.clear();
				return;
			}
			const u32 frame_header = swap_msb ? SWAP32(p_data[0]) : p_data[0];

			//Command code
			const u32 command = frame_header & 0xFF;
			//Recipient address
			const u32 reci = (frame_header >> 8) & 0xFF;//0-5;
			//Sender address
			//u32 send = (frame_header >> 16) & 0xFF;
			//Number of additional words in frame
			//u32 inlen = (frame_header >> 24) & 0xFF;

			u32 port = 5;
			// If the connected device doesn't have expansion ports, ignore the message header
			// and send everything to the main device.
			auto pDevice = MapleDevices[bus][5];
			if (pDevice != nullptr
					&& maple_getPortCount(pDevice->get_device_type()) != 0)
			{
				port = getPort(reci);
				if (port != 5)
					pDevice = MapleDevices[bus][port];
			}

			if (pDevice != nullptr)
			{
				if (swap_msb)
				{
					static u32 maple_in_buf[1024 / sizeof(u32)];
					maple_in_buf[0] = frame_header;
					for (u32 i = 1; i < plen; i++)
						maple_in_buf[i] = SWAP32(p_data[i]);
					p_data = maple_in_buf;
				}
				u32 outbuf[1024 / sizeof(u32)];
				u32 outlen = pDevice->RawDma(&p_data[0], plen * sizeof(u32), outbuf);
				xferIn += plen * sizeof(u32) + 3; // start, parity and stop bytes
				xferOut += outlen + 3;
				if (!check_mdapro(header_2 + outlen - 1))
				{
					asic_RaiseInterrupt(holly_MAPLE_OVERRUN);
					SB_MDST = 0;
					mapleDmaOut.clear();
					return;
				}
				std::vector<u32> reply(outbuf, outbuf + outlen / 4);
				if (strict::on)
				{
					paced += mapletime::send(plen);
					const auto type = pDevice->get_device_type();
					u32 starts = 0;
					const u32 answer = reply.empty() ? 0 : mapletime::answer(type == MDT_SegaVMU, p_data, reply.data(), (u32)reply.size(), starts);
					if (timeout == 0xffff)
						hangs = true;
					else if (reply.empty() || timeout * 4 < starts) {
						paced += timeout * 4;
						reply.assign(8, 0xFFFFFFFF);
					}
					else {
						paced += answer;
						// Always whole groups of 32 bytes, the last made up with the header
						reply.resize((reply.size() + 7) / 8 * 8, reply[0]);
					}
				}
				if (swap_msb)
					for (u32& word : reply)
						word = SWAP32(word);
				mapleDmaOut.emplace_back(header_2, std::move(reply));
			}
			else
			{
				if (port != 5 && command != 1)
					INFO_LOG(MAPLE, "MAPLE: Unknown device bus %d port %d cmd %d reci %d", bus, port, command, reci);
				if (strict::on) {
					// Nothing answers: the time-out, then 32 bytes of ff
					paced += mapletime::send(plen) + timeout * 4;
					hangs |= timeout == 0xffff;
				}
				mapleDmaOut.emplace_back(header_2, std::vector<u32>(strict::on ? 8 : 1, 0xFFFFFFFF));
			}

			//goto next command
			addr += (2 + plen) * sizeof(u32);
		}
		break;

		case MP_SDCKBOccupy:
		{
			u32 bus = (header_1 >> 16) & 3;
			auto pDevice = MapleDevices[bus][5];
			if (pDevice) {
				SDCKBOccupied = SDCKBOccupied || pDevice->get_lightgun_pos();
				xferIn++;
			}
			addr += 1 * sizeof(u32);
		}
		break;

		case MP_SDCKBOccupyCancel:
			SDCKBOccupied = false;
			addr += 1 * sizeof(u32);
			break;

		case MP_Reset:
			addr += 1 * sizeof(u32);
			xferIn++;
			break;

		case MP_NOP:
			addr += 1 * sizeof(u32);
			break;

		default:
			INFO_LOG(MAPLE, "MAPLE: Unknown maple_op == %d length %d", maple_op, plen * 4);
			addr += 1 * sizeof(u32);
		}
	}

	// Maple bus max speed: 2 Mb/s, actual speed: 1 Mb/s
	// actual measured speed with protocol analyzer for devices (vmu?) is 724-738Kb/s
	// See https://github.com/OrangeFox86/DreamcastControllerUsbPico/blob/main/measurements/Dreamcast-Power-Up-Digital-and-Analog-Player1-Controller-VMU-JumpPack.sal
	if (!SDCKBOccupied)
	{
		// 2 Mb/s from console
		u32 cycles = sh4CyclesForXfer(xferIn, 2'000'000 / 8);
		// 740 Kb/s from devices
		cycles += sh4CyclesForXfer(xferOut, 740'000 / 8);
		if (strict::on)
			cycles = paced;
		cycles = std::min<u32>(cycles, SH4_MAIN_CLOCK);
		// A time-out of 0xffff never ends the transfer on a console
		if (!hangs)
			sh4_sched_request(maple_schid, cycles);
	}
}

static int maple_schd(int tag, int cycles, int jitter, void *arg)
{
	if (SB_MDEN & 1)
	{
		for (const auto& pair : mapleDmaOut)
		{
			if (pair.first == 0)
			{
				asic_RaiseInterrupt(holly_MAPLE_OVERRUN);
				continue;
			}
			size_t size = pair.second.size() * sizeof(u32);
			u32 *p = (u32 *)GetMemPtr(pair.first, size);
			memcpy(p, pair.second.data(), size);
		}
		SB_MDST = 0;
		asic_RaiseInterrupt(holly_MAPLE_DMA);
	}
	else
	{
		INFO_LOG(MAPLE, "WARNING: MAPLE DMA ABORT");
		SB_MDST = 0; //I really wonder what this means, can the DMA be continued ?
	}
	mapleDmaOut.clear();

	return 0;
}

static void maple_SB_MDAPRO_Write(u32 addr, u32 data)
{
	if ((data >> 16) == 0x6155)
		SB_MDAPRO = data & 0x00007f7f;
}

//Init registers :)
void maple_Init()
{
	hollyRegs.setWriteHandler<SB_MDST_addr>(maple_SB_MDST_Write);
	hollyRegs.setWriteHandler<SB_MDEN_addr>(maple_SB_MDEN_Write);
	hollyRegs.setWriteHandler<SB_MSHTCL_addr>(maple_SB_MSHTCL_Write);
	hollyRegs.setWriteOnly<SB_MDAPRO_addr>(maple_SB_MDAPRO_Write);
	hollyRegs.setWriteHandler<SB_MDSTAR_addr>(maple_SB_MDSTAR_Write);

	maple_schid = sh4_sched_register(0, maple_schd);
}

static u64 reconnect_time;

void maple_Reset(bool hard)
{
	maple_ddt_pending_reset = false;
	SB_MDTSEL = 0;
	SB_MDEN   = 0;
	SB_MDST   = 0;
	SB_MSYS   = 0x3A980000;
	SB_MSHTCL = 0;
	SB_MDAPRO = 0x00007F00;
	SB_MMSEL  = 1;
	mapleDmaOut.clear();
	reconnect_time = 0;
}

void maple_Term()
{
	mcfg_DestroyDevices();
	sh4_sched_unregister(maple_schid);
	maple_schid = -1;
}

void maple_ReconnectDevices()
{
	mcfg_DestroyDevices();
	reconnect_time = sh4_sched_now64() + SH4_MAIN_CLOCK / 10;
}

void maple_ReconnectDevice(int bus, int port)
{
	if (port == 5)
	{
		// main device
		for (int i = 0; i <= 5; i++)
			MapleDevices[bus][i].reset();
	}
	else {
		// sub device
		MapleDevices[bus][port].reset();
	}
	reconnect_time = sh4_sched_now64() + SH4_MAIN_CLOCK / 10;
}

static void maple_handle_reconnect()
{
	if (reconnect_time != 0 && reconnect_time <= sh4_sched_now64())
	{
		reconnect_time = 0;
		mcfg_CreateDevices();
	}
}
