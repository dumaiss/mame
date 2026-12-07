// license:BSD-3-Clause
// copyright-holders:Kitamura

#ifndef MAME_PBITZ_ZEPHYR80_DAT_H
#define MAME_PBITZ_ZEPHYR80_DAT_H

#pragma once

#include "osdcomm.h"


// The Zephyr-80 memory mapper: a 74LS612 DAT (KonaOS architecture 2.7).
// Sixteen 8-bit page entries (system 0-7, working 8-15) translate the Z80's
// 64 KiB logical space in 8 KiB pages over a 2 MiB physical space of 256
// pages: pages 00h-3Fh are the 512 KiB ROM (physical 00000h-7FFFFh), pages
// 40h-7Fh absent PMA (080000h-0FFFFFh), 80h-FFh the 1 MiB SRAM
// (100000h-1FFFFFh).
//
// Programming, from the full 16-bit I/O address the Z80 core presents
// (`OUT (n),A` drives A on A15-A8, `OUT (C),A` and block output drive B):
//
//   low byte 00h-0Fh, A15 = 0   write entry (low byte) with all 8 data bits
//   low byte 0Fh,     A15 = 1   write the control register (D0 DAT_BANK,
//                               D1 MAP_ENABLE; D7-D2 are ignored)
//   low byte 00h-0Eh, A15 = 1   nothing
//
// A14-A8 are not decoded: every value of them aliases the same register.  No
// mapper port reads back (the idle bus, FFh).  The machine's I/O map applies
// these constants; the translation below is shared by the CPU's accesses, the
// debugger's phys() and the plugin.
namespace zephyr80_dat {

namespace io {
static constexpr u32 ENTRY_FIRST = 0x0000;     // I/O A15 = 0, low byte 00h-0Fh
static constexpr u32 ENTRY_LAST = 0x000f;
static constexpr u32 NO_REGISTER_FIRST = 0x8000; // I/O A15 = 1, low byte 00h-0Eh: no register
static constexpr u32 NO_REGISTER_LAST = 0x800e;
static constexpr u32 CONTROL_PORT = 0x800f;    // I/O A15 = 1, low byte 0Fh
static constexpr u32 A14_A8_ALIAS = 0x7f00;    // A14-A8 are not decoded
static constexpr u32 A15_A8_ALIAS = 0xff00;    // reads ignore A15 as well
static constexpr u8 READBACK = 0xff;              // no register reads back
} // namespace io

static constexpr unsigned ENTRIES = 16;
static constexpr unsigned PAGE_SHIFT = 13;
static constexpr u32 PAGE_OFFSET_MASK = 0x1fff;
static constexpr u8 PAGE_MASK = 0xff;             // eight page bits
static constexpr u8 ROM_PAGES = 0x40;             // pages 00h-3Fh are ROM
static constexpr u32 ROM_SIZE = 0x80000;
static constexpr u32 SRAM_BASE = 0x100000;        // physical address of page 80h
static constexpr u32 SRAM_SIZE = 0x100000;
static constexpr u8 DAT_BANK = 0x01;
static constexpr u8 MAP_ENABLE = 0x02;
static constexpr u8 CONTROL_MASK = DAT_BANK | MAP_ENABLE;

// Where a logical address goes: the 21-bit physical address and device.
// PMA selects no backing storage. SRAM offsets are address - SRAM_BASE.
enum class region { ROM, PMA, SRAM };
struct translation
{
	region device;
	u32 address;
};

struct mapper
{
	u8 entry[ENTRIES] = {};
	u8 control = 0;

	bool mapped() const { return (control & MAP_ENABLE) != 0; }
	unsigned bank() const { return control & DAT_BANK; }

	// Reset: system bank, pass mode, and the entries in an arbitrary pattern
	// standing in for the LS612's undefined power-on contents.  The pattern
	// is 16 distinct pages (an odd step through the 256 pages) that differs
	// with every `seed`.
	void reset(u32 seed)
	{
		control = 0;
		u32 const mixed = seed * 2654435761u;
		u8 const first = u8(mixed >> 24) & PAGE_MASK;
		u8 const step = u8(((mixed >> 8) & PAGE_MASK) | 1);
		for (unsigned i = 0; i < ENTRIES; i++)
			entry[i] = u8(first + i * step) & PAGE_MASK;
	}

	void write_entry(unsigned index, u8 data) { entry[index & (ENTRIES - 1)] = data & PAGE_MASK; }
	void write_control(u8 data) { control = data & CONTROL_MASK; }

	// Pass mode shows the first 64 KiB of ROM whatever the entries hold.
	translation translate(u16 logical) const
	{
		if (!mapped())
			return { region::ROM, logical };
		u8 const page = entry[(bank() << 3) | (logical >> PAGE_SHIFT)] & PAGE_MASK;
		u32 const address = (u32(page) << PAGE_SHIFT) | (logical & PAGE_OFFSET_MASK);
		return { page < ROM_PAGES ? region::ROM : (address < SRAM_BASE ? region::PMA : region::SRAM), address };
	}
};

static_assert(ENTRIES == 16 && ROM_SIZE == 0x80000 && ROM_SIZE * 2 == SRAM_BASE && SRAM_BASE + SRAM_SIZE == 0x200000);
static_assert((io::ENTRY_LAST & io::A14_A8_ALIAS) == 0 && (io::CONTROL_PORT & io::A14_A8_ALIAS) == 0);

} // namespace zephyr80_dat

#endif // MAME_PBITZ_ZEPHYR80_DAT_H
