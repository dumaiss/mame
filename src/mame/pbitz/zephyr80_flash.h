// license:BSD-3-Clause
// copyright-holders:Kitamura
#ifndef MAME_PBITZ_ZEPHYR80_FLASH_H
#define MAME_PBITZ_ZEPHYR80_FLASH_H

#pragma once

#include "zephyr80_map.h"

// The board's flash chip, an SST39SF040 of 512 KiB.  It starts with the host
// image, and the machine can erase and program it with the command sequences
// of the data sheet (byte program, 4 KiB sector erase, chip erase, software
// ID).  Commands decode A14-A0 only.  A program clears bits, never sets them.
// While the chip is busy it ignores writes, and reads give the status bits:
// DQ7 the complement of the data, DQ6 changing at each read.  Code that runs
// from the flash is then lost, as on the board.  The times are the maxima of
// the data sheet.
//
// Changes live in memory only: the host image is never written.  They survive
// a reset of the machine, not the end of the emulator.  Media changes take
// effect immediately, with an explicit CPU reset needed to boot the
// replacement image.
//
// A save state holds the contents, and the identity of the host image they
// began with (its length and a SHA-1 of the 512 KiB): a state restored with
// another -flash image is refused with a fatal error.
class zephyr80_flash_device : public device_t, public device_image_interface
{
public:
	zephyr80_flash_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	u8 read(u32 address);
	void write(u32 address, u8 data);

	virtual bool is_readable() const noexcept override { return true; }
	virtual bool is_writeable() const noexcept override { return false; }
	virtual bool is_creatable() const noexcept override { return false; }
	virtual bool is_reset_on_load() const noexcept override { return false; }
	virtual const char *file_extensions() const noexcept override { return "bin,rom"; }
	virtual const char *image_type_name() const noexcept override { return "flash"; }
	virtual const char *image_brief_type_name() const noexcept override { return "flash"; }
	virtual std::pair<std::error_condition, std::string> call_load() override;
	virtual void call_unload() override;

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_pre_save() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

private:
	enum : u8 { ERASE_BLOCK_BITS = 12 };

	void identify();
	bool busy() const { return machine().time() < m_busy_until; }
	void start(u32 microseconds, u8 dq7);
	void idle();

	std::array<u8, zephyr80_map::mem::ROM_SIZE> m_data;
	u32 m_length;                     // bytes the image supplied (0: erased)
	std::array<u8, 20> m_digest;      // of the contents it supplied
	u8 m_step;                        // writes of a command sequence seen
	u8 m_id;                          // reads give the identification
	u8 m_dq7;                         // status bits while busy
	u8 m_dq6;
	attotime m_busy_until;
	u32 m_saved_length;               // the identity a state carries
	std::array<u8, 20> m_saved_digest;
};

DECLARE_DEVICE_TYPE(ZEPHYR80_FLASH, zephyr80_flash_device)

#endif // MAME_PBITZ_ZEPHYR80_FLASH_H
