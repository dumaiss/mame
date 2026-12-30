// license:BSD-3-Clause
// copyright-holders:Kitamura
#include "emu.h"
#include "zephyr80_flash.h"

#include "hashing.h"

DEFINE_DEVICE_TYPE(ZEPHYR80_FLASH, zephyr80_flash_device, "zephyr80_flash", "Zephyr-80 flash image")

zephyr80_flash_device::zephyr80_flash_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, ZEPHYR80_FLASH, tag, owner, clock)
	, device_image_interface(mconfig, *this)
	, m_length(0)
	, m_digest{}
	, m_step(0)
	, m_id(0)
	, m_dq7(0)
	, m_dq6(0)
	, m_saved_length(0)
	, m_saved_digest{}
{
	m_data.fill(0xff);
}

void zephyr80_flash_device::idle()
{
	m_step = m_id = m_dq7 = m_dq6 = 0;
	m_busy_until = attotime::zero;
}

void zephyr80_flash_device::start(u32 microseconds, u8 dq7)
{
	m_dq7 = dq7;
	m_busy_until = machine().time() + attotime::from_usec(microseconds);
}

u8 zephyr80_flash_device::read(u32 address)
{
	if (!machine().side_effects_disabled())
	{
		if (busy())
		{
			m_dq6 ^= 0x40;
			return m_dq7 | m_dq6;
		}
		if (m_id)
			return BIT(address, 0) ? 0xb7 : 0xbf;
	}
	return m_data[address];
}

void zephyr80_flash_device::write(u32 address, u8 data)
{
	if (busy())
		return;
	u32 const command = address & 0x7fff;
	u8 const step = m_step;
	m_step = 0;
	switch (step)
	{
	case 0:
	case 3:
		if (command == 0x5555 && data == 0xaa)
			m_step = step + 1;
		else if (data == 0xf0)
			m_id = 0;
		break;
	case 1:
	case 4:
		if (command == 0x2aaa && data == 0x55)
			m_step = step + 1;
		break;
	case 2:
		if (command != 0x5555)
			break;
		if (data == 0xa0)
			m_step = 6;
		else if (data == 0x80)
			m_step = 3;
		else if (data == 0x90)
			m_id = 1;
		else if (data == 0xf0)
			m_id = 0;
		break;
	case 5:
		if (data == 0x30)
		{
			std::fill_n(&m_data[address >> ERASE_BLOCK_BITS << ERASE_BLOCK_BITS], 1 << ERASE_BLOCK_BITS, 0xff);
			start(25'000, 0x00);
		}
		else if (data == 0x10 && command == 0x5555)
		{
			m_data.fill(0xff);
			start(100'000, 0x00);
		}
		break;
	case 6:
		if (data & ~m_data[address])
			logerror("program of %02x over %02x at %05x: the chip cannot set bits\n", data, m_data[address], address);
		m_data[address] &= data;
		start(20, ~data & 0x80);
		break;
	}
}

void zephyr80_flash_device::device_start()
{
	save_item(NAME(m_data));
	save_item(NAME(m_step));
	save_item(NAME(m_id));
	save_item(NAME(m_dq7));
	save_item(NAME(m_dq6));
	save_item(NAME(m_busy_until));
	save_item(NAME(m_saved_length));
	save_item(NAME(m_saved_digest));
}

void zephyr80_flash_device::identify()
{
	util::sha1_creator hash;
	hash.append(m_data.data(), m_data.size());
	util::sha1_t const sum = hash.finish();
	std::copy_n(sum.m_raw, m_digest.size(), m_digest.begin());
}

void zephyr80_flash_device::device_pre_save()
{
	m_saved_length = m_length;
	m_saved_digest = m_digest;
}

void zephyr80_flash_device::device_post_load()
{
	if (m_saved_length != m_length || m_digest != m_saved_digest)
		throw emu_fatalerror("%s: the state was saved with other flash contents (%u bytes then, %u now); restore it with the same -flash image",
				tag(), m_saved_length, m_length);
}

std::pair<std::error_condition, std::string> zephyr80_flash_device::call_load()
{
	m_data.fill(0xff);
	m_length = 0;
	idle();
	u64 size;
	if (auto const err = image_core_file().length(size))
		return { err, "Cannot determine flash image size" };
	if (!size || size > m_data.size())
		return { image_error::INVALIDLENGTH, "Flash image must contain 1 to 524288 bytes (512 KiB); use -flash image.bin" };

	auto const [err, actual] = read_at(image_core_file(), 0, m_data.data(), size);
	if (err || actual != size)
	{
		m_data.fill(0xff);
		m_length = 0;
		return { err ? err : std::make_error_condition(std::errc::io_error), "Cannot read complete flash image" };
	}
	m_length = u32(size);
	identify();
	return { std::error_condition(), std::string() };
}

void zephyr80_flash_device::call_unload()
{
	idle();
	m_data.fill(0xff);
	m_length = 0;
}
