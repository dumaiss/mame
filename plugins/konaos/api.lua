-- license:BSD-3-Clause
-- copyright-holders:Kitamura
-- Physical memory inspection for the Zephyr-80 DAT machine.
local M = {}
local SRAM_BASE = 0x100000

local function fail(fmt, ...)
    error("konaos: " .. string.format(fmt, ...), 0)
end

local function cpu_debug()
    local cpu = manager.machine.devices[":maincpu"]
    if not cpu.debug then fail("address translation needs -debug") end
    return cpu.debug
end

-- Read one byte or n bytes from physical SRAM, independently of the DAT map.
function M.sram(phys, n)
    local s = manager.machine.memory.shares[":sram"]
    if not s then fail("this machine has no :sram share") end
    local length = n or 1
    if length < 0 or phys < SRAM_BASE or phys + length > SRAM_BASE + s.size then
        fail("%06X is outside SRAM (100000h-1FFFFFh)", phys)
    end
    local offset = phys - SRAM_BASE
    if not n then return s:read_u8(offset) end
    local out = {}
    for i = 0, n - 1 do out[i + 1] = string.char(s:read_u8(offset + i)) end
    return table.concat(out)
end

function M.vram(address, n)
	local space = manager.machine.devices[":vdp"].spaces["vram"]
	if not n then return space:read_u8(address) end
	local out = {}
	for i = 0, n - 1 do out[i + 1] = string.char(space:read_u8(address + i)) end
	return table.concat(out)
end

function M.phys(expression)
	cpu_debug()
	local log = manager.machine.debugger.consolelog
	local before = #log
	manager.machine.debugger:command("print phys(" .. (expression or "pc") .. ")")
	local value = tonumber((log[#log] or ""):match("^(%x+)$") or "", 16)
	if #log == before or not value then fail("phys() is not available: %s", log[#log] or "no reply") end
	return value
end

-- Return the device name and physical address for a debugger expression.
function M.translate(expression)
    local address = M.phys(expression)
    return address >= SRAM_BASE and "sram" or (address >= 0x80000 and "pma" or "rom"), address
end

function M.here()
    local device, address = M.translate("pc")
    return string.format("%05X: %s", address, device)
end

return M
