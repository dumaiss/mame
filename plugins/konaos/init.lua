-- license:BSD-3-Clause
-- copyright-holders:Kitamura
-- KonaOS tools: phys/translate/here (-debug), sram, vram, console and keys.
-- Physical SRAM is 100000h-1FFFFFh; ROM 000000h-07FFFFh, absent PMA 080000h-0FFFFFh.
-- KONAOS_SESSION names the SDK run-session file.
local exports = {
	name = "konaos",
	version = "1.0",
	description = "KonaOS on zephyr80: physical memory, console capture, SDK runs",
	license = "BSD-3-Clause",
	author = { name = "Kitamura" } }

local plugin = exports

function plugin.set_folder(path)
	plugin.folder = path
end

function plugin.startplugin()
	local api = require("konaos/api")
	api.console = require("konaos/console")
	api.keys = api.console.keys
	emu.plugin.konaos = api
	_G.konaos = api
	local session = os.getenv("KONAOS_SESSION")
	if session and session ~= "" then
		require("konaos/session").start(api, session)
	end
end

return exports
