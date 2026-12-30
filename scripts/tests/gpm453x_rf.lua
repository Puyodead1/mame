-- End-to-end RF joypad regression test.
-- Run with: ./tvgames leapland (or leaplandu, leappawp) -video none -sound none -nothrottle
--   -seconds_to_run 10 -autoboot_delay 0
--   -autoboot_script scripts/tests/gpm453x_rf.lua
local cpu = manager.machine.devices[':maincpu']
local mem = cpu.spaces['program']
local joy = manager.machine.ioport.ports[':JOY']
local button = nil

-- runtime variables, which move between firmware builds
local addr = ({
 leapland  = { state = 0x14272c, pad = 0x142584, mask = 0x142730 },
 leaplandu = { state = 0x143c24, pad = 0x143c0c, mask = 0x143c28 },
 leappawp  = { state = 0x174d54, pad = 0x174d58, mask = 0x174d5c },
})[emu.romname()]

for _, field in pairs(joy.fields) do
 if field.mask == 0x10 then button = field end
end

local phase = 0
local phase_frame = 0
local frame = 0

emu.register_frame_done(function()
 frame = frame + 1

 local ok, err = pcall(function()
  assert(button, 'JOY raw bit 0x10 field not found')

  if phase == 0 and mem:read_u8(addr.state) == 5 then
   assert(mem:read_u32(addr.pad) == 0x3130464c, 'synthetic pad address was not learned')
   button:set_value(1)
   phase = 1
   phase_frame = frame
  elseif phase == 1 and frame >= phase_frame + 30 then
   assert(mem:read_u32(addr.mask) == 0x10, 'pressed button did not reach the application mask')
   button:set_value(0)
   phase = 2
   phase_frame = frame
  elseif phase == 2 and frame >= phase_frame + 30 then
   assert(mem:read_u32(addr.mask) == 0, 'application mask did not clear on release')
   print('GPM453X RF TESTS PASSED')
   manager.machine:exit()
  end
 end)

 if not ok then
  button:set_value(0)
  print('GPM453X RF TESTS FAILED: ' .. tostring(err))
  manager.machine:exit()
 end
end)
