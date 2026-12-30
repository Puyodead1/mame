-- Focused PPU regression test through the emulated MMIO interface.
-- Run with: ./tvgames leapland -video none -sound none -nothrottle -seconds_to_run 5
--   -autoboot_delay 0 -autoboot_script scripts/tests/gpm453x_ppu.lua
-- The script overwrites scratch guest RAM, tests rendering, and exits.
local ran = false
emu.register_frame_done(function()
 if ran then return end
 ran = true
 local ok, err = pcall(function()
  local m = manager.machine.devices[':maincpu'].spaces['program']
  local ppu, fb, source = 0xd0500000, 0x01800000, 0x01000000
  local function reg(off, val) m:write_u32(ppu + off, val) end
  local function eq(actual, expected, label)
   assert(actual == expected, string.format('%s: got %08x expected %08x', label, actual, expected))
  end
  local function clear()
   for i = 0, 720 * 408 - 1 do m:write_u16(fb + i * 2, 0xffff) end
   for i = 0, 63, 4 do m:write_u32(ppu + 0x2000 + i, 0) end
   for i = 0, 15, 4 do m:write_u32(ppu + 0x6000 + i, 0) end
   reg(0x1e8, fb); reg(0x1fc, 0x81); reg(0x1f4, 0); reg(0x1f8, 0)
   reg(0x36c, 0x02d00195) -- R_FREE_SIZE: 720x405 active, buffer padded to 408
   reg(0x88, 0); reg(0x108, 0x40113); reg(0xe8, 0x10)
  end
  local function sprite(x, y, attr, hi)
   m:write_u16(ppu + 0x2000, 0)
   m:write_u16(ppu + 0x2002, x & 1023)
   m:write_u16(ppu + 0x2004, y & 1023)
   m:write_u16(ppu + 0x2006, attr)
   m:write_u16(ppu + 0x2008, hi or 0x10)
  end
  local function pixel(x, y) return m:read_u16(fb + 2 * (y * 720 + x)) end
  local function go() reg(0x1f0, 1) end

  -- Each CPU page contains four banks of 256 dword palette entries.
  for page = 0, 3 do
   reg(0xe8, 0x10 | (page << 2))
   m:write_u32(ppu + 0x1004, 0x12340000 | page)
  end
  for page = 0, 3 do
   reg(0xe8, 0x10 | (page << 2))
   eq(m:read_u32(ppu + 0x1004), 0x12340000 | page, 'independent palette page')
  end
  m:write_u8(ppu + 0x1005, 0xab)
  eq(m:read_u32(ppu + 0x1004), 0x1234ab03, 'palette byte write')

  clear()
  for i = 0, 255 do m:write_u8(source + i, 0x55) end -- index 1, 2bpp
  m:write_u32(ppu + 0x1404, 0x03e0) -- bank 1, index 1: green RGB555
  sprite(0, 0, 0, 0x90) -- bit 7 is bank select, not character address
  go()
  eq(pixel(0, 0), 0x07e0, 'far address and P1024 bank')
  eq(pixel(7, 7), 0x07e0, '8x8 extent')
  eq(pixel(8, 0), 0xffff, 'sprite right edge')

  -- Palette DMA accepts SDK offsets and does not change the sprite RAM base.
  m:write_u32(source + 0x1000, 0x7c00)
  reg(0x1c0, source + 0x1000); reg(0x1c4, 0x1404); reg(0x1c8, 0)
  eq(m:read_u32(ppu + 0x1404), 0x7c00, 'one-dword palette DMA')
  eq(m:read_u32(ppu + 0x1c8), 0, 'DMA completion')
  go(); eq(pixel(0, 0), 0xf800, 'palette DMA preserves sprite table')

  -- Centre origin: sprite X 0 maps to column 359 (fb_width/2 - 1) and sprite
  -- Y 0 to line 256, so an 8x8 sprite at (-2, 3) lands at (353, 249).
  clear(); sprite(-2, 3, 0, 0x90); reg(0x108, 0x40111); go()
  eq(pixel(353, 249), 0xf800, 'signed center coordinates')
  eq(pixel(352, 249), 0xffff, 'center clipping boundary')

  -- The origin must let content reach the first column and the last active
  -- line; getting either wrong left an uncovered edge on the title screen.
  clear(); sprite(-355, -145, 0, 0x90); reg(0x108, 0x40111); go()
  eq(pixel(0, 397), 0xf800, 'left column reachable')
  eq(pixel(0, 404), 0xf800, 'last active line reachable')

  -- ...and must clip at the active height rather than the padded allocation.
  clear(); sprite(-355, -153, 0, 0x90); reg(0x108, 0x40111); go()
  eq(pixel(0, 404), 0xffff, 'clipped below active area')

  clear(); sprite(0, 0, 0, 0x90); reg(0x108, 0x140113)
  m:write_u32(ppu + 0x6000, 0x40000); go()
  eq(pixel(31, 31), 0xf800, 'large sprite extent')
  eq(pixel(32, 31), 0xffff, 'large sprite right edge')

  clear(); sprite(0, 0, 0x503); reg(0x1f8, 8)
  for i = 0, 63 do m:write_u32(source + i * 4, 0xffffff00) end
  m:write_u32(source, 0xff0000ff) -- opaque red, RRGGBBAA
  m:write_u32(source + 4, 0x0000ff80) -- half-alpha blue over white
  go()
  eq(pixel(0, 0), 0xf800, 'RGBA channel order')
  eq(pixel(1, 0), 0x7bff, 'RGBA alpha blend')
  eq(pixel(2, 0), 0xffff, 'zero alpha preserves background')

  -- Palette field 11 is ARGB4444; 0x0fff is transparent white.
  clear(); sprite(0, 0, 0xb03); reg(0x1f8, 8)
  for i = 0, 31 do m:write_u32(source + i * 4, 0x0fff0fff) end
  m:write_u32(source, 0x800fff00) -- texel 0 opaque red, texel 1 blue at 8/15
  go()
  eq(pixel(0, 0), 0xf800, 'ARGB4444 channel order')
  eq(pixel(1, 0), 0x73bf, 'ARGB4444 alpha blend')
  eq(pixel(2, 0), 0xffff, 'ARGB4444 zero alpha')

  -- Palette field 7 is packed YUV (Y0,U,Y1,V); neutral chroma gives grey.
  clear(); sprite(0, 0, 0x703)
  m:write_u32(source, 0x80008000 | 0xff) -- white, black
  go()
  eq(pixel(0, 0), 0xffff, 'YUV sprite first pixel')
  eq(pixel(1, 0), 0x0000, 'YUV sprite second pixel')

  -- Palette field 15 is an 8-bit index with a 6-bit opacity above it.
  clear(); sprite(0, 0, 0xf03)
  reg(0xe8, 0x10); m:write_u32(ppu + 0x1004, 0x7c00) -- bank 0 entry 1: red
  for i = 0, 31 do m:write_u32(source + i * 4, 0x40014001) end
  m:write_u32(source, 0x60013f01) -- solid, then 32/63
  go()
  eq(pixel(0, 0), 0xf800, 'indexed alpha solid')
  eq(pixel(1, 0) >> 11, 31, 'indexed alpha blend keeps red')
  assert((pixel(1, 0) & 0x1f) > 12 and (pixel(1, 0) & 0x1f) < 18, 'indexed alpha blend level')
  eq(pixel(2, 0), 0xffff, 'indexed alpha clear')

  -- Zoom code 36 doubles a sprite and 16 halves it.
  for i = 0, 31 do m:write_u32(source + i * 4, 0xff00ff00) end
  clear(); sprite(0, 0, 0xb03); reg(0x1f8, 8); reg(0x108, 0x40193)
  m:write_u16(ppu + 0x2004, 36 << 10); go()
  eq(pixel(15, 15), 0xf800, 'zoom in extent')
  eq(pixel(16, 15), 0xffff, 'zoom in right edge')
  clear(); sprite(0, 0, 0xb03); reg(0x1f8, 8); reg(0x108, 0x40193)
  m:write_u16(ppu + 0x2004, 16 << 10); go()
  eq(pixel(3, 3), 0xf800, 'zoom out extent')
  eq(pixel(4, 3), 0xffff, 'zoom out right edge')

  -- Blend level (attribute 1 bits 8-13) is the sprite's opacity.
  clear(); sprite(0, 0, 0x4b03, 0x10); reg(0x1f8, 8); reg(0x108, 0x40117); go()
  eq(pixel(0, 0), 0xffff, 'blend level 0')
  clear(); sprite(0, 0, 0x4b03, 0x3f10); reg(0x1f8, 8); reg(0x108, 0x40117); go()
  eq(pixel(0, 0), 0xf800, 'blend level 63')
  reg(0x108, 0x40113)

  -- Packed YUV type 0 is Y0,U,Y1,V in DDR.  Neutral black and white
  -- are exact endpoints, avoiding color-conversion rounding assumptions.
  clear(); sprite(0, 0, 0x503); reg(0x1f8, 8); reg(0x1fc, 0x581)
  m:write_u32(source + 8, 0xffffff00); m:write_u32(source + 12, 0xffffff00)
  for i = 0, 720 * 408 - 1, 2 do m:write_u32(fb + i * 2, 0x80008000) end
  m:write_u32(source, 0xffffffff); m:write_u32(source + 4, 0xffffffff)
  go()
  eq(m:read_u32(fb), 0x80ff80ff, 'YUV white pair')
  eq(m:read_u32(fb + 4), 0x80008000, 'YUV transparent pair')
 end)
 if ok then print('GPM453X PPU TESTS PASSED')
 else print('GPM453X PPU TESTS FAILED: ' .. tostring(err)) end
 manager.machine:exit()
end)
