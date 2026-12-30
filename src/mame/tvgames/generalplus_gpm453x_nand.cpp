// license:BSD-3-Clause
// copyright-holders:David Haywood


/*****************************************************************************

    ARM Cortex M4F based GPM453x series chips

    all game data is stored on a NAND

    both games here are on HDMI sticks

    These likely boot from an internal ROM so will need bootstrapping without
    a dump of it

    LeapLand Adventures - GPM4530A
    PAW Patrol - GPM4532C

*****************************************************************************/


#include "emu.h"

#include "cpu/armcortex/armm.h"
#include "machine/i2chle.h"

#include "screen.h"
#include "speaker.h"


DECLARE_DEVICE_TYPE(GPM453X_DISPLAY_EDID, device_t)


namespace {

inline uint32_t ppu_mem_read32(const uint8_t *p)
{
	return p[0] | (p[1] << 8) | (p[2] << 16) | (p[3] << 24);
}

inline void ppu_mem_write32(uint8_t *p, uint32_t data, uint32_t mem_mask)
{
	uint32_t v = (ppu_mem_read32(p) & ~mem_mask) | (data & mem_mask);
	p[0] = uint8_t(v);
	p[1] = uint8_t(v >> 8);
	p[2] = uint8_t(v >> 16);
	p[3] = uint8_t(v >> 24);
}

// The attached television, as far as the DDC channel of the HDMI port shows it: a
// generic 1280x720 60Hz display.  Not dumped from real hardware.  The US firmware
// waits at startup until it has read a valid EDID.
class gpm453x_display_edid_device : public device_t, public i2c_hle_interface
{
public:
	gpm453x_display_edid_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock = 0);

protected:
	virtual void device_start() override ATTR_COLD { }
	virtual uint8_t read_data(uint16_t offset) override { return s_edid[offset & 0x7f]; }
	virtual const char *get_tag() override { return tag(); }

private:
	static const uint8_t s_edid[128];
};

const uint8_t gpm453x_display_edid_device::s_edid[128] =
{
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00, 0x34, 0x2d, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x01, 0x1f, 0x01, 0x03, 0x80, 0x00, 0x00, 0x78, 0x0a, 0xee, 0x91, 0xa3, 0x54, 0x4c, 0x99, 0x26,
	0x0f, 0x50, 0x54, 0x20, 0x00, 0x00, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x1d, 0x00, 0x72, 0x51, 0xd0, 0x1e, 0x20, 0x6e, 0x28,
	0x55, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x3b, 0x3d, 0x2c,
	0x2e, 0x08, 0x00, 0x0a, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0xfc, 0x00, 0x4d,
	0x41, 0x4d, 0x45, 0x20, 0x37, 0x32, 0x30, 0x70, 0x0a, 0x20, 0x20, 0x20, 0x00, 0x00, 0x00, 0x10,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xc2,
};

gpm453x_display_edid_device::gpm453x_display_edid_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	device_t(mconfig, GPM453X_DISPLAY_EDID, tag, owner, clock),
	i2c_hle_interface(mconfig, *this, 0x50)
{
}

class generalplus_gpm453x_game_state : public driver_device
{
public:
	generalplus_gpm453x_game_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_screen(*this, "screen"),
		m_edid(*this, "edid"),
		m_joy(*this, "JOY")
	{ }

	void gpm453x(machine_config &config) ATTR_COLD;

	void init_gpm453x();
	void init_leaplandu();
	void init_leappawp();

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void arm_map(address_map &map) ATTR_COLD;

	required_device<armm_cpu_device> m_maincpu;
	required_device<screen_device> m_screen;
	required_device<gpm453x_display_edid_device> m_edid;
	required_ioport m_joy;

	uint32_t screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

private:
	uint32_t timer_counter_r();
	void     debug_tx_w(uint8_t data);
	uint32_t uart_r(unsigned channel, offs_t offset);
	void     uart_w(unsigned channel, offs_t offset, uint32_t data, uint32_t mem_mask = ~0U);
	uint32_t uart0_r(offs_t offset) { return uart_r(0, offset); }
	void     uart0_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0U) { uart_w(0, offset, data, mem_mask); }
	uint32_t uart1_r(offs_t offset) { return uart_r(1, offset); }
	void     uart1_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0U) { uart_w(1, offset, data, mem_mask); }
	uint32_t uart2_r(offs_t offset) { return uart_r(2, offset); }
	void     uart2_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0U) { uart_w(2, offset, data, mem_mask); }
	uint32_t adc_r(offs_t offset);
	// PPU register window (0xD0500000-0xD0506FFF): control regs, palette RAM,
	// sprite attribute RAM, extended sprite attribute RAM
	uint32_t ppu_r(offs_t offset);
	void     ppu_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0U);
	void     ppu_reg_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	void     ppu_composite();
	void     ppu_display_size(int &width, int &height) const;
	uint8_t  ppu_ram_read8(uint32_t addr) const;
	uint16_t ppu_ram_read16(uint32_t addr) const;
	uint32_t ppu_ram_read32(uint32_t addr) const;
	void     ppu_ram_write32(uint32_t addr, uint32_t data);
	uint32_t sd_r(unsigned channel, offs_t offset);
	void     sd_w(unsigned channel, offs_t offset, uint32_t data, uint32_t mem_mask = ~0U);
	uint32_t sd0_r(offs_t offset) { return sd_r(0, offset); }
	void     sd0_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0U) { sd_w(0, offset, data, mem_mask); }
	uint32_t sd1_r(offs_t offset) { return sd_r(1, offset); }
	void     sd1_w(offs_t offset, uint32_t data, uint32_t mem_mask = ~0U) { sd_w(1, offset, data, mem_mask); }
	uint8_t  spi_rtc_r(offs_t offset);
	void     spi_rtc_w(offs_t offset, uint8_t data);
	uint32_t spi1_r(offs_t offset);
	void     spi1_w(offs_t offset, uint32_t data);
	void     rf_build_frame();
	uint32_t extint_r();
	void     extint_w(uint32_t data);
	TIMER_CALLBACK_MEMBER(rf_packet_tick);
	void nand_init(int blocksize, int blocksize_stripped);
	void nand_correct_2k(uint32_t start, uint32_t length);
	void bootstrap();

	// NAND controller registers (0xD0900140-0xD090015F)
	uint32_t nand_r(offs_t offset);
	void     nand_w(offs_t offset, uint32_t data);
	// NAND DMA engine (0xD0900000-0xD090000F)
	uint32_t nand_dma_r(offs_t offset);
	void     nand_dma_w(offs_t offset, uint32_t data);
	// System DMA descriptor registers (0x1FFE001C, 0x1FFE0020) — intercept to copy page data
	uint32_t dma_len_r();
	void     dma_len_w(uint32_t data);
	uint32_t dma_trigger_r();
	void     dma_trigger_w(uint32_t data);

	std::vector<uint8_t> m_strippedrom;

	// Addresses that depend on the firmware build
	struct firmware_layout
	{
		uint32_t runtime_src;       // offset in the data-only NAND image
		uint32_t runtime_size;
		uint32_t fapp_src;          // offset in the data-only NAND image
		uint32_t fapp_size;         // 0 if the firmware loads it itself
		uint32_t bch_ok;            // BCH status getter
		uint32_t nand_lock;
		uint32_t framebuffer_table;
		uint32_t current_buffer_index;
		uint8_t rf_cs_port;         // which m_rf_gpio register selects the RF module
		uint8_t rf_cs_bit;
	};
	static constexpr firmware_layout LAYOUT_UK = { 0x5c0200, 0x12a600, 0x7d90000, 0x15996c, 0x2fbf8, 0x2731c, 0x13d6a0, 0x13d608, 0, 8 };
	static constexpr firmware_layout LAYOUT_US = { 0x5c0200, 0x12be00, 0x7bc7000, 0x159cac, 0x30254, 0x27978, 0x13ed24, 0x13ec8c, 0, 8 };
	static constexpr firmware_layout LAYOUT_PAWP = { 0x2e0200, 0x15ce00, 0, 0, 0x30dec, 0x28510, 0x16fe10, 0x16fd78, 1, 10 };
	firmware_layout const *m_layout = &LAYOUT_UK;
	uint8_t *m_ram = nullptr;

	// Raw NAND image (main + spare interleaved)
	uint32_t m_nand_raw_page = 0x1100;
	uint8_t *m_nandrom      = nullptr;
	uint32_t m_nandrom_size = 0;
	uint8_t  m_nand_id[6]   = { 0x98, 0xdc, 0x90, 0x26, 0x76, 0x16 }; // Toshiba TC58NVG2S0H

	// NAND controller state
	enum : uint8_t { NF_FIFO_NONE, NF_FIFO_ID, NF_FIFO_STATUS, NF_FIFO_DATA };
	uint32_t m_nand_addrl   = 0;   // R_NF_ADDRL 0xD0900148 (column)
	uint32_t m_nand_addrh   = 0;   // R_NF_ADDRH 0xD090014C (page/row)
	uint32_t m_nand_page    = 0;   // page latched when a read is armed (CMD=0x30)
	uint32_t m_nand_pos     = 0;   // current byte position within the raw page
	uint8_t  m_nand_fifo    = NF_FIFO_NONE;
	int      m_nand_id_pos  = 0;
	bool     m_nand_armed   = false; // page data valid (like a real chip: only after 00h..30h)

	// System (AXI) DMA descriptor at 0x1FFE001C/0x1FFE0020 (sub_18CC8) — used by
	// the RF/joypad driver among others; we do not return any data
	uint32_t m_dma_length   = 0;   // length word at 0x1FFE001C
	uint32_t m_dma_trigger  = 0;   // destination | flags at 0x1FFE0020

	// NAND DMA engine (0xD0900000-0xD090000F) — transfers page data to/from RAM
	uint32_t m_nand_dma_ctrl = 0;
	uint32_t m_nand_dma_dest = 0;
	uint32_t m_nand_dma_size = 0;

	// UART0/1/2 register files (data, RX status, control, baud, IRQ status,
	// FIFO control, TX delay, and IRDA registers).
	uint32_t m_uart_regs[3][10] = { };

	// SPI RTC stub (EXT_RTC at 0xC0050000)
	uint8_t  m_spi_cmd  = 0;
	uint8_t  m_spi_ctrl = 0;
	uint8_t  m_spi_status_reg = 0;

	// SPI1 (0xC00A0000) — the RF joypad module.  Register accesses are 3 bytes,
	// full-duplex interleaved: register | read bit, then a 16-bit value.  GPIO
	// 0xC0000044 bit 8 is the module's chip select and delimits transactions.
	template <unsigned Port> void rf_gpio_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t m_rf_gpio[2]  = { }; // 0xC0000044, 0xC0000064
	uint8_t  m_rf_regs[0x80][2] = { };
	uint8_t  m_spi1_cmd    = 0; // first TX byte of the transaction
	int      m_spi1_tx_pos = 0; // bytes sent since chip select
	int      m_spi1_rx_pos = 0; // bytes received since chip select

	// RF packet reader (sub_1AAE8): three back-to-back SPI transfers per poll —
	// 0xB2 command byte, then one byte that returns the frame length, then that
	// many bytes of frame.  m_rf_phase tracks position across the transfers.
	uint8_t  m_rf_frame[13] = { };
	bool     m_rf_active = false;
	uint8_t  m_rf_pos    = 0; // index of the next byte the module will shift out

	// External interrupt control (0xD0100020) for the RF module's data-ready
	// line: bit 2 enables, bit 5 selects edge mode, bit 8 latches the request
	// and is write-1-to-clear.  IRQ13_Handler tests bit 8, clears it, then
	// calls the handler LibJoypad_RfControlTask registered.
	uint32_t   m_extint_ctrl = 0;
	uint32_t ddc_gpio_r(offs_t offset);
	void     ddc_gpio_w(offs_t offset, uint32_t data, uint32_t mem_mask);
	uint32_t   m_ddc_gpio[4]  = { }; // 0xC0000020: input, output, direction, attribute
	int        m_ddc_sda      = 1;   // driven by the display
	emu_timer *m_rf_timer    = nullptr;
	// PPU (0xD0500000-0xD0506FFF), from GPM4 SDK driver_l1/inc/drv_l1_sfr.h /
	// gplib/ppu.  Control regs word-addressed 0xD0500000-0xD0500FFF; palette
	// RAM (16 paged banks x 256 dword RGB555 entries), sprite RAM (1024 x 16
	// bytes), extended sprite attribute RAM (1024 x 4 bytes) stored as byte
	// arrays so DMA copies land on exact struct layout.
	uint32_t m_ppu_regs[0x400] = { };
	uint8_t  m_ppu_palette[0x4000] = { }; // 16 banks, 256 dword entries per bank
	uint8_t  m_ppu_sprite_ram[0x4000] = { };
	uint8_t  m_ppu_sprite_ext_ram[0x1000] = { };
	std::array<std::vector<rgb_t>, 3> m_ppu_rgb_cache;
	std::array<std::vector<uint32_t>, 3> m_ppu_native_cache;
	uint32_t m_ppu_rgb_cache_addr[3] = { };
	unsigned m_ppu_rgb_cache_next = 0;
	std::vector<unsigned> m_ppu_scale_x;
	std::vector<unsigned> m_ppu_scale_y;
	int m_ppu_scale_source_width = 0;
	int m_ppu_scale_source_height = 0;
	uint32_t m_sd_regs[2][0x400] = { };
};


void generalplus_gpm453x_game_state::arm_map(address_map &map)
{
	map(0x00000000, 0x01ffffff).ram(); // 32MB embedded DDR
	// 128KB local memory (LDM).  The size is from the datasheet; the base is inferred
	// from the US firmware, which runs clock and flash-safe code from 0x1fff6000.
	map(0x1FFF0000, 0x2000FFFF).ram();
	// System DMA descriptor registers — intercept to copy page data when triggered
	map(0x1FFE001C, 0x1FFE001F).rw(FUNC(generalplus_gpm453x_game_state::dma_len_r),     FUNC(generalplus_gpm453x_game_state::dma_len_w));
	map(0x1FFE0020, 0x1FFE0023).rw(FUNC(generalplus_gpm453x_game_state::dma_trigger_r), FUNC(generalplus_gpm453x_game_state::dma_trigger_w));
	map(0xC0000000, 0xCFFFFFFF).noprw(); // GPM4 peripherals (GPIO/Timer/UART/NAND/SPU/etc.)
	map(0xC0000044, 0xC0000047).lr32(NAME([this]() { return m_rf_gpio[0]; })).w(FUNC(generalplus_gpm453x_game_state::rf_gpio_w<0>)); // GPIO — LeapLand RF module chip select (bit 8), reset (bit 7)
	map(0xC0000064, 0xC0000067).lr32(NAME([this]() { return m_rf_gpio[1]; })).w(FUNC(generalplus_gpm453x_game_state::rf_gpio_w<1>)); // GPIO — PAW Patrol RF module chip select (bit 10), reset (bit 15)
	// GPIO data 0xC0000060: bit7 = HDMI hot-plug detect (Base_Main init blinks
	// forever until set), bit0 = NAND busy line (must read clear), bit9 = RF
	// module packet-ready (LibJoypad_RfControlTask's sub_1AAD8 gates every
	// receive on it; with it clear the link state machine can never advance
	// past its probe state).  The pad transmits continuously, so a packet is
	// always available -- the guest task's own 10ms loop delay paces polling.
	// PAW Patrol has packet-ready on bit 14 instead.
	map(0xC0000060, 0xC0000063).lr32(NAME([]() { return 0x4280; })).nopw();
	map(0xC0000020, 0xC000002F).rw(FUNC(generalplus_gpm453x_game_state::ddc_gpio_r), FUNC(generalplus_gpm453x_game_state::ddc_gpio_w)); // GPIO — HDMI DDC
	// R_SYSMONI_CTRL bit 1 gates the resident firmware's debug-print path.
	map(0xC0000140, 0xC0000143).lr32(NAME([]() { return 0x02; })).nopw();
	map(0xC0020070, 0xC0020073).r(FUNC(generalplus_gpm453x_game_state::timer_counter_r)); // free-running timer counter
	map(0xC0060000, 0xC0060027).rw(FUNC(generalplus_gpm453x_game_state::uart0_r), FUNC(generalplus_gpm453x_game_state::uart0_w)); // UART0
	map(0xC0070000, 0xC0070027).rw(FUNC(generalplus_gpm453x_game_state::uart1_r), FUNC(generalplus_gpm453x_game_state::uart1_w)); // UART1
	map(0xC0080000, 0xC0080027).rw(FUNC(generalplus_gpm453x_game_state::uart2_r), FUNC(generalplus_gpm453x_game_state::uart2_w)); // UART2
	map(0xC0050000, 0xC005FFFF).rw(FUNC(generalplus_gpm453x_game_state::spi_rtc_r), FUNC(generalplus_gpm453x_game_state::spi_rtc_w)); // SPI RTC (EXT_RTC_BASE)
	map(0xC00A0000, 0xC00AFFFF).rw(FUNC(generalplus_gpm453x_game_state::spi1_r), FUNC(generalplus_gpm453x_game_state::spi1_w)); // SPI1 — RF joypad module
	map(0xC00D0000, 0xC00DFFFF).r(FUNC(generalplus_gpm453x_game_state::adc_r)).nopw(); // ADC (MADC) — return done status so conversion polls exit
	map(0xC0250000, 0xC0250FFF).rw(FUNC(generalplus_gpm453x_game_state::sd0_r), FUNC(generalplus_gpm453x_game_state::sd0_w));
	map(0xC0260000, 0xC0260FFF).rw(FUNC(generalplus_gpm453x_game_state::sd1_r), FUNC(generalplus_gpm453x_game_state::sd1_w));
	map(0xD0000000, 0xDFFFFFFF).noprw(); // GPM4 extended peripherals
	map(0xD0100020, 0xD0100023).rw(FUNC(generalplus_gpm453x_game_state::extint_r), FUNC(generalplus_gpm453x_game_state::extint_w)); // external interrupt — RF data-ready
	map(0xD0500000, 0xD0506FFF).rw(FUNC(generalplus_gpm453x_game_state::ppu_r), FUNC(generalplus_gpm453x_game_state::ppu_w)); // PPU: control regs, palette, sprite attribute RAM
	map(0xD0900000, 0xD090000F).rw(FUNC(generalplus_gpm453x_game_state::nand_dma_r), FUNC(generalplus_gpm453x_game_state::nand_dma_w)); // NAND DMA engine
	map(0xD0900140, 0xD090015F).rw(FUNC(generalplus_gpm453x_game_state::nand_r),     FUNC(generalplus_gpm453x_game_state::nand_w));     // NAND controller registers
}

uint8_t generalplus_gpm453x_game_state::spi_rtc_r(offs_t offset)
{
	switch (offset)
	{
		case 0x10: // status — always report ready (bit0=1) so polls never time out
			return 1;

		case 0x14: // RX data — return value based on last command
			switch (m_spi_cmd)
			{
				case  2: return 0x15; // device ID — firmware requires exactly 0x15
				case 48: return 0x00; // seconds  (BCD 00)
				case 49: return 0x00; // minutes  (BCD 00)
				case 50: return 0x01; // hours    (BCD 01)
				case 51: return 0x01; // days     (BCD 01)
				case 52: return 0x01; // months   (BCD 01)
				case 53: return 0x00; // years    (BCD 00)
				case 80: return m_spi_status_reg; // alarm/status register
				default: return 0x00;
			}

		case 0x0c: return m_spi_ctrl;
		default:   return 0x00;
	}
}

void generalplus_gpm453x_game_state::spi_rtc_w(offs_t offset, uint8_t data)
{
	switch (offset)
	{
		case 0x04: m_spi_cmd  = data; break; // command register
		case 0x0c: m_spi_ctrl = data; break; // control — track so reads see correct value

		// cmd 0x50 (80) = alarm/status register — firmware read-modify-writes it
		case 0x08:
			if (m_spi_cmd == 80)
				m_spi_status_reg = data;
			break;

		default: break;
	}
}

// Build one RF button report.  Frame layout, taken from the runtime's reader
// (sub_1AAE8) and validator (sub_1AB74):
//
//   [0]      frame length, must be 12
//   [1..4]   pad address; latched on first contact and memcmp'd on every later
//            frame, so any stable value works
//   [5..7]   'a','2','z' magic
//   [8]      frame type: 'p' button report, 'z' pairing request
//   [9..10]  16-bit button word, little endian
//   [11]     passed to sub_1CA50 (link quality / pad LED state)
//   [12]     checksum: seed with the length, then for each of [1..11]
//            sum = (sum ^ byte) + 1
void generalplus_gpm453x_game_state::rf_build_frame()
{
	uint16_t const buttons = m_joy->read() & 0x1ff;

	m_rf_frame[0]  = 12;
	m_rf_frame[1]  = 0x4c; // pad address
	m_rf_frame[2]  = 0x46;
	m_rf_frame[3]  = 0x30;
	m_rf_frame[4]  = 0x31;
	m_rf_frame[5]  = 'a';
	m_rf_frame[6]  = '2';
	m_rf_frame[7]  = 'z';
	m_rf_frame[8]  = 'p';
	m_rf_frame[9]  = buttons & 0xff;
	m_rf_frame[10] = (buttons >> 8) & 0xff;
	m_rf_frame[11] = 0;

	uint8_t sum = m_rf_frame[0];
	for (int i = 1; i <= 11; i++)
		sum = uint8_t((sum ^ m_rf_frame[i]) + 1);
	m_rf_frame[12] = sum;
}

uint32_t generalplus_gpm453x_game_state::spi1_r(offs_t offset)
{
	if (offset == 3) // +0x0C status: bit 2 = RX-ready; always set so polls exit
		return 0x4;

	if (offset == 4) // +0x10 RX data
	{
		// A poll started by 0xB2 shifts out one reply to the command byte
		// itself, then the frame length, then the frame.
		if (m_rf_active)
		{
			uint8_t resp;
			if (m_rf_pos == 0)
				resp = 0;                       // reply to the 0xB2 command byte, discarded
			else if (m_rf_pos == 1)
				resp = m_rf_frame[0];           // frame length
			else
				resp = m_rf_frame[m_rf_pos - 1];

			if (++m_rf_pos > 13)
				m_rf_active = false;
			return resp;
		}

		// The byte clocked in with the command is a dummy.  The firmware reads
		// back what it wrote: 0x21 and 0x1b to finish initialisation, then 0x20
		// whenever no packet has arrived for a second, to decide whether the
		// module needs initialising again.
		int const pos = m_spi1_rx_pos++;
		uint8_t const resp = (BIT(m_spi1_cmd, 7) && (pos == 1 || pos == 2)) ? m_rf_regs[m_spi1_cmd & 0x7f][pos - 1] : 0;
		return resp;
	}

	return 0;
}

void generalplus_gpm453x_game_state::spi1_w(offs_t offset, uint32_t data)
{
	if (offset == 2) // +0x08 TX data
	{
		int const pos = m_spi1_tx_pos++;
		if (pos == 0 && (data & 0xff) == 0xb2)
		{
			// Sample the pad once per poll so every byte of the frame, the
			// checksum included, describes the same instant.
			rf_build_frame();
			m_rf_active = true;
			m_rf_pos    = 0;
			return;
		}
		if (m_rf_active)
			return; // the rest of the poll transmits padding

		if (pos == 0)
			m_spi1_cmd = data & 0xff; // latch command/register byte
		else if (pos <= 2 && !BIT(m_spi1_cmd, 7))
			m_rf_regs[m_spi1_cmd][pos - 1] = data & 0xff;
	}
}

template <unsigned Port>
void generalplus_gpm453x_game_state::rf_gpio_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	uint32_t const old = m_rf_gpio[Port];
	COMBINE_DATA(&m_rf_gpio[Port]);
	if (Port == m_layout->rf_cs_port && BIT(old & ~m_rf_gpio[Port], m_layout->rf_cs_bit))
	{
		// selected: start a new transaction
		m_spi1_tx_pos = m_spi1_rx_pos = 0;
		m_rf_active = false;
	}
}

// The firmware bit-bangs the HDMI port's DDC channel: bit 4 is SCL, bit 5 is SDA.
// PAW Patrol polls bit 8 for a connected display before it starts.
uint32_t generalplus_gpm453x_game_state::ddc_gpio_r(offs_t offset)
{
	if (offset != 0)
		return m_ddc_gpio[offset];

	uint32_t const released = ~m_ddc_gpio[2] | m_ddc_gpio[1]; // pulled up when not driven low
	return 0x100 | (released & 0x10) | ((BIT(released, 5) & m_ddc_sda) << 5);
}

void generalplus_gpm453x_game_state::ddc_gpio_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	COMBINE_DATA(&m_ddc_gpio[offset]);
	uint32_t const released = ~m_ddc_gpio[2] | m_ddc_gpio[1];
	m_edid->sda_write(BIT(released, 5));
	m_edid->scl_write(BIT(released, 4));
}

uint32_t generalplus_gpm453x_game_state::extint_r()
{
	return m_extint_ctrl;
}

void generalplus_gpm453x_game_state::extint_w(uint32_t data)
{
	// Writing bit 8 back clears the latched request; the other bits are plain
	// control.  The runtime's handler clears it with a read-modify-write OR,
	// so the value written carries the enable bits too.
	uint32_t const pending = m_extint_ctrl & ~data & 0x100u;
	m_extint_ctrl = (data & ~0x100u) | pending;
	if (!pending)
		m_maincpu->set_input_line(armm_cpu_device::INPUT_LINE_IRQ0 + 13, CLEAR_LINE);
}

// The pad transmits continuously; the module raises its data-ready line once
// per received packet.  100Hz is the rate the runtime's link timeouts are
// scaled for (it drops the link after 4000 of its own ticks without one).
TIMER_CALLBACK_MEMBER(generalplus_gpm453x_game_state::rf_packet_tick)
{
	if (!BIT(m_extint_ctrl, 2)) // interrupt not enabled yet
		return;

	m_extint_ctrl |= 0x100;
	m_maincpu->set_input_line(armm_cpu_device::INPUT_LINE_IRQ0 + 13, ASSERT_LINE);
}

// NAND controller registers (0xD0900140-0xD090015F, 32-bit dword offsets)
//   offset 0 → 0xD0900140 R_NF_CTRL:      read bit15=controller ready/done
//   offset 1 → 0xD0900144 R_NF_CMD:       NAND opcode (0xFF/0x90/0x00/0x30/0xE0/0x70/...)
//   offset 2 → 0xD0900148 R_NF_ADDRL:     column (byte offset within page)
//   offset 3 → 0xD090014C R_NF_ADDRH:     page (row) number
//   offset 4 → 0xD0900150 R_NF_DATA:      byte-by-byte FIFO read
//   offset 5 → 0xD0900154 R_NF_ADDR_CTRL: address cycle count — ignored
//
// The firmware issues real NAND opcodes: 0xFF reset, 0x90 read-ID, 0x00+addr+0x30
// page read (large-page protocol), 0xE0 random-data-output (column change), 0x70
// status, 0x60/0xD0 erase, 0x80/0x10 program. Like a real large-page chip, a bare
// CMD=0x00 does not deliver data — the boot-header scan relies on its 512-byte
// small-page read attempts failing so that it falls through to the 0x30 protocol.
uint32_t generalplus_gpm453x_game_state::nand_r(offs_t offset)
{
	switch (offset)
	{
		case 0: // R_NF_CTRL — bit 15 = ready; all operations complete instantly
			return 0x8000u;

		case 4: // R_NF_DATA — byte FIFO
			switch (m_nand_fifo)
			{
				case NF_FIFO_ID:
					return m_nand_id[m_nand_id_pos++ % 6];
				case NF_FIFO_STATUS:
					return 0xe0; // ready | cache ready | not write-protected, pass
				case NF_FIFO_DATA:
				{
					uint32_t idx = m_nand_page * m_nand_raw_page + m_nand_pos;
					m_nand_pos++;
					return (m_nand_armed && idx < m_nandrom_size) ? m_nandrom[idx] : 0xffu;
				}
				default:
					return 0xff;
			}

		default: return 0;
	}
}

void generalplus_gpm453x_game_state::nand_w(offs_t offset, uint32_t data)
{
	switch (offset)
	{
		case 1: // R_NF_CMD
			switch (data & 0xff)
			{
				case 0xff: // reset
					m_nand_armed = false;
					m_nand_fifo  = NF_FIFO_NONE;
					break;
				case 0x90: // read ID
					m_nand_fifo   = NF_FIFO_ID;
					m_nand_id_pos = 0;
					break;
				case 0x70: // read status
					m_nand_fifo = NF_FIFO_STATUS;
					break;
				case 0x00: // read setup (address latch only — no data until 0x30)
					m_nand_armed = false;
					m_nand_fifo  = NF_FIFO_NONE;
					break;
				case 0x30: // read confirm — arm page data at (ADDRH, ADDRL)
					m_nand_armed = true;
					m_nand_fifo  = NF_FIFO_DATA;
					m_nand_page  = m_nand_addrh;
					m_nand_pos   = m_nand_addrl & 0xffff;
					osd_printf_info("NAND-CMD30 pc=%08x page=%05x pos=%04x\n",
						m_maincpu->pc(), m_nand_page, m_nand_pos);
					break;
				case 0xe0: // random data output — change column within current page
					m_nand_pos = m_nand_addrl & 0xffff;
					break;
				default: // erase/program/etc. — no write-back support
					m_nand_armed = false;
					m_nand_fifo  = NF_FIFO_NONE;
					break;
			}
			break;
		case 2: m_nand_addrl = data; break; // R_NF_ADDRL
		case 3: m_nand_addrh = data; break; // R_NF_ADDRH
		default: break; // R_NF_ADDR_CTRL and others: ignore
	}
}

// NAND DMA engine (0xD0900000-0xD090000F) — transfers page data to/from RAM
//   offset 0 → 0xD0900000 ctrl:  bit0=start/busy (self-clearing), bit1=direction
//                                (0=NAND→RAM), bit2/bit3=IRQ enable/ack
//   offset 1 → 0xD0900004 dest:  RAM address
//   offset 2 → 0xD0900008 size:  byte count
uint32_t generalplus_gpm453x_game_state::nand_dma_r(offs_t offset)
{
	switch (offset)
	{
		case 0: return m_nand_dma_ctrl & ~1u; // bit 0 clears when DMA completes
		case 1: return m_nand_dma_dest;
		case 2: return m_nand_dma_size;
		default: return 0;
	}
}

void generalplus_gpm453x_game_state::nand_dma_w(offs_t offset, uint32_t data)
{
	switch (offset)
	{
		case 0:
			m_nand_dma_ctrl = data & ~1u; // DMA completes instantly
			osd_printf_info("NAND-DMA-CTRL pc=%08x data=%08x page=%05x dest=%08x size=%04x\n",
				m_maincpu->pc(), data, m_nand_page, m_nand_dma_dest, m_nand_dma_size);
			// The completion signal is level-sensitive.  The firmware acknowledges
			// it by writing bit 3 after entering the ISR.
			if (data & 8)
				m_maincpu->set_input_line(armm_cpu_device::INPUT_LINE_IRQ0 + 47, CLEAR_LINE);
			if (data & 1)
			{
				if (!(data & 2)) // NAND→RAM
				{
					address_space &mem = m_maincpu->space(AS_PROGRAM);
					uint32_t src = m_nand_page * m_nand_raw_page + m_nand_pos;
					static int dma_count = 0;
					if (dma_count++ < 32)
						osd_printf_info("NAND-DMA[%d] pc=%08x page=%05x pos=%04x dest=%08x size=%04x src_off=%08x first4=%02x%02x%02x%02x\n",
							dma_count, m_maincpu->pc(), m_nand_page, m_nand_pos, m_nand_dma_dest, m_nand_dma_size, src,
							(m_nand_armed && src+0 < m_nandrom_size) ? m_nandrom[src+0] : 0xff,
							(m_nand_armed && src+1 < m_nandrom_size) ? m_nandrom[src+1] : 0xff,
							(m_nand_armed && src+2 < m_nandrom_size) ? m_nandrom[src+2] : 0xff,
							(m_nand_armed && src+3 < m_nandrom_size) ? m_nandrom[src+3] : 0xff);
					for (uint32_t i = 0; i < m_nand_dma_size; i++)
					{
						uint8_t b = (m_nand_armed && src + i < m_nandrom_size) ? m_nandrom[src + i] : 0xffu;
						mem.write_byte(m_nand_dma_dest + i, b);
					}
					// This lands straight in guest RAM through the address
					// space, so it never trips the CPU's block-cache store
					// barrier -- and it is how executable content (the FAPP
					// overlay among it) gets loaded in the first place.
					m_maincpu->invalidate_code_range(m_nand_dma_dest, m_nand_dma_size);
					m_nand_pos += m_nand_dma_size;
				}
				// completion interrupt (NVIC IRQ 47, enabled by the NAND HAL via
				// ISER1 bit 15) — its ISR acks bit3 and gives the transfer semaphore
				m_maincpu->set_input_line(armm_cpu_device::INPUT_LINE_IRQ0 + 47, ASSERT_LINE);
			}
			break;
		case 1: m_nand_dma_dest = data; break;
		case 2: m_nand_dma_size = data; break;
		default: break;
	}
}

// System (AXI) DMA descriptor at 0x1FFE001C/0x1FFE0020 (written by sub_18CC8)
// sub_18CC8(dest_buf, length):
//   [0x1FFE001C] = length        (m_dma_length)
//   [0x1FFE0020] = dest | 0x80000001  (m_dma_trigger)
// General-purpose async DMA used by the RF/joypad driver (and possibly others).
// We complete the transfer without delivering any data — the RF receive buffer
// stays empty, which the driver treats as "no packet".

uint32_t generalplus_gpm453x_game_state::dma_len_r()     { return m_dma_length; }
void     generalplus_gpm453x_game_state::dma_len_w(uint32_t data) { m_dma_length = data; }

uint32_t generalplus_gpm453x_game_state::dma_trigger_r() { return m_dma_trigger; }
void     generalplus_gpm453x_game_state::dma_trigger_w(uint32_t data)
{
	m_dma_trigger = data;
}

uint32_t generalplus_gpm453x_game_state::timer_counter_r()
{
	// 16-bit free-running counter; the runtime's delay routine waits for an
	// 0x2ED-tick delta (with 16-bit wraparound), so tick at ~1MHz
	return (uint32_t)m_maincpu->total_cycles() / 194 & 0xffff;
}

void generalplus_gpm453x_game_state::debug_tx_w(uint8_t data)
{
	osd_printf_info("%c", data);
}

uint32_t generalplus_gpm453x_game_state::uart_r(unsigned channel, offs_t offset)
{
	if (offset >= 10)
		return 0;

	// IRQ status: transmitter is empty and never full/busy; receiver is empty.
	// The SDK's blocking output routine waits while TX_FULL (bit 5) is set.
	if (offset == 4)
		return 0x00000090;

	return m_uart_regs[channel][offset];
}

void generalplus_gpm453x_game_state::uart_w(unsigned channel, offs_t offset, uint32_t data, uint32_t mem_mask)
{
	if (offset >= 10)
		return;

	COMBINE_DATA(&m_uart_regs[channel][offset]);
	if (offset == 0 && (mem_mask & 0xff))
		osd_printf_info("%c", data & 0xff);
}

uint32_t generalplus_gpm453x_game_state::adc_r(offs_t offset)
{
	// MADC_CTRL (+0x04): return all bits set so any "conversion done" poll exits immediately.
	// DATA register (+0x08) and others: return a positive mid-scale value (12-bit ADC, ~half range).
	// The outer caller checks result > 0 (signed); returning 0xFFFFFFFF (-1) caused an infinite retry.
	if (offset == 1) // offset in dwords: dword 1 = byte offset 4 = MADC_CTRL
		return 0xffffffff;
	return 0x00000800; // positive mid-scale ADC reading
}

// PPU register/RAM window offsets, from GPM4 SDK driver_l1/inc/drv_l1_sfr.h
// (word index relative to 0xD0500000, i.e. byte_offset / 4)
static constexpr unsigned PPU_OFF_SPRITE_SEGMENT    = 0x088 / 4; // R_PPU_SPRITE_SEGMENT
static constexpr unsigned PPU_OFF_SPRITE_CTRL       = 0x108 / 4; // R_PPU_SPRITE_CTRL
static constexpr unsigned PPU_OFF_PALETTE_CTRL      = 0x0E8 / 4; // CPU palette page select in bits 2-3
static constexpr unsigned PPU_OFF_SPRITE_DMA_SOURCE = 0x1C0 / 4; // R_PPU_SPRITE_DMA_SOURCE
static constexpr unsigned PPU_OFF_SPRITE_DMA_TARGET = 0x1C4 / 4; // R_PPU_SPRITE_DMA_TARGET
static constexpr unsigned PPU_OFF_SPRITE_DMA_NUMBER = 0x1C8 / 4; // R_PPU_SPRITE_DMA_NUMBER
static constexpr unsigned PPU_OFF_FBO_ADDR          = 0x1E8 / 4; // R_PPU_FBO_ADDR
static constexpr unsigned PPU_OFF_FB_GO             = 0x1F0 / 4; // R_PPU_FB_GO
static constexpr unsigned PPU_OFF_FREE_SIZE         = 0x36C / 4; // R_FREE_SIZE

uint32_t generalplus_gpm453x_game_state::ppu_r(offs_t offset)
{
	uint32_t const byte_addr = offset * 4;
	if (byte_addr < 0x1000)
		return m_ppu_regs[offset];
	if (byte_addr < 0x2000)
		return ppu_mem_read32(&m_ppu_palette[((m_ppu_regs[PPU_OFF_PALETTE_CTRL] & 0xc) << 10) + byte_addr - 0x1000]);
	if (byte_addr < 0x6000)
		return ppu_mem_read32(&m_ppu_sprite_ram[byte_addr - 0x2000]);
	return ppu_mem_read32(&m_ppu_sprite_ext_ram[byte_addr - 0x6000]);
}

void generalplus_gpm453x_game_state::ppu_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	uint32_t const byte_addr = offset * 4;
	if (byte_addr < 0x1000)
		ppu_reg_w(offset, data, mem_mask);
	else if (byte_addr < 0x2000)
		ppu_mem_write32(&m_ppu_palette[((m_ppu_regs[PPU_OFF_PALETTE_CTRL] & 0xc) << 10) + byte_addr - 0x1000], data, mem_mask);
	else if (byte_addr < 0x6000)
		ppu_mem_write32(&m_ppu_sprite_ram[byte_addr - 0x2000], data, mem_mask);
	else
		ppu_mem_write32(&m_ppu_sprite_ext_ram[byte_addr - 0x6000], data, mem_mask);
}

void generalplus_gpm453x_game_state::ppu_reg_w(offs_t offset, uint32_t data, uint32_t mem_mask)
{
	COMBINE_DATA(&m_ppu_regs[offset]);

	if (offset == PPU_OFF_SPRITE_DMA_NUMBER)
	{
		// The shared PPU DMA targets internal RAM offsets.  The vendor SDK
		// writes offsets, while LeapLand writes full 0xd050xxxx addresses.
		// NUMBER encodes dword_count - 1 (0xfff copies all 1024 sprites).
		uint32_t const src = m_ppu_regs[PPU_OFF_SPRITE_DMA_SOURCE];
		uint32_t const dst = 0xd0500000 | (m_ppu_regs[PPU_OFF_SPRITE_DMA_TARGET] & 0x7fff);
		uint32_t const count_reg = m_ppu_regs[PPU_OFF_SPRITE_DMA_NUMBER];
		uint32_t const count = ((count_reg & 0xfff) + 1) * 4;
		address_space &mem = m_maincpu->space(AS_PROGRAM);
		for (uint32_t i = 0; i < count && dst + i < 0xd0507000; i++)
			mem.write_byte(dst + i, mem.read_byte(src + i));
		m_ppu_regs[PPU_OFF_SPRITE_DMA_NUMBER] = 0;
		static unsigned dma_log = 0;
		if (dma_log++ < 50)
			osd_printf_info("PPU-SPRITE-DMA pc=%08x src=%08x dst=%08x count_reg=%u bytes=%u\n",
				m_maincpu->pc(), src, dst, count_reg, count);
	}
	else if (offset == PPU_OFF_FB_GO)
	{
		if (data & 1)
			ppu_composite();
	}
	else
	{
		// Log each register offset only once - firmware does byte-wise
		// memset-style clears of large regions (e.g. the sprite DMA scratch
		// buffer at reg 0x800+) that would otherwise emit thousands of
		// near-identical osd_printf_info calls and tank emulation speed.
		static bool seen[0x400] = { };
		if (!seen[offset])
		{
			seen[offset] = true;
			osd_printf_info("PPU-REG pc=%08x reg=%03x data=%08x mask=%08x\n",
				m_maincpu->pc(), unsigned(offset * 4), data, mem_mask);
		}
	}
}

// PPU packed YUV names describe the dword from MSB to LSB.  Type 0
// (VYUY) therefore has Y0,U,Y1,V byte order in little-endian DDR.
static rgb_t ppu_rgb565(uint16_t pixel)
{
	return rgb_t(pal5bit(pixel >> 11), pal6bit(pixel >> 5), pal5bit(pixel));
}

static rgb_t ppu_rgb555(uint16_t pixel)
{
	return rgb_t(pal5bit(pixel >> 10), pal5bit(pixel >> 5), pal5bit(pixel));
}

static uint16_t ppu_pack_rgb565(rgb_t pixel)
{
	return ((pixel.r() >> 3) << 11) | ((pixel.g() >> 2) << 5) | (pixel.b() >> 3);
}

static inline rgb_t ATTR_FORCE_INLINE ppu_yuv_pixel(uint32_t pair, unsigned pixel, unsigned type)
{
	unsigned const ybyte = ((type & 1) ? 1 : 0) + pixel * 2;
	unsigned const ubyte = ((type & 1) ? 0 : 1) ^ ((type & 2) ? 2 : 0);
	int const y = uint8_t(pair >> (ybyte * 8));
	int const u = uint8_t(pair >> (ubyte * 8)) - 128;
	int const v = uint8_t(pair >> ((ubyte ^ 2) * 8)) - 128;
	// Full-range YCbCr: the runtime clears DDR with Y=0, U=V=128.
	return rgb_t(std::clamp(y + ((359 * v + 128) >> 8), 0, 255),
		std::clamp(y - ((88 * u + 183 * v + 128) >> 8), 0, 255),
		std::clamp(y + ((454 * u + 128) >> 8), 0, 255));
}

static uint32_t ppu_pack_yuv(rgb_t p0, rgb_t p1, unsigned type)
{
	int const y0 = (77 * p0.r() + 150 * p0.g() + 29 * p0.b() + 128) >> 8;
	int const y1 = (77 * p1.r() + 150 * p1.g() + 29 * p1.b() + 128) >> 8;
	int const r = int(p0.r()) + p1.r();
	int const g = int(p0.g()) + p1.g();
	int const b = int(p0.b()) + p1.b();
	int const u = std::clamp(128 + ((-43 * r - 85 * g + 128 * b + 256) >> 9), 0, 255);
	int const v = std::clamp(128 + ((128 * r - 107 * g - 21 * b + 256) >> 9), 0, 255);
	unsigned const ybyte = (type & 1) ? 1 : 0;
	unsigned const ubyte = ((type & 1) ? 0 : 1) ^ ((type & 2) ? 2 : 0);
	return (uint32_t(y0) << (ybyte * 8)) | (uint32_t(y1) << ((ybyte + 2) * 8)) |
		(uint32_t(u) << (ubyte * 8)) | (uint32_t(v) << ((ubyte ^ 2) * 8));
}

// Sprite-only compositor.  Rotation, window clipping, depth ordering and TEXT
// planes remain unimplemented.  Sprites blend in RGB before conversion to the
// native RGB565 or packed YUV framebuffer format.
// R_FREE_SIZE (0xd050036c) holds the active output geometry.  The vendor SDK's
// set_ppu_free_control() packs it as (INTL << 31) | (H_size << 16) | V_size, and
// its 320x240 panel demo writes 0x014000f0.  LeapLand writes 0x02d00195, i.e.
// 720x405, which R_PPU_WINDOW0_X/Y (720 and 405) agree with.  The runtime pads
// the allocation to 408 rows - the three buffer pointers at 0x13d6a0 are 587520
// bytes (720*408*2) apart - but only the 405 active rows are displayed.
void generalplus_gpm453x_game_state::ppu_display_size(int &width, int &height) const
{
	uint32_t const free_size = m_ppu_regs[PPU_OFF_FREE_SIZE];
	width  = (free_size >> 16) & 0x7ff;
	height = free_size & 0x7ff;
	if (width <= 0 || height <= 0 || width * height * 2 > 0x02000000)
	{
		width = 720;
		height = 405;
	}
}

uint8_t generalplus_gpm453x_game_state::ppu_ram_read8(uint32_t addr) const
{
	return addr < 0x02000000 ? m_ram[addr] : m_maincpu->space(AS_PROGRAM).read_byte(addr);
}

uint16_t generalplus_gpm453x_game_state::ppu_ram_read16(uint32_t addr) const
{
	if (addr <= 0x02000000 - 2)
	{
		uint16_t value;
		std::memcpy(&value, m_ram + addr, sizeof(value));
		return value;
	}
	return m_maincpu->space(AS_PROGRAM).read_word(addr);
}

uint32_t generalplus_gpm453x_game_state::ppu_ram_read32(uint32_t addr) const
{
	if (addr <= 0x02000000 - 4)
	{
		uint32_t value;
		std::memcpy(&value, m_ram + addr, sizeof(value));
		return value;
	}
	return m_maincpu->space(AS_PROGRAM).read_dword(addr);
}

void generalplus_gpm453x_game_state::ppu_ram_write32(uint32_t addr, uint32_t data)
{
	if (addr <= 0x02000000 - 4)
		std::memcpy(m_ram + addr, &data, sizeof(data));
	else
		m_maincpu->space(AS_PROGRAM).write_dword(addr, data);
}

void generalplus_gpm453x_game_state::ppu_composite()
{
	uint32_t const sprite_ctrl = m_ppu_regs[PPU_OFF_SPRITE_CTRL];
	if (!(sprite_ctrl & 1)) // SP_EN
		return;

	bool const direct_mode = (sprite_ctrl & (1u << 4)) != 0; // SP_DIRECT
	bool const far_mode = (sprite_ctrl & (1u << 18)) != 0; // SP_FAR_EN: 16-byte address units
	bool const p1024 = (m_ppu_regs[PPU_OFF_PALETTE_CTRL] & 0x10) != 0;
	unsigned const number_field = (sprite_ctrl >> 8) & 0xff; // SP_NUMBER
	unsigned const sprite_count = (number_field == 0) ? 1024 : number_field * 4;

	uint32_t const segment = m_ppu_regs[PPU_OFF_SPRITE_SEGMENT];
	uint32_t const fbo_addr = m_ppu_regs[PPU_OFF_FBO_ADDR];
	int fb_width, fb_height;
	ppu_display_size(fb_width, fb_height);
	if (!fbo_addr || fbo_addr > 0x02000000 - fb_width * fb_height * 2)
		return;

	// Centre-origin mode (SP_COORDINATE == 0).  The horizontal origin sits one
	// pixel left of the active-area centre: LeapLand's tiled background is eleven
	// 64-wide columns plus a 16-wide remainder column, spanning sprite X
	// [-359, +361], and that must map onto framebuffer X [0, 720), so sprite X 0
	// lands on column 359.  Using fb_width/2 instead leaves the single uncovered
	// black column that used to show down the left edge.
	//
	// The vertical origin is NOT the matching fb_height/2 - 1.  LeapLand's Save
	// Selection background spans sprite Y [-155, +261] and only reaches the last
	// of 405 rows when Y 0 lands on line 250 or below it; the world map spans
	// [-191, +257] and only reaches the first row when it lands on line 257 or
	// above.  256, the middle of the positive half of the 10-bit range, is the
	// natural value in that window, but it is inferred rather than documented.
	int const sprite_origin_x = fb_width / 2 - 1;
	int const sprite_origin_y = 256;

	uint32_t const enable = m_ppu_regs[0x1fc / 4];
	bool const yuv_output = (enable & 0x500) == 0x500;
	unsigned const yuv_type = (enable >> 20) & 3;
	unsigned cache_slot = 3;
	for (unsigned slot = 0; slot < 3; slot++)
		if (m_ppu_rgb_cache_addr[slot] == fbo_addr)
		{
			cache_slot = slot;
			break;
		}
	bool const new_cache_slot = cache_slot == 3;
	if (new_cache_slot)
	{
		cache_slot = m_ppu_rgb_cache_next++ % 3;
		m_ppu_rgb_cache_addr[cache_slot] = fbo_addr;
	}
	std::vector<rgb_t> &framebuffer = m_ppu_rgb_cache[cache_slot];
	framebuffer.resize(fb_width * fb_height);
	std::vector<uint32_t> &native_shadow = m_ppu_native_cache[cache_slot];
	bool const framebuffer_unchanged = !new_cache_slot && native_shadow.size() * 2 == framebuffer.size() &&
		!std::memcmp(m_ram + fbo_addr, native_shadow.data(), framebuffer.size() * 2);
	if (!framebuffer_unchanged)
	{
		for (unsigned n = 0; n < framebuffer.size(); n += 2)
		{
			uint32_t const pair = ppu_ram_read32(fbo_addr + n * 2);
			framebuffer[n] = yuv_output ? ppu_yuv_pixel(pair, 0, yuv_type) : ppu_rgb565(pair);
			framebuffer[n + 1] = yuv_output ? ppu_yuv_pixel(pair, 1, yuv_type) : ppu_rgb565(pair >> 16);
		}
	}

	bool const zoom_enable = (sprite_ctrl & (1u << 7)) != 0; // SP_ZOOMEN
	bool const blend64 = (sprite_ctrl & (1u << 2)) != 0; // SP_BLDMODE64: level comes from sprite RAM
	bool const window_enable = (enable & (1u << 13)) != 0; // narrows blend levels to 4 bits
	bool const sprite_rgba = (m_ppu_regs[0x1f8 / 4] & (1u << 3)) != 0; // SPRITE_RGBA_ENABLE

	unsigned active_sprites = 0;

	for (unsigned i = 0; i < sprite_count && i < 1024; i++)
	{
		// Sprite RAM is fixed; palette/text DMA must not redirect this table.
		uint8_t const *const entry = &m_ppu_sprite_ram[i * 16];
		uint16_t const charnum_lo = entry[0] | (entry[1] << 8);
		uint16_t const posx_raw   = entry[2] | (entry[3] << 8);
		uint16_t const posy_raw   = entry[4] | (entry[5] << 8);
		uint16_t const attr0      = entry[6] | (entry[7] << 8);
		uint16_t const attr1      = entry[8] | (entry[9] << 8);

		uint8_t const *const ext_entry = &m_ppu_sprite_ext_ram[i * 4];
		uint16_t const ext = ext_entry[2] | (ext_entry[3] << 8);
		uint32_t const charnum = charnum_lo | (direct_mode ? (uint32_t(attr1 & (p1024 ? 0x7f : 0xff)) << 16) : 0);
		int posx = util::sext(posx_raw, 10);
		int posy = util::sext(posy_raw, 10);

		if (charnum == 0 && posx == 0 && posy == 0)
			continue; // unused sprite slot

		active_sprites++;

		unsigned const color_depth = attr0 & 0x3;        // B_SPN_COLOR
		unsigned const flip        = (attr0 >> 2) & 0x3;  // B_SPN_FLIP: bit0=h, bit1=v
		unsigned const hs          = (attr0 >> 4) & 0x3;  // B_SPN_HS
		unsigned const vs          = (attr0 >> 6) & 0x3;  // B_SPN_VS
		unsigned const palette_sel = (attr0 >> 8) & 0xf;  // B_SPN_PALETTE
		bool const pb_high         = (attr0 & (1u << 15)) != 0; // B_SPN_PB_HIGH
		bool const pb_low          = (attr1 & (1u << 7)) != 0;  // B_SPN_PB_LOW

		bool const large = (sprite_ctrl & (1u << 20)) && (ext & 4);
		int const width  = (large ? 32 : 8) << hs;
		int const height = (large ? 32 : 8) << vs;

		// Zoom code, from the runtime's own code-to-factor helper (US 0xb57c):
		// 1-31 shrink to code/32 and 33-63 enlarge to 1 + (code - 32)/4.
		// Anything else is 1:1.  Held here in 1/32 units.
		unsigned const zoom_code = zoom_enable ? (posy_raw >> 10) : 32; // B_SPN_ZOOM
		unsigned const zoom = !zoom_code ? 32 : zoom_code <= 32 ? zoom_code : (zoom_code - 28) * 8;
		int const out_width = std::max<int>(width * zoom / 32, 1);
		int const out_height = std::max<int>(height * zoom / 32, 1);
		if (!(sprite_ctrl & 2)) // centre origin, positive Y points upwards
		{
			posx += sprite_origin_x - out_width / 2;
			posy = sprite_origin_y - posy - out_height / 2;
		}

		// Sprite-wide opacity.  With windows enabled the low two bits of the
		// 6-bit level select the window, leaving a 4-bit level.  The global
		// 4-level mode (blend64 clear) is not implemented and draws opaque.
		unsigned opacity = 255;
		if (blend64 && (attr0 & (1u << 14))) // B_SPN_BLD
			opacity = window_enable ? ((attr1 >> 10) & 0xf) * 17 : ((attr1 >> 8) & 0x3f) * 255 / 63;

		// Reverse gplib_ppu_sprite_attribute_charnum_calculate(): recover the
		// pixel data address the firmware encoded into charnum.
		uint32_t pixel_addr;
		bool const depth16 = color_depth == 3 && (attr0 & 0x100);
		bool const rgba8888 = depth16 && palette_sel == 5 && sprite_rgba;
		bool const argb4444 = depth16 && palette_sel == 11 && sprite_rgba;
		if (direct_mode)
		{
			// LeapLand's PPU_setSpritePatternAddrOffset (runtime 0xa544)
			// subtracts SEGMENT and shifts by four with SP_FAR_EN enabled.
			pixel_addr = segment + (charnum << (far_mode ? 4 : 1));
		}
		else
		{
			int shift_cnt = 3 + hs + 3 + vs;
			uint32_t adj_charnum = charnum;
			switch (color_depth)
			{
				case 0: shift_cnt -= 2; break; // 2bpp
				case 1: shift_cnt -= 1; break; // 4bpp
				case 2: adj_charnum = charnum + charnum / 3; break; // 6bpp (approx inverse of char_num -= char_num>>2)
				case 3:
					if (attr0 & 0x100) // palette-field bit0, per SDK: selects 16bpp direct color
						shift_cnt += 1;
					break; // else 8bpp
			}
			pixel_addr = segment + (adj_charnum << shift_cnt);
		}

		unsigned const bank = p1024 ? ((unsigned(pb_high) << 1) | unsigned(pb_low) | ((ext >> 8) & 3) << 2) : 0;
		uint32_t const palette_bank_base = bank * 0x400;

		bool const hflip = (flip & 1) != 0;
		bool const vflip = (flip & 2) != 0;

		int const x_begin = std::max(0, -posx);
		int const x_end = std::min(out_width, fb_width - posx);
		int const y_begin = std::max(0, -posy);
		int const y_end = std::min(out_height, fb_height - posy);
		if (!opacity || x_begin >= x_end || y_begin >= y_end)
			continue;

		// fetch(pixel_index) returns ARGB8888; zero alpha is transparent.  It is
		// a template argument so that each format gets its own tight loop.
		auto const draw = [&] (auto const &fetch)
		{
			for (int y = y_begin; y < y_end; y++)
			{
				unsigned const zoomed_y = (zoom == 32) ? y : std::min<int>(y * 32 / zoom, height - 1);
				uint32_t const row = (vflip ? (height - 1 - zoomed_y) : zoomed_y) * width;
				rgb_t *const dest_row = &framebuffer[(posy + y) * fb_width + posx + x_begin];
				for (int x = x_begin; x < x_end; x++)
				{
					unsigned const zoomed_x = (zoom == 32) ? x : std::min<int>(x * 32 / zoom, width - 1);
					rgb_t const pixel(fetch(row + (hflip ? (width - 1 - zoomed_x) : zoomed_x)));
					unsigned alpha = pixel.a();
					if (!alpha)
						continue;
					if (opacity != 255)
						alpha = (alpha * opacity + 127) / 255;
					rgb_t &dest = dest_row[x - x_begin];
					if (alpha == 255)
						dest = pixel;
					else
						dest = rgb_t((pixel.r() * alpha + dest.r() * (255 - alpha) + 127) / 255,
							(pixel.g() * alpha + dest.g() * (255 - alpha) + 127) / 255,
							(pixel.b() * alpha + dest.b() * (255 - alpha) + 127) / 255);
				}
			}
		};

		// Read DDR directly when the whole pattern lies inside it.
		uint8_t const *const pattern = pixel_addr <= 0x02000000 - width * height * 4 ? m_ram + pixel_addr : nullptr;

		if (rgba8888)
		{
			// RRGGBBAA dwords (AA,BB,GG,RR bytes in DDR).
			auto const convert = [] (uint32_t color) { return (color >> 8) | (color << 24); };
			if (pattern)
				draw([&] (uint32_t n) { uint32_t color; std::memcpy(&color, pattern + n * 4, 4); return convert(color); });
			else
				draw([&] (uint32_t n) { return convert(ppu_ram_read32(pixel_addr + n * 4)); });
		}
		else if (argb4444)
		{
			// Inferred from LeapLand's map screen, whose water overlays store
			// transparent texels as 0x0fff and 0x0000 with ramps in bits 12-15.
			draw([&] (uint32_t n)
			{
				uint32_t const color = ppu_ram_read16(pixel_addr + n * 2);
				return (((color & 0xf000) << 12) | ((color & 0x0f00) << 8) | ((color & 0x00f0) << 4) | (color & 0x000f)) * 0x11;
			});
		}
		else if (depth16 && palette_sel == 7)
		{
			// Opaque packed YUV, stored as Y0,U,Y1,V like the framebuffer.
			// Inferred from PAW Patrol's backgrounds.
			draw([&] (uint32_t n) -> uint32_t { return ppu_yuv_pixel(ppu_ram_read32(pixel_addr + (n & ~1U) * 2), n & 1, 0); });
		}
		else if (depth16 && palette_sel != 15)
		{
			uint32_t const transparent = m_ppu_regs[0x1f4 / 4];
			bool const keyed = (transparent & (1u << 24)) != 0;
			uint16_t const key = transparent;
			draw([&] (uint32_t n) -> uint32_t
			{
				uint16_t const color = ppu_ram_read16(pixel_addr + n * 2);
				if ((keyed && color == key) || (palette_sel == 1 && (color & 0x8000)))
					return 0;
				return palette_sel == 1 ? ppu_rgb555(color) : ppu_rgb565(color);
			});
		}
		else
		{
			// Palette entries occupy dwords; their low halfword is RGB555
			// with bit 15 marking transparency (including nonzero indices).
			static constexpr unsigned INDEX_COUNT[4] = { 4, 16, 64, 256 };
			uint32_t const index_base = color_depth < 2 ? palette_sel << 4 : 0;
			uint32_t colors[256];
			for (unsigned n = 0; n < INDEX_COUNT[color_depth]; n++) // field 15 has 8-bit indices too
			{
				uint32_t const pal_off = (palette_bank_base + (index_base | n) * 4) & 0x3fff;
				uint16_t const color = m_ppu_palette[pal_off] | (m_ppu_palette[pal_off + 1] << 8);
				colors[n] = (color & 0x8000) ? 0 : uint32_t(ppu_rgb555(color));
			}
			switch (color_depth)
			{
				case 0: // 2bpp
					draw([&] (uint32_t n) { return colors[(ppu_ram_read8(pixel_addr + n / 4) >> ((n & 3) * 2)) & 0x3]; });
					break;
				case 1: // 4bpp
					draw([&] (uint32_t n) { return colors[(ppu_ram_read8(pixel_addr + n / 2) >> ((n & 1) * 4)) & 0xf]; });
					break;
				case 2: // 6bpp
					draw([&] (uint32_t n)
					{
						uint32_t const bit_off = n * 6;
						uint32_t const addr = pixel_addr + bit_off / 8;
						return colors[((ppu_ram_read8(addr) | (ppu_ram_read8(addr + 1) << 8)) >> (bit_off & 7)) & 0x3f];
					});
					break;
				default: // 8bpp
					if (depth16)
					{
						// The SDK's "8+6 blending": index, then a 6-bit opacity.  Bit 14
						// is set on every texel that is not solid.  Inferred from PAW
						// Patrol's characters (0x3f solid, 0x40 clear, 0x41-0x7f edges).
						draw([&] (uint32_t n) -> uint32_t
						{
							uint32_t const texel = ppu_ram_read16(pixel_addr + n * 2);
							uint32_t const color = colors[texel & 0xff];
							return color ? (color & 0x00ffffff) | (((texel >> 8 & 0x3f) * 255 / 63) << 24) : 0;
						});
						break;
					}
					draw([&] (uint32_t n) { return colors[ppu_ram_read8(pixel_addr + n)]; });
					break;
			}
		}
	}

	native_shadow.resize(framebuffer.size() / 2);
	for (unsigned n = 0; n < framebuffer.size(); n += 2)
	{
		uint32_t const pair = yuv_output ? ppu_pack_yuv(framebuffer[n], framebuffer[n + 1], yuv_type) :
			ppu_pack_rgb565(framebuffer[n]) | (uint32_t(ppu_pack_rgb565(framebuffer[n + 1])) << 16);
		ppu_ram_write32(fbo_addr + n * 2, pair);
		// Keep the compositor's RGB result for scanout.  The packed native value
		// is still written to DDR and shadowed for change detection; decoding it
		// straight back to RGB here performed a redundant full-frame conversion.
		native_shadow[n / 2] = pair;
	}

	// Framebuffer output bypasses the CPU too.  It has never held code, so in
	// practice this walks a run of empty page slots and returns -- but the span
	// is driver-controlled, and the alternative to spending that once a frame is
	// a silent wrong-code bug if it ever moves.
	m_maincpu->invalidate_code_range(fbo_addr, uint32_t(framebuffer.size()) * 2);

	static unsigned frame_log = 0;
	if (frame_log < 8 || !(frame_log % 120))
		osd_printf_info("PPU-COMPOSITE: frame=%u active_sprites=%u fbo_addr=%08x\n",
			frame_log, active_sprites, fbo_addr);
	frame_log++;

}

uint32_t generalplus_gpm453x_game_state::sd_r(unsigned channel, offs_t offset)
{
	uint32_t data = m_sd_regs[channel][offset & 0x3ff];
	static unsigned log_count = 0;
	if (log_count++ < 400)
		osd_printf_info("SD%u-R pc=%08x reg=%03x data=%08x\n",
			channel, m_maincpu->pc(), unsigned(offset * 4), data);
	return data;
}

void generalplus_gpm453x_game_state::sd_w(unsigned channel, offs_t offset, uint32_t data, uint32_t mem_mask)
{
	uint32_t &reg = m_sd_regs[channel][offset & 0x3ff];
	if ((offset & 0x3ff) == 5) // +0x14 interrupt/status: write-one-to-clear
	{
		reg &= ~(data & mem_mask);
		if (!reg)
			m_maincpu->set_input_line(armm_cpu_device::INPUT_LINE_IRQ0 + 52 + channel, CLEAR_LINE);
	}
	else
		COMBINE_DATA(&reg);

	if ((offset & 0x3ff) == 2) // +0x08 command: complete synchronously
	{
		unsigned const command = data & 0x3f;
		m_sd_regs[channel][5] |= 0x40; // command-response complete
		if (command == 6 || command == 17 || command == 18 || command == 24 || command == 25 || command == 51)
			m_sd_regs[channel][5] |= 0x100; // data phase complete
		switch (command)
		{
			case 8:  m_sd_regs[channel][4] = 0x000001aa; break; // SEND_IF_COND
			case 3:  m_sd_regs[channel][4] = 0x12340500; break; // SEND_RELATIVE_ADDR
			case 13: m_sd_regs[channel][4] = 0x00000900; break; // ready, TRANSFER state
			case 55: m_sd_regs[channel][4] = 0x00000020; break; // APP_CMD accepted
			case 41: m_sd_regs[channel][4] = 0xc0ff8000; break; // ACMD41: ready, high capacity
			case 1:  m_sd_regs[channel][4] = 0xc0ff8000; break; // MMC SEND_OP_COND fallback
			default: m_sd_regs[channel][4] = 0; break;
		}
		// Bit 6 starts the command engine.  Since this model completes the
		// operation synchronously above, clear it before returning just as the
		// hardware does on completion.  Leaving it set forced the SDK to escape
		// through its timer-based error path and could hold Dynarmic in the poll.
		m_sd_regs[channel][2] &= ~0x40U;
		m_maincpu->set_input_line(armm_cpu_device::INPUT_LINE_IRQ0 + 52 + channel, ASSERT_LINE);
	}
	static unsigned log_count = 0;
	if (log_count++ < 400)
		osd_printf_info("SD%u-W pc=%08x reg=%03x data=%08x mask=%08x\n",
			channel, m_maincpu->pc(), unsigned(offset * 4), data, mem_mask);
}

uint32_t generalplus_gpm453x_game_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	// The runtime allocates three 16-bit framebuffers at the pointers in 0x13d6a0,
	// each padded to 408 rows.  PPU_switchFrameBuffer (0x7f84) copies the requested
	// index at 0x13d664 to the current index at 0x13d608 and programs the
	// corresponding pointer into the hardware PPU.  Scan out only the active area
	// from R_FREE_SIZE (720x405 here); the padding rows are never displayed.
	// Decode the configured native framebuffer format (LeapLand selects packed YUV)
	// and scale to the HDMI dimensions.
	uint32_t const framebuffer_table = m_layout->framebuffer_table;
	uint32_t const current_buffer_index = m_layout->current_buffer_index;
	int source_width, source_height;
	ppu_display_size(source_width, source_height);

	uint32_t const index = ppu_ram_read32(current_buffer_index);
	uint32_t const framebuffer = index < 3 ? ppu_ram_read32(framebuffer_table + index * 4) : 0;
	if (!framebuffer || framebuffer > 0x02000000 - source_width * source_height * 2)
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	uint32_t const enable = m_ppu_regs[0x1fc / 4];
	bool const yuv_output = (enable & 0x500) == 0x500;
	unsigned const yuv_type = (enable >> 20) & 3;
	rgb_t const *cached = nullptr;
	for (unsigned slot = 0; slot < 3; slot++)
		if (m_ppu_rgb_cache_addr[slot] == framebuffer && m_ppu_rgb_cache[slot].size() == unsigned(source_width * source_height))
		{
			cached = m_ppu_rgb_cache[slot].data();
			break;
		}
	if (m_ppu_scale_source_width != source_width || int(m_ppu_scale_x.size()) != bitmap.width())
	{
		m_ppu_scale_source_width = source_width;
		m_ppu_scale_x.resize(bitmap.width());
		for (unsigned x = 0; x < m_ppu_scale_x.size(); x++)
			m_ppu_scale_x[x] = x * source_width / bitmap.width();
	}
	if (m_ppu_scale_source_height != source_height || int(m_ppu_scale_y.size()) != bitmap.height())
	{
		m_ppu_scale_source_height = source_height;
		m_ppu_scale_y.resize(bitmap.height());
		for (unsigned y = 0; y < m_ppu_scale_y.size(); y++)
			m_ppu_scale_y[y] = y * source_height / bitmap.height();
	}
	if (cached)
	{
		for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
		{
			rgb_t const *const source = cached + m_ppu_scale_y[y] * source_width;
			for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
				bitmap.pix(y, x) = source[m_ppu_scale_x[x]];
		}
		return 0;
	}
	for (int y = cliprect.min_y; y <= cliprect.max_y; y++)
	{
		int const source_y = m_ppu_scale_y[y];
		for (int x = cliprect.min_x; x <= cliprect.max_x; x++)
		{
			int const source_x = m_ppu_scale_x[x];
			uint32_t const pixel_index = source_y * source_width + source_x;
			if (yuv_output)
				bitmap.pix(y, x) = ppu_yuv_pixel(ppu_ram_read32(framebuffer + (pixel_index & ~1u) * 2), pixel_index & 1, yuv_type);
			else
				bitmap.pix(y, x) = ppu_rgb565(ppu_ram_read16(framebuffer + pixel_index * 2));
		}
	}
	return 0;
}

void generalplus_gpm453x_game_state::machine_start()
{
	// VTOR=0: runtime vector table at 0x00000000 (MSP=0x01F00000, reset=0x0001E540)
	// We skip the bootloader because it requires a working NAND controller to copy
	// the runtime from NAND. The runtime is pre-loaded directly by bootstrap().
	m_maincpu->set_vtor(0x00000000);
	m_ram = static_cast<uint8_t *>(m_maincpu->space(AS_PROGRAM).get_write_ptr(0));
	m_maincpu->set_fast_ram(0, 0x02000000, m_ram);

	m_rf_timer = timer_alloc(FUNC(generalplus_gpm453x_game_state::rf_packet_tick), this);
	m_rf_timer->adjust(attotime::from_hz(100), 0, attotime::from_hz(100));
}

void generalplus_gpm453x_game_state::machine_reset()
{
	bootstrap();
	m_maincpu->reset(); // re-run device_reset so it picks up the bootstrapped vector table
}

// The pad sends a 16-bit button word in bytes 9/10 of each RF frame.  The
// runtime keeps raw bit 0 by itself at 0x142588 and translates the rest into
// the mask at 0x142730 that the application reads:
//
//   RF bit  0x002 0x004 0x008 0x010 0x020 0x040 0x080 0x100
//   mask    0x20  0x08  0x40  0x10  0x01  0x02  0x04  0x80
//
// That table is read straight out of LibJoypad_RfControlTask and is exact.
// Menu navigation establishes the physical meanings used below: application
// masks 0x40/0x10/0x80/0x08 are up/down/left/right and 0x02 confirms the
// highlighted save.  The remaining face-button labels are still provisional.
static INPUT_PORTS_START( gpm453x )
	PORT_START("JOY")
	PORT_BIT( 0x0001, IP_ACTIVE_HIGH, IPT_UNKNOWN )        // held separately at 0x142588
	PORT_BIT( 0x0002, IP_ACTIVE_HIGH, IPT_BUTTON2 )        // mask 0x20
	PORT_BIT( 0x0004, IP_ACTIVE_HIGH, IPT_JOYSTICK_RIGHT ) // mask 0x08
	PORT_BIT( 0x0008, IP_ACTIVE_HIGH, IPT_JOYSTICK_UP )    // mask 0x40
	PORT_BIT( 0x0010, IP_ACTIVE_HIGH, IPT_JOYSTICK_DOWN )  // mask 0x10
	PORT_BIT( 0x0020, IP_ACTIVE_HIGH, IPT_BUTTON3 )        // mask 0x01
	PORT_BIT( 0x0040, IP_ACTIVE_HIGH, IPT_BUTTON1 )        // mask 0x02 (confirm/A)
	PORT_BIT( 0x0080, IP_ACTIVE_HIGH, IPT_START1 )         // mask 0x04
	PORT_BIT( 0x0100, IP_ACTIVE_HIGH, IPT_JOYSTICK_LEFT )  // mask 0x80
	PORT_BIT( 0xfe00, IP_ACTIVE_HIGH, IPT_UNUSED )
INPUT_PORTS_END

void generalplus_gpm453x_game_state::bootstrap()
{
	address_space &mem = m_maincpu->space(AS_PROGRAM);

	// Load runtime directly to 0x00000000 (skipping bootloader — it needs NAND controller)
	// APP partition 0 payload at 0x5C0200 in stripped NAND, 0x953 sectors * 512 = 0x12A600 bytes (UK)
	const int runtime_src  = m_layout->runtime_src;
	const int runtime_size = m_layout->runtime_size;
	if ((int)m_strippedrom.size() >= runtime_src + runtime_size)
	{
		for (int i = 0; i < runtime_size; i++)
			mem.write_byte(i, m_strippedrom[runtime_src + i]);
	}

	// The FAT volume's FAPP.BIN is stored contiguously beginning at cluster
	// 0x73ea.  It is linked at 0x00300000 (its absolute pointers extend through
	// 0x004597xx), so preload it exactly where the resident file loader would.
	// This lets bring-up continue while the still-incomplete NAND FTL/FAT path is
	// being modelled; execution remains under control of the resident runtime.
	const int fapp_src  = m_layout->fapp_src;
	const int fapp_dst  = 0x00300000;
	const int fapp_size = m_layout->fapp_size;
	if ((int)m_strippedrom.size() >= fapp_src + fapp_size)
	{
		for (int i = 0; i < fapp_size; i++)
			mem.write_byte(fapp_dst + i, m_strippedrom[fapp_src + i]);
	}

	// sub_2FBF8 (0x2FBF8) is the BCH-OK guard: returns MEMORY[0x2752B0].
	// On real hardware the BCH engine writes 0xFF to 0x2752B8, sub_30B70 calls
	// sub_2FC04(1) → MEMORY[0x2752B0]=1, and sub_2FBF8 returns 1 from then on.
	// In MAME there is no BCH engine and no MMIO intercept exists between sub_30720's
	// STRB (overwrites the BCH-result slot) and sub_3068C's LDRB.  The firmware's
	// BSS-init also zeroes 0x2752B0 before sub_26294 runs, so pre-initialisation in
	// machine_reset does not survive.  Instead, patch sub_2FBF8 in-place to always
	// return 1: replace the LDRB R0,[R3] (18 78) with MOVS R0,#1 (01 20).
	// Original: 2FBF8: 01 4B LDR R3,[PC,#4]   2FBFA: 18 78 LDRB R0,[R3]   2FBFC: 70 47 BX LR
	// Patched:  2FBF8: 01 4B (dead, harmless)  2FBFA: 01 20 MOVS R0,#1     2FBFC: 70 47 BX LR
	mem.write_byte(m_layout->bch_ok + 2, 0x01);
	mem.write_byte(m_layout->bch_ok + 3, 0x20);

	// The resident runtime enters its NAND lock at 0x2731c before the second
	// filesystem initialisation.  Its statically-created semaphore is empty at
	// that point, although no task owns the NAND, so Base_Main blocks forever in
	// xQueueReceive and only the idle task remains runnable.  Until the semaphore
	// construction semantics are modelled, make this uncontended lock acquisition
	// succeed (MOVS r0,#0; BX lr).  NAND transfers remain serialized by Base_Main.
	mem.write_byte(m_layout->nand_lock, 0x00);
	mem.write_byte(m_layout->nand_lock + 1, 0x20);
	mem.write_byte(m_layout->nand_lock + 2, 0x70);
	mem.write_byte(m_layout->nand_lock + 3, 0x47);

}

void generalplus_gpm453x_game_state::gpm453x(machine_config &config)
{
	CORTEX_M4(config, m_maincpu, 193'500'000);
	m_maincpu->set_addrmap(AS_PROGRAM, &generalplus_gpm453x_game_state::arm_map);
	// SysTick external reference is a 32.768kHz clock: the runtime hardcodes
	// LOAD=32 with CLKSOURCE=0, giving the standard ~1kHz FreeRTOS tick
	m_maincpu->set_systick_ext_divider(193'500'000 / 32'768);
	// The resident formatter at 0x31434 emits characters through a production
	// null stub at 0x4BBC rather than touching a hardware UART.
	m_maincpu->set_debug_tx_address(0x00004bbc);
	m_maincpu->debug_tx_callback().set(FUNC(generalplus_gpm453x_game_state::debug_tx_w));

	auto &edid = downcast<gpm453x_display_edid_device &>(GPM453X_DISPLAY_EDID(config, "edid", 0U));
	edid.sda_callback().set([this] (int state) { m_ddc_sda = state; });

	SCREEN(config, m_screen);
	m_screen->set_refresh_hz(60);
	m_screen->set_physical_aspect(16, 9);
	m_screen->set_size(1280, 720);
	m_screen->set_visarea(0, 1280-1, 0, 720-1);
	m_screen->set_screen_update(FUNC(generalplus_gpm453x_game_state::screen_update));
	m_screen->screen_vblank().set([this] (int state) { if (state) m_maincpu->gpm453x_vblank(); });

	SPEAKER(config, "speaker", 2).front();
}

void generalplus_gpm453x_game_state::nand_init(int blocksize, int blocksize_stripped)
{
	uint8_t* rom = memregion("nand")->base();
	int size = memregion("nand")->bytes();

	// NAND controller stub reads straight from the raw (main+spare) image
	m_nandrom      = rom;
	m_nandrom_size = size;
	if (size <= 0x11000000) // 2Gbit part (leappawp): TC58NVG1S3H ID
	{
		// TODO: the remaining ID bytes describe the 4Gbit part's geometry
		m_nand_id[1] = 0xda;
		m_nand_id[3] = 0x15;
	}

	m_nand_raw_page = blocksize;
	int numblocks = size / blocksize;

	m_strippedrom.resize(numblocks * blocksize_stripped);

	for (int i = 0; i < numblocks; i++)
	{
		const int base = i * blocksize;
		const int basestripped = i * blocksize_stripped;

		for (int j = 0; j < blocksize_stripped; j++)
		{
			m_strippedrom[basestripped + j] = rom[base + j];
		}
	}

	// debug to allow for easy use of unidasm.exe
	if (1)
	{
		auto filename = "stripped_" + std::string(machine().system().name);
		auto fp = fopen(filename.c_str(), "w+b");
		if (fp)
		{
			fwrite(&m_strippedrom[0], blocksize_stripped * numblocks, 1, fp);
			fclose(fp);
		}
	}
}

void generalplus_gpm453x_game_state::init_gpm453x()
{
	nand_init(0x1100, 0x1000); // 4096 data + 256 OOB per page; bootstrap runs on every reset
}

void generalplus_gpm453x_game_state::init_leaplandu()
{
	init_gpm453x();
	m_layout = &LAYOUT_US;
	m_maincpu->set_gpm453x_firmware(armm_cpu_device::gpm453x_firmware::LEAPLAND_US);
	m_maincpu->set_debug_tx_address(0x000053fc);
}

// Correct single and double bit errors in a range of a 2048+128 byte page dump.
// Each page holds four 515-byte segments (data, then 12 metadata bytes), each with
// a 13-byte BCH-8 block over GF(2^13); the blocks are stored in reverse order.
// The field and the constant offset (applied here to the syndromes) were recovered
// from the dump, in which no segment has more than two errors.
void generalplus_gpm453x_game_state::nand_correct_2k(uint32_t start, uint32_t length)
{
	static constexpr unsigned ORDER = 8191, DATA_BITS = 515 * 8, CODE_BITS = DATA_BITS + 13 * 8;
	static constexpr uint16_t OFFSETS[8] = { 0x128f, 0x1d66, 0x08d1, 0x1113, 0x098c, 0x0545, 0x1879, 0x1454 };
	std::vector<uint16_t> power(ORDER), log(ORDER + 1);
	for (unsigned i = 0, x = 1; i < ORDER; i++)
	{
		power[i] = x;
		log[x] = i;
		x <<= 1;
		if (x & 0x2000)
			x ^= 0x25af;
	}

	unsigned corrected = 0, failed = 0;
	for (uint32_t page = start / 2048; page <= (start + length - 1) / 2048; page++)
		for (unsigned segment = 0; segment < 4; segment++)
		{
			uint8_t *const data = &m_nandrom[page * 2176 + segment * 515];
			uint8_t *const parity = &m_nandrom[page * 2176 + 2060 + (3 - segment) * 13];
			auto const byte_at = [&] (unsigned n) -> uint8_t & { return n < 515 ? data[n] : parity[n - 515]; };
			auto const syndrome = [&] (unsigned odd)
			{
				unsigned sum = OFFSETS[odd];
				for (unsigned n = 0; n < CODE_BITS; n++)
					if (BIT(byte_at(n / 8), n % 8))
						sum ^= power[(odd * 2 + 1) * (CODE_BITS - 1 - n) % ORDER];
				return sum;
			};
			unsigned const s1 = syndrome(0), s3 = syndrome(1);
			if (!s1 && !s3)
				continue;

			// find powers a (and b) of the generator with a+b = s1, a^3+b^3 = s3
			auto const cube = [&] (unsigned x) { return x ? power[log[x] * 3 % ORDER] : 0; };
			bool fixed = false;
			if (s1 && cube(s1) == s3 && log[s1] < CODE_BITS)
			{
				unsigned const n = CODE_BITS - 1 - log[s1];
				byte_at(n / 8) ^= 1 << (n % 8);
				fixed = true;
				corrected++;
			}
			for (unsigned i = 0; i < CODE_BITS && !fixed; i++)
			{
				unsigned const other = s1 ^ power[i];
				if (!other || log[other] >= CODE_BITS || (cube(power[i]) ^ cube(other)) != s3)
					continue;
				for (unsigned position : { i, unsigned(log[other]) })
				{
					unsigned const n = CODE_BITS - 1 - position;
					byte_at(n / 8) ^= 1 << (n % 8);
				}
				fixed = true;
				corrected += 2;
			}
			for (unsigned odd = 2; odd < 8 && fixed; odd++)
				fixed = !syndrome(odd);
			if (!fixed)
				failed++;
		}
	osd_printf_info("NAND-ECC %08x-%08x: %u bits corrected, %u segments failed\n", start, start + length - 1, corrected, failed);
}

void generalplus_gpm453x_game_state::init_leappawp()
{
	m_layout = &LAYOUT_PAWP;
	m_nandrom = memregion("nand")->base();
	nand_correct_2k(m_layout->runtime_src, m_layout->runtime_size);
	nand_init(0x880, 0x800); // 2048 data + 128 OOB per page
	m_maincpu->set_gpm453x_firmware(armm_cpu_device::gpm453x_firmware::PAWP_UK);
	m_maincpu->set_debug_tx_address(0x00005aec);
}

ROM_START( leapland )
	ROM_REGION( 0x22000000, "nand", ROMREGION_ERASEFF )
	ROM_LOAD( "tc58nvg2s0hta00_withspare.u2", 0x000000, 0x22000000, CRC(2482c26d) SHA1(2ebaacdcc9188bcf86507ebdc9cea6e13f9b9988) )
ROM_END

// Consensus of five raw reads, then corrected with the BCH-12 parity stored in the
// spare area: 1408 single-bit errors fixed, no uncorrectable segments.
ROM_START( leaplandu )
	ROM_REGION( 0x22000000, "nand", ROMREGION_ERASEFF )
	ROM_LOAD( "leapland_us_tc58nvg2s0hta00_ecc_corrected.bin", 0x000000, 0x22000000, CRC(500091a5) SHA1(cfb144c685c1049c15620057e54f5030116eaae4) )
ROM_END

ROM_START( leappawp )
	ROM_REGION( 0x11000000, "nand", ROMREGION_ERASEFF )
	ROM_LOAD( "tc58nvg1s3hta00_withspare.u2", 0x000000, 0x11000000, CRC(0d7ff9a1) SHA1(9916c3578595b89e94c0ab64f4356badc5b8a0dd) )
ROM_END

} // anonymous namespace


DEFINE_DEVICE_TYPE_PRIVATE(GPM453X_DISPLAY_EDID, device_t, gpm453x_display_edid_device, "gpm453x_display_edid", "GPM453x HDMI display EDID")

CONS( 2021, leapland, 0, 0, gpm453x, gpm453x, generalplus_gpm453x_game_state, init_gpm453x, "LeapFrog", "LeapLand Adventures (UK)",        MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
CONS( 2022, leaplandu, leapland, 0, gpm453x, gpm453x, generalplus_gpm453x_game_state, init_leaplandu, "LeapFrog", "LeapLand Adventures (US)",       MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
CONS( 2021, leappawp, 0, 0, gpm453x, gpm453x, generalplus_gpm453x_game_state, init_leappawp, "LeapFrog", "PAW Patrol: To the Rescue! (UK)", MACHINE_NO_SOUND | MACHINE_NOT_WORKING )
