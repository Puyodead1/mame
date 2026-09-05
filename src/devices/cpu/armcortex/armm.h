// license:BSD-3-Clause
// copyright-holders:Puyodead1
/*
    ARM Cortex-M4F CPU emulator

    Reference: ARM Cortex-M4 Devices Generic User Guide (ARM DUI 0553B)
               ARMv7-M Architecture Reference Manual
*/

#ifndef MAME_CPU_ARMCORTEX_ARMM_H
#define MAME_CPU_ARMCORTEX_ARMM_H

#pragma once

#include "armmdasm.h"

#include <cstring>

//**************************************************************************
//  REGISTER ENUMERATION
//**************************************************************************

enum
{
    ARMM_R0 = 1,
    ARMM_R1,  ARMM_R2,  ARMM_R3,
    ARMM_R4,  ARMM_R5,  ARMM_R6,  ARMM_R7,
    ARMM_R8,  ARMM_R9,  ARMM_R10, ARMM_R11,
    ARMM_R12,
    ARMM_SP,   // R13 (MSP in Thread mode by default)
    ARMM_LR,   // R14
    ARMM_PC,   // R15
    ARMM_xPSR,
    ARMM_MSP,
    ARMM_PSP,
    ARMM_PRIMASK,
    ARMM_BASEPRI,
    ARMM_FAULTMASK,
    ARMM_CONTROL,
    // FPU registers
    ARMM_S0,  ARMM_S1,  ARMM_S2,  ARMM_S3,
    ARMM_S4,  ARMM_S5,  ARMM_S6,  ARMM_S7,
    ARMM_S8,  ARMM_S9,  ARMM_S10, ARMM_S11,
    ARMM_S12, ARMM_S13, ARMM_S14, ARMM_S15,
    ARMM_S16, ARMM_S17, ARMM_S18, ARMM_S19,
    ARMM_S20, ARMM_S21, ARMM_S22, ARMM_S23,
    ARMM_S24, ARMM_S25, ARMM_S26, ARMM_S27,
    ARMM_S28, ARMM_S29, ARMM_S30, ARMM_S31,
    ARMM_FPSCR,
};

//**************************************************************************
//  xPSR / CPSR bit definitions
//**************************************************************************

#define ARMM_PSR_N      (1U << 31)  // Negative
#define ARMM_PSR_Z      (1U << 30)  // Zero
#define ARMM_PSR_C      (1U << 29)  // Carry
#define ARMM_PSR_V      (1U << 28)  // Overflow
#define ARMM_PSR_Q      (1U << 27)  // Saturation
#define ARMM_PSR_T      (1U << 24)  // Thumb state (always 1 on M-profile)
#define ARMM_PSR_ISR_MASK   0x1ff   // Active exception number

//**************************************************************************
//  NVIC / SCB definitions
//**************************************************************************

// Total external IRQs supported (implementation-defined, up to 240)
// GPM453x uses IRQs above 32 (e.g. NAND DMA complete = IRQ 47)
#define ARMM_NUM_IRQ    64

// Exception numbers (ARMv7-M)
enum armm_exception : int
{
    ARMM_EXC_NONE       = 0,
    ARMM_EXC_RESET      = 1,
    ARMM_EXC_NMI        = 2,
    ARMM_EXC_HARDFAULT  = 3,
    ARMM_EXC_MEMMANAGE  = 4,
    ARMM_EXC_BUSFAULT   = 5,
    ARMM_EXC_USAGEFAULT = 6,
    ARMM_EXC_SVCALL     = 11,
    ARMM_EXC_DEBUGMON   = 12,
    ARMM_EXC_PENDSV     = 14,
    ARMM_EXC_SYSTICK    = 15,
    ARMM_EXC_IRQ0       = 16,
};

//**************************************************************************
//  TYPE DEFINITIONS
//**************************************************************************

class armm_cpu_device : public cpu_device
{
public:
    armm_cpu_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

    void set_vtor(uint32_t vtor) { m_vtor = vtor & 0xffffff80U; }
    void set_debug_tx_address(uint32_t address) { m_debug_tx_address = address & ~1U; }
    auto debug_tx_callback() { return m_debug_tx_cb.bind(); }

    // SysTick external reference clock (CTRL.CLKSOURCE=0), expressed as a divider
    // from the CPU clock. Implementation-defined per ARMv7-M; default is AHB/8.
    void set_systick_ext_divider(uint32_t div) { m_systick_ext_div = div ? div : 1; }

    // Optional fixed, contiguous RAM mapping. The driver owns the backing store;
    // DMA and interpreter accesses therefore see the same bytes. Never use this
    // for banked memory or mappings with read/write side effects.
    void set_fast_ram(uint32_t start, uint32_t bytes, void *base)
    {
        m_fast_ram_start = start;
        m_fast_ram_bytes = base && bytes >= 4 ? bytes : 0;
        m_fast_ram = static_cast<uint8_t *>(base);
    }

    // IRQ input lines (external interrupts 0..ARMM_NUM_IRQ-1)
    // Plus dedicated lines for NMI
    enum input_line
    {
        INPUT_LINE_NMI  = 0,
        INPUT_LINE_IRQ0 = 1,
        // IRQ1..IRQ31 follow sequentially
        INPUT_LINE_LAST = INPUT_LINE_IRQ0 + ARMM_NUM_IRQ - 1,
    };

protected:
    armm_cpu_device(const machine_config &mconfig, device_type type,
                    const char *tag, device_t *owner, uint32_t clock);

    // device_t
    virtual void device_start() override ATTR_COLD;
    virtual void device_reset() override ATTR_COLD;

    // device_execute_interface
    virtual uint32_t execute_min_cycles() const noexcept override { return 1; }
    virtual uint32_t execute_max_cycles() const noexcept override { return 7; }
    virtual void execute_run() override;
    virtual void execute_set_input(int inputnum, int state) override;

    // device_memory_interface
    virtual space_config_vector memory_space_config() const override;

    // device_disasm_interface
    virtual std::unique_ptr<util::disasm_interface> create_disassembler() override;

    // device_state_interface
    virtual void state_string_export(const device_state_entry &entry, std::string &str) const override;

private:
    address_space_config m_program_config;
    address_space *m_program;
    // Cached bank lookup for the hot fetch/load/store path - avoids re-walking
    // the address map dispatch on every single instruction fetch and memory
    // access, which is otherwise the dominant per-instruction cost for a
    // plain (non-JIT) interpreter running a 193.5MHz guest core.
    memory_access<32, 2, 0, ENDIANNESS_LITTLE>::cache m_cache;
    uint8_t *m_fast_ram = nullptr;
    uint32_t m_fast_ram_start = 0;
    uint32_t m_fast_ram_bytes = 0;
    uint32_t m_fast_ram_limit = 0; // zero while debugger memory hooks are enabled
    devcb_write8 m_debug_tx_cb;
    uint32_t m_debug_tx_address;

    //----------------------------------------------------------------------
    // Core registers
    //----------------------------------------------------------------------
    uint32_t m_r[16];       // R0-R15 (R13=active SP, R14=LR, R15=PC)
    uint32_t m_xpsr;        // combined xPSR
    uint32_t m_msp;         // Main Stack Pointer (banked storage; m_r[13] is live)
    uint32_t m_psp;         // Process Stack Pointer (banked storage; m_r[13] is live)
    uint8_t  m_itstate;     // ITSTATE: [7:4] cond base, [3:0] mask
    bool     m_in_it;       // current instruction executes inside an IT block

    // Special-purpose registers
    uint8_t  m_primask;     // bit 0 = PM
    uint8_t  m_basepri;     // bits [7:0]
    uint8_t  m_faultmask;   // bit 0 = FM
    uint8_t  m_control;     // bit1=SPSEL (0=MSP,1=PSP), bit0=nPRIV

    //----------------------------------------------------------------------
    // FPU registers (Cortex-M4F — single-precision only)
    //----------------------------------------------------------------------
    float    m_s[32];
    uint32_t m_fpscr;

    //----------------------------------------------------------------------
    // NVIC state
    //----------------------------------------------------------------------
    uint64_t m_irq_pending;     // bitmask of pending external IRQs
    uint64_t m_irq_active;      // bitmask of currently active external IRQs
    uint64_t m_irq_enabled;     // bitmask of NVIC-enabled IRQs
    int8_t   m_irq_priority[ARMM_NUM_IRQ]; // -128..127 (lower = higher priority)

    // System handler priorities (stored separately)
    int8_t   m_exc_priority[16]; // indices 0-15 for exceptions 0-15

    bool     m_nmi_pending;
    bool     m_pendsv_pending;
    int      m_current_exception; // 0 = thread mode

    //----------------------------------------------------------------------
    // System Control Block
    //----------------------------------------------------------------------
    uint32_t m_vtor;        // Vector Table Offset Register (SCB+0x08, addr 0xE000ED08)

    //----------------------------------------------------------------------
    // SysTick
    //----------------------------------------------------------------------
    uint32_t m_systick_ctrl;
    uint32_t m_systick_load;
    uint32_t m_systick_val;
    uint32_t m_systick_frac;    // sub-tick accumulator for the external-clock prescaler
    uint32_t m_systick_ext_div; // CPU-clock divider for the external reference (default 8 = AHB/8)
    bool     m_systick_pending; // SysTick exception pending (separate from COUNTFLAG)

    //----------------------------------------------------------------------
    // Execution state
    //----------------------------------------------------------------------
    int      m_icount;
    bool     m_sleeping;    // WFI/WFE

    //----------------------------------------------------------------------
    // Helpers: flag accessors
    //----------------------------------------------------------------------
    inline bool n_flag() const  { return (m_xpsr >> 31) & 1; }
    inline bool z_flag() const  { return (m_xpsr >> 30) & 1; }
    inline bool c_flag() const  { return (m_xpsr >> 29) & 1; }
    inline bool v_flag() const  { return (m_xpsr >> 28) & 1; }
    inline void set_n(bool v)   { m_xpsr = (m_xpsr & ~ARMM_PSR_N) | (v ? ARMM_PSR_N : 0); }
    inline void set_z(bool v)   { m_xpsr = (m_xpsr & ~ARMM_PSR_Z) | (v ? ARMM_PSR_Z : 0); }
    inline void set_c(bool v)   { m_xpsr = (m_xpsr & ~ARMM_PSR_C) | (v ? ARMM_PSR_C : 0); }
    inline void set_v(bool v)   { m_xpsr = (m_xpsr & ~ARMM_PSR_V) | (v ? ARMM_PSR_V : 0); }
    inline void set_nz(uint32_t result) { set_n(BIT(result, 31)); set_z(result == 0); }
    inline void set_nzcv(uint32_t result, bool c, bool v) { set_nz(result); set_c(c); set_v(v); }

    // m_r[13] always holds the live SP; m_msp/m_psp hold banked copies.
    inline uint32_t &sp() { return m_r[13]; }
    inline bool msp_active() const { return (m_current_exception != 0) || !(m_control & 0x02); }

    // Raw bit access to single-precision FPU registers
    inline uint32_t sreg_raw(int i) const { uint32_t v; std::memcpy(&v, &m_s[i], 4); return v; }
    inline void set_sreg_raw(int i, uint32_t v) { std::memcpy(&m_s[i], &v, 4); }

    // SCB / PPB internal register handlers
    uint32_t scb_r(offs_t offset);
    void     scb_w(offs_t offset, uint32_t data);
    uint32_t systick_r(offs_t offset);
    void     systick_w(offs_t offset, uint32_t data);
    uint32_t nvic_r(offs_t offset);
    void     nvic_w(offs_t offset, uint32_t data);
    void     internal_map(address_map &map) ATTR_COLD;

    //----------------------------------------------------------------------
    // Memory access helpers
    //----------------------------------------------------------------------
    template <typename T> T ram_read(uint32_t addr)
    {
#ifdef LSB_FIRST
        uint32_t const offset = addr - m_fast_ram_start;
        if (offset < m_fast_ram_limit && !(addr & (sizeof(T) - 1)))
        {
            T value;
            std::memcpy(&value, m_fast_ram + offset, sizeof(value));
            return value;
        }
#endif
        // ARMv7E-M permits unaligned LDR/LDRH to normal memory, and the
        // firmware relies on it -- its LZ4 decompressor reads the 16-bit match
        // offset straight out of the compressed stream at whatever alignment it
        // lands on.  MAME's aligned accessors mask the low address bits off, so
        // an odd address would silently return the halfword below it; the
        // unaligned variants must be used instead.
        if constexpr (sizeof(T) == 1) return m_cache.read_byte(addr);
        else if constexpr (sizeof(T) == 2)
            return (addr & 1) ? m_cache.read_word_unaligned(addr) : m_cache.read_word(addr);
        else
            return (addr & 3) ? m_cache.read_dword_unaligned(addr) : m_cache.read_dword(addr);
    }

    template <typename T> void ram_write(uint32_t addr, T value)
    {
#ifdef LSB_FIRST
        uint32_t const offset = addr - m_fast_ram_start;
        if (offset < m_fast_ram_limit && !(addr & (sizeof(T) - 1)))
        {
            std::memcpy(m_fast_ram + offset, &value, sizeof(value));
            return;
        }
#endif
        // See ram_read: unaligned stores must not be silently aligned down.
        if constexpr (sizeof(T) == 1) m_cache.write_byte(addr, value);
        else if constexpr (sizeof(T) == 2)
        {
            if (addr & 1) m_cache.write_word_unaligned(addr, value);
            else m_cache.write_word(addr, value);
        }
        else
        {
            if (addr & 3) m_cache.write_dword_unaligned(addr, value);
            else m_cache.write_dword(addr, value);
        }
    }

    uint8_t  read8(uint32_t addr)  { return ram_read<uint8_t>(addr); }
    uint16_t read16(uint32_t addr) { return ram_read<uint16_t>(addr); }
    uint32_t read32(uint32_t addr) { return ram_read<uint32_t>(addr); }
    void write8(uint32_t addr, uint8_t v)   { ram_write(addr, v); }
    void write16(uint32_t addr, uint16_t v) { ram_write(addr, v); }
    void write32(uint32_t addr, uint32_t v) { ram_write(addr, v); }

    uint32_t stack_pop32()                 { uint32_t v = read32(sp()); sp() += 4; return v; }
    void     stack_push32(uint32_t v)      { sp() -= 4; write32(sp(), v); }

    //----------------------------------------------------------------------
    // Instruction decode/execute helpers
    //----------------------------------------------------------------------
    uint16_t fetch16();
    uint32_t fetch32_thumb2(uint16_t hw1);

    // Condition code check
    bool check_cond(uint8_t cond) const;

    // Thumb instruction handlers
    void execute_thumb16(uint16_t op);
    void execute_thumb32(uint32_t op);

    // Thumb-16 groups
    void t16_shift_imm(uint16_t op);
    void t16_add_sub_reg_imm3(uint16_t op);
    void t16_add_sub_cmp_mov_imm8(uint16_t op);
    void t16_data_proc(uint16_t op);
    void t16_special_branch(uint16_t op);
    void t16_ldr_pc(uint16_t op);
    void t16_load_store(uint16_t op);
    void t16_load_store_imm(uint16_t op);
    void t16_load_store_halfword(uint16_t op);
    void t16_load_store_sp(uint16_t op);
    void t16_adr_sp(uint16_t op);
    void t16_misc(uint16_t op);
    void t16_push_pop(uint16_t op);
    void t16_ldm_stm(uint16_t op);
    void t16_cond_branch(uint16_t op);
    void t16_svc(uint16_t op);
    void t16_uncond_branch(uint16_t op);

    // Thumb-32 groups
    void t32_alu(int opc, bool s, int rn, int rd, uint32_t a, uint32_t b, bool shift_carry);
    void t32_data_proc_shifted(uint32_t op);
    void t32_data_proc_imm(uint32_t op);
    void t32_data_proc_plain_imm(uint32_t op);
    void t32_branch_misc(uint32_t op);
    void t32_load_store_multiple(uint32_t op);
    void t32_load_store(uint32_t op);
    void t32_data_proc_reg(uint32_t op);
    void t32_multiply(uint32_t op);
    void t32_long_multiply(uint32_t op);
    void t32_coprocessor(uint32_t op);
    void t32_fpu(uint32_t op);

    // Exception / interrupt handling
    void exception_entry(int exc_num);
    void exception_return(uint32_t exc_return);
    void check_pending_exceptions();
    int  highest_priority_pending() const;
    uint32_t exception_priority(int exc) const;

    // SysTick
    void systick_tick(int cycles);
};

// device type declarations
DECLARE_DEVICE_TYPE(CORTEX_M4, armm_cpu_device)

#endif // MAME_CPU_ARMCORTEX_ARMM_H
