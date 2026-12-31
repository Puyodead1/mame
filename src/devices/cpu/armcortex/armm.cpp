// license:BSD-3-Clause
// copyright-holders:Puyodead1
/*
    ARM Cortex-M4F CPU emulator

    Implements the ARMv7E-M architecture:
      - Thumb / Thumb-2 instruction set (no ARM state on M-profile)
      - IT blocks
      - NVIC with 32 external IRQs
      - SysTick timer
      - Single-precision FPU (FPv4-SP-D16)
      - Nested exception handling with hardware stacking

    Reference: ARM Cortex-M4 Devices Generic User Guide (ARM DUI 0553B)
               ARMv7-M Architecture Reference Manual (ARM DDI 0403E)
*/

#include "emu.h"
#include "armm.h"
#include "armmdasm.h"

#include "emuopts.h"
#include "fileio.h"

#include "hashing.h"
#include "path.h"
#include "unzip.h"

#include <bit>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <unordered_map>
#include <vector>

//**************************************************************************
//  DEVICE TYPE
//**************************************************************************

DEFINE_DEVICE_TYPE(CORTEX_M4, armm_cpu_device, "cortex_m4", "ARM Cortex-M4F")

//**************************************************************************
//  CONSTRUCTOR
//**************************************************************************

armm_cpu_device::armm_cpu_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
    : armm_cpu_device(mconfig, CORTEX_M4, tag, owner, clock)
{
}

void armm_cpu_device::internal_map(address_map &map)
{
    // Private Peripheral Bus (0xE0000000 - 0xE00FFFFF)
    // SysTick: 0xE000E010, NVIC: 0xE000E100, SCB: 0xE000ED00
    map(0xE000E000, 0xE000EFFF).noprw(); // stub the whole PPB as NOP by default
    map(0xE000E010, 0xE000E01F).rw(FUNC(armm_cpu_device::systick_r), FUNC(armm_cpu_device::systick_w));
    map(0xE000E100, 0xE000E4FF).rw(FUNC(armm_cpu_device::nvic_r),    FUNC(armm_cpu_device::nvic_w));
    map(0xE000ED00, 0xE000ED3F).rw(FUNC(armm_cpu_device::scb_r),     FUNC(armm_cpu_device::scb_w));
}

uint32_t armm_cpu_device::scb_r(offs_t offset)
{
    switch (offset)
    {
        case 0x00/4: return 0x410fc241; // CPUID — Cortex-M4 r0p1
        case 0x04/4: // ICSR
            return (m_pendsv_pending ? 0x10000000U : 0) |
                   (m_systick_pending ? 0x04000000U : 0) |
                   ((uint32_t)m_current_exception & 0x1ffU);
        case 0x08/4: return m_vtor;     // VTOR
        case 0x18/4: // SHPR1: exceptions 4-7
            return ((uint32_t)(uint8_t)m_exc_priority[4]) | ((uint32_t)(uint8_t)m_exc_priority[5] << 8) |
                   ((uint32_t)(uint8_t)m_exc_priority[6] << 16) | ((uint32_t)(uint8_t)m_exc_priority[7] << 24);
        case 0x1c/4: // SHPR2: exceptions 8-11 (SVCall = 11)
            return ((uint32_t)(uint8_t)m_exc_priority[8]) | ((uint32_t)(uint8_t)m_exc_priority[9] << 8) |
                   ((uint32_t)(uint8_t)m_exc_priority[10] << 16) | ((uint32_t)(uint8_t)m_exc_priority[11] << 24);
        case 0x20/4: // SHPR3: exceptions 12-15 (PendSV = 14, SysTick = 15)
            return ((uint32_t)(uint8_t)m_exc_priority[12]) | ((uint32_t)(uint8_t)m_exc_priority[13] << 8) |
                   ((uint32_t)(uint8_t)m_exc_priority[14] << 16) | ((uint32_t)(uint8_t)m_exc_priority[15] << 24);
        default:     return 0;
    }
}

void armm_cpu_device::scb_w(offs_t offset, uint32_t data)
{
    switch (offset)
    {
        case 0x04/4: // ICSR — Interrupt Control and State Register
            if (data & 0x10000000U) m_pendsv_pending = true;  // PENDSVSET
            if (data & 0x08000000U) m_pendsv_pending = false; // PENDSVCLR
            if (data & 0x04000000U) m_systick_pending = true;  // PENDSTSET
            if (data & 0x02000000U) m_systick_pending = false; // PENDSTCLR
            break;
        case 0x08/4: m_vtor = data & 0xffffff80U; break; // VTOR
        case 0x18/4: // SHPR1
            for (int i = 0; i < 4; i++)
                m_exc_priority[4 + i] = (int8_t)((data >> (i * 8)) & 0xff);
            break;
        case 0x1c/4: // SHPR2
            for (int i = 0; i < 4; i++)
                m_exc_priority[8 + i] = (int8_t)((data >> (i * 8)) & 0xff);
            break;
        case 0x20/4: // SHPR3
            for (int i = 0; i < 4; i++)
                m_exc_priority[12 + i] = (int8_t)((data >> (i * 8)) & 0xff);
            break;
        default: break;
    }
}

uint32_t armm_cpu_device::systick_r(offs_t offset)
{
    switch (offset)
    {
        case 0: { uint32_t v = m_systick_ctrl; m_systick_ctrl &= ~0x10000U; return v; } // reading CTRL clears COUNTFLAG
        case 1: return m_systick_load;
        case 2: return m_systick_val;
        case 3: return 0x00000004U; // CALIB: SKEW set, no TENMS
        default: return 0;
    }
}

void armm_cpu_device::systick_w(offs_t offset, uint32_t data)
{
    switch (offset)
    {
        case 0: m_systick_ctrl = (m_systick_ctrl & 0x10000U) | (data & 0x7U); break; // CTRL: preserve COUNTFLAG
        case 1: m_systick_load = data & 0x00FFFFFFU; break; // LOAD
        case 2: m_systick_val = 0; m_systick_ctrl &= ~0x10000U; break; // any write clears VAL and COUNTFLAG
        default: break;
    }
}

uint32_t armm_cpu_device::nvic_r(offs_t offset)
{
    // ISERn (0xE000E100, offset 0+): Interrupt Set-Enable
    if (offset < 2)                  return uint32_t(m_irq_enabled >> (32 * offset));
    // ICERn (0xE000E180, offset 32+): Interrupt Clear-Enable
    if (offset >= 32 && offset < 34) return uint32_t(m_irq_enabled >> (32 * (offset - 32)));
    // ISPRn (0xE000E200, offset 64+): Interrupt Set-Pending
    if (offset >= 64 && offset < 66) return uint32_t(m_irq_pending >> (32 * (offset - 64)));
    // IPR0-IPR15 (0xE000E400, dword offset 192+): Interrupt Priority
    if (offset >= 192 && offset < 192 + ARMM_NUM_IRQ / 4)
    {
        int base = (offset - 192) * 4;
        uint32_t v = 0;
        for (int i = 0; i < 4 && base + i < ARMM_NUM_IRQ; i++)
            v |= (uint32_t)(uint8_t)m_irq_priority[base + i] << (i * 8);
        return v;
    }
    return 0;
}

void armm_cpu_device::nvic_w(offs_t offset, uint32_t data)
{
	if (offset < 2)                  { m_irq_enabled |=  uint64_t(data) << (32 * offset);        return; } // ISERn: set bits
    if (offset >= 32 && offset < 34) { m_irq_enabled &= ~(uint64_t(data) << (32 * (offset - 32))); return; } // ICERn: clear bits
    if (offset >= 64 && offset < 66) { m_irq_pending |=  uint64_t(data) << (32 * (offset - 64)); return; } // ISPRn: set pending
    if (offset >= 96 && offset < 98) { m_irq_pending &= ~(uint64_t(data) << (32 * (offset - 96))); return; } // ICPRn: clear pending
    if (offset >= 192 && offset < 192 + ARMM_NUM_IRQ / 4)  // IPRn at 0xE000E400: priority bytes
    {
        int base = (offset - 192) * 4;
        for (int i = 0; i < 4 && base + i < ARMM_NUM_IRQ; i++)
            m_irq_priority[base + i] = (int8_t)((data >> (i * 8)) & 0xFF);
    }
}

armm_cpu_device::armm_cpu_device(const machine_config &mconfig, device_type type,
                                  const char *tag, device_t *owner, uint32_t clock)
    : cpu_device(mconfig, type, tag, owner, clock)
    , m_program_config("program", ENDIANNESS_LITTLE, 32, 32, 0, address_map_constructor(FUNC(armm_cpu_device::internal_map), this))
    , m_program(nullptr)
    , m_debug_tx_cb(*this)
    , m_debug_tx_address(~0U)
    , m_xpsr(ARMM_PSR_T)       // Thumb always set on M-profile
    , m_msp(0)
    , m_psp(0)
    , m_itstate(0)
    , m_in_it(false)
    , m_primask(0)
    , m_basepri(0)
    , m_faultmask(0)
    , m_control(0)
    , m_fpscr(0)
    , m_irq_pending(0)
    , m_irq_active(0)
    , m_irq_enabled(0)
    , m_nmi_pending(false)
    , m_pendsv_pending(false)
    , m_current_exception(0)
    , m_vtor(0)
    , m_systick_ctrl(0)
    , m_systick_load(0)
    , m_systick_val(0)
    , m_systick_frac(0)
    , m_systick_ext_div(8)
    , m_systick_pending(false)
    , m_icount(0)
    , m_sleeping(false)
{
    std::fill(std::begin(m_r), std::end(m_r), 0U);
    std::fill(std::begin(m_s), std::end(m_s), 0.0f);
    std::fill(std::begin(m_irq_priority), std::end(m_irq_priority), 0);
    std::fill(std::begin(m_exc_priority), std::end(m_exc_priority), 0);
}

//**************************************************************************
//  DEVICE INTERFACE
//**************************************************************************

device_memory_interface::space_config_vector armm_cpu_device::memory_space_config() const
{
    return space_config_vector { std::make_pair(AS_PROGRAM, &m_program_config) };
}


std::unique_ptr<util::disasm_interface> armm_cpu_device::create_disassembler()
{
    return std::make_unique<armm_disassembler>();
}

void armm_cpu_device::device_start()
{
    m_program = &space(AS_PROGRAM);
    m_program->cache(m_cache);

    // State for debugger
    state_add(STATE_GENPC,     "GENPC",  m_r[15]).noshow();
    state_add(STATE_GENPCBASE, "CURPC",  m_r[15]).noshow();
    state_add(STATE_GENFLAGS,  "GENFLAGS", m_xpsr).formatstr("%10s").noshow();

    state_add(ARMM_R0,  "R0",   m_r[0]);
    state_add(ARMM_R1,  "R1",   m_r[1]);
    state_add(ARMM_R2,  "R2",   m_r[2]);
    state_add(ARMM_R3,  "R3",   m_r[3]);
    state_add(ARMM_R4,  "R4",   m_r[4]);
    state_add(ARMM_R5,  "R5",   m_r[5]);
    state_add(ARMM_R6,  "R6",   m_r[6]);
    state_add(ARMM_R7,  "R7",   m_r[7]);
    state_add(ARMM_R8,  "R8",   m_r[8]);
    state_add(ARMM_R9,  "R9",   m_r[9]);
    state_add(ARMM_R10, "R10",  m_r[10]);
    state_add(ARMM_R11, "R11",  m_r[11]);
    state_add(ARMM_R12, "R12",  m_r[12]);
    state_add(ARMM_SP,  "SP",   m_r[13]);
    state_add(ARMM_LR,  "LR",   m_r[14]);
    state_add(ARMM_PC,  "PC",   m_r[15]);
    state_add(ARMM_xPSR,    "xPSR",     m_xpsr);
    state_add(ARMM_MSP,     "MSP",      m_msp);
    state_add(ARMM_PSP,     "PSP",      m_psp);
    state_add(ARMM_PRIMASK, "PRIMASK",  m_primask).mask(0x01);
    state_add(ARMM_BASEPRI, "BASEPRI",  m_basepri);
    state_add(ARMM_FAULTMASK, "FAULTMASK", m_faultmask).mask(0x01);
    state_add(ARMM_CONTROL,  "CONTROL",  m_control).mask(0x03);
    state_add(ARMM_FPSCR,    "FPSCR",    m_fpscr);

    // FPU S registers exposed as raw uint32 via a union-style view
    for (int i = 0; i < 32; i++)
    {
        // Store as uint32 for debugger; reinterpret_cast is safe here
        uint32_t *raw = reinterpret_cast<uint32_t *>(&m_s[i]);
        state_add(ARMM_S0 + i, util::string_format("S%d", i).c_str(), *raw);
    }

    // Save state
    save_item(NAME(m_r));
    save_item(NAME(m_xpsr));
    save_item(NAME(m_msp));
    save_item(NAME(m_psp));
    save_item(NAME(m_itstate));
    save_item(NAME(m_primask));
    save_item(NAME(m_basepri));
    save_item(NAME(m_faultmask));
    save_item(NAME(m_control));
    save_item(NAME(m_s));
    save_item(NAME(m_fpscr));
    save_item(NAME(m_irq_pending));
    save_item(NAME(m_irq_active));
    save_item(NAME(m_irq_enabled));
    save_item(NAME(m_irq_priority));
    save_item(NAME(m_exc_priority));
    save_item(NAME(m_nmi_pending));
    save_item(NAME(m_pendsv_pending));
    save_item(NAME(m_current_exception));
    save_item(NAME(m_vtor));
    save_item(NAME(m_systick_ctrl));
    save_item(NAME(m_systick_load));
    save_item(NAME(m_systick_val));
    save_item(NAME(m_systick_frac));
    save_item(NAME(m_systick_pending));
    save_item(NAME(m_sleeping));
    save_item(NAME(m_gpm453x_vblank));

    set_icountptr(m_icount);
}

void armm_cpu_device::device_reset()
{
    // The driver's bootstrap() rewrites large parts of guest RAM (and patches
    // instructions in place) around reset, and a state load restores RAM
    // wholesale, so nothing compiled before this point can be trusted.
    jit_flush();

    // On reset, read initial SP and PC from vector table at VTOR (default 0x00000000)
    m_msp = read32(m_vtor + 0x00) & ~3U;
    uint32_t reset_vector = read32(m_vtor + 0x04);

    std::fill(std::begin(m_r), std::end(m_r), 0U);
    m_r[13] = m_msp;
    m_r[14] = 0xFFFFFFFF;  // EXC_RETURN sentinel
    m_r[15] = reset_vector & ~1U;

    m_xpsr        = ARMM_PSR_T;  // Thumb always set, no active exception
    m_psp         = 0;
    m_itstate     = 0;
    m_in_it       = false;
    m_primask     = 0;
    m_basepri     = 0;
    m_faultmask   = 0;
    m_control     = 0;           // Thread mode, MSP, privileged

    m_fpscr       = 0;

    m_irq_pending    = 0;
    m_irq_active     = 0;
    m_irq_enabled    = 0;
    m_nmi_pending    = false;
    m_pendsv_pending = false;
    m_current_exception = 0;

    // m_vtor is intentionally NOT reset here — it must be set by the driver
    // before reset (via set_vtor) to reflect the bootloader remap address.
    m_systick_ctrl = 0;
    m_systick_load = 0;
    m_systick_val  = 0;
    m_systick_frac = 0;
    m_systick_pending = false;

    m_sleeping = false;
    m_gpm453x_vblank = false;
}

void armm_cpu_device::state_string_export(const device_state_entry &entry, std::string &str) const
{
    if (entry.index() == STATE_GENFLAGS)
    {
        str = util::string_format("%c%c%c%c",
            n_flag() ? 'N' : '-',
            z_flag() ? 'Z' : '-',
            c_flag() ? 'C' : '-',
            v_flag() ? 'V' : '-');
    }
}

//**************************************************************************
//  IRQ INPUT
//**************************************************************************

void armm_cpu_device::execute_set_input(int inputnum, int state)
{
    if (inputnum == INPUT_LINE_NMI)
    {
        if (state)
            m_nmi_pending = true;
        if (state)
            dynarmic_request_exit();
        return;
    }

    int irq = inputnum - INPUT_LINE_IRQ0;
    if (irq < 0 || irq >= ARMM_NUM_IRQ)
        return;

    if (state)
    {
        m_irq_pending |= (uint64_t(1) << irq);
        dynarmic_request_exit();
    }
    else
        m_irq_pending &= ~(uint64_t(1) << irq);
}

//**************************************************************************
//  EXCEPTION / INTERRUPT HANDLING
//**************************************************************************

// ITSTATE is architecturally part of xPSR: IT[1:0] in bits [26:25] and IT[7:2]
// in bits [15:10].  It is held separately in m_itstate while executing, so it
// has to be folded into the xPSR value pushed by exception entry and recovered
// from the unstacked value on exception return.  Losing it means the remaining
// instructions of an IT block run unconditionally after any interrupt taken
// inside that block.
static constexpr uint32_t ARMM_PSR_IT_MASK = 0x0600fc00U;

static constexpr uint32_t armm_pack_itstate(uint8_t itstate)
{
	return ((uint32_t(itstate) & 0x03U) << 25) | ((uint32_t(itstate) >> 2) << 10);
}

static constexpr uint8_t armm_unpack_itstate(uint32_t xpsr)
{
	return uint8_t(((xpsr >> 25) & 0x03U) | (((xpsr >> 10) & 0x3fU) << 2));
}

void armm_cpu_device::exception_entry(int exc_num)
{
    // Hardware stacking — push exception frame onto current SP (m_r[13])
    // Frame: R0, R1, R2, R3, R12, LR, PC, xPSR
    bool was_psp = (m_current_exception == 0) && (m_control & 0x02);

    uint32_t frame_sp = m_r[13] - 32;
    bool pad = frame_sp & 4;
    if (pad)
        frame_sp -= 4; // 8-byte align; flag recorded in stacked xPSR[9]

    write32(frame_sp + 0,  m_r[0]);
    write32(frame_sp + 4,  m_r[1]);
    write32(frame_sp + 8,  m_r[2]);
    write32(frame_sp + 12, m_r[3]);
    write32(frame_sp + 16, m_r[12]);
    write32(frame_sp + 20, m_r[14]);       // LR saved
    write32(frame_sp + 24, m_r[15]);       // Return PC
    write32(frame_sp + 28, m_xpsr | armm_pack_itstate(m_itstate) | (pad ? 0x200 : 0));

    // EXC_RETURN value in LR: 0xFFFFFFF9 = return to Thread, MSP
    // 0xFFFFFFFD = return to Thread, PSP
    // 0xFFFFFFF1 = return to Handler
    if (m_current_exception != 0)
        m_r[14] = 0xFFFFFFF1U;
    else if (was_psp)
        m_r[14] = 0xFFFFFFFDU;
    else
        m_r[14] = 0xFFFFFFF9U;

    // Bank the frame SP, switch to MSP for the handler
    if (was_psp)
        m_psp = frame_sp;
    else
        m_msp = frame_sp;
    m_r[13] = m_msp;
    m_control &= ~0x02;
    m_itstate = 0;

    // Update xPSR with active exception number
    m_xpsr = (m_xpsr & ~0x1ffU) | (uint32_t)exc_num;
    m_current_exception = exc_num;

    // Fetch vector
    uint32_t vector = read32(m_vtor + exc_num * 4) & ~1U;
    m_r[15] = vector;

    m_icount -= 12; // typical exception entry latency
}

void armm_cpu_device::exception_return(uint32_t exc_return)
{
    // Determine SP to use for unstacking. Handlers run on MSP, which is live in
    // m_r[13]; a return to PSP unstacks from the banked PSP instead.
    bool to_psp = ((exc_return & 0x0f) == 0x0d);
    uint32_t frame_sp = to_psp ? m_psp : m_r[13];

    m_r[0]  = read32(frame_sp + 0);
    m_r[1]  = read32(frame_sp + 4);
    m_r[2]  = read32(frame_sp + 8);
    m_r[3]  = read32(frame_sp + 12);
    m_r[12] = read32(frame_sp + 16);
    m_r[14] = read32(frame_sp + 20);
    m_r[15] = read32(frame_sp + 24) & ~1U;
    uint32_t stacked_xpsr = read32(frame_sp + 28);

    // The stacked IPSR identifies the handler that was interrupted.  It is
    // zero when returning to Thread mode and non-zero for EXC_RETURN F1
    // (return to Handler mode).
    int const returning_from = m_current_exception;
    int const restored_exception = stacked_xpsr & ARMM_PSR_ISR_MASK;
    m_xpsr = (stacked_xpsr & ~(0x200U | ARMM_PSR_IT_MASK)) | ARMM_PSR_T;

    uint32_t new_sp = frame_sp + 32 + ((stacked_xpsr & 0x200) ? 4 : 0);

    if (to_psp)
    {
        m_psp = new_sp;
        m_control |= 0x02;
    }
    else
    {
        m_msp = new_sp;
        m_control &= ~0x02;
    }
    m_r[13] = new_sp;

    // Deactivate the exception being returned from and restore the handler
    // that it pre-empted, if any.
    if (returning_from >= ARMM_EXC_IRQ0)
        m_irq_active &= ~(uint64_t(1) << (returning_from - ARMM_EXC_IRQ0));
    m_current_exception = restored_exception;
    m_itstate = armm_unpack_itstate(stacked_xpsr);

    m_icount -= 10;
}

// Priority of a pending exception, as unsigned 0-255 (lower = more urgent)
uint32_t armm_cpu_device::exception_priority(int exc) const
{
    if (exc >= ARMM_EXC_IRQ0)
        return (uint8_t)m_irq_priority[exc - ARMM_EXC_IRQ0];
    if (exc >= 4 && exc < 16)
        return (uint8_t)m_exc_priority[exc];
    return 0; // reset/NMI/hardfault: fixed high priority
}

int armm_cpu_device::highest_priority_pending() const
{
    // NMI first (priority -2, not maskable)
    if (m_nmi_pending)
        return ARMM_EXC_NMI;

    int best = 0;
    uint32_t best_pri = 0x100;

    // Lower exception number wins ties, so scan PendSV (14) before SysTick (15)
    if (m_pendsv_pending && exception_priority(ARMM_EXC_PENDSV) < best_pri)
    {
        best = ARMM_EXC_PENDSV;
        best_pri = exception_priority(ARMM_EXC_PENDSV);
    }
    if (m_systick_pending && exception_priority(ARMM_EXC_SYSTICK) < best_pri)
    {
        best = ARMM_EXC_SYSTICK;
        best_pri = exception_priority(ARMM_EXC_SYSTICK);
    }

    uint64_t active = m_irq_pending & m_irq_enabled;
    while (active)
    {
        int const i = std::countr_zero(active);
        active &= active - 1;
        if ((uint8_t)m_irq_priority[i] < best_pri)
        {
            best = ARMM_EXC_IRQ0 + i;
            best_pri = (uint8_t)m_irq_priority[i];
        }
    }

    return best;
}

void armm_cpu_device::check_pending_exceptions()
{
    // Cheap fast-out for the overwhelmingly common case (nothing pending) -
    // avoids the 64-line IRQ bitmask scan in highest_priority_pending() on
    // every single interpreted instruction.
    if (!m_nmi_pending && !m_pendsv_pending && !m_systick_pending && !(m_irq_pending & m_irq_enabled))
        return;

    // NMI still bypasses masking and the current simplified no-preemption
    // rule. Do not repeatedly arbitrate IRQs that cannot be taken anyway.
    if (!m_nmi_pending && ((m_primask & 1) || m_current_exception != 0))
        return;

    int exc = highest_priority_pending();
    if (exc == 0)
        return;

    // NMI always preempts
    if (exc == ARMM_EXC_NMI)
    {
        m_nmi_pending = false;
        exception_entry(exc);
        return;
    }

    if (m_primask & 1)
        return; // all configurable-priority exceptions masked

    // BASEPRI masks exceptions whose priority value is >= BASEPRI (when nonzero).
    // FreeRTOS critical sections rely on this.
    if (m_basepri != 0 && exception_priority(exc) >= m_basepri)
        return;

    if (m_current_exception != 0)
        return; // simplified: no preemption of an active handler

    if (exc == ARMM_EXC_PENDSV)
    {
        m_pendsv_pending = false;
        exception_entry(exc);
        return;
    }

    if (exc == ARMM_EXC_SYSTICK)
    {
        m_systick_pending = false;
        exception_entry(exc);
        return;
    }

    // External IRQ
    int irq = exc - ARMM_EXC_IRQ0;
    if (irq >= 0 && irq < ARMM_NUM_IRQ)
    {
        m_irq_pending &= ~(uint64_t(1) << irq);
        m_irq_active  |= (uint64_t(1) << irq);
        exception_entry(exc);
    }
}

//**************************************************************************
//  SYSTICK
//**************************************************************************

void armm_cpu_device::systick_tick(int cycles)
{
    if (!(m_systick_ctrl & 1))
        return; // SysTick not enabled

    // CLKSOURCE (CTRL bit2) = 0 selects the implementation-defined external
    // reference clock, modelled as CPU clock / m_systick_ext_div
    if (!(m_systick_ctrl & 4))
    {
        m_systick_frac += cycles;
        if (m_systick_frac < m_systick_ext_div)
            return;
        cycles = m_systick_frac / m_systick_ext_div;
        m_systick_frac %= m_systick_ext_div;
        if (cycles == 0)
            return;
    }

    if (cycles == 0)
        return;

    // A zero VAL reloads on the next edge without setting COUNTFLAG.
    if (m_systick_val == 0)
    {
        m_systick_val = m_systick_load;
        --cycles;
    }
    if (cycles == 0 || m_systick_val == 0)
        return; // LOAD=0 never produces a 1-to-0 transition

    if (uint32_t(cycles) < m_systick_val)
    {
        m_systick_val -= cycles;
        return;
    }

    cycles -= m_systick_val;
    m_systick_ctrl |= 0x10000;
    if (m_systick_ctrl & 2)
        m_systick_pending = true;

    // Subsequent periods consist of one reload edge and LOAD decrement
    // edges. Fold whole periods so sleeping CPUs need not count each edge.
    uint32_t const remainder = uint32_t(cycles) % (m_systick_load + 1);
    m_systick_val = remainder ? m_systick_load + 1 - remainder : 0;
}

//**************************************************************************
//  FETCH HELPERS
//**************************************************************************

uint16_t armm_cpu_device::fetch16()
{
    uint16_t v = read16(m_r[15]);
    m_r[15] += 2;
    return v;
}

uint32_t armm_cpu_device::fetch32_thumb2(uint16_t hw1)
{
    uint16_t hw2 = fetch16();
    return ((uint32_t)hw1 << 16) | hw2;
}

//**************************************************************************
//  CONDITION CODE CHECK
//**************************************************************************

bool armm_cpu_device::check_cond(uint8_t cond) const
{
    switch (cond & 0xf)
    {
        case 0x0: return  z_flag();                         // EQ
        case 0x1: return !z_flag();                         // NE
        case 0x2: return  c_flag();                         // CS/HS
        case 0x3: return !c_flag();                         // CC/LO
        case 0x4: return  n_flag();                         // MI
        case 0x5: return !n_flag();                         // PL
        case 0x6: return  v_flag();                         // VS
        case 0x7: return !v_flag();                         // VC
        case 0x8: return  c_flag() && !z_flag();            // HI
        case 0x9: return !c_flag() ||  z_flag();            // LS
        case 0xa: return  n_flag() == v_flag();             // GE
        case 0xb: return  n_flag() != v_flag();             // LT
        case 0xc: return !z_flag() && (n_flag() == v_flag()); // GT
        case 0xd: return  z_flag() || (n_flag() != v_flag()); // LE
        case 0xe: return true;                               // AL
        default:  return true;                               // AL (0xf)
    }
}

//**************************************************************************
//  EXECUTE LOOP
//**************************************************************************

// Set to 1 to enable instruction trace; 0 to disable
#define ARMM_TRACE 0
#if ARMM_TRACE
static FILE *s_trace_fp = nullptr;
static uint64_t s_trace_count = 0;
static constexpr uint64_t TRACE_MAX = 500000;
// After TRACE_MAX sequential lines, keep logging only first-visits of new PCs
// (coverage mode) so long loops don't swamp the trace.
static std::vector<bool> s_trace_seen;
#endif

// "PKGz" packed-archive lookup for LeapFrog gfx package files (e.g. gfx.pkz).
// Format (reverse-engineered from gfx.pkz): 4-byte magic "PKGz"; u32 fields at
// 0x4 (unknown/checksum), 0x8 (approximate total size, not exactly filesize -
// unreliable, do not use), 0xc (entry count), 0x10 (unknown, maybe version),
// 0x14 (data start offset); then a flat directory table of `count` 8-byte
// {u32 offset, u32 length} entries starting at 0x20, each entry's byte range
// possibly followed by a few bytes of zero padding before the next entry
// (alignment filler, not part of any entry's data). There is no separate
// name table - guest code opens sub-entries by bare filename (e.g.
// "PUPPET_TITLE.geb") with no drive prefix.  Each directory entry is an LZ4
// block whose 128 KiB output contains several self-describing resources.
// Searching the compressed bytes only finds names emitted as literals and
// misses names represented by LZ4 matches, so build a complete name-to-block
// index from the decompressed directory instead.
static bool gpm453x_pkgz_lookup(std::string const &package_path, std::string const &name, uint32_t &out_offset, uint32_t &out_length)
{
	struct cache_entry
	{
		std::string data;
		std::unordered_map<std::string, std::pair<uint32_t, uint32_t>> names;
	};
	static std::unordered_map<std::string, cache_entry> s_cache;
	auto it = s_cache.find(package_path);
	if (it == s_cache.end())
	{
		std::ifstream f(package_path, std::ios::binary);
		if (!f)
			return false;
		std::string bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
		// Mirror the verified bad-dump corrections applied by File_read below,
		// otherwise their blocks cannot contribute names to this host index.
		auto const patch = [&] (char const *package, size_t offset, uint8_t value)
		{
			if (package_path.find(package) != std::string::npos && offset < bytes.size())
				bytes[offset] = char(value);
		};
		patch("/UK/Gfx/COM/gfx.pkz",  0x0fff22, 0x06);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x8d18c3, 0x0e);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x8d18f5, 0x68);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x320a6d, 0x0c);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x33e437, 0x03);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x3c6e7f, 0x08);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x1fb4e0, 0x61);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x259a39, 0xf4);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x292e71, 0x15);
		patch("/UK/Gfx/MENU/gfx.pkz", 0x292e75, 0xb0);
		it = s_cache.emplace(package_path, cache_entry{ std::move(bytes), { } }).first;
	}
	std::string const &data = it->second.data;
	if (data.size() < 0x24 || std::memcmp(data.data(), "PKGz", 4) != 0)
		return false;
	uint32_t count;
	std::memcpy(&count, data.data() + 0xc, 4);
	if (uint64_t(0x20) + uint64_t(count) * 8 > data.size())
		return false;
	if (it->second.names.empty())
	{
		for (uint32_t i = 0; i < count; i++)
		{
			uint32_t off, len;
			std::memcpy(&off, data.data() + 0x20 + i * 8, 4);
			std::memcpy(&len, data.data() + 0x20 + i * 8 + 4, 4);
			if (uint64_t(off) + len > data.size())
				continue;
			uint8_t const *src = reinterpret_cast<uint8_t const *>(data.data()) + off;
			size_t ip = 0;
			std::vector<uint8_t> output;
			output.reserve(0x20000);
			bool valid = true;
			while (ip < len && output.size() <= 0x20000)
			{
				uint8_t const token = src[ip++];
				size_t literal_length = token >> 4;
				if (literal_length == 15)
				{
					uint8_t extension;
					do
					{
						if (ip >= len) { valid = false; break; }
						extension = src[ip++];
						literal_length += extension;
					} while (extension == 255);
				}
				if (!valid || ip + literal_length > len || output.size() + literal_length > 0x20000)
					{ valid = false; break; }
				output.insert(output.end(), src + ip, src + ip + literal_length);
				ip += literal_length;
				if (ip == len)
					break;
				if (ip + 2 > len)
					{ valid = false; break; }
				uint32_t const distance = src[ip] | (uint32_t(src[ip + 1]) << 8);
				ip += 2;
				if (!distance || distance > output.size())
					{ valid = false; break; }
				size_t match_length = (token & 15) + 4;
				if ((token & 15) == 15)
				{
					uint8_t extension;
					do
					{
						if (ip >= len) { valid = false; break; }
						extension = src[ip++];
						match_length += extension;
					} while (extension == 255);
				}
				if (!valid || output.size() + match_length > 0x20000)
					{ valid = false; break; }
				for (size_t j = 0; j < match_length; j++)
					output.push_back(output[output.size() - distance]);
			}
			if (!valid)
				continue;
			size_t name_count = 0;
			for (size_t end = 3; end < output.size(); end++)
				if (output[end - 3] == '.' && output[end - 2] == 'g' && output[end - 1] == 'e' && output[end] == 'b')
					name_count++;
			// RESOURCE_RCX.BIN itself occupies several package blocks and
			// repeats hundreds of resource names as catalogue records.  Those
			// are not the blocks File_open must return for the named artwork.
			if (name_count > 100)
				continue;
			for (size_t end = 3; end + 1 < output.size(); end++)
			{
				if (output[end - 3] != '.' || output[end - 2] != 'g' || output[end - 1] != 'e' || output[end] != 'b')
					continue;
				size_t begin = end - 3;
				while (begin)
				{
					uint8_t const ch = output[begin - 1];
					if (!((ch >= 'A' && ch <= 'Z') || (ch >= 'a' && ch <= 'z') ||
						(ch >= '0' && ch <= '9') || ch == '_' || ch == '-' || ch == '.'))
						break;
					--begin;
				}
				// Pixel data immediately preceding a trailing resource name can
				// itself end in ASCII and otherwise become part of the key.
				// Generated sprite resources have an unambiguous S_ prefix.
				for (size_t p = begin; p + 1 < end; p++)
					if (output[p] == 'S' && output[p + 1] == '_')
						begin = p;
				if (begin < end - 3)
					// Names also occur in an early package catalogue.  The later
					// occurrence is the resource's actual data block, so overwrite
					// catalogue mappings as the directory is scanned in order.
					it->second.names.insert_or_assign(std::string(reinterpret_cast<char const *>(&output[begin]), end + 1 - begin),
						std::make_pair(off, len));
			}
		}
	}
	auto const found = it->second.names.find(name);
	if (found != it->second.names.end())
	{
		out_offset = found->second.first;
		out_length = found->second.second;
		return true;
	}
	// This final frame name itself crosses the boundary after MENU block 75;
	// its resource begins in that block but no complete copy of the name exists
	// in either decompressed block for the indexer to discover.
	if (package_path.find("/UK/Gfx/MENU/gfx.pkz") != std::string::npos &&
		name == "S_191_ATV_NIS_INTRO_NIS1_BG1_PNG_65.geb")
	{
		out_offset = 0x27de50;
		out_length = 0x15031;
		return true;
	}
	// A filename can straddle a 128 KiB LZ4 boundary and therefore not exist
	// contiguously in either decompressed block.  If the immediately adjacent
	// numbered resources exist, the missing one begins in the lower block.
	size_t const suffix = name.rfind(".geb");
	if (suffix != std::string::npos)
	{
		size_t digits = suffix;
		while (digits && name[digits - 1] >= '0' && name[digits - 1] <= '9')
			--digits;
		if (digits < suffix)
		{
			unsigned number = 0;
			for (size_t p = digits; p < suffix; p++)
				number = number * 10 + unsigned(name[p] - '0');
			if (number)
			{
				char lower_digits[16], upper_digits[16];
				std::snprintf(lower_digits, sizeof(lower_digits), "%0*u", int(suffix - digits), number - 1);
				std::snprintf(upper_digits, sizeof(upper_digits), "%0*u", int(suffix - digits), number + 1);
				auto const lower = it->second.names.find(name.substr(0, digits) + lower_digits + name.substr(suffix));
				auto const upper = it->second.names.find(name.substr(0, digits) + upper_digits + name.substr(suffix));
				if (lower != it->second.names.end() && upper != it->second.names.end())
				{
					out_offset = lower->second.first;
					out_length = lower->second.second;
					return true;
				}
			}
		}
	}
	return false;
}

// Bring-up state for the GPM453x FAPP/NAND/filesystem traps.  These were
// function-local statics of execute_run(); they are file-scope now only so
// that pc_trap(), split out of that function, can still see them.  Lifetime
// and (non-)save-state behaviour are unchanged.
static bool gpm453x_mount_active = false;
static FILE *gpm453x_host_files[48] = { };
static std::string gpm453x_host_file_paths[48];
static std::string gpm453x_last_pkgz_path;

// Firmware PCs intercepted by pc_trap() below.  Kept as a sorted array so
// the block compiler can query the set (a trap PC must be a block start,
// and a trap may skip the instruction entirely), rather than the list
// existing only as case labels inside the switch where it cannot be read.
// Verified against the case labels by a static_assert-style unit below.
const uint32_t armm_cpu_device::s_trap_pcs[armm_cpu_device::TRAP_PC_COUNT] =
{
	0x00003aa0, 0x000063e4, 0x0000644c, 0x00006488,
	0x000064a8, 0x000064f8, 0x00006524, 0x0000658c,
	0x00006664, 0x0000a31c, 0x0001e310, 0x0001e3ec,
	0x000216dc, 0x0002307c, 0x003003a4, 0x003007c4,
	0x003007c8, 0x00300be4, 0x00301024, 0x00330d28,
	0x003324f8, 0x0033250e, 0x00332528, 0x00333f84,
	0x0033426c, 0x003346d0, 0x003346de, 0x00334728,
	0x0033475c, 0x003347ac, 0x003347b2, 0x00334a08,
	0x0033536e, 0x0033537e, 0x0033539a, 0x00352794,
	0x00358cf0, 0x0035d680, 0x0035d998, 0x00368f22,
	0x0036a488, 0x0036a874,
};

// The US build (Mar 31 2022) of the UK build's (Jun 24 2021) code, found by
// matching the surrounding instructions.  Its Base_Main has three copies of the
// final wait loop at UK 0x1e3ec, selected by region code.  The US region code takes
// another path, with boot audio, which reaches the same hand-off at 0x1e8f6.
const armm_cpu_device::trap_remap armm_cpu_device::s_us_traps[] =
{
	{ 0x000042e0, 0x00003aa0 }, { 0x00006ca8, 0x000063e4 }, { 0x00006d10, 0x0000644c },
	{ 0x00006d4c, 0x00006488 }, { 0x00006d6c, 0x000064a8 }, { 0x00006dbc, 0x000064f8 },
	{ 0x00006de8, 0x00006524 }, { 0x00006e50, 0x0000658c }, { 0x00006f28, 0x00006664 },
	{ 0x0000abe0, 0x0000a31c }, { 0x0001e844, 0x0001e310 }, { 0x0001e8f6, 0x0001e3ec },
	{ 0x0001e97c, 0x0001e3ec }, { 0x0001e9da, 0x0001e3ec }, { 0x0001eac6, 0x0001e3ec },
	{ 0x00021d38, 0x000216dc }, { 0x000236d8, 0x0002307c }, { 0x00046db0, 0x00046db0 },
	{ 0x003003a4, 0x003003a4 }, { 0x003007c4, 0x003007c4 }, { 0x003007c8, 0x003007c8 },
	{ 0x00300be4, 0x00300be4 }, { 0x00301024, 0x00301024 }, { 0x00330fd4, 0x00330d28 },
	{ 0x003327a4, 0x003324f8 }, { 0x003327ba, 0x0033250e }, { 0x003327d4, 0x00332528 },
	{ 0x00334230, 0x00333f84 }, { 0x00334518, 0x0033426c }, { 0x0033497c, 0x003346d0 },
	{ 0x0033498a, 0x003346de }, { 0x003349d4, 0x00334728 }, { 0x00334a08, 0x0033475c },
	{ 0x00334a58, 0x003347ac }, { 0x00334a5e, 0x003347b2 }, { 0x00334cb4, 0x00334a08 },
	{ 0x0033561a, 0x0033536e }, { 0x0033562a, 0x0033537e }, { 0x00335646, 0x0033539a },
	{ 0x00352a40, 0x00352794 }, { 0x00358f98, 0x00358cf0 }, { 0x0035d93c, 0x0035d680 },
	{ 0x0035dc54, 0x0035d998 }, { 0x003691de, 0x00368f22 }, { 0x0036a744, 0x0036a488 },
	{ 0x0036ab30, 0x0036a874 },
};

const armm_cpu_device::firmware_info armm_cpu_device::s_firmware_uk =
{
	nullptr, 0,
	0x0013d650, 0x0048d988, 0x0048d9c4, 0x0045eafc, 0x0002c800,
	0x00002eb5, 0x0001ed8f, 0x00033cad, 0x00142b7c, 0x00142b94,
	0x00300000, "leapland_fs", "/tmp/leapland-fs-overlay"
};

const armm_cpu_device::firmware_info armm_cpu_device::s_firmware_us =
{
	s_us_traps, unsigned(std::size(s_us_traps)),
	0x0013ecd4, 0x0048dcc8, 0x0048dd04, 0x0045ee3c, 0x0002ce5c,
	0x00003729, 0x0001f3eb, 0x00034309, 0x001441fc, 0x00144214,
	0x00300000, "leaplandu_fs", "/tmp/leaplandu-fs-overlay"
};

// PAW Patrol (Feb 4 2021) shares LeapLand's resident code.  Its FAPP region is
// overlaid by a different program for each mini game, so only resident-code
// traps are safe here; the LeapLand FAPP ones are nearly all logging anyway.
// Base_Main has three copies of the final wait loop, selected by region code; all
// of them time out to 0x1f43c.  That enters the firmware's own application loader,
// which reads fapp.bin or the queued mini game from the file system and runs it.
const armm_cpu_device::trap_remap armm_cpu_device::s_pawp_traps[] =
{
	{ 0x000049d0, 0x00003aa0 }, { 0x0000739c, 0x000063e4 }, { 0x00007404, 0x0000644c },
	{ 0x00007440, 0x00006488 }, { 0x00007460, 0x000064a8 }, { 0x000074b0, 0x000064f8 },
	{ 0x000074dc, 0x00006524 }, { 0x00007544, 0x0000658c }, { 0x0000761c, 0x00006664 },
	{ 0x0000b2cc, 0x0000a31c }, { 0x0001e06c, 0x0001d124 }, { 0x0001f316, 0x0001e310 },
	{ 0x0001f424, 0x0001e3ec }, { 0x0001f594, 0x0001e3ec }, { 0x0001f630, 0x0001e3ec },
	{ 0x000228d0, 0x000216dc }, { 0x00024270, 0x0002307c }, { 0x00047950, 0x00046db0 },
};

const armm_cpu_device::firmware_info armm_cpu_device::s_firmware_pawp =
{
	s_pawp_traps, unsigned(std::size(s_pawp_traps)),
	0x0016fdc0, 0, 0, 0, 0x0002d9f4, // the zeroes are used by FAPP traps only
	0x00003e0d, 0x0001ff83, 0x00034ea1, 0x0017533c, 0x00175354,
	0x0001f43c, "leappawp_fs", "/tmp/leappawp-fs-overlay"
};

// Where the files extracted from the NAND file system are.  In order: the
// LEAPLAND_FS_ROOT folder, a loose folder in the working directory, or the "fs/"
// entries of the set's own ROM archive.  The latter are unpacked to a temporary
// folder, because the bridge needs seekable files; entries already there with the
// right checksum are kept.
std::string const &armm_cpu_device::gpm453x_fs_root()
{
	if (!m_fs_root.empty())
		return m_fs_root;

	m_fs_root = m_firmware->fs_root;
	if (char const *const configured_root = std::getenv("LEAPLAND_FS_ROOT"))
	{
		m_fs_root = configured_root;
		return m_fs_root;
	}

	std::error_code ec;
	if (std::filesystem::is_directory(m_fs_root, ec))
		return m_fs_root;

	std::filesystem::path const cache = std::filesystem::temp_directory_path(ec) / (std::string("mame-") + m_firmware->fs_root);
	path_iterator paths(machine().options().media_path());
	std::string directory;
	unsigned found = 0, failed = 0;
	while (!found && !failed && paths.next(directory))
	{
		util::archive_file::ptr archive;
		if (util::archive_file::open_zip(util::path_concat(directory, std::string(machine().system().name) + ".zip"), archive))
			continue;

		std::vector<uint8_t> data;
		for (int entry = archive->first_file(); entry >= 0; entry = archive->next_file())
		{
			std::string const name = archive->current_name();
			if (archive->current_is_directory() || name.compare(0, 3, "fs/") || name.find("..") != std::string::npos)
				continue;

			found++;
			std::filesystem::path const target = cache / name.substr(3);
			uint64_t const length = archive->current_uncompressed_length();
			data.resize(length);
			if (std::filesystem::file_size(target, ec) == length && !ec)
			{
				std::ifstream existing(target, std::ios::binary);
				if (existing.read(reinterpret_cast<char *>(data.data()), length) &&
					uint32_t(util::crc32_creator::simple(data.data(), length)) == archive->current_crc())
					continue;
			}

			std::filesystem::create_directories(target.parent_path(), ec);
			bool written = false;
			if (!archive->decompress(data.data(), length))
			{
				std::ofstream output(target, std::ios::binary | std::ios::trunc);
				output.write(reinterpret_cast<char const *>(data.data()), length);
				output.close();
				written = bool(output);
			}
			if (!written)
				failed++;
		}
	}

	if (found && !failed)
		m_fs_root = cache.string();
	else
		osd_printf_error("%s: no usable extracted file system (%u files found in the ROM archive, %u failed to unpack)\n", machine().system().name, found, failed);
	return m_fs_root;
}

void armm_cpu_device::set_gpm453x_firmware(gpm453x_firmware firmware)
{
	switch (firmware)
	{
	case gpm453x_firmware::LEAPLAND_UK: m_firmware = &s_firmware_uk; break;
	case gpm453x_firmware::LEAPLAND_US: m_firmware = &s_firmware_us; break;
	case gpm453x_firmware::PAWP_UK:     m_firmware = &s_firmware_pawp; break;
	}
}

// Returns true if the trap fully handled this PC and the instruction at it
// must be skipped -- i.e. the `continue` of the original inline switch.
// Returning false means "fall through to normal execution", which is what
// every switch-level `break` below does by reaching the end of the function.
// Guest-RAM writes performed by the bring-up traps.  These go through the
// address space rather than ram_write(), so they bypass the block cache's store
// barrier entirely -- and several of them genuinely patch code (the
// DrvNand_initial stub at 0x2c800, the COMTBL bit fixups, and every byte of the
// FAPP overlay delivered by the host-file bridge).  Routing them through one
// place means a new trap cannot silently leave a stale block behind.  The extra
// invalidation on the ones that only touch data costs nothing measurable; these
// fire a few thousand times over a whole boot.
void armm_cpu_device::trap_write_byte(uint32_t addr, uint8_t value)
{
	m_program->write_byte(addr, value);
	invalidate_code_range(addr, 1);
}

void armm_cpu_device::trap_write_dword(uint32_t addr, uint32_t value)
{
	m_program->write_dword(addr, value);
	invalidate_code_range(addr, 4);
}

bool armm_cpu_device::pc_trap()
{
	// Bring-up instrumentation for the GPM453x FAPP/NAND/filesystem boot
	// path.  These traps intercept specific host-runtime PCs to substitute
	// host file I/O and to skip hardware that isn't modelled (AXI DMA, SPU,
	// PPU vblank ack).  Dispatched as a single switch (rather than a chain
	// of sequential PC compares) since this runs on every interpreted
	// instruction once gpm453x_mount_active is set, which is for virtually
	// the whole session.
	switch (m_firmware->remap ? trap_id(m_r[15]) : m_r[15])
	{
	case 0x00046db0:
		// US build only (this ID is the US address; the UK build has no such
		// code and no trap here).  Veneer to the clock setup routine that runs
		// from local memory.  It retrains the DDR timing after changing the PLL,
		// stepping the read delay until a test pattern comes back wrong; emulated
		// memory never returns a wrong value, so that search cannot end.  Return
		// to the caller, leaving the clock state as the UK build has it.
		m_r[15] = m_r[14] & ~1u;
		return true;

	case 0x0000a31c:
		// PPU_waitVBLK.  0x13d650 is a "frame already pending" flag: the
		// function spins while it is set, then sets it itself and tail-calls
		// sub_98ac, which is the entire per-frame commit -- sprite DMA,
		// palette/textplane/sprite register copy, and finally R_PPU_FB_GO.
		// Only the real PPU vblank ISR clears the flag, and we raise no
		// periodic PPU interrupt, so stand in for the ISR here: clear the
		// flag once per display blank and let the guest's own code go on to
		// commit the frame it just built.
		//
		// Until that blank arrives the hardware would spin.  Sleep at the
		// function's entry instead; SysTick still wakes the CPU every
		// millisecond, so other tasks are scheduled as usual, and the trap
		// is taken again on return.  Clearing the flag unconditionally made
		// the engine build hundreds of frames a second that nobody saw.
		if (gpm453x_mount_active)
		{
			if (!m_gpm453x_vblank)
			{
				m_sleeping = true;
				return true;
			}
			m_gpm453x_vblank = false;
			trap_write_dword(m_firmware->vblank_flag, 0);
		}
		break;

	case 0x00358cf0:
		// sub_358CF0 (FAPP generic JSON load utility) - LR at the
		// File_open trap below is always this function's own return
		// address (it's the direct caller of File_open), so it can't
		// distinguish which of the ~87 higher-level call sites is
		// driving the observed steady per-tick SaveSelectionMenu.json/
		// save1_record.json read loop.  Log this function's own
		// caller (its LR) instead - purely observational, does not
		// alter control flow.
		if (gpm453x_mount_active)
		{
			static unsigned json_load_calls = 0;
			if (json_load_calls++ < 4096)
				osd_printf_info("FAPP JSON-LOAD-CALLER lr=%08x\n", m_r[14]);
		}
		break;

	case 0x003003a4:
		// sub_3003A4 ("OurStage::init()" per its own debug string) -
		// top-level app/stage init: constructs the Frontend/GameControl
		// object (sub_300F9C -> Frontend_GameControl_init) which loads
		// the menu's real graphics package ("Applications/Bundle/MENU/
		// gfx.pkz" via load_gfx_package_bank).  Purely observational:
		// does this ever run at all during boot?
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP OurStage-init-ENTRY lr=%08x count=%u\n", m_r[14], hits);
		}
		break;

	case 0x00368f22:
		// sub_368F22 - the real event-post backend behind sub_368F18
		// (the thin >=1000 filter called from the sub_3013B8 message
		// handler and elsewhere).  Purely observational: are UI/scene
		// events actually being posted/pumped at all after the initial
		// boot sequence, or does event flow stop entirely?
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 256)
				osd_printf_info("FAPP EVENT-POST lr=%08x count=%u\n", m_r[14], hits);
		}
		break;

	case 0x00300be4:
		// load_gfx_package_bank(root, bundle, filename, bank) - IDA-named.
		// Frontend_GameControl_init calls this unconditionally with
		// ("Applications/Bundle","MENU","gfx.pkz",1), yet gfx.pkz never
		// shows up via the File_open host bridge. Purely observational:
		// does execution actually reach this function at all, and with
		// what filename/bank (r2=filename ptr, r3=bank)?
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
			{
				char fname[64];
				fname[0] = 0;
				uint32_t fptr = m_r[2];
				for (unsigned i = 0; i < sizeof(fname) - 1; i++)
				{
					uint8_t ch = m_program->read_byte(fptr + i);
					fname[i] = (char)ch;
					fname[i + 1] = 0;
					if (ch == 0)
						break;
				}
				osd_printf_info("FAPP GFX-PKG-LOAD-ENTRY lr=%08x filename=%s bank=%u count=%u\n", m_r[14], fname, m_r[3], hits);
			}
		}
		break;

	case 0x0035d680:
		// sub_35D680 - dynamic-lookup wrapper that resolves "File_open"
		// via MEMORY[0x340](name) and calls through the resulting
		// function pointer, cached at 0x48D988. Used by the
		// gfx-package resource loader (sub_334198) instead of the
		// direct static call the JSON loader uses. Purely
		// observational: is this reached, and what does the cached
		// resolved pointer at 0x48D988 hold (should end up == the
		// File_open trap PC 0x63e4 if resolution works correctly)?
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP DYN-FILEOPEN-ENTRY lr=%08x r0=%08x resolved_ptr=%08x count=%u\n", m_r[14], m_r[0], m_program->read_dword(m_firmware->file_open_ptr), hits);
		}
		break;

	case 0x0035d998:
		// sub_35D998 - same dynamic-lookup pattern for "FileSys_getFileSize".
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP DYN-GETFILESIZE-ENTRY lr=%08x r0=%08x resolved_ptr=%08x count=%u\n", m_r[14], m_r[0], m_program->read_dword(m_firmware->file_size_ptr), hits);
		}
		break;

	case 0x00006664:
		// FileSys_getFileSize - dynamically resolved (cached at 0x48D9C4),
		// same low-address syscall-stub region as File_open (0x63e4) and
		// its siblings (read/write/seek/close/eof/tell at 0x64f8/0x6524/
		// 0x644c/0x6488/0x64a8/0x658c) but never itself bridged, so it ran
		// the real firmware's NAND/FTL-metadata-based lookup and always
		// returned -6 (matching case 0x658c's error sentinel) for files
		// that only exist via the host filesystem bridge, e.g.
		// RESOURCE_RCX.BIN - silently aborting gfx-package resource loads.
		// Calling convention (confirmed via GETFILESIZE-ENTRY-RAW trace):
		// r0 = guest path string pointer (identical convention to
		// File_open's r0); r1 = caller-supplied pointer of unknown
		// purpose (passed through unused here); r2 = address of the
		// caller's local size variable (from the decompiled
		// sub_368B50 -> sub_334260(..., v35, &v34) call chain, r2 is
		// &v34, the actual size the caller consumes); r3 is just the
		// BLX target register, not a real argument. Return: r0 = 0 on
		// success (matching the other bridged file primitives' 0/-1
		// conventions), or 0xfffffffa (-6) on failure, with *r2 left
		// untouched on failure.
		if (gpm453x_mount_active)
		{
			std::string guest_path;
			for (unsigned i = 0; i < 512; i++)
			{
				char const ch = char(m_program->read_byte(m_r[0] + i));
				if (!ch)
					break;
				guest_path.push_back(ch == '\\' ? '/' : ch);
			}
			bool const explicit_drive = guest_path.size() >= 2 && guest_path[1] == ':';
			bool const asset_drive = explicit_drive && (guest_path[0] == 'A' || guest_path[0] == 'a');
			bool const save_drive = explicit_drive && (guest_path[0] == 'B' || guest_path[0] == 'b');
			if (!explicit_drive || asset_drive || save_drive)
			{
				std::string relative = explicit_drive ? guest_path.substr(2) : guest_path;
				while (!relative.empty() && relative.front() == '/')
					relative.erase(relative.begin());
				std::string const &root = gpm453x_fs_root();
				char const *const configured_overlay = std::getenv("LEAPLAND_FS_OVERLAY");
				std::string const overlay = configured_overlay ? configured_overlay : m_firmware->fs_overlay;
				std::string const overlay_path = overlay + "/" + relative;
				std::string const source_path = root + "/" + relative;
				std::error_code ec;
				std::string const host_path = (save_drive || std::filesystem::exists(overlay_path, ec)) ? overlay_path : source_path;
				uintmax_t const size = std::filesystem::file_size(host_path, ec);
				static unsigned hits = 0;
				if (hits++ < 4096)
					osd_printf_info("FAPP host getfilesize path=%s size=%llu ok=%u\n", host_path, (unsigned long long)size, ec ? 0u : 1u);
				if (!ec)
				{
					trap_write_dword(m_r[2], uint32_t(size));
					m_r[0] = 0;
					m_r[15] = m_r[14] & ~1u;
					return true;
				}
				if (relative.find('/') == std::string::npos && !gpm453x_last_pkgz_path.empty())
				{
					uint32_t entry_offset = 0, entry_length = 0;
					if (gpm453x_pkgz_lookup(gpm453x_last_pkgz_path, relative, entry_offset, entry_length))
					{
						if (hits <= 4096)
							osd_printf_info("FAPP host getfilesize pkgz-subentry package=%s name=%s length=%u\n",
								gpm453x_last_pkgz_path, relative, entry_length);
						trap_write_dword(m_r[2], entry_length);
						m_r[0] = 0;
						m_r[15] = m_r[14] & ~1u;
						return true;
					}
				}
			}
		}
		break;

	case 0x00301024:
		// Entry of sub_301024, the screen-transition state-machine
		// dispatcher: constructs a new screen object by type (a2, in
		// r1) then always activates it via sub_300FE0. Diagnostic-only
		// trap to confirm at runtime whether/when this chain executes
		// and with which screen type, since the whole call chain
		// (sub_301024 -> sub_306180/etc -> sub_305F28 -> sub_36A874 ->
		// sub_3324F8 -> sub_3312E0 -> sub_343EEC) was only traced
		// statically via IDA so far.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP SCREEN-FACTORY-ENTRY type=%d count=%u\n", int8_t(m_r[1]), hits);
		}
		break;

	case 0x003324f8:
		// Entry of sub_3324F8, the common "build scene node tree by
		// resource id" trampoline (calls sub_330D28 then sub_3312E0).
		// Confirmed via runtime trace that SCREEN-BUILD-ENTRY
		// (sub_305F28, case 15 of the sub_301024 screen-transition
		// dispatcher) never fires even though PUPPET_TITLE.geb /
		// ALL_SPRITE_PAL.geb ARE requested - so the real caller is one
		// of several OTHER static call sites into this shared
		// trampoline (sub_36A874's generic widget-add API used by 32
		// different screen-builders, or the more direct callers
		// sub_32C664/sub_332530/sub_36B36C/sub_36B460). Logging r14
		// (direct caller's return address) and r1 (a2, resource/type
		// id argument) here identifies the real caller unambiguously
		// at runtime instead of guessing from static xrefs.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 200)
				osd_printf_info("FAPP NODEBUILD-ENTRY lr=%08x a2=%d count=%u\n", m_r[14], int(m_r[1]), hits);
		}
		break;

	case 0x0036a874:
		// Entry of sub_36A874, the generic 32-call-site "AddWidget" API.
		// NODEBUILD-ENTRY showed this is the caller feeding sub_3324F8
		// resource id 296 (PUPPET_TITLE/ALL_SPRITE_PAL) repeatedly, but
		// sub_36A874 itself does not loop (single call, error path on
		// failure, no retry) - so the real per-tick retry driver is one
		// of ITS 32 callers. Logging r14 (caller's return address, i.e.
		// which of the 32 static call sites) and r3 (a4, the resource id
		// forwarded to sub_3324F8) here identifies that outer caller.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP ADDWIDGET-ENTRY lr=%08x a4=%d count=%u\n", m_r[14], int(m_r[3]), hits);
		}
		break;

	// ------------------------------------------------------------------
	// sub_3346D0 -- the package index builder.  This is the sole writer of
	// pkg+0x11C (+284), the field sub_352794 tests before it will even try
	// to look a name up inside a package.  The firmware log shows resource
	// creation failing with NO accompanying "GE: cannot find resource"
	// message, and the only branch of sub_352794 that is silent like that
	// is the one taken when +284 is zero -- i.e. this builder bailed out.
	// These traps sit on the exact instructions each bail-out path passes
	// through, so a run says which one fires instead of us guessing.
	//
	// Object layout (offsets as the disassembly uses them):
	//   +0x000 16-byte header read from the package
	//   +0x008 entry count      +0x11C stream/handle ("is open")
	//   +0x124 data start       +0x128 bucket array   +0x12C mode byte
	//   +0x130 bucket count
	case 0x00330d28:
	{
		// sub_330D28 -- the node-table bounds check every widget lookup funnels
		// through.  r0 = manager, r1 = index, r2 = slot.  Slot 0 reads the
		// vector embedded at manager+4; any other slot goes through the pointer
		// array at manager+0x1c.  Only failing lookups are logged: those are
		// the ones that become a null node and then a Com_Puppet fatal error.
		uint32_t begin, end, esz;
		if (m_r[2])
		{
			uint32_t const vec = m_program->read_dword(
				m_program->read_dword(m_r[0] + 0x1c) + 4 * m_r[2]);
			begin = m_program->read_dword(vec);
			esz   = m_program->read_dword(vec + 0x10);
			end   = m_program->read_dword(vec + 0x14);
		}
		else
		{
			begin = m_program->read_dword(m_r[0] + 0x04);
			esz   = m_program->read_dword(m_r[0] + 0x14);
			end   = m_program->read_dword(m_r[0] + 0x18);
		}
		uint32_t const size = esz ? (end - begin) / esz : 0;
		if (m_r[1] >= size)
		{
			static unsigned nd_fail = 0;
			if (nd_fail++ < 32)
				osd_printf_info("FAPP NODETBL-MISS mgr=%08x idx=%u slot=%u size=%u lr=%08x\n",
					m_r[0], m_r[1], m_r[2], size, m_r[14] & ~1);
		}
		break;
	}

	case 0x003007c4:
	{
		// WORKAROUND for two uncorrected NAND bit errors in the dump.
		//
		// The next instruction parses the firmware-embedded COM stage table
		// (0x3f2b7c, 0x6627c bytes) into slot 0 of node manager 0x45eafc.
		// Records are self-describing -- stride = hdr[1] + hdr[4] + 5 dwords --
		// so a single wrong length field derails the walk and truncates the
		// table.  Two bytes in this region have a stuck 1 bit:
		//
		//   0x0040df88  0x0c -> 0x04   (bit 3)   record hdr[4] (child count)
		//   0x00415f90  0x4b -> 0x0b   (bit 6)   record hdr[1] (payload dwords)
		//
		// With them the walk stops after 1640 records with 74% of the table
		// unread; without them it consumes exactly 104607/104607 dwords and
		// yields 6151 records.  Both neighbouring records are byte-identical
		// in shape, which is what identifies the intended values.
		//
		// The dump is "withspare", so the real fix is to apply the ECC the
		// spare area carries -- the NAND stub currently reads main+spare
		// straight through with no correction, so every uncorrected flip in
		// the image reaches the guest.  Until that exists, repair the two
		// bytes that stop the frontend from building any widget at all.
		static bool patched = false;
		if (!patched && m_firmware == &s_firmware_uk)
		{
			patched = true;
			static constexpr struct { uint32_t addr; uint8_t bad, good; } fixups[] = {
				{ 0x0040df88, 0x0c, 0x04 },
				{ 0x00415f90, 0x4b, 0x0b }
			};
			for (auto const &f : fixups)
			{
				uint8_t const got = m_program->read_byte(f.addr);
				if (got == f.bad)
					trap_write_byte(f.addr, f.good);
				osd_printf_info("FAPP COMTBL-BITFIX addr=%08x read=%02x expected=%02x %s\n",
					f.addr, got, f.bad, (got == f.bad) ? "patched" : "left alone");
			}
		}
		break;
	}

	case 0x003007c8:
	{
		// Just after "BL sub_332530" in load_common_gfx_package.  That call
		// parses the firmware-embedded COM stage table (0x3f2b7c, 0x6627c
		// bytes) into slot 0 of manager 0x45eafc -- the table every widget id
		// is looked up in.  Report how many records it actually produced.
		uint32_t const begin = m_program->read_dword(m_firmware->node_manager + 0x04);
		uint32_t const esz   = m_program->read_dword(m_firmware->node_manager + 0x14);
		uint32_t const end   = m_program->read_dword(m_firmware->node_manager + 0x18);
		osd_printf_info("FAPP COMTBL-LOADED size=%u (begin=%08x end=%08x esz=%u)\n",
			esz ? (end - begin) / esz : 0, begin, end, esz);
		break;
	}

	case 0x00332528:
	{
		// sub_3324F8 (node build) bailing out on its "a3 > 15 || a4 > 15"
		// guard.  R4 holds a3 and R3 a4 at this point.  The caller's LR was
		// pushed by "PUSH {R4-R6,LR}" and then SP dropped by 0x10, so it
		// sits at SP+0x1C.
		static unsigned nb_guard = 0;
		if (nb_guard++ < 32)
			osd_printf_info("FAPP NODEBUILD-FAIL-GUARD a3=%d a4=%d caller_lr=%08x\n",
				m_r[4], m_r[3], m_program->read_dword(m_r[13] + 0x1c) & ~1);
		break;
	}

	case 0x0033250e:
	{
		// Just after "BL sub_330D28" inside sub_3324F8: r0 == 0 means the
		// node allocator came back empty, which is the other way this
		// function returns null.
		if (!m_r[0])
		{
			static unsigned nb_alloc = 0;
			if (nb_alloc++ < 32)
				osd_printf_info("FAPP NODEBUILD-FAIL-ALLOC a3=%d a4=%d caller_lr=%08x\n",
					m_r[4], m_r[5], m_program->read_dword(m_r[13] + 0x1c) & ~1);
		}
		break;
	}

	case 0x0036a488:
	{
		// Com_Puppet's fatal-error reporter (sub_36A488): r1 = the "err
		// case" number.  The firmware's own log prints the case but not
		// the call site, and 25 different places call this, so log the
		// return address too -- that is what identifies which check
		// actually failed.
		static unsigned puppet_hits = 0;
		if (puppet_hits++ < 64)
			osd_printf_info("FAPP PUPPET-ERR case=%d lr=%08x r0=%08x\n",
				m_r[1], m_r[14] & ~1, m_r[0]);
		break;
	}

	// Mode (a3) is 1 for .pkz and 0 for .pkg: .pkz is read through a
	// decompression stream (sub_33510C/sub_335134), .pkg through raw file
	// reads (sub_3341BC).  So the 16 bytes the magic test sees for a .pkz
	// are *decompressed* bytes, which is why the on-disk "PKGz" magic not
	// matching "JFS2" is not by itself evidence of anything.
	case 0x003346d0:
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
			{
				std::string path;
				for (unsigned i = 0; i < 200; i++)
				{
					char const ch = char(m_program->read_byte(m_r[1] + i));
					if (!ch)
						break;
					path.push_back(ch);
				}
				osd_printf_info("FAPP PKGOPEN-ENTRY obj=%08x mode=%d already_open=%08x path=%s\n",
						m_r[0], int(m_r[2]), m_program->read_dword(m_r[0] + 0x11c), path);
			}
		}
		break;

	case 0x0033475c:
		// Just after "BL sub_33510C" on the .pkz path: r0 is the
		// decompression-stream open result.  Zero here means the stream
		// never opened and the builder returns before touching +284.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKGOPEN-STREAM result=%08x\n", m_r[0]);
		}
		break;

	case 0x00334728:
		// "CMP R0,#0x10" after sub_335134: r0 = header bytes read via the
		// decompression stream (expects 16).
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKGOPEN-HDR-STREAM got=%d want=16\n", int32_t(m_r[0]));
		}
		break;

	case 0x003347ac:
		// "CMP R0,#0x10" after sub_3341BC: same, for the raw .pkg path.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKGOPEN-HDR-RAW got=%d want=16\n", int32_t(m_r[0]));
		}
		break;

	case 0x003347b2:
		// The magic test.  r4 = the package object, and its first 16 bytes
		// are now whatever the read above produced.  Dump the magic, the
		// entry count and the bucket count: on the non-JFS2 branch the
		// bucket count at +0x130 is NOT loaded from the file, so if it is
		// zero the "v33 % bucket_count" that follows divides by zero.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKGOPEN-MAGIC hdr=%08x %08x %08x %08x buckets=%08x (JFS2=3253464a)\n",
						m_program->read_dword(m_r[4] + 0),
						m_program->read_dword(m_r[4] + 4),
						m_program->read_dword(m_r[4] + 8),
						m_program->read_dword(m_r[4] + 12),
						m_program->read_dword(m_r[4] + 0x130));
		}
		break;

	case 0x00334a08:
		// "MOVS R5,#1" -- the one success return.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKGOPEN-OK obj=%08x entries=%08x buckets=%08x\n",
						m_r[4], m_program->read_dword(m_r[4] + 8),
						m_program->read_dword(m_r[4] + 0x130));
		}
		break;

	case 0x003346de:
		// "MOVS R5,#0" -- the common failure return.  lr distinguishes the
		// caller; the branch that reached it is implied by which of the
		// traps above fired last.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKGOPEN-FAIL obj=%08x lr=%08x\n", m_r[4], m_r[14]);
		}
		break;

	// ------------------------------------------------------------------
	// sub_3352F0 -- one decompressed block of a .pkz stream.  The run shows
	// the very first 16-byte read through the stream returning -1 while the
	// raw .pkg path works perfectly, so the fault is inside here.  All three
	// of its failure paths branch to the same "MOV R0,#-1" epilogue, so trap
	// each decision point instead to say which one fires:
	//   0x33536e  after the block seek   (r0 != 0 -> fail)
	//   0x33537e  after the block read   (r0 != compressed length -> fail)
	//   0x33539a  after sub_3375C0       (r0 <= 0 -> decompression failed)
	// r5 points at the 8-byte directory entry (file offset, compressed len).
	case 0x0033536e:
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKZ-SEEK result=%d entry_off=%08x entry_len=%08x\n",
						int32_t(m_r[0]), m_program->read_dword(m_r[5]), m_program->read_dword(m_r[5] + 4));
		}
		break;

	case 0x0033537e:
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKZ-READ got=%d want=%d\n",
						int32_t(m_r[0]), int32_t(m_program->read_dword(m_r[5] + 4)));
		}
		break;

	case 0x0033539a:
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP PKZ-INFLATE out=%d\n", int32_t(m_r[0]));
		}
		break;

	case 0x00352794:
		// Entry of sub_352794, the resource-name -> data resolver.  It
		// walks 5 candidate search paths (257-byte strings at
		// a1 + 1285*a3 + 132) and only falls through to the bare-name
		// File_open fallback we observe when every candidate is empty.
		// The firmware log shows "Failed to create resource" WITHOUT the
		// accompanying "GE: cannot find resource %s from %s" that the
		// .pkz branch would print, which implies the candidate list is
		// empty, i.e. no package was ever registered as a search path
		// for this slot.  Dump the slot, the requested resource name
		// (*(a2+16)) and all 5 candidates to confirm that directly.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 32)
			{
				auto const read_guest_string = [this] (u32 addr)
				{
					std::string out;
					if ((addr >= 0x1000) && (addr < 0x02000000))
					{
						for (unsigned i = 0; i < 256; i++)
						{
							char const ch = char(m_program->read_byte(addr + i));
							if (!ch)
								break;
							out.push_back(ch);
						}
					}
					return out;
				};
				u32 const base = m_r[0];
				u32 const slot = m_r[2];
				std::string const wanted = read_guest_string(m_program->read_dword(m_r[1] + 16));
				osd_printf_info("FAPP RESOLVE-ENTRY slot=%u want=%s\n", slot, wanted);
				for (unsigned i = 0; i < 5; i++)
				{
					u32 const cand = base + (1285 * slot) + 132 + (257 * i);
					std::string const text = read_guest_string(cand);
					osd_printf_info("FAPP RESOLVE-CAND [%u] %s\n", i, text.empty() ? "<EMPTY>" : text.c_str());
				}
			}
		}
		break;

	case 0x00333f84:
		// The firmware's own printf-style logger (sub_333F84): r0 = the
		// logger object, r1 = format string, r2/r3 = the first two
		// varargs.  FAPP emits genuinely useful diagnostics through this
		// ("GE: cannot find resource %s from %s", "loadResource
		// rc_table_slot %d ok!", "Error in loadResourceTable.") which
		// were invisible to every previous bring-up session because
		// nothing routes guest printf output to the host log.  Render
		// %s/%d for the two register-passed arguments only; call sites
		// with more varargs pass them on the stack and none of the
		// resource-loading messages we care about need them.
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 4096)
			{
				auto const read_guest_string = [this] (u32 addr)
				{
					std::string out;
					if ((addr >= 0x1000) && (addr < 0x02000000))
					{
						for (unsigned i = 0; i < 256; i++)
						{
							char const ch = char(m_program->read_byte(addr + i));
							if (!ch)
								break;
							out.push_back(ch);
						}
					}
					return out;
				};
				std::string const format = read_guest_string(m_r[1]);
				std::string rendered;
				unsigned arg = 0;
				for (size_t i = 0; i < format.size(); i++)
				{
					if ((format[i] != '%') || ((i + 1) >= format.size()))
					{
						rendered.push_back(format[i]);
						continue;
					}
					char const conv = format[++i];
					if (conv == '%')
					{
						rendered.push_back('%');
					}
					else if (arg >= 2)
					{
						rendered.append("<arg on stack>");
					}
					else
					{
						u32 const value = arg ? m_r[3] : m_r[2];
						arg++;
						if (conv == 's')
							rendered.append(read_guest_string(value));
						else
							rendered.append(std::to_string(int32_t(value)));
					}
				}
				while (!rendered.empty() && ((rendered.back() == '\n') || (rendered.back() == '\r')))
					rendered.pop_back();
				osd_printf_info("FAPP FW-LOG %s\n", rendered);
			}
		}
		break;

	case 0x0033426c:
		// Return address right after sub_334260 -> sub_35D998
		// ("FileSys_getFileSize") completes for the RESOURCE_RCX.BIN
		// gfx-package load. Purely observational: did the dynamic
		// symbol resolution for "FileSys_getFileSize" (cached at
		// 0x48D9C4) succeed, and what did calling through it return
		// in r0 (file size, or an error/zero)?
		if (gpm453x_mount_active)
		{
			static unsigned hits = 0;
			if (hits++ < 64)
				osd_printf_info("FAPP GETFILESIZE-RETURN r0=%08x resolved_ptr=%08x count=%u\n", m_r[0], m_program->read_dword(m_firmware->file_size_ptr), hits);
		}
		break;

	case 0x0001d124:
		// The application loader's "read this program to 0x300000".  It uses the
		// low-level file calls, which need the flash translation layer, so take the
		// program from the extracted file system instead.  Only reached on PAW Patrol:
		// LeapLand's single program is entered directly by the hand-off below.
		if (gpm453x_mount_active)
		{
			std::string guest_path;
			for (unsigned i = 0; i < 512; i++)
			{
				char const ch = char(m_program->read_byte(m_r[0] + i));
				if (!ch)
					break;
				guest_path.push_back(ch == '\\' ? '/' : ch);
			}
			m_r[0] = 0;
			if (guest_path.size() > 3 && (guest_path[0] == 'A' || guest_path[0] == 'a') && guest_path[1] == ':')
			{
				std::string const host_path = gpm453x_fs_root() + "/" + guest_path.substr(std::min(guest_path.find_first_not_of('/', 2), guest_path.size()));
				if (FILE *const file = std::fopen(host_path.c_str(), "rb"))
				{
					uint32_t length = 0;
					for (int ch; length < 0x400000 && (ch = std::fgetc(file)) != EOF; length++)
						trap_write_byte(0x00300000 + length, uint8_t(ch));
					std::fclose(file);
					m_r[0] = length ? 1 : 0;
				}
			}
			osd_printf_info("FAPP load application path=%s ok=%u\n", guest_path, m_r[0]);
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		break;

	case 0x000063e4:
		if (gpm453x_mount_active)
		{
			std::string guest_path;
			for (unsigned i = 0; i < 512; i++)
			{
				char const ch = char(m_program->read_byte(m_r[0] + i));
				if (!ch)
					break;
				guest_path.push_back(ch == '\\' ? '/' : ch);
			}
			static unsigned host_open_attempts = 0;
			if (host_open_attempts++ < 4096)
				osd_printf_info("FAPP host open request lr=%08x mode=%u path=%s\n", m_r[14], m_r[1], guest_path);
			bool const explicit_drive = guest_path.size() >= 2 && guest_path[1] == ':';
			bool const asset_drive = explicit_drive && (guest_path[0] == 'A' || guest_path[0] == 'a');
			bool const save_drive = explicit_drive && (guest_path[0] == 'B' || guest_path[0] == 'b');
			if (!explicit_drive || asset_drive || save_drive)
			{
				std::string relative = explicit_drive ? guest_path.substr(2) : guest_path;
				while (!relative.empty() && relative.front() == '/')
					relative.erase(relative.begin());
				std::string const &root = gpm453x_fs_root();
				char const *const configured_overlay = std::getenv("LEAPLAND_FS_OVERLAY");
				std::string const overlay = configured_overlay ? configured_overlay : m_firmware->fs_overlay;
				std::string const source_path = root + "/" + relative;
				std::string const overlay_path = overlay + "/" + relative;
				unsigned const guest_mode = m_r[1];
				char const *host_mode = nullptr;
				switch (guest_mode)
				{
					case 1: host_mode = "rb"; break;
					case 2: host_mode = "wb"; break;
					case 3: host_mode = "r+b"; break;
					case 6: host_mode = "ab"; break;
					case 7: host_mode = "a+b"; break;
				}
				std::string host_path;
				std::error_code path_error; // an unusable path just fails to open
				FILE *file = nullptr;
				bool pkgz_subentry = false;
				if (host_mode)
				{
					if (guest_mode == 1)
					{
						// B: is writable profile data and exists only in the overlay.  A:
						// falls back to the extracted read-only assets when not overridden.
						host_path = (save_drive || std::filesystem::exists(overlay_path, path_error)) ? overlay_path : source_path;
					}
					else
					{
						host_path = overlay_path;
						std::filesystem::create_directories(std::filesystem::path(host_path).parent_path(), path_error);
					}
					file = std::fopen(host_path.c_str(), host_mode);
					if (!file && guest_mode == 3)
						file = std::fopen(host_path.c_str(), "w+b");
					if (!file && guest_mode == 1 && relative.find('/') == std::string::npos && !gpm453x_last_pkgz_path.empty())
					{
						// Bare filename with no path separator, not found as a
						// literal host file - try resolving it as a named
						// sub-entry of the most recently opened "PKGz" package
						// (e.g. "PUPPET_TITLE.geb" inside gfx.pkz).
						uint32_t entry_offset = 0, entry_length = 0;
						if (gpm453x_pkgz_lookup(gpm453x_last_pkgz_path, relative, entry_offset, entry_length))
						{
							FILE *const pkg_file = std::fopen(gpm453x_last_pkgz_path.c_str(), "rb");
							if (pkg_file && std::fseek(pkg_file, long(entry_offset), SEEK_SET) == 0)
							{
								file = pkg_file;
								pkgz_subentry = true;
								host_path = gpm453x_last_pkgz_path + "!" + relative;
								osd_printf_info("FAPP host open pkgz-subentry package=%s name=%s offset=%u length=%u\n",
									gpm453x_last_pkgz_path, relative, entry_offset, entry_length);
							}
							else if (pkg_file)
							{
								std::fclose(pkg_file);
							}
						}
						else
						{
							// Lookup miss: the requested name isn't in the most
							// recently opened package. Diagnostic-only stack scan
							// to empirically find the per-tick retry driver's
							// return address (26 static xref candidates into the
							// generic resource accessor made manual xref-walking
							// impractical) - dump words near SP that fall inside
							// the FAPP text range as candidate LR values.
							static unsigned miss_hits = 0;
							if (miss_hits++ < 16)
							{
								std::string stack_dump;
								for (unsigned i = 0; i < 64; i++)
								{
									uint32_t const word = m_program->read_dword(m_r[13] + i * 4);
									if (word >= 0x300000 && word < 0x400000)
									{
										char buf[24];
										std::snprintf(buf, sizeof(buf), "%08x ", word);
										stack_dump += buf;
									}
								}
								osd_printf_info("FAPP pkgz-lookup-miss name=%s sp=%08x candidates=%s\n", relative, m_r[13], stack_dump);
							}
						}
					}
				}
				if (file && guest_mode == 1 && !pkgz_subentry)
				{
					// Detect (and remember) "PKGz"-format packages as they're
					// opened, so a subsequent bare-filename open can resolve
					// against this package's directory (see gpm453x_pkgz_lookup).
					unsigned char magic[4] = { };
					if (std::fread(magic, 1, 4, file) == 4 && std::memcmp(magic, "PKGz", 4) == 0)
						gpm453x_last_pkgz_path = host_path;
					std::fseek(file, 0, SEEK_SET);
				}
				if (file)
				{
					bool assigned = false;
					for (unsigned handle = 0; handle < std::size(gpm453x_host_files); handle++)
					{
						if (!gpm453x_host_files[handle])
						{
							gpm453x_host_files[handle] = file;
							gpm453x_host_file_paths[handle] = host_path;
							m_r[0] = handle;
							m_r[15] = m_r[14] & ~1u;
							osd_printf_info("FAPP host open handle=%u mode=%u path=%s\n", handle, guest_mode, host_path);
							assigned = true;
							break;
						}
					}
					if (assigned)
						return true;
					else
						std::fclose(file);
				}
			}
		}
		break;

	case 0x000064f8:
		if (gpm453x_mount_active && m_r[2] < std::size(gpm453x_host_files) && gpm453x_host_files[m_r[2]])
		{
			unsigned const handle = m_r[2];
			FILE *const file = gpm453x_host_files[handle];
			uint32_t const destination = m_r[0];
			uint32_t const requested = m_r[1];
			long const start = std::ftell(file);
			uint32_t transferred = 0;
			while (transferred < requested)
			{
				int const ch = std::fgetc(file);
				if (ch == EOF)
					break;
				trap_write_byte(destination + transferred++, uint8_t(ch));
			}
			// The raw NAND dump contains single-bit errors in several LZ4 blocks.
			// The title/menu replacements are structurally constrained by a valid
			// stream and exact 128 KiB output; the intro replacements additionally
			// minimize pixel discontinuity against adjacent intact animation blocks.
			// Apply them only to this host-filesystem
			// bridge; remove this bad-dump workaround when NAND BCH correction is
			// implemented.
			auto const patch_byte = [&] (char const *package, long offset, uint8_t value)
			{
				if (start >= 0 && offset >= start && offset - start < transferred &&
					gpm453x_host_file_paths[handle].find(package) != std::string::npos)
					trap_write_byte(destination + uint32_t(offset - start), value);
			};
			patch_byte("/UK/Gfx/COM/gfx.pkz",  0x0fff22, 0x06);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x8d18c3, 0x0e);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x8d18f5, 0x68);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x320a6d, 0x0c);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x33e437, 0x03);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x3c6e7f, 0x08);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x1fb4e0, 0x61);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x259a39, 0xf4);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x292e71, 0x15);
			patch_byte("/UK/Gfx/MENU/gfx.pkz", 0x292e75, 0xb0);
			m_r[0] = transferred;
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		break;

	case 0x00006524:
		if (gpm453x_mount_active && m_r[2] < std::size(gpm453x_host_files) && gpm453x_host_files[m_r[2]])
		{
			FILE *const file = gpm453x_host_files[m_r[2]];
			uint32_t const source = m_r[0];
			uint32_t const requested = m_r[1];
			uint32_t transferred = 0;
			while (transferred < requested &&
				std::fputc(m_program->read_byte(source + transferred), file) != EOF)
				transferred++;
			m_r[0] = transferred;
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		break;

	case 0x0000644c:
		if (gpm453x_mount_active && m_r[0] < std::size(gpm453x_host_files) && gpm453x_host_files[m_r[0]])
		{
			static constexpr int origin[3] = { SEEK_SET, SEEK_END, SEEK_CUR };
			m_r[0] = (m_r[2] < std::size(origin) &&
				std::fseek(gpm453x_host_files[m_r[0]], int32_t(m_r[1]), origin[m_r[2]]) == 0) ? 0 : 0xffffffff;
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		break;

	case 0x00006488:
		if (gpm453x_mount_active && m_r[0] < std::size(gpm453x_host_files) && gpm453x_host_files[m_r[0]])
		{
			unsigned const handle = m_r[0];
			std::fclose(gpm453x_host_files[handle]);
			gpm453x_host_files[handle] = nullptr;
			gpm453x_host_file_paths[handle].clear();
			m_r[0] = 0;
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		break;

	case 0x000064a8:
		if (gpm453x_mount_active && m_r[0] < std::size(gpm453x_host_files) && gpm453x_host_files[m_r[0]])
		{
			m_r[0] = std::feof(gpm453x_host_files[m_r[0]]) ? 1 : 0;
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		break;

	case 0x0000658c:
		if (gpm453x_mount_active && m_r[0] < std::size(gpm453x_host_files) && gpm453x_host_files[m_r[0]])
		{
			long const position = std::ftell(gpm453x_host_files[m_r[0]]);
			m_r[0] = position < 0 ? 0xfffffffa : uint32_t(position);
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		break;

	case 0x000216dc:
		gpm453x_mount_active = true;
		// The runtime has already completed NAND/FTL initialization before it
		// mounts the filesystem.  Its second DrvNand_initial call attempts to
		// rebuild the controller event queue, which real boot firmware would
		// have left initialized.  Skip only that inner hardware reinitialisation;
		// the per-drive wrappers must still run because they populate capacity,
		// partition offsets, and logical-sector translation state.
		trap_write_byte(m_firmware->drvnand_initial, 0x00); // MOVS r0,#0
		trap_write_byte(m_firmware->drvnand_initial + 1, 0x20);
		trap_write_byte(m_firmware->drvnand_initial + 2, 0x70); // BX lr
		trap_write_byte(m_firmware->drvnand_initial + 3, 0x47);
		break;

	case 0x00003aa0:
		if (m_r[14] == m_firmware->axi_dma_wait_lr && m_r[2] == 0xffffffff)
		{
			// Return pdFALSE so sub_20E8 (AXI DMA wait) fails and sub_273A8
			// falls through to sub_31250 (CPU memcpy) which actually copies data.
			// Returning pdTRUE here caused sub_20E8 to claim success without the
			// AXI DMA hardware (noprw) ever transferring any bytes.  This wait can
			// occur before the filesystem mount trap becomes active, notably while
			// the RF task reads its manufacturing-data block.
			m_r[0] = 0;
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		if (gpm453x_mount_active && m_r[14] == m_firmware->base_main_wait_lr && m_r[0] == 0x00700a00)
		{
			m_r[0] = 1;
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		if (gpm453x_mount_active && m_r[14] == m_firmware->sd_mutex_lr && m_r[2] == 0xffffffff)
		{
			// The SD layer's statically-created mutex is initially empty in this
			// bootstrap environment even though it has no owner.
			m_r[0] = 1;
			m_r[15] = m_r[14] & ~1u;
			return true;
		}
		break;

	case 0x0002307c:
		if (gpm453x_mount_active && m_r[9] < 2 &&
			m_program->read_dword(m_r[13] + 24) == 0 &&
			m_program->read_dword(m_r[13] + 28) == 512)
		{
			// The retained NAND HAL reports its sector size but loses the cached
			// capacity when the runtime's unsafe second initialisation is skipped.
			// Both NAND-backed logical drives are comfortably below this bound; the
			// filesystem BPB supplies the exact volume size after sector 0 is read.
			trap_write_dword(m_r[13] + 24, 0x00100000);
		}
		break;

	case 0x0001e310:
		if (gpm453x_mount_active)
		{
			// The GPM453x SPU callback at 0x1df24 normally marks boot-audio
			// playback ready and advances its completion counter.  Until the SPU
			// is modelled, complete that asynchronous operation when Base_Main
			// reaches its first wait loop.  The callback counts through three
			// stages and Base_Main waits for each in turn, so report the last.
			trap_write_dword(m_firmware->audio_ready, 3);
			trap_write_dword(m_firmware->audio_count, 11);
		}
		break;

	case 0x0001e3ec:
		if (gpm453x_mount_active)
		{
			// Native NAND/partition/file setup is complete.  The undumped boot
			// environment would hand off to the FAPP overlay after its boot-audio
			// sequence; enter the preloaded image instead of the recovery delay.
			m_r[15] = m_firmware->hand_off;
			return true;
		}
		break;
	}

	return false;
}

void armm_cpu_device::execute_run()
{
    // The final three bytes use the normal path, keeping unaligned accesses
    // crossing the end of RAM (or wrapping the address space) out of memcpy.
    m_fast_ram_limit = !debugger_enabled() && m_fast_ram_bytes >= 4 ? m_fast_ram_bytes - 3 : 0;
#if ARMM_TRACE
    if (!s_trace_fp)
    {
        s_trace_fp = fopen("armm_trace.txt", "w");
        s_trace_seen.resize(0x2000000 / 2, false); // one bit per halfword of the 32MB RAM
    }
#endif

    // The block cache needs the flat RAM window (its compile-time fetch reads
    // the backing store directly, so decoding ahead of execution cannot have
    // side effects), and m_fast_ram_limit is already zero whenever the debugger
    // is attached.  -nodrc selects the plain interpreter in the same binary,
    // which is both the A/B measurement and the debugging escape hatch.
    //
    // Dynarmic is the default when it was compiled in; otherwise the in-tree
    // native backend remains the default on supported hosts.  The environment
    // remains useful for A/B testing and non-native cache development:
    //   ARMM_JIT=0      interpreter
    //   ARMM_JIT=1      block cache plus the native x86-64 back end
    //   ARMM_JIT=cache  block cache only, executed by execute_block()
    //   ARMM_JIT=dynarmic  Dynarmic A32/Thumb translator (when compiled in)
    // On its own the block cache is measurably *slower* than the interpreter
    // on this workload; it is kept because it is the front end the native back end
    // compiles from, and because it is the reference the native path is diffed
    // against.
    static int const jit_requested = []
    {
        char const *const env = std::getenv("ARMM_JIT");
        if (!env)
#if defined(ARMM_HAS_DYNARMIC)
            return 3;
#else
            return native_supported() ? 2 : 0;
#endif
        if (env[0] == '0')
            return 0;
        if (env[0] == '1')
            return 2;           // cache + native
        if (env[0] == 'c')
            return 1;           // cache only
        if (env[0] == 'd')
            return 3;           // Dynarmic
        return 0;
    }();
    m_dynarmic_enabled = jit_requested == 3 && m_fast_ram_limit != 0 && allow_drc();
#if !defined(ARMM_HAS_DYNARMIC)
    m_dynarmic_enabled = false;
#endif
    if (m_dynarmic_enabled)
    {
        m_code_page_base = nullptr;
        dynarmic_init();
        execute_run_dynarmic();
        return;
    }
    m_jit_enabled = jit_requested != 0 && jit_requested != 3 && m_fast_ram_limit != 0 && allow_drc();
#if ARMM_TRACE
    m_jit_enabled = false;      // the trace is emitted from the interpreter loop
#endif
    m_native_enabled = m_jit_enabled && jit_requested == 2;

    if (m_jit_enabled)
    {
        if (m_code_page.empty())
            m_code_page.resize((m_fast_ram_start + m_fast_ram_bytes + (1u << CODE_PAGE_SHIFT) - 1) >> CODE_PAGE_SHIFT);
        m_code_page_base = m_code_page.data();
        if (m_native_enabled)
        {
            native_init();
            if (!m_native_cache)
                m_native_enabled = false;
        }
        execute_run_cached();
        return;
    }

    m_code_page_base = nullptr;     // disarms the store barrier
    execute_run_interpreted();
}

void armm_cpu_device::sleep_until_event()
{
    // No instruction or memory access occurs during WFI. Advance to
    // the next possible wake event, bounded by the scheduler slice
    // so device timers and external IRQs still run at the same time.
    int cycles = 1;
    if (highest_priority_pending() == 0)
    {
        cycles = m_icount;
        if ((m_systick_ctrl & 3) == 3 && (m_systick_val || m_systick_load))
        {
            uint64_t edges = m_systick_val ? m_systick_val : uint64_t(m_systick_load) + 1;
            if (!(m_systick_ctrl & 4))
                edges = edges * m_systick_ext_div - m_systick_frac;
            cycles = int(std::min<uint64_t>(cycles, edges));
        }
    }
    systick_tick(cycles);
    if (highest_priority_pending() != 0)
        m_sleeping = false;
    m_icount -= cycles;
}

void armm_cpu_device::execute_run_interpreted()
{
    while (m_icount > 0)
    {
        check_pending_exceptions();

        if (m_sleeping)
        {
            sleep_until_event();
            continue;
        }

		debugger_instruction_hook(m_r[15]);

		if (pc_trap())
			continue;

        // Some embedded production builds retain their formatted debug output
        // path but replace the board-specific character sink with a null stub.
        // A driver may identify that stub and route its R0 character externally.
        if (m_r[15] == m_debug_tx_address)
            m_debug_tx_cb(m_r[0] & 0xff);

#if ARMM_TRACE
        if (s_trace_fp)
        {
            uint32_t trace_pc = m_r[15];
            bool log_it = (s_trace_count < TRACE_MAX);
            if (!log_it && trace_pc < 0x2000000)
            {
                if (!s_trace_seen[trace_pc >> 1])
                    log_it = true; // first visit to this PC after the sequential window
            }
            if (trace_pc < 0x2000000)
                s_trace_seen[trace_pc >> 1] = true;
            if (log_it)
            {
                fprintf(s_trace_fp, "PC=%08X r0=%08X r1=%08X r2=%08X r3=%08X r4=%08X r5=%08X r6=%08X r7=%08X r8=%08X r9=%08X r10=%08X r11=%08X r12=%08X sp=%08X lr=%08X xpsr=%08X it=%02X\n",
                    trace_pc, m_r[0], m_r[1], m_r[2], m_r[3], m_r[4], m_r[5], m_r[6], m_r[7],
                    m_r[8], m_r[9], m_r[10], m_r[11], m_r[12], m_r[13], m_r[14], m_xpsr, m_itstate);
                s_trace_count++;
                if (s_trace_count == TRACE_MAX)
                {
                    fprintf(s_trace_fp, "--- sequential trace limit reached; switching to first-visit logging ---\n");
                    fflush(s_trace_fp);
                }
            }
        }
#endif

        uint16_t hw1 = fetch16();
        m_icount--;

        // Thumb-2: 32-bit instruction if bits[15:11] are 11101, 11110, or 11111
        uint8_t top5 = hw1 >> 11;
        bool is32 = (top5 == 0x1d || top5 == 0x1e || top5 == 0x1f);
        uint32_t op32 = 0;
        if (is32)
            op32 = fetch32_thumb2(hw1); // always consume hw2, even if skipped by IT

        bool exec = true;
        m_in_it = false;
        if (m_itstate != 0)
        {
            m_in_it = true;
            exec = check_cond(m_itstate >> 4);
            // Advance ITSTATE
            if ((m_itstate & 7) == 0)
                m_itstate = 0;
            else
                m_itstate = (m_itstate & 0xe0) | ((m_itstate << 1) & 0x1f);
        }

        if (exec)
        {
            if (is32)
                execute_thumb32(op32);
            else
                execute_thumb16(hw1);
        }

        systick_tick(1);
    }
}

//**************************************************************************
//  THUMB-16 DISPATCH
//**************************************************************************

void armm_cpu_device::execute_thumb16(uint16_t op)
{
    uint8_t bits15_10 = op >> 10;

    if (bits15_10 < 0x06)               // 00000x-00010x — LSL/LSR/ASR (imm)
        t16_shift_imm(op);
    else if (bits15_10 < 0x08)          // 00011x — ADD/SUB (reg/imm3)
        t16_add_sub_reg_imm3(op);
    else if (bits15_10 < 0x10)          // 001xxx — MOV/CMP/ADD/SUB (imm8)
        t16_add_sub_cmp_mov_imm8(op);
    else if (bits15_10 == 0x10)         // 010000 — data processing (register)
        t16_data_proc(op);
    else if (bits15_10 == 0x11)         // 010001 — hi-reg ADD/CMP/MOV, BX/BLX
        t16_special_branch(op);
    else if (bits15_10 < 0x14)          // 01001x — LDR (literal)
        t16_ldr_pc(op);
    else if (bits15_10 < 0x18)          // 0101xx — load/store (register offset)
        t16_load_store(op);
    else if (bits15_10 < 0x20)          // 011xxx — LDR/STR/LDRB/STRB (imm5)
        t16_load_store_imm(op);
    else if (bits15_10 < 0x24)          // 1000xx — LDRH/STRH (imm5)
        t16_load_store_halfword(op);
    else if (bits15_10 < 0x28)          // 1001xx — LDR/STR (SP-relative)
        t16_load_store_sp(op);
    else if (bits15_10 < 0x2c)          // 1010xx — ADR / ADD SP
        t16_adr_sp(op);
    else if (bits15_10 < 0x30)          // 1011xx — miscellaneous
        t16_misc(op);
    else if (bits15_10 < 0x34)          // 1100xx — STM/LDM
        t16_ldm_stm(op);
    else if (bits15_10 < 0x38)          // 1101xx — conditional branch / SVC / UDF
        t16_cond_branch(op);
    else                                // 11100x — B (unconditional)
        t16_uncond_branch(op);
}

//******* Thumb-16 instruction implementations *******

void armm_cpu_device::t16_add_sub_cmp_mov_imm8(uint16_t op)
{
    int rd = (op >> 8) & 7;
    uint32_t imm8 = op & 0xff;
    int opc = (op >> 11) & 3;
    bool flags = !m_in_it; // inside an IT block these encodings do not set flags

    switch (opc)
    {
        case 0: // MOV Rd, #imm8
            m_r[rd] = imm8;
            if (flags) set_nz(m_r[rd]);
            break;
        case 1: // CMP Rn, #imm8 (always sets flags)
        {
            uint64_t res = (uint64_t)m_r[rd] - imm8;
            set_nz((uint32_t)res);
            set_c(m_r[rd] >= imm8);
            set_v((m_r[rd] ^ imm8) & (m_r[rd] ^ (uint32_t)res) & 0x80000000);
            break;
        }
        case 2: // ADD Rd, #imm8
        {
            uint64_t res = (uint64_t)m_r[rd] + imm8;
            if (flags)
            {
                set_v(~(m_r[rd] ^ imm8) & (m_r[rd] ^ (uint32_t)res) & 0x80000000);
                set_c(res >> 32);
            }
            m_r[rd] = (uint32_t)res;
            if (flags) set_nz(m_r[rd]);
            break;
        }
        case 3: // SUB Rd, #imm8
        {
            uint64_t res = (uint64_t)m_r[rd] - imm8;
            if (flags)
            {
                set_v((m_r[rd] ^ imm8) & (m_r[rd] ^ (uint32_t)res) & 0x80000000);
                set_c(m_r[rd] >= imm8);
            }
            m_r[rd] = (uint32_t)res;
            if (flags) set_nz(m_r[rd]);
            break;
        }
    }
}

void armm_cpu_device::t16_shift_imm(uint16_t op)
{
    int rd = op & 7;
    int rm = (op >> 3) & 7;
    int imm5 = (op >> 6) & 0x1f;
    int opc = (op >> 11) & 3;

    uint32_t src = m_r[rm];
    uint32_t res = 0;
    bool carry = c_flag();

    switch (opc)
    {
        case 0: // LSL
            if (imm5 == 0) { res = src; }
            else { carry = (src >> (32 - imm5)) & 1; res = src << imm5; }
            break;
        case 1: // LSR
            if (imm5 == 0) { carry = BIT(src, 31); res = 0; }
            else { carry = (src >> (imm5 - 1)) & 1; res = src >> imm5; }
            break;
        case 2: // ASR
            if (imm5 == 0) { carry = BIT(src, 31); res = BIT(src, 31) ? 0xffffffff : 0; }
            else { carry = (src >> (imm5 - 1)) & 1; res = (uint32_t)((int32_t)src >> imm5); }
            break;
    }

    m_r[rd] = res;
    if (!m_in_it)
    {
        set_c(carry);
        set_nz(res);
    }
}

void armm_cpu_device::t16_add_sub_reg_imm3(uint16_t op)
{
    int rd = op & 7;
    int rn = (op >> 3) & 7;
    int rm_imm = (op >> 6) & 7;
    int sub = BIT(op, 9);
    int use_imm = BIT(op, 10);
    bool flags = !m_in_it;

    uint32_t operand = use_imm ? (uint32_t)rm_imm : m_r[rm_imm];

    if (!sub)
    {
        uint64_t res = (uint64_t)m_r[rn] + operand;
        if (flags)
        {
            set_v(~(m_r[rn] ^ operand) & (m_r[rn] ^ (uint32_t)res) & 0x80000000);
            set_c(res >> 32);
        }
        m_r[rd] = (uint32_t)res;
    }
    else
    {
        uint64_t res = (uint64_t)m_r[rn] - operand;
        if (flags)
        {
            set_v((m_r[rn] ^ operand) & (m_r[rn] ^ (uint32_t)res) & 0x80000000);
            set_c(m_r[rn] >= operand);
        }
        m_r[rd] = (uint32_t)res;
    }
    if (flags) set_nz(m_r[rd]);
}

void armm_cpu_device::t16_data_proc(uint16_t op)
{
    int rd = op & 7;
    int rm = (op >> 3) & 7;
    int opc = (op >> 6) & 0xf;
    bool flags = !m_in_it; // TST/CMP/CMN always set flags regardless
    uint32_t res;

    switch (opc)
    {
        case 0x0: m_r[rd] &= m_r[rm]; if (flags) set_nz(m_r[rd]); break; // AND
        case 0x1: m_r[rd] ^= m_r[rm]; if (flags) set_nz(m_r[rd]); break; // EOR
        case 0x2: // LSL
        {
            int sh = m_r[rm] & 0xff;
            bool carry = c_flag();
            if (sh >= 32) { carry = (sh == 32) ? BIT(m_r[rd], 0) : 0; m_r[rd] = 0; }
            else if (sh > 0) { carry = BIT(m_r[rd], 32 - sh); m_r[rd] <<= sh; }
            if (flags) { set_c(carry); set_nz(m_r[rd]); }
            break;
        }
        case 0x3: // LSR
        {
            int sh = m_r[rm] & 0xff;
            bool carry = c_flag();
            if (sh >= 32) { carry = (sh == 32) ? BIT(m_r[rd], 31) : 0; m_r[rd] = 0; }
            else if (sh > 0) { carry = BIT(m_r[rd], sh - 1); m_r[rd] >>= sh; }
            if (flags) { set_c(carry); set_nz(m_r[rd]); }
            break;
        }
        case 0x4: // ASR
        {
            int sh = m_r[rm] & 0xff;
            bool carry = c_flag();
            if (sh >= 32) { bool sign = BIT(m_r[rd], 31); carry = sign; m_r[rd] = sign ? 0xffffffff : 0; }
            else if (sh > 0) { carry = BIT(m_r[rd], sh - 1); m_r[rd] = (uint32_t)((int32_t)m_r[rd] >> sh); }
            if (flags) { set_c(carry); set_nz(m_r[rd]); }
            break;
        }
        case 0x5: // ADC
        {
            uint64_t r = (uint64_t)m_r[rd] + m_r[rm] + c_flag();
            if (flags)
            {
                set_v(~(m_r[rd] ^ m_r[rm]) & (m_r[rd] ^ (uint32_t)r) & 0x80000000);
                set_c(r >> 32);
            }
            m_r[rd] = (uint32_t)r;
            if (flags) set_nz(m_r[rd]);
            break;
        }
        case 0x6: // SBC
        {
            uint64_t r = (uint64_t)m_r[rd] - m_r[rm] - !c_flag();
            if (flags)
            {
                set_v((m_r[rd] ^ m_r[rm]) & (m_r[rd] ^ (uint32_t)r) & 0x80000000);
                set_c(!(r >> 32));
            }
            m_r[rd] = (uint32_t)r;
            if (flags) set_nz(m_r[rd]);
            break;
        }
        case 0x7: // ROR
        {
            int sh8 = m_r[rm] & 0xff;
            bool carry = c_flag();
            if (sh8 != 0)
            {
                int sh = sh8 & 0x1f;
                if (sh)
                    m_r[rd] = (m_r[rd] >> sh) | (m_r[rd] << (32 - sh));
                carry = BIT(m_r[rd], 31);
            }
            if (flags) { set_c(carry); set_nz(m_r[rd]); }
            break;
        }
        case 0x8: // TST (always sets flags)
            res = m_r[rd] & m_r[rm]; set_nz(res); break;
        case 0x9: // NEG / RSB #0
        {
            uint64_t r = (uint64_t)0 - m_r[rm];
            if (flags)
            {
                set_v(m_r[rm] & (uint32_t)r & 0x80000000);
                set_c(m_r[rm] == 0);
            }
            m_r[rd] = (uint32_t)r;
            if (flags) set_nz(m_r[rd]);
            break;
        }
        case 0xa: // CMP (always sets flags)
        {
            uint64_t r = (uint64_t)m_r[rd] - m_r[rm];
            set_nz((uint32_t)r);
            set_c(m_r[rd] >= m_r[rm]);
            set_v((m_r[rd] ^ m_r[rm]) & (m_r[rd] ^ (uint32_t)r) & 0x80000000);
            break;
        }
        case 0xb: // CMN (always sets flags)
        {
            uint64_t r = (uint64_t)m_r[rd] + m_r[rm];
            set_nz((uint32_t)r);
            set_c(r >> 32);
            set_v(~(m_r[rd] ^ m_r[rm]) & (m_r[rd] ^ (uint32_t)r) & 0x80000000);
            break;
        }
        case 0xc: m_r[rd] |= m_r[rm];  if (flags) set_nz(m_r[rd]); break; // ORR
        case 0xd: // MUL
            m_r[rd] = m_r[rd] * m_r[rm]; if (flags) set_nz(m_r[rd]); break;
        case 0xe: m_r[rd] &= ~m_r[rm]; if (flags) set_nz(m_r[rd]); break; // BIC
        case 0xf: m_r[rd] = ~m_r[rm];  if (flags) set_nz(m_r[rd]); break; // MVN
    }
}

void armm_cpu_device::t16_special_branch(uint16_t op)
{
    int opc = (op >> 8) & 3;
    int rm = (op >> 3) & 0xf;
    int rdn = (op & 7) | (BIT(op, 7) << 3);
    // Reads of PC in these encodings see the architectural PC (instr + 4);
    // m_r[15] is instr + 2 after fetch16.
    uint32_t rm_val = (rm == 15) ? m_r[15] + 2 : m_r[rm];

    switch (opc)
    {
        case 0: // ADD (high registers)
            if (rdn == 15)
                m_r[15] = (m_r[15] + 2 + rm_val) & ~1U;
            else
                m_r[rdn] += rm_val;
            break;
        case 1: // CMP (high registers)
        {
            uint32_t rn_val = (rdn == 15) ? m_r[15] + 2 : m_r[rdn];
            uint64_t r = (uint64_t)rn_val - rm_val;
            set_nz((uint32_t)r);
            set_c(rn_val >= rm_val);
            set_v((rn_val ^ rm_val) & (rn_val ^ (uint32_t)r) & 0x80000000);
            break;
        }
        case 2: // MOV (high registers)
            if (rdn == 15)
                m_r[15] = rm_val & ~1U;
            else
                m_r[rdn] = rm_val;
            break;
        case 3: // BX / BLX
            if (BIT(op, 7)) // BLX
            {
                m_r[14] = m_r[15] | 1;
                m_r[15] = rm_val & ~1U;
            }
            else // BX
            {
                if (rm_val >= 0xFFFFFFF0U)
                {
                    exception_return(rm_val);
                    return;
                }
                m_r[15] = rm_val & ~1U;
            }
            break;
    }
}

void armm_cpu_device::t16_ldr_pc(uint16_t op)
{
    int rt = (op >> 8) & 7;
    uint32_t imm8 = (op & 0xff) << 2;
    uint32_t base = (m_r[15] + 2) & ~3U; // Align(PC,4), PC = instr + 4
    m_r[rt] = read32(base + imm8);
    m_icount--;
}

void armm_cpu_device::t16_load_store(uint16_t op)
{
    int rm = (op >> 6) & 7;
    int rn = (op >> 3) & 7;
    int rt = op & 7;
    int opc = (op >> 9) & 7;
    uint32_t addr = m_r[rn] + m_r[rm];

    switch (opc)
    {
        case 0: write32(addr, m_r[rt]); break;           // STR
        case 1: write16(addr, (uint16_t)m_r[rt]); break; // STRH
        case 2: write8(addr,  (uint8_t)m_r[rt]);  break; // STRB
        case 3: m_r[rt] = (int32_t)(int8_t)read8(addr);  break; // LDRSB
        case 4: m_r[rt] = read32(addr);            break; // LDR
        case 5: m_r[rt] = read16(addr);            break; // LDRH
        case 6: m_r[rt] = read8(addr);             break; // LDRB
        case 7: m_r[rt] = (int32_t)(int16_t)read16(addr); break; // LDRSH
    }
    m_icount--;
}

void armm_cpu_device::t16_load_store_imm(uint16_t op)
{
    int rt = op & 7;
    int rn = (op >> 3) & 7;
    int imm5 = (op >> 6) & 0x1f;
    int bits15_11 = (op >> 11) & 0x1f;

    switch (bits15_11)
    {
        case 0b01100: write32(m_r[rn] + (imm5 << 2), m_r[rt]); break; // STR
        case 0b01101: m_r[rt] = read32(m_r[rn] + (imm5 << 2)); break; // LDR
        case 0b01110: write8(m_r[rn] + imm5, (uint8_t)m_r[rt]); break; // STRB
        case 0b01111: m_r[rt] = read8(m_r[rn] + imm5); break;          // LDRB
    }
    m_icount--;
}

void armm_cpu_device::t16_load_store_halfword(uint16_t op)
{
    int rt = op & 7;
    int rn = (op >> 3) & 7;
    int imm5 = (op >> 6) & 0x1f;
    uint32_t addr = m_r[rn] + (imm5 << 1);

    if (BIT(op, 11))
        m_r[rt] = read16(addr);
    else
        write16(addr, (uint16_t)m_r[rt]);
    m_icount--;
}

void armm_cpu_device::t16_load_store_sp(uint16_t op)
{
    int rt = (op >> 8) & 7;
    uint32_t imm8 = (op & 0xff) << 2;
    uint32_t addr = m_r[13] + imm8;

    if (BIT(op, 11))
        m_r[rt] = read32(addr);
    else
        write32(addr, m_r[rt]);
    m_icount--;
}

void armm_cpu_device::t16_adr_sp(uint16_t op)
{
    int rd = (op >> 8) & 7;
    uint32_t imm8 = (op & 0xff) << 2;

    if (BIT(op, 11))
        m_r[rd] = m_r[13] + imm8;   // ADD Rd, SP, #imm8
    else
        m_r[rd] = ((m_r[15] + 2) & ~3U) + imm8; // ADR
}

void armm_cpu_device::t16_misc(uint16_t op)
{
    if ((op & 0xff00) == 0xb000) // ADD/SUB SP, #imm7
    {
        uint32_t imm7 = (op & 0x7f) << 2;
        if (BIT(op, 7))
            m_r[13] -= imm7;
        else
            m_r[13] += imm7;
    }
    else if ((op & 0xf500) == 0xb100) // CBZ / CBNZ
    {
        bool nonzero = BIT(op, 11);
        int rn = op & 7;
        uint32_t imm = (BIT(op, 9) << 6) | (((op >> 3) & 0x1f) << 1);
        if ((m_r[rn] == 0) != nonzero)
        {
            m_r[15] = m_r[15] + 2 + imm; // PC = instr + 4 + imm
            m_icount--;
        }
    }
    else if ((op & 0xff00) == 0xb200) // SXTH/SXTB/UXTH/UXTB
    {
        int rd = op & 7;
        int rm = (op >> 3) & 7;
        switch ((op >> 6) & 3)
        {
            case 0: m_r[rd] = (int32_t)(int16_t)m_r[rm]; break; // SXTH
            case 1: m_r[rd] = (int32_t)(int8_t)m_r[rm];  break; // SXTB
            case 2: m_r[rd] = m_r[rm] & 0xffff;           break; // UXTH
            case 3: m_r[rd] = m_r[rm] & 0x00ff;           break; // UXTB
        }
    }
    else if ((op & 0xf600) == 0xb400) // PUSH / POP
    {
        t16_push_pop(op);
    }
    else if ((op & 0xff00) == 0xba00) // REV, REV16, REVSH
    {
        int rd = op & 7;
        int rm = (op >> 3) & 7;
        switch ((op >> 6) & 3)
        {
            case 0: // REV
                m_r[rd] = swapendian_int32(m_r[rm]); break;
            case 1: // REV16
                m_r[rd] = ((m_r[rm] >> 8) & 0x00ff00ff) | ((m_r[rm] << 8) & 0xff00ff00); break;
            case 3: // REVSH
                m_r[rd] = (int32_t)(int16_t)(((m_r[rm] & 0xff) << 8) | ((m_r[rm] >> 8) & 0xff)); break;
        }
    }
    else if ((op & 0xffe8) == 0xb660) // CPS
    {
        bool disable = BIT(op, 4);
        if (BIT(op, 1)) m_primask   = disable ? 1 : 0; // I
        if (BIT(op, 0)) m_faultmask = disable ? 1 : 0; // F
    }
    else if ((op & 0xff00) == 0xbe00) // BKPT
    {
        logerror("ARMM: BKPT #%d at PC=%08X\n", op & 0xff, m_r[15] - 2);
    }
    else if ((op & 0xff00) == 0xbf00) // IT / hints
    {
        uint8_t mask = op & 0xf;
        if (mask != 0)
        {
            m_itstate = op & 0xff; // IT
        }
        else
        {
            switch ((op >> 4) & 0xf)
            {
                case 0: break; // NOP
                case 1: break; // YIELD
                case 2: break; // WFE
                case 3: m_sleeping = true; break; // WFI
                case 4: break; // SEV
                default: break;
            }
        }
    }
    else
    {
        logerror("ARMM: unhandled T16 misc %04X at PC=%08X\n", op, m_r[15] - 2);
    }
}

void armm_cpu_device::t16_push_pop(uint16_t op)
{
    bool pop = BIT(op, 11);
    bool pc_lr = BIT(op, 8);
    uint8_t rlist = op & 0xff;

    if (!pop)
    {
        // PUSH (stores LR if bit8 set)
        int total = __builtin_popcount(rlist) + (pc_lr ? 1 : 0);
        m_r[13] -= total * 4;
        uint32_t addr = m_r[13];
        for (int i = 0; i < 8; i++)
            if (rlist & (1 << i)) { write32(addr, m_r[i]); addr += 4; }
        if (pc_lr) write32(addr, m_r[14]); // LR
    }
    else
    {
        // POP (loads PC if bit8 set)
        uint32_t addr = m_r[13];
        for (int i = 0; i < 8; i++)
            if (rlist & (1 << i)) { m_r[i] = read32(addr); addr += 4; }
        if (pc_lr)
        {
            uint32_t target = read32(addr);
            addr += 4;
            m_r[13] = addr;
            if (target >= 0xFFFFFFF0U)
            {
                exception_return(target);
                m_icount -= __builtin_popcount(rlist);
                return;
            }
            m_r[15] = target & ~1U;
        }
        else
        {
            m_r[13] = addr;
        }
    }
    m_icount -= __builtin_popcount(rlist);
}

void armm_cpu_device::t16_ldm_stm(uint16_t op)
{
    int rn = (op >> 8) & 7;
    uint8_t rlist = op & 0xff;
    uint32_t addr = m_r[rn];
    bool load = BIT(op, 11);

    for (int i = 0; i < 8; i++)
    {
        if (rlist & (1 << i))
        {
            if (load)
                m_r[i] = read32(addr);
            else
                write32(addr, m_r[i]);
            addr += 4;
        }
    }

    // Writeback (for STM always; for LDM if Rn not in list)
    if (!load || !(rlist & (1 << rn)))
        m_r[rn] = addr;

    m_icount -= __builtin_popcount(rlist);
}

void armm_cpu_device::t16_cond_branch(uint16_t op)
{
    uint8_t cond = (op >> 8) & 0xf;
    if (cond == 0xf) { t16_svc(op); return; }
    if (cond == 0xe)
    {
        logerror("ARMM: UDF #%d at PC=%08X\n", op & 0xff, m_r[15] - 2);
        exception_entry(ARMM_EXC_USAGEFAULT);
        return;
    }

    if (check_cond(cond))
    {
        int32_t offset = (int32_t)(int8_t)(op & 0xff);
        m_r[15] = m_r[15] + 2 + (offset << 1); // PC = instr + 4 + offset
        m_icount--;
    }
}

void armm_cpu_device::t16_svc(uint16_t op)
{
    exception_entry(ARMM_EXC_SVCALL);
}

void armm_cpu_device::t16_uncond_branch(uint16_t op)
{
    int32_t imm11 = op & 0x7ff;
    if (imm11 & 0x400) imm11 |= ~0x7ff; // sign-extend
    m_r[15] = m_r[15] + 2 + (imm11 << 1); // PC = instr + 4 + offset
    m_icount--;
}

//**************************************************************************
//  THUMB-32 DISPATCH AND IMPLEMENTATIONS
//**************************************************************************

// Thumb-2 32-bit: op1 = bits[28:27] (11101=01, 11110=10, 11111=11)
void armm_cpu_device::execute_thumb32(uint32_t op)
{
    uint8_t op1 = (op >> 27) & 3;

    switch (op1)
    {
        case 0b01:
            // hw1 = 1110 1xxx ...
            if (BIT(op, 26))
                t32_coprocessor(op);            // 0xEC-0xEF: coprocessor / FP
            else if (BIT(op, 25))
                t32_data_proc_shifted(op);      // 0xEA-0xEB: data processing (shifted register)
            else
                t32_load_store_multiple(op);    // 0xE8-0xE9: LDM/STM, LDRD/STRD, LDREX/STREX, TBB/TBH
            break;
        case 0b10:
            // hw1 = 1111 0xxx ...
            if (BIT(op, 15))
                t32_branch_misc(op);
            else if (BIT(op, 25))
                t32_data_proc_plain_imm(op);    // ADDW/SUBW/MOVW/MOVT/SSAT/USAT/SBFX/UBFX/BFI/BFC
            else
                t32_data_proc_imm(op);          // data processing (modified immediate)
            break;
        case 0b11:
            // hw1 = 1111 1xxx ...
            if (BIT(op, 26))
                t32_coprocessor(op);            // 0xFC-0xFF: coprocessor
            else if (BIT(op, 25))
            {
                if (BIT(op, 24))
                {
                    // 0xFB: multiply / long multiply / divide
                    if (BIT(op, 23))
                        t32_long_multiply(op);
                    else
                        t32_multiply(op);
                }
                else
                    t32_data_proc_reg(op);      // 0xFA: register shifts, extends, REV/CLZ etc.
            }
            else
                t32_load_store(op);             // 0xF8-0xF9: load/store single
            break;
        default:
            logerror("ARMM: undefined Thumb-32 instruction %08X at PC=%08X\n", op, m_r[15] - 4);
            exception_entry(ARMM_EXC_USAGEFAULT);
            break;
    }
}

// Shared ALU for T32 data-processing (modified immediate and shifted register).
// T32 opcode table (ARMv7-M A5.3.1 / A5.3.11):
//   0000 AND/TST  0001 BIC       0010 ORR/MOV  0011 ORN/MVN
//   0100 EOR/TEQ  0110 PKH       1000 ADD/CMN  1010 ADC
//   1011 SBC      1101 SUB/CMP   1110 RSB
void armm_cpu_device::t32_alu(int opc, bool s, int rn, int rd, uint32_t a, uint32_t b, bool shift_carry)
{
    uint32_t result;

    switch (opc)
    {
        case 0x0: // AND (Rd=15,S → TST)
            result = a & b;
            if (rd != 15) m_r[rd] = result;
            if (s) { set_nz(result); set_c(shift_carry); }
            return;
        case 0x1: // BIC
            result = a & ~b;
            m_r[rd] = result;
            if (s) { set_nz(result); set_c(shift_carry); }
            return;
        case 0x2: // ORR (Rn=15 → MOV)
            result = (rn == 15) ? b : (a | b);
            m_r[rd] = result;
            if (s) { set_nz(result); set_c(shift_carry); }
            return;
        case 0x3: // ORN (Rn=15 → MVN)
            result = (rn == 15) ? ~b : (a | ~b);
            m_r[rd] = result;
            if (s) { set_nz(result); set_c(shift_carry); }
            return;
        case 0x4: // EOR (Rd=15,S → TEQ)
            result = a ^ b;
            if (rd != 15) m_r[rd] = result;
            if (s) { set_nz(result); set_c(shift_carry); }
            return;
        case 0x8: // ADD (Rd=15,S → CMN)
        {
            uint64_t r = (uint64_t)a + b;
            result = (uint32_t)r;
            if (rd != 15) m_r[rd] = result;
            if (s) { set_nz(result); set_c(r >> 32); set_v(~(a ^ b) & (a ^ result) & 0x80000000); }
            return;
        }
        case 0xa: // ADC
        {
            uint64_t r = (uint64_t)a + b + c_flag();
            result = (uint32_t)r;
            m_r[rd] = result;
            if (s) { set_nz(result); set_c(r >> 32); set_v(~(a ^ b) & (a ^ result) & 0x80000000); }
            return;
        }
        case 0xb: // SBC
        {
            uint64_t r = (uint64_t)a - b - !c_flag();
            result = (uint32_t)r;
            m_r[rd] = result;
            if (s) { set_nz(result); set_c(!(r >> 32)); set_v((a ^ b) & (a ^ result) & 0x80000000); }
            return;
        }
        case 0xd: // SUB (Rd=15,S → CMP)
        {
            uint64_t r = (uint64_t)a - b;
            result = (uint32_t)r;
            if (rd != 15) m_r[rd] = result;
            if (s) { set_nz(result); set_c(a >= b); set_v((a ^ b) & (a ^ result) & 0x80000000); }
            return;
        }
        case 0xe: // RSB
        {
            uint64_t r = (uint64_t)b - a;
            result = (uint32_t)r;
            m_r[rd] = result;
            if (s) { set_nz(result); set_c(b >= a); set_v((b ^ a) & (b ^ result) & 0x80000000); }
            return;
        }
        default:
            logerror("ARMM: unhandled T32 ALU opc=%X at PC=%08X\n", opc, m_r[15] - 4);
            return;
    }
}

void armm_cpu_device::t32_data_proc_shifted(uint32_t op)
{
    int opc  = (op >> 21) & 0xf;
    bool s   = BIT(op, 20);
    int rn   = (op >> 16) & 0xf;
    int rd   = (op >> 8)  & 0xf;
    int rm   = op & 0xf;
    int type = (op >> 4)  & 3;
    int imm5 = ((op >> 10) & 0x1c) | ((op >> 6) & 3);

    // Apply shift to Rm
    uint32_t shifted = m_r[rm];
    bool shift_carry = c_flag();
    switch (type)
    {
        case 0: // LSL
            if (imm5) { shift_carry = BIT(shifted, 32 - imm5); shifted <<= imm5; }
            break;
        case 1: // LSR
            if (imm5 == 0) { shift_carry = BIT(shifted, 31); shifted = 0; }
            else { shift_carry = BIT(shifted, imm5 - 1); shifted >>= imm5; }
            break;
        case 2: // ASR
            if (imm5 == 0) { shift_carry = BIT(shifted, 31); shifted = BIT(shifted, 31) ? 0xffffffff : 0; }
            else { shift_carry = BIT(shifted, imm5 - 1); shifted = (uint32_t)((int32_t)shifted >> imm5); }
            break;
        case 3: // ROR / RRX
            if (imm5 == 0)
            {
                bool c = BIT(shifted, 0);
                shifted = (shifted >> 1) | ((uint32_t)c_flag() << 31);
                shift_carry = c;
            }
            else
            {
                shifted = (shifted >> imm5) | (shifted << (32 - imm5));
                shift_carry = BIT(shifted, 31);
            }
            break;
    }

    t32_alu(opc, s, rn, rd, m_r[rn], shifted, shift_carry);
}

void armm_cpu_device::t32_data_proc_imm(uint32_t op)
{
    int opc = (op >> 21) & 0xf;
    bool s  = BIT(op, 20);
    int rn  = (op >> 16) & 0xf;
    int rd  = (op >> 8)  & 0xf;

    // Decode modified immediate (i:imm3:imm8 with rotation)
    uint32_t i    = BIT(op, 26);
    uint32_t imm3 = (op >> 12) & 7;
    uint32_t imm8 = op & 0xff;
    uint32_t imm12 = (i << 11) | (imm3 << 8) | imm8;

    uint32_t imm32;
    bool imm_carry = c_flag();

    // Thumb modified immediate constant expansion (ARMv7-M A5.3.2)
    uint32_t rot = imm12 >> 8;
    if (rot == 0)
        imm32 = imm8;
    else if (rot == 1)
        imm32 = (imm8 << 16) | imm8;
    else if (rot == 2)
        imm32 = (imm8 << 24) | (imm8 << 8);
    else if (rot == 3)
        imm32 = imm8 | (imm8 << 8) | (imm8 << 16) | (imm8 << 24);
    else
    {
        uint32_t val = 0x80 | (imm12 & 0x7f);
        int shift = (imm12 >> 7) & 0x1f;
        imm32 = (val >> shift) | (val << (32 - shift));
        imm_carry = BIT(imm32, 31);
    }

    t32_alu(opc, s, rn, rd, m_r[rn], imm32, imm_carry);
}

void armm_cpu_device::t32_data_proc_plain_imm(uint32_t op)
{
    // Data processing (plain binary immediate) — hw1 = 1111 0i1x ...
    int op5 = (op >> 20) & 0x1f;
    int rn  = (op >> 16) & 0xf;
    int rd  = (op >> 8)  & 0xf;
    uint32_t imm12 = (BIT(op, 26) << 11) | (((op >> 12) & 7) << 8) | (op & 0xff);

    switch (op5)
    {
        case 0x00: // ADDW / ADR
            if (rn == 15)
                m_r[rd] = (m_r[15] & ~3U) + imm12;
            else
                m_r[rd] = m_r[rn] + imm12;
            break;
        case 0x0a: // SUBW / ADR (sub form)
            if (rn == 15)
                m_r[rd] = (m_r[15] & ~3U) - imm12;
            else
                m_r[rd] = m_r[rn] - imm12;
            break;
        case 0x04: // MOVW
            m_r[rd] = ((uint32_t)rn << 12) | imm12;
            break;
        case 0x0c: // MOVT
            m_r[rd] = (m_r[rd] & 0x0000ffff) | ((((uint32_t)rn << 12) | imm12) << 16);
            break;
        case 0x10: case 0x12: // SSAT
        {
            int sat = (op & 0x1f) + 1;
            int sh = ((op >> 10) & 0x1c) | ((op >> 6) & 3);
            int32_t val = m_r[rn];
            if (BIT(op, 21)) val = (sh == 0) ? (val >> 31) : (val >> sh); // ASR
            else val <<= sh; // LSL
            int32_t maxv = (1 << (sat - 1)) - 1;
            int32_t minv = -(1 << (sat - 1));
            if (val > maxv) { val = maxv; m_xpsr |= ARMM_PSR_Q; }
            else if (val < minv) { val = minv; m_xpsr |= ARMM_PSR_Q; }
            m_r[rd] = (uint32_t)val;
            break;
        }
        case 0x14: // SBFX
        {
            int lsb = ((op >> 10) & 0x1c) | ((op >> 6) & 3);
            int width = (op & 0x1f) + 1;
            uint32_t field = (m_r[rn] >> lsb) & ((width == 32) ? 0xffffffff : ((1U << width) - 1));
            if (width < 32 && (field & (1U << (width - 1))))
                field |= ~((1U << width) - 1);
            m_r[rd] = field;
            break;
        }
        case 0x16: // BFI / BFC
        {
            int lsb = ((op >> 10) & 0x1c) | ((op >> 6) & 3);
            int msb = op & 0x1f;
            if (msb >= lsb)
            {
                int width = msb - lsb + 1;
                uint32_t mask = ((width == 32) ? 0xffffffff : ((1U << width) - 1)) << lsb;
                uint32_t src = (rn == 15) ? 0 : (m_r[rn] << lsb); // Rn=15 → BFC
                m_r[rd] = (m_r[rd] & ~mask) | (src & mask);
            }
            break;
        }
        case 0x18: case 0x1a: // USAT
        {
            int sat = op & 0x1f;
            int sh = ((op >> 10) & 0x1c) | ((op >> 6) & 3);
            int32_t val = m_r[rn];
            if (BIT(op, 21)) val = (sh == 0) ? (val >> 31) : (val >> sh); // ASR
            else val <<= sh; // LSL
            int64_t maxv = ((int64_t)1 << sat) - 1;
            if (val > maxv) { val = (int32_t)maxv; m_xpsr |= ARMM_PSR_Q; }
            else if (val < 0) { val = 0; m_xpsr |= ARMM_PSR_Q; }
            m_r[rd] = (uint32_t)val;
            break;
        }
        case 0x1c: // UBFX
        {
            int lsb = ((op >> 10) & 0x1c) | ((op >> 6) & 3);
            int width = (op & 0x1f) + 1;
            m_r[rd] = (m_r[rn] >> lsb) & ((width == 32) ? 0xffffffff : ((1U << width) - 1));
            break;
        }
        default:
            logerror("ARMM: unhandled T32 plain-imm op=%02X (%08X) at PC=%08X\n", op5, op, m_r[15] - 4);
            break;
    }
}

void armm_cpu_device::t32_branch_misc(uint32_t op)
{
    // B, BL, MSR, MRS, hints, barriers (hw2[15] == 1)
    if (BIT(op, 12)) // hw2[12] set → B (T4) or BL
    {
        bool bl = BIT(op, 14);
        uint32_t s   = BIT(op, 26);
        uint32_t j1  = BIT(op, 13);
        uint32_t j2  = BIT(op, 11);
        uint32_t i1  = ~(j1 ^ s) & 1;
        uint32_t i2  = ~(j2 ^ s) & 1;
        uint32_t imm10 = (op >> 16) & 0x3ff;
        uint32_t imm11 = op & 0x7ff;
        int32_t offset = (int32_t)((s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1));
        if (s) offset |= 0xfe000000; // sign extend

        if (bl)
            m_r[14] = m_r[15] | 1; // m_r[15] = instr + 4 = return address
        m_r[15] = m_r[15] + offset;
        m_icount--;
        return;
    }

    uint8_t cond = (op >> 22) & 0xf;
    if ((cond >> 1) != 7) // conditional branch (T3): cond != 111x
    {
        if (check_cond(cond))
        {
            uint32_t s    = BIT(op, 26);
            uint32_t j1   = BIT(op, 13);
            uint32_t j2   = BIT(op, 11);
            uint32_t imm6 = (op >> 16) & 0x3f;
            uint32_t imm11 = op & 0x7ff;
            int32_t offset = (int32_t)((s << 20) | (j2 << 19) | (j1 << 18) | (imm6 << 12) | (imm11 << 1));
            if (s) offset |= 0xffe00000;
            m_r[15] = m_r[15] + offset;
            m_icount--;
        }
        return;
    }

    // Miscellaneous control: examine hw1 bits [26:20]
    uint8_t op7 = (op >> 20) & 0x7f;
    switch (op7)
    {
        case 0x38: case 0x39: // MSR
        {
            int rn = (op >> 16) & 0xf;
            int sysm = op & 0xff;
            uint32_t val = m_r[rn];
            switch (sysm)
            {
                case 0: case 1: case 2: case 3: // APSR/IAPSR/EAPSR/XPSR
                    m_xpsr = (m_xpsr & 0x07ffffff) | (val & 0xf8000000);
                    break;
                case 8: // MSP
                    m_msp = val;
                    if (msp_active()) m_r[13] = val;
                    break;
                case 9: // PSP
                    m_psp = val;
                    if (!msp_active()) m_r[13] = val;
                    break;
                case 16: m_primask   = val & 1;    break;
                case 17: m_basepri   = val & 0xff; break;
                case 18: m_basepri   = val & 0xff; break; // BASEPRI_MAX (simplified)
                case 19: m_faultmask = val & 1;    break;
                case 20: // CONTROL
                {
                    uint8_t new_control = val & 3;
                    if (m_current_exception == 0 && ((new_control ^ m_control) & 0x02))
                    {
                        // SPSEL change in Thread mode: swap live SP
                        if (m_control & 0x02) { m_psp = m_r[13]; m_r[13] = m_msp; }
                        else                  { m_msp = m_r[13]; m_r[13] = m_psp; }
                    }
                    m_control = new_control;
                    break;
                }
                default: break;
            }
            return;
        }
        case 0x3e: case 0x3f: // MRS
        {
            int rd = (op >> 8) & 0xf;
            int sysm = op & 0xff;
            uint32_t const apsr = m_xpsr & 0xf8000000U;
            uint32_t const ipsr = m_xpsr & ARMM_PSR_ISR_MASK;
            uint32_t const epsr = (m_xpsr & ARMM_PSR_T) | armm_pack_itstate(m_itstate);
            switch (sysm)
            {
                case 0: m_r[rd] = apsr; break;                         // APSR
                case 1: m_r[rd] = apsr | ipsr; break;                  // IAPSR
                case 2: m_r[rd] = apsr | epsr; break;                  // EAPSR
                case 3: m_r[rd] = apsr | ipsr | epsr; break;           // XPSR
                case 5: m_r[rd] = ipsr; break;                         // IPSR
                case 6: m_r[rd] = epsr; break;                         // EPSR
                case 7: m_r[rd] = ipsr | epsr; break;                  // IEPSR
                case 8: m_r[rd] = msp_active() ? m_r[13] : m_msp; break; // MSP
                case 9: m_r[rd] = msp_active() ? m_psp : m_r[13]; break; // PSP
                case 16: m_r[rd] = m_primask; break;
                case 17: case 18: m_r[rd] = m_basepri; break;
                case 19: m_r[rd] = m_faultmask; break;
                case 20: m_r[rd] = m_control; break;
                default: m_r[rd] = 0; break;
            }
            return;
        }
        case 0x3a: // hints (NOP.W etc.)
            return;
        case 0x3b: // misc control: DSB/DMB/ISB/CLREX — no-ops for us
            return;
        default:
            logerror("ARMM: unhandled T32 branch/misc %08X at PC=%08X\n", op, m_r[15] - 4);
            return;
    }
}

void armm_cpu_device::t32_load_store(uint32_t op)
{
    // LDR/STR/LDRH/STRH/LDRB/STRB (immediate, register, literal forms)
    int rn   = (op >> 16) & 0xf;
    int rt   = (op >> 12) & 0xf;
    int size = (op >> 21) & 3;  // 00=byte, 01=halfword, 10=word
    bool load = BIT(op, 20);
    bool sign = BIT(op, 24);    // signed load variants (LDRSB/LDRSH)

    // PLD/PLI hint space: load to PC with byte/halfword size — treat as NOP
    if (load && rt == 15 && size != 2)
        return;

    uint32_t addr;
    if (rn == 15) // literal
    {
        int32_t imm12 = op & 0xfff;
        uint32_t base = m_r[15] & ~3U; // m_r[15] = instr + 4 already
        addr = BIT(op, 23) ? base + imm12 : base - imm12;
    }
    else if (BIT(op, 23)) // positive 12-bit immediate offset
    {
        addr = m_r[rn] + (op & 0xfff);
    }
    else if (BIT(op, 11)) // PUW encoding (imm8, pre/post-index)
    {
        int32_t imm8 = op & 0xff;
        bool p = BIT(op, 10);
        bool u = BIT(op, 9);
        bool w = BIT(op, 8);
        uint32_t offset_addr = u ? m_r[rn] + imm8 : m_r[rn] - imm8;
        addr = p ? offset_addr : m_r[rn];
        if (w) m_r[rn] = offset_addr;
    }
    else // register offset (no writeback!)
    {
        int rm    = op & 0xf;
        int shift = (op >> 4) & 3;
        addr = m_r[rn] + (m_r[rm] << shift);
    }

    if (load)
    {
        switch (size)
        {
            case 0: m_r[rt] = sign ? (uint32_t)(int32_t)(int8_t)read8(addr) : read8(addr); break;
            case 1: m_r[rt] = sign ? (uint32_t)(int32_t)(int16_t)read16(addr) : read16(addr); break;
            case 2:
            {
                uint32_t v = read32(addr);
                if (rt == 15)
                {
                    if (v >= 0xFFFFFFF0U)
                        exception_return(v);
                    else
                        m_r[15] = v & ~1U;
                }
                else
                    m_r[rt] = v;
                break;
            }
        }
    }
    else
    {
        switch (size)
        {
            case 0: write8(addr, (uint8_t)m_r[rt]);   break;
            case 1: write16(addr, (uint16_t)m_r[rt]); break;
            case 2: write32(addr, m_r[rt]);            break;
        }
    }
    m_icount--;
}

void armm_cpu_device::t32_load_store_multiple(uint32_t op)
{
    // TBB / TBH: 1110 1000 1101 Rn | 1111 0000 000H Rm
    if ((op & 0xfff0ffe0) == 0xe8d0f000)
    {
        bool halfword = BIT(op, 4); // H=1 → TBH, H=0 → TBB
        int rn = (op >> 16) & 0xf;
        int rm = op & 0xf;
        uint32_t base = m_r[rn]; // m_r[15] is already instr+4 for Rn=PC
        uint32_t idx = m_r[rm];
        uint32_t offset;
        if (halfword)
            offset = 2 * read16(base + idx * 2);
        else
            offset = 2 * read8(base + idx);
        m_r[15] = (m_r[15] + offset) & ~1U; // branch is relative to PC (= instr+4)
        // note: for Rn=PC, base == m_r[15]; for other Rn the table is elsewhere but
        // the branch target is still PC-relative per the ARM ARM
        m_icount--;
        return;
    }

    if (BIT(op, 22)) // LDRD/STRD, LDREX/STREX
    {
        int rn = (op >> 16) & 0xf;

        if (!BIT(op, 24) && !BIT(op, 23) && !BIT(op, 21))
        {
            // LDREX / STREX (word)
            int rt = (op >> 12) & 0xf;
            uint32_t imm = (op & 0xff) << 2;
            if (BIT(op, 20)) // LDREX
            {
                m_r[rt] = read32(m_r[rn] + imm);
            }
            else // STREX
            {
                int rd = (op >> 8) & 0xf;
                write32(m_r[rn] + imm, m_r[rt]);
                m_r[rd] = 0; // always succeeds (no other masters)
            }
            m_icount--;
            return;
        }

        // LDRD / STRD
        bool p = BIT(op, 24);
        bool u = BIT(op, 23);
        bool w = BIT(op, 21);
        bool load = BIT(op, 20);
        int rt  = (op >> 12) & 0xf;
        int rt2 = (op >> 8)  & 0xf;
        uint32_t imm = (op & 0xff) << 2;

        uint32_t offset_addr = u ? m_r[rn] + imm : m_r[rn] - imm;
        uint32_t addr = p ? offset_addr : m_r[rn];

        if (load)
        {
            m_r[rt]  = read32(addr);
            m_r[rt2] = read32(addr + 4);
        }
        else
        {
            write32(addr,     m_r[rt]);
            write32(addr + 4, m_r[rt2]);
        }
        if (w)
            m_r[rn] = offset_addr;
        m_icount -= 2;
        return;
    }

    // LDM/STM (wide)
    int rn     = (op >> 16) & 0xf;
    bool load  = BIT(op, 20);
    bool wb    = BIT(op, 21);
    bool inc   = BIT(op, 23); // U bit: 1=IA, 0=DB
    uint16_t rlist = op & 0xffff;

    uint32_t addr = m_r[rn];
    if (!inc)
        addr -= 4 * __builtin_popcount(rlist);

    uint32_t base = addr;
    uint32_t new_pc = 0;
    bool got_pc = false;
    for (int i = 0; i <= 15; i++)
    {
        if (rlist & (1 << i))
        {
            if (load)
            {
                uint32_t v = read32(addr);
                if (i == 15) { got_pc = true; new_pc = v; }
                else m_r[i] = v;
            }
            else
                write32(addr, (i == 15) ? m_r[15] + 2 : m_r[i]);
            addr += 4;
        }
    }

    if (wb && !(load && (rlist & (1 << rn))))
        m_r[rn] = inc ? addr : base;

    if (got_pc)
    {
        if (new_pc >= 0xFFFFFFF0U)
            exception_return(new_pc);
        else
            m_r[15] = new_pc & ~1U;
    }

    m_icount -= __builtin_popcount(rlist);
}

void armm_cpu_device::t32_data_proc_reg(uint32_t op)
{
    // hw1 = 1111 1010 ... : register-controlled shifts, extends, misc ops
    int type = (op >> 20) & 0xf;
    int op2  = (op >> 4)  & 0xf;
    int rn   = (op >> 16) & 0xf;
    int rd   = (op >> 8)  & 0xf;
    int rm   = op & 0xf;

    if (op2 == 0 && type < 8)
    {
        // LSL/LSR/ASR/ROR (register), S = type bit0
        int kind = type >> 1;
        bool s = type & 1;
        uint32_t val = m_r[rn];
        int sh = m_r[rm] & 0xff;
        bool carry = c_flag();

        switch (kind)
        {
            case 0: // LSL
                if (sh >= 32) { carry = (sh == 32) ? BIT(val, 0) : 0; val = 0; }
                else if (sh > 0) { carry = BIT(val, 32 - sh); val <<= sh; }
                break;
            case 1: // LSR
                if (sh >= 32) { carry = (sh == 32) ? BIT(val, 31) : 0; val = 0; }
                else if (sh > 0) { carry = BIT(val, sh - 1); val >>= sh; }
                break;
            case 2: // ASR
                if (sh >= 32) { bool sign2 = BIT(val, 31); carry = sign2; val = sign2 ? 0xffffffff : 0; }
                else if (sh > 0) { carry = BIT(val, sh - 1); val = (uint32_t)((int32_t)val >> sh); }
                break;
            case 3: // ROR
                if (sh != 0)
                {
                    int r = sh & 0x1f;
                    if (r)
                        val = (val >> r) | (val << (32 - r));
                    carry = BIT(val, 31);
                }
                break;
        }
        m_r[rd] = val;
        if (s) { set_c(carry); set_nz(val); }
        return;
    }

    if ((type & 0x8) == 0 && (op2 & 0xc) == 0x8)
    {
        // Sign/zero extend (with optional add): SXTAH/UXTAH/SXTAB/UXTAB and Rn=15 forms
        int rotate = (op2 & 3) << 3;
        uint32_t val = m_r[rm];
        if (rotate)
            val = (val >> rotate) | (val << (32 - rotate));

        uint32_t res;
        switch (type)
        {
            case 0: res = (uint32_t)(int32_t)(int16_t)val; break; // SXTH/SXTAH
            case 1: res = val & 0xffff; break;                    // UXTH/UXTAH
            case 4: res = (uint32_t)(int32_t)(int8_t)val; break;  // SXTB/SXTAB
            case 5: res = val & 0xff; break;                      // UXTB/UXTAB
            default:
                logerror("ARMM: unhandled T32 extend type=%d (%08X) at PC=%08X\n", type, op, m_r[15] - 4);
                return;
        }
        if (rn != 15)
            res += m_r[rn];
        m_r[rd] = res;
        return;
    }

    // Miscellaneous operations
    if ((op & 0xfff0f0f0) == 0xfa90f080) { m_r[rd] = swapendian_int32(m_r[rm]); return; } // REV
    if ((op & 0xfff0f0f0) == 0xfa90f090) { m_r[rd] = ((m_r[rm] >> 8) & 0x00ff00ff) | ((m_r[rm] << 8) & 0xff00ff00); return; } // REV16
    if ((op & 0xfff0f0f0) == 0xfa90f0a0) // RBIT
    {
        uint32_t v = m_r[rm], r = 0;
        for (int i = 0; i < 32; i++) { r = (r << 1) | (v & 1); v >>= 1; }
        m_r[rd] = r;
        return;
    }
    if ((op & 0xfff0f0f0) == 0xfa90f0b0) { m_r[rd] = (uint32_t)(int32_t)(int16_t)(((m_r[rm] & 0xff) << 8) | ((m_r[rm] >> 8) & 0xff)); return; } // REVSH
    if ((op & 0xfff0f0f0) == 0xfab0f080) { m_r[rd] = m_r[rm] ? __builtin_clz(m_r[rm]) : 32; return; } // CLZ

    logerror("ARMM: unhandled T32 data-proc-reg %08X at PC=%08X\n", op, m_r[15] - 4);
}

void armm_cpu_device::t32_multiply(uint32_t op)
{
    // hw1 = 1111 1011 0xxx: MUL/MLA/MLS and DSP multiplies
    int op1 = (op >> 20) & 7;
    int op2 = (op >> 4)  & 0xf;
    int rn = (op >> 16) & 0xf;
    int rd = (op >> 8)  & 0xf;
    int rm = op & 0xf;
    int ra = (op >> 12) & 0xf;

    if (op1 == 0 && op2 == 0)
    {
        // MLA / MUL (Ra=15)
        if (ra == 15)
            m_r[rd] = m_r[rn] * m_r[rm];
        else
            m_r[rd] = m_r[rn] * m_r[rm] + m_r[ra];
    }
    else if (op1 == 0 && op2 == 1)
    {
        // MLS
        m_r[rd] = m_r[ra] - m_r[rn] * m_r[rm];
    }
    else if (op1 == 1 && op2 <= 3)
    {
        // SMLA<x><y> / SMUL<x><y>.  Bits N/M select the top (T) or
        // bottom (B) signed halfword of Rn/Rm; Ra=PC selects SMUL.
        int32_t lhs = (int16_t)(m_r[rn] >> ((op2 & 2) ? 16 : 0));
        int32_t rhs = (int16_t)(m_r[rm] >> ((op2 & 1) ? 16 : 0));
        int32_t product = lhs * rhs;
        m_r[rd] = (ra == 15) ? uint32_t(product) : uint32_t(product + int32_t(m_r[ra]));
    }
    else
    {
        logerror("ARMM: unhandled T32 multiply %08X at PC=%08X\n", op, m_r[15] - 4);
    }
    m_icount--;
}

void armm_cpu_device::t32_long_multiply(uint32_t op)
{
    // hw1 = 1111 1011 1xxx: long multiplies and divide; decode on hw1[22:20]
    int op1  = (op >> 20) & 7;
    int rn   = (op >> 16) & 0xf;
    int rdlo = (op >> 12) & 0xf;
    int rdhi = (op >> 8)  & 0xf;
    int rm   = op & 0xf;

    switch (op1)
    {
        case 0: // SMULL
        {
            int64_t r = (int64_t)(int32_t)m_r[rn] * (int32_t)m_r[rm];
            m_r[rdlo] = (uint32_t)r;
            m_r[rdhi] = (uint32_t)(r >> 32);
            break;
        }
        case 1: // SDIV
            if (m_r[rm] != 0)
                m_r[rdhi] = (uint32_t)((int32_t)m_r[rn] / (int32_t)m_r[rm]);
            else
                m_r[rdhi] = 0;
            break;
        case 2: // UMULL
        {
            uint64_t r = (uint64_t)m_r[rn] * m_r[rm];
            m_r[rdlo] = (uint32_t)r;
            m_r[rdhi] = (uint32_t)(r >> 32);
            break;
        }
        case 3: // UDIV
            if (m_r[rm] != 0)
                m_r[rdhi] = m_r[rn] / m_r[rm];
            else
                m_r[rdhi] = 0;
            break;
        case 4: // SMLAL
        {
            int64_t acc = ((int64_t)m_r[rdhi] << 32) | m_r[rdlo];
            acc += (int64_t)(int32_t)m_r[rn] * (int32_t)m_r[rm];
            m_r[rdlo] = (uint32_t)acc;
            m_r[rdhi] = (uint32_t)(acc >> 32);
            break;
        }
        case 6: // UMLAL
        {
            uint64_t acc = ((uint64_t)m_r[rdhi] << 32) | m_r[rdlo];
            acc += (uint64_t)m_r[rn] * m_r[rm];
            m_r[rdlo] = (uint32_t)acc;
            m_r[rdhi] = (uint32_t)(acc >> 32);
            break;
        }
        default:
            logerror("ARMM: unhandled T32 long-multiply %08X at PC=%08X\n", op, m_r[15] - 4);
            break;
    }
    m_icount -= 2;
}

void armm_cpu_device::t32_coprocessor(uint32_t op)
{
    int cp = (op >> 8) & 0xf;
    if (cp == 10 || cp == 11)
    {
        t32_fpu(op);
        return;
    }
    logerror("ARMM: coprocessor %d instruction %08X at PC=%08X\n", cp, op, m_r[15] - 4);
}

//**************************************************************************
//  FPU (FPv4-SP, single-precision)
//**************************************************************************

// VFPExpandImm for single precision
static uint32_t vfp_expand_imm32(uint8_t imm8)
{
    uint32_t sign = (imm8 >> 7) & 1;
    uint32_t b6   = (imm8 >> 6) & 1;
    uint32_t exp  = ((b6 ^ 1) << 7) | (b6 ? 0x7c : 0x00) | ((imm8 >> 4) & 3);
    uint32_t frac = (uint32_t)(imm8 & 0xf) << 19;
    return (sign << 31) | (exp << 23) | frac;
}

void armm_cpu_device::t32_fpu(uint32_t op)
{
    const bool dbl = BIT(op, 8); // hw2[11:8]: 1010 = single, 1011 = double

    if (((op >> 24) & 0xff) == 0xee)
    {
        if (BIT(op, 4))
        {
            // Register transfer: VMOV core<->S, VMSR/VMRS
            int opc = (op >> 21) & 7;
            bool to_arm = BIT(op, 20);
            int rt = (op >> 12) & 0xf;

            if (opc == 0 && !dbl)
            {
                int sn = (((op >> 16) & 0xf) << 1) | BIT(op, 7);
                if (to_arm)
                    m_r[rt] = sreg_raw(sn);
                else
                    set_sreg_raw(sn, m_r[rt]);
            }
            else if (opc == 7)
            {
                // VMRS / VMSR (FPSCR)
                if (to_arm)
                {
                    if (rt == 15) // VMRS APSR_nzcv, FPSCR
                        m_xpsr = (m_xpsr & 0x0fffffff) | (m_fpscr & 0xf0000000);
                    else
                        m_r[rt] = m_fpscr;
                }
                else
                    m_fpscr = m_r[rt];
            }
            else
            {
                logerror("ARMM: unhandled FPU transfer %08X at PC=%08X\n", op, m_r[15] - 4);
            }
            return;
        }

        // Data processing
        if (dbl)
        {
            logerror("ARMM: double-precision FPU arithmetic %08X at PC=%08X (unsupported on M4F)\n", op, m_r[15] - 4);
            return;
        }

        int sd = (((op >> 12) & 0xf) << 1) | BIT(op, 22);
        int sn = (((op >> 16) & 0xf) << 1) | BIT(op, 7);
        int sm = ((op & 0xf) << 1) | BIT(op, 5);
        int key = (BIT(op, 23) << 2) | ((op >> 20) & 3);
        bool op6 = BIT(op, 6);

        switch (key)
        {
            case 0: // VMLA / VMLS
                if (op6) m_s[sd] -= m_s[sn] * m_s[sm];
                else     m_s[sd] += m_s[sn] * m_s[sm];
                break;
            case 1: // VNMLS / VNMLA
                if (op6) m_s[sd] = -m_s[sd] - m_s[sn] * m_s[sm];
                else     m_s[sd] = -m_s[sd] + m_s[sn] * m_s[sm];
                break;
            case 2: // VMUL / VNMUL
                m_s[sd] = op6 ? -(m_s[sn] * m_s[sm]) : (m_s[sn] * m_s[sm]);
                break;
            case 3: // VADD / VSUB
                m_s[sd] = op6 ? (m_s[sn] - m_s[sm]) : (m_s[sn] + m_s[sm]);
                break;
            case 4: // VDIV
                m_s[sd] = m_s[sn] / m_s[sm];
                break;
            case 7: // extension ops
            {
                if (!op6)
                {
                    // VMOV.F32 immediate
                    uint8_t imm8 = ((op >> 12) & 0xf0) | (op & 0xf);
                    set_sreg_raw(sd, vfp_expand_imm32(imm8));
                    break;
                }
                int opc2 = (op >> 16) & 0xf;
                bool o3 = BIT(op, 7);
                switch (opc2)
                {
                    case 0x0: // VMOV / VABS
                        m_s[sd] = o3 ? fabsf(m_s[sm]) : m_s[sm];
                        break;
                    case 0x1: // VNEG / VSQRT
                        m_s[sd] = o3 ? sqrtf(m_s[sm]) : -m_s[sm];
                        break;
                    case 0x4: case 0x5: // VCMP / VCMPE
                    {
                        float a = m_s[sd];
                        float b = (opc2 == 5) ? 0.0f : m_s[sm];
                        uint32_t nzcv;
                        if (std::isnan(a) || std::isnan(b)) nzcv = 0x30000000; // C V
                        else if (a == b)                    nzcv = 0x60000000; // Z C
                        else if (a < b)                     nzcv = 0x80000000; // N
                        else                                nzcv = 0x20000000; // C
                        m_fpscr = (m_fpscr & 0x0fffffff) | nzcv;
                        break;
                    }
                    case 0x8: // VCVT int -> float (signedness in bit7)
                        if (o3) m_s[sd] = (float)(int32_t)sreg_raw(sm);
                        else    m_s[sd] = (float)sreg_raw(sm);
                        break;
                    case 0xc: // VCVT float -> unsigned int (round toward zero)
                    {
                        float v = m_s[sm];
                        uint32_t r = (v <= 0.0f) ? 0 : (v >= 4294967295.0f) ? 0xffffffffU : (uint32_t)v;
                        set_sreg_raw(sd, r);
                        break;
                    }
                    case 0xd: // VCVT float -> signed int (round toward zero)
                    {
                        float v = m_s[sm];
                        int32_t r = (v <= -2147483648.0f) ? INT32_MIN : (v >= 2147483647.0f) ? INT32_MAX : (int32_t)v;
                        set_sreg_raw(sd, (uint32_t)r);
                        break;
                    }
                    default:
                        logerror("ARMM: unhandled FPU ext op %08X at PC=%08X\n", op, m_r[15] - 4);
                        break;
                }
                break;
            }
            default:
                logerror("ARMM: unhandled FPU data op %08X at PC=%08X\n", op, m_r[15] - 4);
                break;
        }
        m_icount--;
        return;
    }

    // 0xEC/0xED: extension register load/store (and two-register transfers)
    bool p = BIT(op, 24);
    bool u = BIT(op, 23);
    bool w = BIT(op, 21);
    bool l = BIT(op, 20);
    int rn = (op >> 16) & 0xf;
    int vd = (op >> 12) & 0xf;
    int imm8 = op & 0xff;
    int sd = dbl ? (((BIT(op, 22) << 4) | vd) << 1) : ((vd << 1) | BIT(op, 22));

    if (!p && !u && !w)
    {
        // 1110 1100 010L (bits[24:21] = 0010): VMOV two core regs <-> two singles / one double
        if (BIT(op, 22))
        {
            int rt  = (op >> 12) & 0xf;
            int rt2 = (op >> 16) & 0xf;
            int m = dbl ? (((BIT(op, 5) << 4) | (op & 0xf)) << 1) : (((op & 0xf) << 1) | BIT(op, 5));
            if (l)
            {
                m_r[rt]  = sreg_raw(m);
                m_r[rt2] = sreg_raw(m + 1);
            }
            else
            {
                set_sreg_raw(m,     m_r[rt]);
                set_sreg_raw(m + 1, m_r[rt2]);
            }
            return;
        }
        logerror("ARMM: unhandled FPU ls %08X at PC=%08X\n", op, m_r[15] - 4);
        return;
    }

    if (p && !w)
    {
        // VLDR / VSTR
        uint32_t base = (rn == 15) ? (m_r[15] & ~3U) : m_r[rn];
        uint32_t addr = u ? base + (imm8 << 2) : base - (imm8 << 2);
        int count = dbl ? 2 : 1;
        for (int i = 0; i < count; i++)
        {
            if (l) set_sreg_raw(sd + i, read32(addr + i * 4));
            else   write32(addr + i * 4, sreg_raw(sd + i));
        }
        m_icount -= count;
        return;
    }

    // VLDM / VSTM (IA or DB with writeback; VPUSH/VPOP are the SP forms)
    int regs = imm8; // number of single words to transfer (doubles use 2 each)
    if (regs == 0 || sd + regs > 32)
    {
        logerror("ARMM: bad FPU ldm/stm %08X at PC=%08X\n", op, m_r[15] - 4);
        return;
    }

    uint32_t addr, new_rn;
    if (p && !u && w)       // DB with writeback (VPUSH/VSTMDB)
    {
        addr = m_r[rn] - 4 * regs;
        new_rn = addr;
    }
    else if (!p && u)       // IA (VPOP/VLDMIA/VSTMIA)
    {
        addr = m_r[rn];
        new_rn = addr + 4 * regs;
    }
    else
    {
        logerror("ARMM: unhandled FPU ldm/stm form %08X at PC=%08X\n", op, m_r[15] - 4);
        return;
    }

    for (int i = 0; i < regs; i++)
    {
        if (l) set_sreg_raw(sd + i, read32(addr));
        else   write32(addr, sreg_raw(sd + i));
        addr += 4;
    }
    if (w)
        m_r[rn] = new_rn;
    m_icount -= regs;
}
