// license:BSD-3-Clause
// copyright-holders:Puyodead1
/*
    Optional Dynarmic execution backend for the ARMv7E-M core.

    Dynarmic presents an ARMv7-A architectural shell, but its Thumb-2 integer
    and VFP translator is useful for Cortex-M4F too.  M-profile exceptions,
    special registers, sleeping, and the GPM453x firmware traps remain owned
    by armm_cpu_device.  Instructions Dynarmic cannot translate are executed
    by the existing interpreter through InterpreterFallback.
*/

#include "emu.h"
#include "armm.h"

#if defined(ARMM_HAS_DYNARMIC)

#if defined(__GNUC__) && !defined(__clang__)
#define __clang_major__ 0
#define __clang_major___WORKAROUND_GUARD 1
#endif
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wundef"
#endif
#include <dynarmic/frontend/A32/a32_ir_emitter.h>
#include <dynarmic/frontend/A32/a32_types.h>
#include <dynarmic/interface/A32/a32.h>
#include <dynarmic/ir/acc_type.h>
#include <dynarmic/ir/terminal.h>
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#include <limits>

class armm_cpu_device::dynarmic_state final : public Dynarmic::A32::UserCallbacks
{
public:
	explicit dynarmic_state(armm_cpu_device &owner) : m_owner(owner)
	{
		m_page_table = std::make_unique<page_table>();
		m_page_table->fill(nullptr);
		uint32_t const first = m_owner.m_fast_ram_start >> Dynarmic::A32::UserConfig::PAGE_BITS;
		uint32_t const count = m_owner.m_fast_ram_bytes >> Dynarmic::A32::UserConfig::PAGE_BITS;
		for (uint32_t page = 0; page != count; ++page)
			(*m_page_table)[first + page] = m_owner.m_fast_ram + (page << Dynarmic::A32::UserConfig::PAGE_BITS);
		m_code_pages.resize(first + count);

		Dynarmic::A32::UserConfig config;
		config.callbacks = this;
		config.arch_version = Dynarmic::A32::ArchVersion::v7;
		config.always_little_endian = true;
		config.hook_hint_instructions = true;
		// FreeRTOS uses ISB after changing interrupt masks.  Hook it as an
		// exception-arbitration boundary, but never clear the code cache here:
		// doing so on every context transition turns execution into compilation.
		config.hook_isb = true;
		config.page_table = m_page_table.get();
		config.detect_misaligned_access_via_page_table = 16 | 32 | 64;
		// MMIO callbacks can assert an IRQ synchronously.  execute_set_input()
		// raises Dynarmic's halt flag, and this check returns at the following
		// memory boundary so Cortex-M exception arbitration happens promptly.
		config.check_halt_on_memory_access = true;
		config.code_cache_size = 128U << 20;
		m_jit = std::make_unique<Dynarmic::A32::Jit>(config);
	}

	void sync_to_jit()
	{
		auto &regs = m_jit->Regs();
		std::copy(std::begin(m_owner.m_r), std::end(m_owner.m_r), regs.begin());
		auto &ext = m_jit->ExtRegs();
		for (unsigned i = 0; i != 32; ++i)
			ext[i] = m_owner.sreg_raw(i);
		m_jit->SetFpscr(m_owner.m_fpscr);
		// APSR flags have the same positions in CPSR and xPSR.  Dynarmic's
		// Thumb and mode bits are A-profile state and must not leak into xPSR.
		uint32_t const cpsr = (m_owner.m_xpsr & 0xf8000000U)
			| ((uint32_t(m_owner.m_itstate) & 3U) << 25)
			| ((uint32_t(m_owner.m_itstate) >> 2) << 10)
			| 0x30U;
		m_jit->SetCpsr(cpsr);
	}

	void sync_from_jit()
	{
		auto const &regs = m_jit->Regs();
		std::copy(regs.begin(), regs.end(), std::begin(m_owner.m_r));
		auto const &ext = m_jit->ExtRegs();
		for (unsigned i = 0; i != 32; ++i)
			m_owner.set_sreg_raw(i, ext[i]);
		m_owner.m_fpscr = m_jit->Fpscr();
		uint32_t const cpsr = m_jit->Cpsr();
		m_owner.m_xpsr = (m_owner.m_xpsr & ~0xf8000000U) | (cpsr & 0xf8000000U) | ARMM_PSR_T;
		m_owner.m_itstate = uint8_t(((cpsr >> 25) & 3U) | (((cpsr >> 10) & 0x3fU) << 2));
	}

	void run()
	{
		sync_to_jit();
		m_jit->ClearHalt(Dynarmic::HaltReason::UserDefined1);
		m_jit->Run();
		sync_from_jit();
	}

	void invalidate(uint32_t start, size_t bytes) { m_jit->InvalidateCacheRange(start, bytes); }
	void clear() { m_jit->ClearCache(); }
	void request_exit() { m_jit->HaltExecution(); }
	bool is_code_page(uint32_t address) const
	{
		uint32_t const page = address >> Dynarmic::A32::UserConfig::PAGE_BITS;
		return page < m_code_pages.size() && m_code_pages[page];
	}

	std::optional<uint32_t> MemoryReadCode(uint32_t addr) override
	{
		uint32_t const offset = addr - m_owner.m_fast_ram_start;
		if (offset > m_owner.m_fast_ram_bytes - 4 || (addr & 1))
			return std::nullopt;
		uint32_t const page = addr >> Dynarmic::A32::UserConfig::PAGE_BITS;
		// Code pages use callbacks for data stores so guest self-modification
		// reaches Dynarmic's targeted invalidator.  Data-only pages stay direct.
		(*m_page_table)[page] = nullptr;
		m_code_pages[page] = 1;
		uint32_t value;
		std::memcpy(&value, m_owner.m_fast_ram + offset, sizeof(value));
		return value;
	}

	uint8_t MemoryRead8(uint32_t addr) override { return m_owner.read8(addr); }
	uint16_t MemoryRead16(uint32_t addr) override { return m_owner.read16(addr); }
	uint32_t MemoryRead32(uint32_t addr) override
	{
		if ((addr & 0xffffff00U) == SPECIAL_BASE)
		{
			switch ((addr >> 2) & 0xff)
			{
			case 5: return m_owner.m_xpsr & ARMM_PSR_ISR_MASK;
			case 16: return m_owner.m_primask;
			case 17: case 18: return m_owner.m_basepri;
			case 19: return m_owner.m_faultmask;
			case 20: return m_owner.m_control;
			default: return 0;
			}
		}
		return m_owner.read32(addr);
	}
	uint64_t MemoryRead64(uint32_t addr) override
	{
		return uint64_t(m_owner.read32(addr)) | (uint64_t(m_owner.read32(addr + 4)) << 32);
	}

	void MemoryWrite8(uint32_t addr, uint8_t value) override { m_owner.write8(addr, value); }
	void MemoryWrite16(uint32_t addr, uint16_t value) override { m_owner.write16(addr, value); }
	void MemoryWrite32(uint32_t addr, uint32_t value) override
	{
		if ((addr & 0xffffff00U) == SPECIAL_BASE)
		{
			switch ((addr >> 2) & 0xff)
			{
			case 16: m_owner.m_primask = value & 1; break;
			case 17: case 18: m_owner.m_basepri = value & 0xff; break;
			case 19: m_owner.m_faultmask = value & 1; break;
			case 20: m_owner.m_control = value & 3; break;
			default: break;
			}
			// Lowering an interrupt mask can make an already-pending exception
			// eligible immediately.  Return to the Cortex-M dispatcher before
			// executing the following guest instruction.
			m_jit->HaltExecution();
			return;
		}
		m_owner.write32(addr, value);
	}
	void MemoryWrite64(uint32_t addr, uint64_t value) override
	{
		m_owner.write32(addr, uint32_t(value));
		m_owner.write32(addr + 4, uint32_t(value >> 32));
	}

	bool MemoryWriteExclusive8(uint32_t addr, uint8_t value, uint8_t expected) override
	{
		if (MemoryRead8(addr) != expected) return false;
		MemoryWrite8(addr, value);
		return true;
	}
	bool MemoryWriteExclusive16(uint32_t addr, uint16_t value, uint16_t expected) override
	{
		if (MemoryRead16(addr) != expected) return false;
		MemoryWrite16(addr, value);
		return true;
	}
	bool MemoryWriteExclusive32(uint32_t addr, uint32_t value, uint32_t expected) override
	{
		if (MemoryRead32(addr) != expected) return false;
		MemoryWrite32(addr, value);
		return true;
	}
	bool MemoryWriteExclusive64(uint32_t addr, uint64_t value, uint64_t expected) override
	{
		if (MemoryRead64(addr) != expected) return false;
		MemoryWrite64(addr, value);
		return true;
	}

	bool PreCodeReadHook(bool is_thumb, uint32_t pc, Dynarmic::A32::IREmitter &ir) override
	{
		bool interpret = is_thumb && (m_owner.is_trap_pc(pc) || pc == m_owner.m_debug_tx_address);
		if (is_thumb)
		{
			auto const code = MemoryReadCode(pc);
			if (code)
			{
				uint16_t const hw1 = uint16_t(*code);
				uint8_t const top5 = hw1 >> 11;
				if (top5 == 0x1d || top5 == 0x1e || top5 == 0x1f)
				{
					uint32_t const op = (uint32_t(hw1) << 16) | uint16_t(*code >> 16);
					uint8_t const op7 = (op >> 20) & 0x7f;
					if (op7 == 0x38 || op7 == 0x39 || op7 == 0x3e || op7 == 0x3f)
					{
						int const sysm = op & 0xff;
						bool const msr = op7 == 0x38 || op7 == 0x39;
						bool const fast_special = sysm == 5 || (sysm >= 16 && sysm <= 20);
						if (fast_special && (!msr || (sysm != 5 && sysm != 20)))
						{
							auto const address = ir.Imm32(SPECIAL_BASE | (uint32_t(sysm) << 2));
							if (msr)
							{
								int const rn = (op >> 16) & 0xf;
								ir.WriteMemory32(address, ir.GetRegister(Dynarmic::A32::Reg(rn)), Dynarmic::IR::AccType::NORMAL);
							}
							else
							{
								int const rd = (op >> 8) & 0xf;
								ir.SetRegister(Dynarmic::A32::Reg(rd), ir.ReadMemory32(address, Dynarmic::IR::AccType::NORMAL));
							}
							ir.UpdateUpperLocationDescriptor();
							ir.BranchWritePC(ir.Imm32(pc + 4));
							ir.SetTerm(Dynarmic::IR::Term::LinkBlock{ir.current_location.AdvancePC(4).AdvanceIT()});
							return false;
						}
						// MSP/PSP, CONTROL stack selection, and composite xPSR
						// accesses need the complete Cortex-M interpreter state.
						interpret = true;
					}
				}
			}
		}
		if (interpret)
		{
			ir.SetTerm(Dynarmic::IR::Term::Interpret(ir.current_location));
			return false;
		}
		return true;
	}

	void InterpreterFallback(uint32_t pc, size_t instructions) override
	{
		sync_from_jit();
		m_owner.dynarmic_interpret(pc, instructions);
		sync_to_jit();
		if (m_owner.m_sleeping) // a PC trap can put the CPU to sleep
			m_jit->HaltExecution();
	}

	void CallSVC(uint32_t) override
	{
		sync_from_jit();
		m_owner.exception_entry(ARMM_EXC_SVCALL);
		sync_to_jit();
		m_jit->HaltExecution();
	}

	void ExceptionRaised(uint32_t pc, Dynarmic::A32::Exception exception) override
	{
		sync_from_jit();
		if (exception == Dynarmic::A32::Exception::NoExecuteFault && pc >= 0xfffffff0U)
		{
			m_owner.exception_return(pc | 1U);
		}
		else switch (exception)
		{
		case Dynarmic::A32::Exception::WaitForInterrupt:
		case Dynarmic::A32::Exception::WaitForEvent:
			m_owner.m_sleeping = true;
			break;
		case Dynarmic::A32::Exception::SendEvent:
		case Dynarmic::A32::Exception::SendEventLocal:
		case Dynarmic::A32::Exception::Yield:
		case Dynarmic::A32::Exception::PreloadData:
		case Dynarmic::A32::Exception::PreloadDataWithIntentToWrite:
		case Dynarmic::A32::Exception::PreloadInstruction:
			break;
		default:
			m_owner.logerror("ARMM Dynarmic: exception %u at PC=%08X\n", unsigned(exception), pc);
			m_owner.exception_entry(ARMM_EXC_USAGEFAULT);
			break;
		}
		sync_to_jit();
		m_jit->HaltExecution();
	}

	void InstructionSynchronizationBarrierRaised() override
	{
		if (m_owner.highest_priority_pending() != ARMM_EXC_NONE)
			m_jit->HaltExecution();
	}

	void AddTicks(uint64_t ticks) override
	{
		int const elapsed = int(std::min<uint64_t>(ticks, unsigned(std::max(m_owner.m_icount, 0))));
		m_owner.systick_tick(elapsed);
		m_owner.m_icount -= elapsed;
	}

	uint64_t GetTicksRemaining() override { return uint64_t(std::max(m_owner.m_icount, 0)); }

private:
	static constexpr uint32_t SPECIAL_BASE = 0xffff0000U;
	using page_table = std::array<uint8_t *, Dynarmic::A32::UserConfig::NUM_PAGE_TABLE_ENTRIES>;
	armm_cpu_device &m_owner;
	std::unique_ptr<page_table> m_page_table;
	std::vector<uint8_t> m_code_pages;
	std::unique_ptr<Dynarmic::A32::Jit> m_jit;
};

armm_cpu_device::~armm_cpu_device() { dynarmic_destroy(); }

void armm_cpu_device::dynarmic_init()
{
	if (!m_dynarmic)
		m_dynarmic = new dynarmic_state(*this);
}

void armm_cpu_device::dynarmic_destroy()
{
	delete m_dynarmic;
	m_dynarmic = nullptr;
}

void armm_cpu_device::dynarmic_flush()
{
	if (m_dynarmic)
		m_dynarmic->clear();
}

void armm_cpu_device::dynarmic_invalidate(uint32_t start, size_t bytes)
{
	if (m_dynarmic)
		m_dynarmic->invalidate(start, bytes);
}

bool armm_cpu_device::dynarmic_has_code_at(uint32_t address) const
{
	return m_dynarmic && m_dynarmic->is_code_page(address);
}

void armm_cpu_device::dynarmic_request_exit()
{
	if (m_dynarmic)
		m_dynarmic->request_exit();
}

void armm_cpu_device::execute_run_dynarmic()
{
	while (m_icount > 0)
	{
		check_pending_exceptions();
		if (m_sleeping)
		{
			sleep_until_event();
			continue;
		}
		m_dynarmic->run();
	}
}

void armm_cpu_device::dynarmic_interpret(uint32_t pc, size_t instructions)
{
	// Dynarmic's Interpret terminal may be reached exactly as the translated
	// prefix exhausts the timeslice.  Its contract still requires us to execute
	// the requested instruction; allowing m_icount==0 to suppress it traps the
	// dispatcher forever on MRS/MSR.
	while (instructions--)
	{
		m_r[15] = pc;
		if (pc_trap())
			return;
		if (m_r[15] == m_debug_tx_address)
			m_debug_tx_cb(m_r[0] & 0xff);

		int const before = m_icount;
		uint16_t const hw1 = fetch16();
		m_icount--;
		uint8_t const top5 = hw1 >> 11;
		bool const is32 = top5 == 0x1d || top5 == 0x1e || top5 == 0x1f;
		uint32_t const op32 = is32 ? fetch32_thumb2(hw1) : 0;
		bool execute = true;
		m_in_it = false;
		if (m_itstate)
		{
			m_in_it = true;
			execute = check_cond(m_itstate >> 4);
			m_itstate = (m_itstate & 7) ? uint8_t((m_itstate & 0xe0) | ((m_itstate << 1) & 0x1f)) : 0;
		}
		if (execute)
			is32 ? execute_thumb32(op32) : execute_thumb16(hw1);
		int const elapsed = before - m_icount;
		systick_tick(elapsed);
		pc = m_r[15];
	}
}

#else

class armm_cpu_device::dynarmic_state { };
armm_cpu_device::~armm_cpu_device() = default;
void armm_cpu_device::dynarmic_init() { }
void armm_cpu_device::dynarmic_destroy() { }
void armm_cpu_device::dynarmic_flush() { }
void armm_cpu_device::dynarmic_invalidate(uint32_t, size_t) { }
bool armm_cpu_device::dynarmic_has_code_at(uint32_t) const { return false; }
void armm_cpu_device::dynarmic_request_exit() { }
void armm_cpu_device::execute_run_dynarmic() { execute_run_interpreted(); }
void armm_cpu_device::dynarmic_interpret(uint32_t, size_t) { }

#endif
