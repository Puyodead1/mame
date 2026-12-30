// license:BSD-3-Clause
// copyright-holders:Puyodead1
/*
    ARM Cortex-M4F block cache

    A predecode-and-cache front end for armm.cpp's interpreter.  Each guest
    instruction is fetched, classified and turned into an armm_op exactly once;
    the ops are grouped into basic blocks keyed on PC, and executing a block is
    a walk over an array of 16-byte records.

    No instruction semantics live in this file.  Every t16_* / t32_* handler is
    called unchanged, which is the whole point: the CPU core is still mid
    bring-up, and a second implementation of the instruction set would be a
    second set of bugs.  What the cache removes is the work *around* the
    handler -- two memory-cache reads to fetch, the 16-vs-32 classification, and
    a dispatch ladder up to fourteen compares deep.

    Two invariants do most of the correctness work:

      1. m_r[15] is materialised before every instruction, exactly as the
         interpreter leaves it after fetch16()/fetch32_thumb2().  Every hidden
         PC dependency -- Align(PC,4) literal loads, ADR, BL return addresses,
         TBB/TBH, STM-with-PC, and the logerror() calls printing m_r[15]-2 --
         therefore keeps working with no changes at all.

      2. "m_r[15] changed unexpectedly" is a universal escape hatch out of the
         block.  It catches every branch, exception_entry(), exception_return()
         and anything not yet thought of.  Static classification of which
         instructions end a block is used only to make blocks shorter, never for
         correctness, so a misclassification costs speed and cannot cost
         behaviour.
*/

#include "emu.h"
#include "armm.h"

//**************************************************************************
//  DECODE
//**************************************************************************

// Mirrors execute_thumb16()'s ladder.  Group granularity, not per-encoding:
// splitting the hot groups into specialised handlers with pre-extracted
// operands is Phase 4, and doing it now would mean tuning before measuring.
armm_cpu_device::armm_op_fn armm_cpu_device::classify16(uint16_t op)
{
	uint8_t const bits15_10 = op >> 10;

	if (bits15_10 < 0x06)       return &op_thunk<uint16_t, &armm_cpu_device::t16_shift_imm>;
	if (bits15_10 < 0x08)       return &op_thunk<uint16_t, &armm_cpu_device::t16_add_sub_reg_imm3>;
	if (bits15_10 < 0x10)       return &op_thunk<uint16_t, &armm_cpu_device::t16_add_sub_cmp_mov_imm8>;
	if (bits15_10 == 0x10)      return &op_thunk<uint16_t, &armm_cpu_device::t16_data_proc>;
	if (bits15_10 == 0x11)      return &op_thunk<uint16_t, &armm_cpu_device::t16_special_branch>;
	if (bits15_10 < 0x14)       return &op_thunk<uint16_t, &armm_cpu_device::t16_ldr_pc>;
	if (bits15_10 < 0x18)       return &op_thunk<uint16_t, &armm_cpu_device::t16_load_store>;
	if (bits15_10 < 0x20)       return &op_thunk<uint16_t, &armm_cpu_device::t16_load_store_imm>;
	if (bits15_10 < 0x24)       return &op_thunk<uint16_t, &armm_cpu_device::t16_load_store_halfword>;
	if (bits15_10 < 0x28)       return &op_thunk<uint16_t, &armm_cpu_device::t16_load_store_sp>;
	if (bits15_10 < 0x2c)       return &op_thunk<uint16_t, &armm_cpu_device::t16_adr_sp>;
	if (bits15_10 < 0x30)       return &op_thunk<uint16_t, &armm_cpu_device::t16_misc>;
	if (bits15_10 < 0x34)       return &op_thunk<uint16_t, &armm_cpu_device::t16_ldm_stm>;
	if (bits15_10 < 0x38)       return &op_thunk<uint16_t, &armm_cpu_device::t16_cond_branch>;
	return &op_thunk<uint16_t, &armm_cpu_device::t16_uncond_branch>;
}

// Mirrors execute_thumb32()'s switch.  Its default arm (undefined instruction)
// is unreachable -- op1 is bits 12:11 of hw1, and is32 already required those
// to be 01, 10 or 11 -- but is routed back through the full dispatcher rather
// than duplicated, so the fault message and exception stay in one place.
armm_cpu_device::armm_op_fn armm_cpu_device::classify32(uint32_t op)
{
	switch ((op >> 27) & 3)
	{
		case 0b01:
			if (BIT(op, 26))    return &op_thunk<uint32_t, &armm_cpu_device::t32_coprocessor>;
			if (BIT(op, 25))    return &op_thunk<uint32_t, &armm_cpu_device::t32_data_proc_shifted>;
			return &op_thunk<uint32_t, &armm_cpu_device::t32_load_store_multiple>;

		case 0b10:
			if (BIT(op, 15))    return &op_thunk<uint32_t, &armm_cpu_device::t32_branch_misc>;
			if (BIT(op, 25))    return &op_thunk<uint32_t, &armm_cpu_device::t32_data_proc_plain_imm>;
			return &op_thunk<uint32_t, &armm_cpu_device::t32_data_proc_imm>;

		case 0b11:
			if (BIT(op, 26))    return &op_thunk<uint32_t, &armm_cpu_device::t32_coprocessor>;
			if (BIT(op, 25))
			{
				if (BIT(op, 24))
					return BIT(op, 23) ? &op_thunk<uint32_t, &armm_cpu_device::t32_long_multiply>
									   : &op_thunk<uint32_t, &armm_cpu_device::t32_multiply>;
				return &op_thunk<uint32_t, &armm_cpu_device::t32_data_proc_reg>;
			}
			return &op_thunk<uint32_t, &armm_cpu_device::t32_load_store>;

		default:
			return &op_thunk<uint32_t, &armm_cpu_device::execute_thumb32>;
	}
}

// Conservative: "might write PC".  Being wrong in the permissive direction only
// shortens a block; being wrong in the other direction is caught at run time by
// the m_r[15] check, so this never needs to be exhaustive.
bool armm_cpu_device::t16_ends_block(uint16_t op)
{
	uint8_t const bits15_10 = op >> 10;

	if (bits15_10 == 0x11)
	{
		unsigned const opc = (op >> 8) & 3;
		unsigned const rdn = (op & 7) | (BIT(op, 7) << 3);
		return opc == 3 || ((opc == 0 || opc == 2) && rdn == 15);
	}
	if (bits15_10 >= 0x2c && bits15_10 < 0x30)
	{
		if ((op & 0xf500) == 0xb100) return true; // CBZ/CBNZ
		if ((op & 0xf600) == 0xb400) return BIT(op, 11) && BIT(op, 8); // POP {PC}
		if ((op & 0xffe8) == 0xb660) return true; // CPS changes exception masks
		if ((op & 0xff00) == 0xbf00)
			return (op & 0xf) != 0 || (op & 0xfff0) == 0xbf30; // IT or WFI
	}
	if (bits15_10 >= 0x34)                  return true;  // Bcc, SVC, UDF, B
	return false;
}

bool armm_cpu_device::t32_ends_block(uint32_t op)
{
	switch ((op >> 27) & 3)
	{
		case 0b01:
			if (BIT(op, 26) || BIT(op, 25))
				return false;
			if ((op & 0xfff0ffe0) == 0xe8d0f000) // TBB/TBH
				return true;
			if (!BIT(op, 22)) // ordinary LDM/STM
				return BIT(op, 20) && BIT(op, 15); // LDM including PC
			// Doubleword/exclusive encodings should not name PC, but keep
			// malformed encodings conservative.
			return ((op >> 12) & 15) == 15 || ((op >> 8) & 15) == 15;

		case 0b10:
			if (!BIT(op, 15))
				return false;
			if (BIT(op, 12))
				return true; // B/BL
			if ((((op >> 22) & 15) >> 1) != 7)
				return true; // conditional B
			{
				unsigned const op7 = (op >> 20) & 0x7f;
				return op7 == 0x38 || op7 == 0x39 || op7 == 0x3b; // MSR/barrier
			}

		case 0b11:
			// Load/store single with Rt = PC, i.e. LDR pc, [...].
			return !BIT(op, 26) && !BIT(op, 25) && ((op >> 12) & 0xf) == 15;
	}
	return false;
}

//**************************************************************************
//  CACHE MANAGEMENT
//**************************************************************************

void armm_cpu_device::jit_flush()
{
	m_ops.clear();
	m_blocks.clear();
	for (auto &page : m_code_page)
		page.reset();
	m_code_dirty = false;
	native_flush();
	dynarmic_flush();
}

// Discards every block compiled from this page.  Blocks never span a page
// boundary (compile_block() enforces it), so dropping the page's lookup table
// is sufficient -- there is no reverse map from a guest address to the blocks
// containing it, and this is precisely why that map is not needed.
//
// Releasing the table rather than refilling it with BLOCK_NONE matters for more
// than allocation churn: a null slot is also how the store barrier decides a
// page holds no code, so a page being rewritten in bulk goes quiet after its
// first store instead of paying an 8K memset per byte.  The first version filled
// the table in place, and the host-file bridge -- which copies the FAPP overlay
// into RAM one byte at a time through trap_write_byte() -- spent 92% of the
// emulator's time in this function.
//
// The op arena is deliberately not reclaimed: an executing block is walking it
// right now, and this is reachable from a store inside that very block.  Dead
// ops are recovered by the arena-overflow flush instead.
void armm_cpu_device::invalidate_code_page(uint32_t page)
{
	m_code_page[page].reset();
	m_code_dirty = true;
}

void armm_cpu_device::invalidate_code_range(uint32_t start, uint32_t bytes)
{
	if (!bytes)
		return;
	dynarmic_invalidate(start, bytes);
	if (m_code_page.empty())
		return;

	uint64_t const last = uint64_t(start) + bytes - 1;
	uint32_t const first_page = start >> CODE_PAGE_SHIFT;
	uint32_t const last_page = uint32_t(std::min<uint64_t>(last >> CODE_PAGE_SHIFT, m_code_page.size() - 1));

	for (uint32_t page = first_page; page <= last_page; page++)
		if (m_code_page[page])
			invalidate_code_page(page);
}

//**************************************************************************
//  BLOCK COMPILATION
//**************************************************************************

// Instruction fetch for the compiler.  Reads the RAM backing store directly
// rather than going through read16(), for two reasons: it must be free of side
// effects (the compiler runs ahead of execution and may decode instructions the
// guest never reaches), and it must not disturb the memory cache.  Anything
// outside the flat RAM window is simply not cached.
bool armm_cpu_device::jit_read16(uint32_t pc, uint16_t &out) const
{
	uint32_t const offset = pc - m_fast_ram_start;
	if (offset >= m_fast_ram_limit || (pc & 1))
		return false;
	std::memcpy(&out, m_fast_ram + offset, sizeof(out));
	return true;
}

// PCs that must begin a block, so that the checks the block executor does not
// perform per instruction still happen at every PC where they could fire.
bool armm_cpu_device::jit_block_start(uint32_t pc) const
{
	return is_trap_pc(pc) || pc == m_debug_tx_address;
}

uint32_t armm_cpu_device::compile_block(uint32_t pc)
{
	if (m_ops.size() + BLOCK_MAX_OPS > OP_ARENA_MAX)
		jit_flush();

	uint32_t const page = pc >> CODE_PAGE_SHIFT;
	if (page >= m_code_page.size())
		return BLOCK_NONE;

	if (!m_code_page[page])
	{
		m_code_page[page] = std::make_unique<uint32_t[]>(CODE_PAGE_HALFWORDS);
		std::fill_n(m_code_page[page].get(), CODE_PAGE_HALFWORDS, BLOCK_NONE);
		m_pages_compiled++;
	}

	uint32_t const first = uint32_t(m_ops.size());
	uint32_t const page_end = (page + 1) << CODE_PAGE_SHIFT;
	uint32_t cur = pc;
	unsigned count = 0;

	while (count < BLOCK_MAX_OPS)
	{
		// A forced boundary ends the block before this instruction, but must
		// never produce an empty one -- the caller has already run the checks
		// for the block's own start PC.
		if (count && jit_block_start(cur))
			break;

		uint16_t hw1;
		if (!jit_read16(cur, hw1))
			break;

		uint8_t const top5 = hw1 >> 11;
		bool const is32 = (top5 == 0x1d || top5 == 0x1e || top5 == 0x1f);
		uint32_t const len = is32 ? 4 : 2;

		// Keeping blocks inside one page is what makes page-granular
		// invalidation correct.
		if (cur + len > page_end)
			break;

		armm_op op;
		if (is32)
		{
			uint16_t hw2;
			if (!jit_read16(cur + 2, hw2))
				break;
			op.raw = (uint32_t(hw1) << 16) | hw2;
			op.fn = classify32(op.raw);
		}
		else
		{
			op.raw = hw1;
			op.fn = classify16(hw1);
		}
		op.pc_next = cur + len;

		m_ops.push_back(op);
		count++;
		cur += len;

		if (is32 ? t32_ends_block(op.raw) : t16_ends_block(uint16_t(op.raw)))
			break;
	}

	if (!count)
		return BLOCK_NONE;

	m_blocks.push_back({ first, pc, uint16_t(count), uint16_t(is_trap_pc(pc) ? BLOCKF_TRAP : 0), nullptr });
	uint32_t const index = uint32_t(m_blocks.size() - 1);
	m_code_page[page][(pc & ((1u << CODE_PAGE_SHIFT) - 1)) >> 1] = index;
	return index;
}

uint32_t armm_cpu_device::lookup_block(uint32_t pc)
{
	uint32_t const page = pc >> CODE_PAGE_SHIFT;
	if (page < m_code_page.size() && m_code_page[page])
	{
		uint32_t const index = m_code_page[page][(pc & ((1u << CODE_PAGE_SHIFT) - 1)) >> 1];
		if (index != BLOCK_NONE)
			return index;
	}
	return compile_block(pc);
}

//**************************************************************************
//  BLOCK EXECUTION
//**************************************************************************

// `expected` tracks the PC the next op was compiled for.  Anything that moves
// m_r[15] somewhere else -- a taken branch, an exception entry or return, a
// fault inside a handler -- fails the test at the top of the next iteration and
// leaves the block without executing a stale op.
void armm_cpu_device::execute_block(const armm_block &blk)
{
	armm_op const *const ops = &m_ops[blk.first];
	uint32_t expected = blk.pc;
	unsigned i = 0;

	// The dispatch site is replicated four times on purpose.  With a single
	// indirect call serving every opcode, the branch predictor sees one site
	// with ~28 targets and mispredicts constantly: measured against the
	// interpreter, one call site tripled branch misses (0.43% -> 1.71%) and
	// cost more than the fetch and decode work the cache removes.  Four sites
	// each accumulate their own history.  The interpreter does not have this
	// problem because its dispatch ladder ends in a *direct* call.
#define ARMM_CACHED_STEP                                                    \
	{                                                                       \
		if (i >= blk.count || m_icount <= 0)                                \
			return;                                                         \
		check_pending_exceptions();                                         \
		/* m_code_dirty: a store landed on a page holding compiled code, */ \
		/* possibly this block's own.  Bail out and let the outer loop   */ \
		/* re-look-up the PC, so self-modifying code sees its writes.    */ \
		if (m_sleeping || m_code_dirty || m_r[15] != expected)              \
			return;                                                         \
		armm_op const &op = ops[i++];                                       \
		m_r[15] = op.pc_next;                                               \
		bool exec = true;                                                   \
		m_in_it = false;                                                    \
		if (m_itstate != 0)                                                 \
		{                                                                   \
			m_in_it = true;                                                 \
			exec = check_cond(m_itstate >> 4);                              \
			if ((m_itstate & 7) == 0)                                       \
				m_itstate = 0;                                              \
			else                                                            \
				m_itstate = (m_itstate & 0xe0) | ((m_itstate << 1) & 0x1f); \
		}                                                                   \
		m_icount--;                                                         \
		if (exec)                                                           \
			op.fn(*this, op.raw);                                           \
		systick_tick(1);                                                    \
		expected = op.pc_next;                                              \
	}

	while (true)
	{
		ARMM_CACHED_STEP
		ARMM_CACHED_STEP
		ARMM_CACHED_STEP
		ARMM_CACHED_STEP
	}
#undef ARMM_CACHED_STEP
}

//**************************************************************************
//  CACHED EXECUTION LOOP
//**************************************************************************

// The interpreter's loop in execute_run() is left byte for byte alone; it is
// both the -nodrc fallback and the reference this path is diffed against, and
// factoring the two together would have put a call in its hot path.  The WFI
// arm below is therefore a deliberate copy.
void armm_cpu_device::execute_run_cached()
{
	while (m_icount > 0)
	{
		m_code_dirty = false;

		// Flushed here rather than inside native_compile(), which is called
		// with a live reference into m_blocks.
		if (m_native_full)
			jit_flush();

		check_pending_exceptions();

		if (m_sleeping)
		{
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
			continue;
		}

		if (m_r[15] == m_debug_tx_address)
			m_debug_tx_cb(m_r[0] & 0xff);

		uint32_t index = lookup_block(m_r[15]);
		if (index == BLOCK_NONE)
		{
			// PC outside the flat RAM window: nothing to cache.  Fall back to
			// the interpreter for the whole remaining timeslice rather than
			// bouncing between the two per instruction.
			execute_run_interpreted();
			return;
		}

		// Trap identity is compile-time block metadata.  Ordinary blocks pay
		// no bitmap/binary-search/switch precheck at all.  Re-look-up after a
		// falling-through trap because it may have invalidated guest code.
		if (m_blocks[index].flags & BLOCKF_TRAP)
		{
			if (pc_trap())
				continue;
			index = lookup_block(m_r[15]);
			if (index == BLOCK_NONE)
			{
				execute_run_interpreted();
				return;
			}
		}

		armm_block &blk = m_blocks[index];
		// Native code assumes ITSTATE is zero on entry (see native_compile());
		// a block reached in the middle of an IT sequence runs interpreted.
		// Native blocks deliberately omit the per-op timeslice test.  The
		// largest instruction debit is a 32-register FPU transfer plus its base
		// cycle, so this conservative admission test guarantees the complete
		// block fits.  A short processor-clock SysTick reload needs per-op
		// observation and uses the cached interpreter as well.
		bool const native_budget = m_icount >= int(blk.count) * 33;
		bool const short_systick = (m_systick_ctrl & 5) == 5 && m_systick_load < BLOCK_MAX_OPS;
		if (m_native_enabled && m_itstate == 0 && native_budget && !short_systick)
		{
			if (!blk.native)
				native_compile(blk);
			if (blk.native)
			{
				blk.native(this);
				continue;
			}
		}
		execute_block(blk);
	}
}
