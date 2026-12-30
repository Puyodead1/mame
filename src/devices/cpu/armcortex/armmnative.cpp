// license:BSD-3-Clause
// copyright-holders:Puyodead1
/*
    Native x86-64 back end for the Cortex-M4F core.

    This is call threading, not a full recompiler: for each cached basic block
    it emits straight-line machine code that performs the interpreter's own
    per-instruction bookkeeping inline and then makes a *direct* CALL to the
    same t16 / t32 handler the interpreter would have called.  No instruction
    semantics are duplicated here, which is what keeps the risk bounded on a
    core that is still being brought up.

    Direct calls are the entire point of the exercise.  The predecoded-op cache
    (armmjit.cpp) removed the fetch, the 32-vs-16 classification, the firmware
    trap switch and the dispatch ladder, and still ran 2.7% *slower* than the
    interpreter, because it funnelled every opcode through one indirect call
    site with ~28 targets: branch misses went from 0.43% to 1.71% and ate the
    saving whole.  Here every guest instruction gets its own call site with
    exactly one target, so the predictor sees what it saw in the interpreter's
    dispatch ladder while the fetch and decode work stays gone.
*/

#include "emu.h"
#include "armm.h"

#include "emuopts.h"

#if defined(__x86_64__) || defined(_M_X64)
#define ARMM_NATIVE_X64 1
#include "asmjit/asmjit/x86.h"
#endif


//**************************************************************************
//  RUNTIME HELPERS CALLED FROM GENERATED CODE
//**************************************************************************

// Each of these is exactly the code the interpreter runs at that point; they
// exist only because an emitted CALL needs a plain function pointer.

void armm_cpu_device::native_check_exceptions(armm_cpu_device *cpu)
{
	cpu->check_pending_exceptions();
}

void armm_cpu_device::native_systick(armm_cpu_device *cpu)
{
	cpu->systick_tick(1);
}


//**************************************************************************
//  CACHE MANAGEMENT
//**************************************************************************

void armm_cpu_device::native_init()
{
#ifdef ARMM_NATIVE_X64
	if (!m_native_cache)
	{
		m_native_cache = std::make_unique<drc_cache>(NATIVE_CACHE_BYTES);
		m_native_cache->allocate_cache(mconfig().options().drc_rwx());
	}
#endif
}

void armm_cpu_device::native_flush()
{
	if (m_native_cache)
		m_native_cache->flush();
	m_native_blocks = 0;
	m_native_bytes = 0;
	m_native_full = false;
}


//**************************************************************************
//  CODE GENERATION
//**************************************************************************

#ifdef ARMM_NATIVE_X64

using namespace asmjit;
using namespace asmjit::x86;

namespace {

// Emit a direct CALL when the target is within rel32, otherwise materialise the
// address and call through a register.  Handlers live in the main binary and
// the code cache is wherever the OS put it, so the far case is possible; it is
// still one target per site, which is the property that matters.  Lifted from
// drcbe_x64::smart_call_r64().
inline void emit_call(Assembler &a, void const *target)
{
	int64_t const delta = int64_t(uintptr_t(target)) - int64_t(a.code()->base_address() + a.offset() + 5);
	if (int64_t(int32_t(delta)) == delta)
		a.call(imm(target));
	else
	{
		a.mov(rax, uintptr_t(target));
		a.call(rax);
	}
}

} // anonymous namespace

bool armm_cpu_device::native_compile(armm_block &blk)
{
	if (!m_native_cache || m_native_full)
		return false;

	// Displacements from the device pointer that generated code keeps in RBX.
	// Computed rather than taken with offsetof(), which is not well defined for
	// a polymorphic class.
	auto const off = [this] (void const *member)
	{
		return int32_t(intptr_t(member) - intptr_t(this));
	};
	int32_t const off_icount     = off(&m_icount);
	int32_t const off_pc         = off(&m_r[15]);
	int32_t const off_sleeping   = off(&m_sleeping);
	int32_t const off_dirty      = off(&m_code_dirty);
	int32_t const off_in_it      = off(&m_in_it);
	int32_t const off_nmi        = off(&m_nmi_pending);
	int32_t const off_pendsv     = off(&m_pendsv_pending);
	int32_t const off_stpending  = off(&m_systick_pending);
	int32_t const off_irq_pend   = off(&m_irq_pending);
	int32_t const off_irq_en     = off(&m_irq_enabled);

	armm_op const *const ops = &m_ops[blk.first];

	uint8_t *const dst = m_native_cache->top();
	CodeHolder ch;
	ch.init(Environment::host(), uint64_t(uintptr_t(dst)));
	Assembler a(&ch);

	Label const exit = a.new_label();
	std::vector<std::pair<Label, Label>> stubs;
	stubs.reserve(blk.count);

	// Prologue.  RBX is callee-saved, and pushing it also restores the 16-byte
	// stack alignment the ABI wants at a call site.
	a.push(rbx);
	a.mov(rbx, rdi);

	// ITSTATE is zero for every op in the block, so m_in_it is cleared once
	// here instead of once per instruction.  The only writer of a nonzero
	// ITSTATE is the IT instruction, which ends a block (t16_ends_block()
	// covers 0xbfxx), and exception entry and return both move the PC, which
	// leaves the block at the guard below.  The caller only enters native code
	// with ITSTATE already zero; a block reached mid-IT runs on execute_block(),
	// which does the full per-instruction conditional dance.
	a.mov(byte_ptr(rbx, off_in_it), 0);

	uint32_t expected = blk.pc;
	for (unsigned i = 0; i < blk.count; i++)
	{
		armm_op const &op = ops[i];

		// --- guards, in the interpreter's order -------------------------
		a.cmp(dword_ptr(rbx, off_icount), 0);
		a.jle(exit);

		// check_pending_exceptions()'s own fast-out, inlined: the call is worth
		// ~5% of run time and almost never has anything to do.  Two
		// well-predicted not-taken branches replace it; the arbitration itself
		// stays in the out-of-line stub below.
		Label const pending = a.new_label();
		Label const checked = a.new_label();
		a.movzx(eax, byte_ptr(rbx, off_nmi));
		a.or_(al, byte_ptr(rbx, off_pendsv));
		a.or_(al, byte_ptr(rbx, off_stpending));
		a.jne(pending);
		a.mov(rax, qword_ptr(rbx, off_irq_pend));
		a.and_(rax, qword_ptr(rbx, off_irq_en));
		a.jne(pending);
		a.bind(checked);
		stubs.push_back({ pending, checked });

		a.cmp(byte_ptr(rbx, off_sleeping), 0);
		a.jne(exit);
		// A store landed on a page holding compiled code, possibly this
		// block's own: abandon the stale ops and let the outer loop re-look-up.
		a.cmp(byte_ptr(rbx, off_dirty), 0);
		a.jne(exit);
		// Universal control-flow escape hatch: a taken branch, an exception
		// entry or return, or a fault inside a handler all show up here.
		a.cmp(dword_ptr(rbx, off_pc), int32_t(expected));
		a.jne(exit);

		// --- PC as the handler must see it ------------------------------
		a.mov(dword_ptr(rbx, off_pc), int32_t(op.pc_next));

		// --- execute ---------------------------------------------------
		a.dec(dword_ptr(rbx, off_icount));
		a.mov(rdi, rbx);
		a.mov(esi, int32_t(op.raw));
		emit_call(a, (void const *)op.fn);

		a.mov(rdi, rbx);
		emit_call(a, (void const *)&armm_cpu_device::native_systick);

		expected = op.pc_next;
	}

	a.bind(exit);
	a.pop(rbx);
	a.ret();

	// Cold stubs, placed past the RET so they never enter the hot instruction
	// stream.  One per guest instruction, taken only when an exception is
	// actually pending.
	for (auto const &stub : stubs)
	{
		a.bind(stub.first);
		a.mov(rdi, rbx);
		emit_call(a, (void const *)&armm_cpu_device::native_check_exceptions);
		a.jmp(stub.second);
	}

	if (a.is_destroyed() || (ch.code_size() == 0))
		return false;

	size_t const alignment = ch.base_address() - uintptr_t(m_native_cache->top());
	size_t const code_size = ch.code_size();
	void *const space = m_native_cache->alloc_transient(alignment + code_size, std::align_val_t(1));
	if (!space)
	{
		// Out of room.  The caller flushes at a point where no armm_block
		// reference is live; doing it here would invalidate blk.
		m_native_full = true;
		return false;
	}

	if (ch.copy_flattened_data(drccodeptr(ch.base_address()), code_size, CopySectionFlags::kPadTargetBuffer) != kErrorOk)
		return false;
	osd::invalidate_instruction_cache(drccodeptr(ch.base_address()), code_size);
	m_native_cache->codegen_complete();

	blk.native = armm_native_fn(uintptr_t(ch.base_address()));
	m_native_blocks++;
	m_native_bytes += code_size;
	return true;
}

#else // !ARMM_NATIVE_X64

bool armm_cpu_device::native_compile(armm_block &blk)
{
	return false;
}

#endif
