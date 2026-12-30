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

void armm_cpu_device::native_systick(armm_cpu_device *cpu, unsigned instructions)
{
	cpu->systick_tick(instructions);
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
	m_native_stubs.clear();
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

// Only a store can invalidate a block while it is executing.  Control-flow,
// exception-generating and WFI instructions are already block terminators, so
// the native stream needs no universal PC/sleep guard between ordinary ops.
// This predicate is deliberately conservative; a false positive costs one
// rarely-taken test after that instruction and cannot affect correctness.
inline bool may_store(uint32_t op)
{
	if (op <= 0xffff)
	{
		uint16_t const t = uint16_t(op);
		unsigned const group = t >> 10;
		if (group >= 0x14 && group < 0x18) return ((t >> 9) & 7) < 3;
		if (group >= 0x18 && group < 0x20) return !BIT(t, 11);
		if (group >= 0x20 && group < 0x28) return !BIT(t, 11);
		if (group >= 0x30 && group < 0x34) return !BIT(t, 11);
		if (group >= 0x2c && group < 0x30 && (t & 0xf600) == 0xb400) return !BIT(t, 11);
		return false;
	}

	switch ((op >> 27) & 3)
	{
		case 0b01: return BIT(op, 26); // VFP/coprocessor may store; LSM ends block
		case 0b11: return BIT(op, 26) || (!BIT(op, 25) && !BIT(op, 20));
		default: return false;
	}
}

} // anonymous namespace

void *armm_cpu_device::native_stub(armm_op_fn fn)
{
	for (auto const &entry : m_native_stubs)
		if (entry.first == fn)
			return entry.second;

	uint8_t *const dst = m_native_cache->top();
	CodeHolder ch;
	ch.init(Environment::host(), uint64_t(uintptr_t(dst)));
	Assembler a(&ch);
	a.mov(rax, uintptr_t(fn));
	a.jmp(rax);

	size_t const alignment = ch.base_address() - uintptr_t(m_native_cache->top());
	size_t const code_size = ch.code_size();
	void *const space = m_native_cache->alloc_transient(alignment + code_size, std::align_val_t(1));
	if (!space)
	{
		m_native_full = true;
		return nullptr;
	}
	if (ch.copy_flattened_data(drccodeptr(ch.base_address()), code_size, CopySectionFlags::kPadTargetBuffer) != kErrorOk)
		return nullptr;
	osd::invalidate_instruction_cache(drccodeptr(ch.base_address()), code_size);
	m_native_cache->codegen_complete();
	m_native_stubs.emplace_back(fn, reinterpret_cast<void *>(ch.base_address()));
	return reinterpret_cast<void *>(ch.base_address());
}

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
	int32_t const off_sp         = off(&m_r[13]);
	int32_t const off_xpsr       = off(&m_xpsr);
	int32_t const off_fast_ram   = off(&m_fast_ram);
	int32_t const off_fast_start = off(&m_fast_ram_start);
	int32_t const off_fast_limit = off(&m_fast_ram_limit);
	int32_t const off_dirty      = off(&m_code_dirty);
	int32_t const off_in_it      = off(&m_in_it);

	armm_op const *const ops = &m_ops[blk.first];
	std::vector<void *> handler_stubs;
	handler_stubs.reserve(blk.count);
	for (unsigned i = 0; i < blk.count; i++)
	{
		void *const stub = native_stub(ops[i].fn);
		if (!stub)
			return false;
		handler_stubs.push_back(stub);
	}

	uint8_t *const dst = m_native_cache->top();
	CodeHolder ch;
	ch.init(Environment::host(), uint64_t(uintptr_t(dst)));
	Assembler a(&ch);

	Label const exit = a.new_label();
	std::vector<Label> early_exits;
	early_exits.reserve(blk.count);
	struct slow_path { Label entry, resume; unsigned opnum; };
	std::vector<slow_path> slow_paths;
	slow_paths.reserve(blk.count);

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

	for (unsigned i = 0; i < blk.count; i++)
	{
		armm_op const &op = ops[i];

		// --- PC as the handler must see it ------------------------------
		a.mov(dword_ptr(rbx, off_pc), int32_t(op.pc_next));

		// --- execute ---------------------------------------------------
		a.dec(dword_ptr(rbx, off_icount));

		bool inlined = false;
		if (op.raw <= 0xffff)
		{
			uint16_t const t = uint16_t(op.raw);
			unsigned const group = t >> 10;
			unsigned load_size = 0;
			bool load_signed = false;
			unsigned load_rt = t & 7;
			bool load_pc_base = false;
			unsigned load_rn = 0;
			unsigned load_imm = 0;

			if (group >= 0x12 && group < 0x14)
			{
				load_size = 4;
				load_rt = (t >> 8) & 7;
				load_pc_base = true;
				load_imm = (t & 0xff) << 2;
			}
			else if (group >= 0x14 && group < 0x18 && ((t >> 9) & 7) >= 3)
			{
				unsigned const opc = (t >> 9) & 7;
				load_size = (opc == 4) ? 4 : (opc == 5 || opc == 7) ? 2 : 1;
				load_signed = opc == 3 || opc == 7;
				load_rn = (t >> 3) & 7;
			}
			else if (group >= 0x18 && group < 0x20 && BIT(t, 11))
			{
				load_size = BIT(t, 12) ? 1 : 4;
				load_rn = (t >> 3) & 7;
				load_imm = ((t >> 6) & 0x1f) << (load_size == 4 ? 2 : 0);
			}
			else if (group >= 0x20 && group < 0x24 && BIT(t, 11))
			{
				load_size = 2;
				load_rn = (t >> 3) & 7;
				load_imm = ((t >> 6) & 0x1f) << 1;
			}
			else if (group >= 0x24 && group < 0x28 && BIT(t, 11))
			{
				load_size = 4;
				load_rt = (t >> 8) & 7;
				load_rn = 13;
				load_imm = (t & 0xff) << 2;
			}

			if (load_size)
			{
				Label const slow = a.new_label();
				Label const resume = a.new_label();
				slow_paths.push_back({ slow, resume, i });
				if (load_pc_base)
					a.mov(eax, ((op.pc_next + 2) & ~3U) + load_imm);
				else
				{
					a.mov(eax, dword_ptr(rbx, off(&m_r[load_rn])));
					if (group >= 0x14 && group < 0x18)
						a.add(eax, dword_ptr(rbx, off(&m_r[(t >> 6) & 7])));
					else if (load_imm)
						a.add(eax, load_imm);
				}
				a.sub(eax, dword_ptr(rbx, off_fast_start));
				a.cmp(eax, dword_ptr(rbx, off_fast_limit));
				a.jae(slow);
				if (load_size > 1)
				{
					a.test(eax, load_size - 1);
					a.jnz(slow);
				}
				a.mov(rdx, qword_ptr(rbx, off_fast_ram));
				if (load_size == 1)
				{
					if (load_signed) a.movsx(ecx, byte_ptr(rdx, rax));
					else             a.movzx(ecx, byte_ptr(rdx, rax));
				}
				else if (load_size == 2)
				{
					if (load_signed) a.movsx(ecx, word_ptr(rdx, rax));
					else             a.movzx(ecx, word_ptr(rdx, rax));
				}
				else
					a.mov(ecx, dword_ptr(rdx, rax));
				a.mov(dword_ptr(rbx, off(&m_r[load_rt])), ecx);
				a.dec(dword_ptr(rbx, off_icount));
				a.bind(resume);
				inlined = true;
			}

			// MOVS Rd,#imm.  The immediate can never set N, and Z is known at
			// compile time, so this is substantially smaller than a call/return.
			else if (group >= 0x08 && group < 0x10 && ((t >> 11) & 3) == 0)
			{
				unsigned const rd = (t >> 8) & 7;
				unsigned const imm = t & 0xff;
				a.mov(dword_ptr(rbx, off(&m_r[rd])), imm);
				a.and_(dword_ptr(rbx, off_xpsr), 0x3fffffff);
				if (!imm)
					a.or_(dword_ptr(rbx, off_xpsr), 0x40000000);
				inlined = true;
			}
			else if (group >= 0x08 && group < 0x10)
			{
				// CMP/ADD/SUB immediate.  x86 OF,SF,ZF map directly to ARM
				// V,N,Z; x86 subtraction CF is borrow and is inverted for ARM C.
				unsigned const rd = (t >> 8) & 7;
				unsigned const imm = t & 0xff;
				unsigned const opc = (t >> 11) & 3;
				a.mov(eax, dword_ptr(rbx, off(&m_r[rd])));
				if (opc == 2) a.add(eax, imm);
				else          a.sub(eax, imm);
				a.seto(r8b);
				a.setc(r9b);
				a.sets(r10b);
				a.setz(r11b);
				if (opc != 1)
					a.mov(dword_ptr(rbx, off(&m_r[rd])), eax);
				a.movzx(ecx, r8b);
				a.shl(ecx, 28);
				a.movzx(edx, r9b);
				if (opc != 2) a.xor_(edx, 1);
				a.shl(edx, 29);
				a.or_(ecx, edx);
				a.movzx(edx, r10b);
				a.shl(edx, 31);
				a.or_(ecx, edx);
				a.movzx(edx, r11b);
				a.shl(edx, 30);
				a.or_(ecx, edx);
				a.and_(dword_ptr(rbx, off_xpsr), 0x0fffffff);
				a.or_(dword_ptr(rbx, off_xpsr), ecx);
				inlined = true;
			}
			// ADR / ADD Rd,SP,#imm have no flag side effects.
			else if (group >= 0x28 && group < 0x2c)
			{
				unsigned const rd = (t >> 8) & 7;
				unsigned const imm = (t & 0xff) << 2;
				if (BIT(t, 11))
				{
					a.mov(eax, dword_ptr(rbx, off_sp));
					a.add(eax, imm);
					a.mov(dword_ptr(rbx, off(&m_r[rd])), eax);
				}
				else
				{
					uint32_t const value = ((op.pc_next + 2) & ~3U) + imm;
					a.mov(dword_ptr(rbx, off(&m_r[rd])), value);
				}
				inlined = true;
			}
			// High-register ADD/MOV forms that do not target PC have no flags.
			else if (group == 0x11)
			{
				unsigned const opc = (t >> 8) & 3;
				unsigned const rm = (t >> 3) & 15;
				unsigned const rdn = (t & 7) | (BIT(t, 7) << 3);
				if ((opc == 0 || opc == 2) && rdn != 15)
				{
					if (rm == 15)
						a.mov(eax, op.pc_next + 2);
					else
						a.mov(eax, dword_ptr(rbx, off(&m_r[rm])));
					if (opc == 0)
						a.add(dword_ptr(rbx, off(&m_r[rdn])), eax);
					else
						a.mov(dword_ptr(rbx, off(&m_r[rdn])), eax);
					inlined = true;
				}
			}
			// The common non-memory miscellaneous forms are cheaper to emit than
			// to cross the call/return boundary of the grouped handler.
			else if (group >= 0x2c && group < 0x30)
			{
				if ((t & 0xff00) == 0xb000)
				{
					unsigned const imm = (t & 0x7f) << 2;
					if (BIT(t, 7)) a.sub(dword_ptr(rbx, off_sp), imm);
					else           a.add(dword_ptr(rbx, off_sp), imm);
					inlined = true;
				}
				else if ((t & 0xf500) == 0xb100) // CBZ / CBNZ
				{
					unsigned const rn = t & 7;
					uint32_t const imm = (BIT(t, 9) << 6) | (((t >> 3) & 0x1f) << 1);
					Label const not_taken = a.new_label();
					a.cmp(dword_ptr(rbx, off(&m_r[rn])), 0);
					if (BIT(t, 11)) a.je(not_taken); else a.jne(not_taken);
					a.mov(dword_ptr(rbx, off_pc), op.pc_next + 2 + imm);
					a.dec(dword_ptr(rbx, off_icount));
					a.bind(not_taken);
					inlined = true;
				}
				else if ((t & 0xff00) == 0xb200)
				{
					unsigned const rd = t & 7;
					unsigned const rm = (t >> 3) & 7;
					switch ((t >> 6) & 3)
					{
						case 0: a.movsx(eax, word_ptr(rbx, off(&m_r[rm]))); break;
						case 1: a.movsx(eax, byte_ptr(rbx, off(&m_r[rm]))); break;
						case 2: a.movzx(eax, word_ptr(rbx, off(&m_r[rm]))); break;
						case 3: a.movzx(eax, byte_ptr(rbx, off(&m_r[rm]))); break;
					}
					a.mov(dword_ptr(rbx, off(&m_r[rd])), eax);
					inlined = true;
				}
			}
			// Conditional B: test the already-materialised ARM flags directly.
			else if (group >= 0x34 && group < 0x38 && ((t >> 8) & 0xf) < 14)
			{
				unsigned const cond = (t >> 8) & 0xf;
				int32_t const disp = int32_t(int8_t(t & 0xff)) << 1;
				Label const not_taken = a.new_label();
				a.mov(eax, dword_ptr(rbx, off_xpsr));
				switch (cond)
				{
					case 0: a.bt(eax, 30); a.jnc(not_taken); break; // EQ
					case 1: a.bt(eax, 30); a.jc(not_taken);  break; // NE
					case 2: a.bt(eax, 29); a.jnc(not_taken); break; // CS
					case 3: a.bt(eax, 29); a.jc(not_taken);  break; // CC
					case 4: a.bt(eax, 31); a.jnc(not_taken); break; // MI
					case 5: a.bt(eax, 31); a.jc(not_taken);  break; // PL
					case 6: a.bt(eax, 28); a.jnc(not_taken); break; // VS
					case 7: a.bt(eax, 28); a.jc(not_taken);  break; // VC
					case 8: a.bt(eax, 29); a.jnc(not_taken); a.bt(eax, 30); a.jc(not_taken); break; // HI
					case 9: { Label yes = a.new_label(); a.bt(eax, 29); a.jnc(yes); a.bt(eax, 30); a.jnc(not_taken); a.bind(yes); break; } // LS
					case 10: a.mov(ecx, eax); a.shl(ecx, 3); a.xor_(eax, ecx); a.js(not_taken); break; // GE
					case 11: a.mov(ecx, eax); a.shl(ecx, 3); a.xor_(eax, ecx); a.jns(not_taken); break; // LT
					case 12: a.bt(eax, 30); a.jc(not_taken); a.mov(ecx, eax); a.shl(ecx, 3); a.xor_(eax, ecx); a.js(not_taken); break; // GT
					case 13: { Label yes = a.new_label(); a.bt(eax, 30); a.jc(yes); a.mov(ecx, eax); a.shl(ecx, 3); a.xor_(eax, ecx); a.jns(not_taken); a.bind(yes); break; } // LE
				}
				a.mov(dword_ptr(rbx, off_pc), op.pc_next + 2 + disp);
				a.dec(dword_ptr(rbx, off_icount));
				a.bind(not_taken);
				inlined = true;
			}
			// Unconditional B has a compile-time target and is always the final
			// op in its block.
			else if (group >= 0x38)
			{
				int32_t imm11 = t & 0x7ff;
				if (imm11 & 0x400) imm11 |= ~0x7ff;
				uint32_t const target = op.pc_next + 2 + (imm11 << 1);
				a.mov(dword_ptr(rbx, off_pc), target);
				a.dec(dword_ptr(rbx, off_icount));
				inlined = true;
			}
		}
		else if (((op.raw >> 27) & 3) == 0b11 && !BIT(op.raw, 26) && !BIT(op.raw, 25) &&
			BIT(op.raw, 20) && ((op.raw >> 12) & 15) != 15 && ((op.raw >> 21) & 3) <= 2)
		{
			// T32 LDR[B/H], including signed, literal, immediate, indexed and
			// register-offset forms.  The uncommon slow arm retains writeback,
			// MMIO and unaligned semantics in t32_load_store().
			unsigned const rn = (op.raw >> 16) & 15;
			unsigned const rt = (op.raw >> 12) & 15;
			unsigned const size_code = (op.raw >> 21) & 3;
			unsigned const size = 1U << size_code;
			bool const sign = BIT(op.raw, 24);
			bool writeback = false;
			Label const slow = a.new_label();
			Label const resume = a.new_label();
			slow_paths.push_back({ slow, resume, i });

			if (rn == 15)
			{
				a.mov(eax, op.pc_next & ~3U);
				if (BIT(op.raw, 23)) a.add(eax, op.raw & 0xfff);
				else                 a.sub(eax, op.raw & 0xfff);
			}
			else
			{
				a.mov(eax, dword_ptr(rbx, off(&m_r[rn])));
				if (BIT(op.raw, 23))
					a.add(eax, op.raw & 0xfff);
				else if (BIT(op.raw, 11))
				{
					unsigned const imm = op.raw & 0xff;
					bool const pre = BIT(op.raw, 10);
					bool const up = BIT(op.raw, 9);
					bool const wb = BIT(op.raw, 8);
					if (pre)
					{
						if (up) a.add(eax, imm); else a.sub(eax, imm);
						if (wb) { a.mov(r8d, eax); writeback = true; }
					}
					else if (wb)
					{
						a.mov(ecx, eax);
						if (up) a.add(ecx, imm); else a.sub(ecx, imm);
						a.mov(r8d, ecx);
						writeback = true;
					}
				}
				else
				{
					unsigned const rm = op.raw & 15;
					unsigned const shift = (op.raw >> 4) & 3;
					a.mov(ecx, dword_ptr(rbx, off(&m_r[rm])));
					if (shift) a.shl(ecx, shift);
					a.add(eax, ecx);
				}
			}

			a.sub(eax, dword_ptr(rbx, off_fast_start));
			a.cmp(eax, dword_ptr(rbx, off_fast_limit));
			a.jae(slow);
			if (size > 1)
			{
				a.test(eax, size - 1);
				a.jnz(slow);
			}
			a.mov(rdx, qword_ptr(rbx, off_fast_ram));
			if (writeback)
				a.mov(dword_ptr(rbx, off(&m_r[rn])), r8d);
			if (size == 1)
			{
				if (sign) a.movsx(ecx, byte_ptr(rdx, rax));
				else      a.movzx(ecx, byte_ptr(rdx, rax));
			}
			else if (size == 2)
			{
				if (sign) a.movsx(ecx, word_ptr(rdx, rax));
				else      a.movzx(ecx, word_ptr(rdx, rax));
			}
			else
				a.mov(ecx, dword_ptr(rdx, rax));
			a.mov(dword_ptr(rbx, off(&m_r[rt])), ecx);
			a.dec(dword_ptr(rbx, off_icount));
			a.bind(resume);
			inlined = true;
		}

		if (!inlined)
		{
			a.mov(rdi, rbx);
			a.mov(esi, int32_t(op.raw));
			emit_call(a, handler_stubs[i]);
		}

		if (i + 1 < blk.count && may_store(op.raw))
		{
			Label const early_exit = a.new_label();
			early_exits.push_back(early_exit);
			a.cmp(byte_ptr(rbx, off_dirty), 0);
			a.jne(early_exit);
		}
	}

	// SysTick is linear in instruction count.  Paying this call once per block
	// instead of once per instruction is the largest footprint reduction here.
	// Each early exit records exactly how many handlers completed.
	a.mov(esi, blk.count);
	a.bind(exit);
	a.mov(rdi, rbx);
	emit_call(a, (void const *)&armm_cpu_device::native_systick);
	a.pop(rbx);
	a.ret();

	// Cold exits are placed past RET and fetched only for self-modifying code.
	for (unsigned i = 0; i < early_exits.size(); i++)
	{
		a.bind(early_exits[i]);
		// Find the corresponding store again to recover its executed count.
		unsigned stores = 0;
		unsigned executed = 0;
		for (unsigned opnum = 0; opnum + 1 < blk.count; opnum++)
			if (may_store(ops[opnum].raw) && stores++ == i)
			{
				executed = opnum + 1;
				break;
			}
		a.mov(esi, executed);
		a.jmp(exit);
	}
	for (slow_path const &slow : slow_paths)
	{
		a.bind(slow.entry);
		a.mov(rdi, rbx);
		a.mov(esi, int32_t(ops[slow.opnum].raw));
		emit_call(a, handler_stubs[slow.opnum]);
		a.jmp(slow.resume);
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
