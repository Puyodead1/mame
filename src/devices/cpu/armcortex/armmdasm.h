// license:BSD-3-Clause
// copyright-holders:Puyodead1
/*
    ARM Cortex-M4F (Thumb-2) disassembler
*/

#ifndef MAME_CPU_ARMCORTEX_ARMMDASM_H
#define MAME_CPU_ARMCORTEX_ARMMDASM_H

#pragma once

class armm_disassembler : public util::disasm_interface
{
public:
    armm_disassembler() = default;

    virtual u32 opcode_alignment() const override { return 2; }
    virtual offs_t disassemble(std::ostream &stream, offs_t pc, const data_buffer &opcodes, const data_buffer &params) override;

private:
    offs_t disasm_thumb16(std::ostream &stream, offs_t pc, u16 op);
    offs_t disasm_thumb32(std::ostream &stream, offs_t pc, u32 op);

    static const char *reg_name(int r);
    static void print_reglist(std::ostream &stream, u32 regs);
    static void print_imm_shift(std::ostream &stream, int type, int imm5);
};

#endif // MAME_CPU_ARMCORTEX_ARMMDASM_H
