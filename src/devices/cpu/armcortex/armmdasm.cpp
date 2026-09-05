// license:BSD-3-Clause
// copyright-holders:Puyodead1
/*
    ARM Cortex-M4F (Thumb / Thumb-2) disassembler

    Covers the ARMv7E-M Thumb and Thumb-2 instruction set.
*/

#include "emu.h"
#include "armmdasm.h"

//**************************************************************************
//  HELPERS
//**************************************************************************

const char *armm_disassembler::reg_name(int r)
{
    static const char *const names[16] = {
        "r0", "r1", "r2",  "r3",  "r4",  "r5", "r6", "r7",
        "r8", "r9", "r10", "r11", "r12", "sp", "lr", "pc"
    };
    return (r >= 0 && r < 16) ? names[r] : "??";
}

void armm_disassembler::print_reglist(std::ostream &stream, u32 regs)
{
    stream << '{';
    bool first = true;
    for (int i = 0; i < 16; i++)
    {
        if (regs & (1 << i))
        {
            if (!first) stream << ',';
            stream << reg_name(i);
            first = false;
        }
    }
    stream << '}';
}

void armm_disassembler::print_imm_shift(std::ostream &stream, int type, int imm5)
{
    if (imm5 == 0 && type == 0) return; // LSL #0 = no shift
    static const char *const shift_names[4] = { "lsl", "lsr", "asr", "ror" };
    if (type == 3 && imm5 == 0)
        stream << ",rrx";
    else
        util::stream_format(stream, ",%s #%d", shift_names[type], imm5 ? imm5 : 32);
}

static const char *const cond_names[16] = {
    "eq","ne","cs","cc","mi","pl","vs","vc",
    "hi","ls","ge","lt","gt","le","",""
};

//**************************************************************************
//  MAIN DISASSEMBLY ENTRY
//**************************************************************************

offs_t armm_disassembler::disassemble(std::ostream &stream, offs_t pc, const data_buffer &opcodes, const data_buffer &params)
{
    u16 hw1 = opcodes.r16(pc);
    u8 top5 = hw1 >> 11;

    if (top5 == 0x1d || top5 == 0x1e || top5 == 0x1f)
    {
        u16 hw2 = opcodes.r16(pc + 2);
        u32 op = ((u32)hw1 << 16) | hw2;
        return disasm_thumb32(stream, pc, op);
    }
    return disasm_thumb16(stream, pc, hw1);
}

//**************************************************************************
//  THUMB-16
//**************************************************************************

offs_t armm_disassembler::disasm_thumb16(std::ostream &stream, offs_t pc, u16 op)
{
    u8 bits15_10 = op >> 10;

    // Shift / add / sub / move / compare
    if (bits15_10 < 0x10)
    {
        int opc = (op >> 11) & 3;
        int imm5 = (op >> 6) & 0x1f;
        int rm = (op >> 3) & 7;
        int rd = op & 7;

        if (opc < 3)
        {
            static const char *const shift_ops[3] = { "lsl", "lsr", "asr" };
            util::stream_format(stream, "%s %s,%s,#%d", shift_ops[opc], reg_name(rd), reg_name(rm), imm5 ? imm5 : 32);
        }
        else
        {
            bool sub = BIT(op, 9);
            bool use_imm = BIT(op, 10);
            int rm_imm = (op >> 6) & 7;
            if (!use_imm)
                util::stream_format(stream, "%s %s,%s,%s", sub ? "sub" : "add", reg_name(rd), reg_name(rm), reg_name(rm_imm));
            else
                util::stream_format(stream, "%s %s,%s,#%d", sub ? "sub" : "add", reg_name(rd), reg_name(rm), rm_imm);
        }
        return 2 | SUPPORTED;
    }

    if (bits15_10 < 0x14)
    {
        if ((op >> 10) == 0x10)
        {
            // Data processing
            static const char *const dp_ops[16] = {
                "and","eor","lsl","lsr","asr","adc","sbc","ror",
                "tst","neg","cmp","cmn","orr","mul","bic","mvn"
            };
            int opc = (op >> 6) & 0xf;
            int rd = op & 7;
            int rm = (op >> 3) & 7;
            util::stream_format(stream, "%s %s,%s", dp_ops[opc], reg_name(rd), reg_name(rm));
        }
        else
        {
            // Special / BX / BLX
            int opc = (op >> 6) & 0xf;
            int rdn = (op & 7) | (BIT(op, 7) << 3);
            int rm = (op >> 3) & 0xf;
            if ((opc & 0xc) == 0x0)
                util::stream_format(stream, "add %s,%s", reg_name(rdn), reg_name(rm));
            else if ((opc & 0xc) == 0x4)
                util::stream_format(stream, "cmp %s,%s", reg_name(rdn), reg_name(rm));
            else if ((opc & 0xc) == 0x8)
                util::stream_format(stream, "mov %s,%s", reg_name(rdn), reg_name(rm));
            else if ((opc & 0xe) == 0xc)
                util::stream_format(stream, "bx %s", reg_name(rm));
            else
                util::stream_format(stream, "blx %s", reg_name(rm));
        }
        return 2 | SUPPORTED;
    }

    // LDR literal
    if (bits15_10 == 0x14 || bits15_10 == 0x15)
    {
        int rt = (op >> 8) & 7;
        u32 base = (pc + 4) & ~3U;
        u32 addr = base + ((op & 0xff) << 2);
        util::stream_format(stream, "ldr %s,[pc,#%d] ; 0x%08X", reg_name(rt), (op & 0xff) << 2, addr);
        return 2 | SUPPORTED;
    }

    // Load/store (register offset)
    if (bits15_10 < 0x20)
    {
        static const char *const ls_ops[8] = {
            "str","strh","strb","ldrsb","ldr","ldrh","ldrb","ldrsh"
        };
        int opc = (op >> 9) & 7;
        int rm = (op >> 6) & 7, rn = (op >> 3) & 7, rt = op & 7;
        util::stream_format(stream, "%s %s,[%s,%s]", ls_ops[opc], reg_name(rt), reg_name(rn), reg_name(rm));
        return 2 | SUPPORTED;
    }

    // LDR/STR immediate
    if (bits15_10 < 0x28)
    {
        bool byte_op = BIT(op, 12);
        bool load = BIT(op, 11);
        int imm5 = (op >> 6) & 0x1f;
        int rn = (op >> 3) & 7, rt = op & 7;
        int shift = byte_op ? 0 : 2;
        util::stream_format(stream, "%s%s %s,[%s,#%d]",
            load ? "ldr" : "str", byte_op ? "b" : "",
            reg_name(rt), reg_name(rn), imm5 << shift);
        return 2 | SUPPORTED;
    }

    // LDRH/STRH immediate
    if (bits15_10 < 0x30)
    {
        bool load = BIT(op, 11);
        int imm5 = (op >> 6) & 0x1f;
        int rn = (op >> 3) & 7, rt = op & 7;
        util::stream_format(stream, "%s %s,[%s,#%d]", load ? "ldrh" : "strh", reg_name(rt), reg_name(rn), imm5 << 1);
        return 2 | SUPPORTED;
    }

    // LDR/STR SP-relative
    if (bits15_10 < 0x38)
    {
        bool load = BIT(op, 11);
        int rt = (op >> 8) & 7;
        util::stream_format(stream, "%s %s,[sp,#%d]", load ? "ldr" : "str", reg_name(rt), (op & 0xff) << 2);
        return 2 | SUPPORTED;
    }

    // ADR / ADD SP
    if (bits15_10 < 0x40)
    {
        bool sp = BIT(op, 11);
        int rd = (op >> 8) & 7;
        util::stream_format(stream, "add %s,%s,#%d", reg_name(rd), sp ? "sp" : "pc", (op & 0xff) << 2);
        return 2 | SUPPORTED;
    }

    // Miscellaneous 16-bit
    if (bits15_10 < 0x48)
    {
        if ((op & 0xff00) == 0xb000 || (op & 0xff80) == 0xb080)
        {
            util::stream_format(stream, "%s sp,#%d", BIT(op, 7) ? "sub" : "add", (op & 0x7f) << 2);
        }
        else if ((op & 0xfe00) == 0xb400)
        {
            util::stream_format(stream, "push ");
            u32 rlist = (op & 0xff) | (BIT(op, 8) ? (1 << 14) : 0);
            print_reglist(stream, rlist);
        }
        else if ((op & 0xfe00) == 0xbc00)
        {
            util::stream_format(stream, "pop ");
            u32 rlist = (op & 0xff) | (BIT(op, 8) ? (1 << 15) : 0);
            print_reglist(stream, rlist);
        }
        else if ((op & 0xffc0) == 0xb240)
        {
            static const char *const ext_ops[4] = { "sxth","sxtb","uxth","uxtb" };
            util::stream_format(stream, "%s %s,%s", ext_ops[(op >> 6) & 3], reg_name(op & 7), reg_name((op >> 3) & 7));
        }
        else if ((op & 0xffc0) == 0xba40)
        {
            static const char *const rev_ops[4] = { "rev","rev16","??","revsh" };
            util::stream_format(stream, "%s %s,%s", rev_ops[(op >> 6) & 3], reg_name(op & 7), reg_name((op >> 3) & 7));
        }
        else if ((op & 0xff00) == 0xbf00)
        {
            if ((op & 0xff) == 0x00) stream << "nop";
            else if ((op & 0xff) == 0x10) stream << "yield";
            else if ((op & 0xff) == 0x20) stream << "wfe";
            else if ((op & 0xff) == 0x30) stream << "wfi";
            else util::stream_format(stream, "it%s %s", "", cond_names[(op >> 4) & 0xf]); // simplified
        }
        else
        {
            util::stream_format(stream, "unk16 %04x", op);
        }
        return 2 | SUPPORTED;
    }

    // STM / LDM
    if (bits15_10 < 0x50)
    {
        bool load = BIT(op, 11);
        int rn = (op >> 8) & 7;
        util::stream_format(stream, "%s %s!,", load ? "ldm" : "stm", reg_name(rn));
        print_reglist(stream, op & 0xff);
        return 2 | SUPPORTED;
    }

    // Conditional branch / SVC
    if (bits15_10 < 0x5e)
    {
        u8 cond = (op >> 8) & 0xf;
        if (cond == 0xe) { stream << "undef"; return 2 | SUPPORTED; }
        if (cond == 0xf) { util::stream_format(stream, "svc #%d", op & 0xff); return 2 | SUPPORTED; }
        int32_t off = (int32_t)(int8_t)(op & 0xff);
        util::stream_format(stream, "b%s 0x%08X", cond_names[cond], (u32)(pc + 4 + (off << 1)));
        return 2 | SUPPORTED;
    }

    // Unconditional branch
    {
        int32_t imm11 = op & 0x7ff;
        if (imm11 & 0x400) imm11 |= ~0x7ff;
        util::stream_format(stream, "b 0x%08X", (u32)(pc + 4 + (imm11 << 1)));
        return 2 | SUPPORTED;
    }
}

//**************************************************************************
//  THUMB-32
//**************************************************************************

offs_t armm_disassembler::disasm_thumb32(std::ostream &stream, offs_t pc, u32 op)
{
    u8 op1 = (op >> 27) & 3;

    // BL / B (wide)
    if ((op >> 12) & 1)
    {
        bool bl = BIT(op, 14);
        u32 s    = BIT(op, 26);
        u32 j1   = BIT(op, 13);
        u32 j2   = BIT(op, 11);
        u32 i1   = ~(j1 ^ s) & 1;
        u32 i2   = ~(j2 ^ s) & 1;
        u32 imm10 = (op >> 16) & 0x3ff;
        u32 imm11 = op & 0x7ff;
        int32_t off = (int32_t)((s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1));
        if (s) off |= (int32_t)0xfe000000;
        util::stream_format(stream, "%s 0x%08X", bl ? "bl" : "b.w", (u32)(pc + 4 + off));
        return 4 | SUPPORTED;
    }

    // Data-processing (shifted register)
    if (op1 == 0b01 && !BIT(op, 26) && !BIT(op, 23))
    {
        static const char *const dp_ops[16] = {
            "and","bic","orr","orn","eor","???","pkhbt","???",
            "add","???","adc","sbc","???","sub","rsb","???"
        };
        int opc  = (op >> 21) & 0xf;
        bool s   = BIT(op, 20);
        int rn   = (op >> 16) & 0xf;
        int rd   = (op >> 8)  & 0xf;
        int rm   = op & 0xf;
        int type = (op >> 4) & 3;
        int imm5 = ((op >> 10) & 0x1c) | ((op >> 6) & 3);
        util::stream_format(stream, "%s%s %s,%s,%s", dp_ops[opc], s ? "s" : "", reg_name(rd), reg_name(rn), reg_name(rm));
        print_imm_shift(stream, type, imm5);
        return 4 | SUPPORTED;
    }

    // Data-processing (immediate)
    if (op1 == 0b10 && !BIT(op, 15))
    {
        static const char *const dp_imm_ops[16] = {
            "and","bic","orr","orn","eor","???","???","???",
            "add","???","adc","sbc","???","sub","rsb","???"
        };
        int opc = (op >> 21) & 0xf;
        bool s  = BIT(op, 20);
        int rn  = (op >> 16) & 0xf;
        int rd  = (op >> 8)  & 0xf;
        u32 imm = (BIT(op, 26) << 11) | ((op >> 12) & 0x700) | (op & 0xff);
        util::stream_format(stream, "%s%s %s,%s,#0x%x", dp_imm_ops[opc], s ? "s" : "", reg_name(rd), reg_name(rn), imm);
        return 4 | SUPPORTED;
    }

    // Load/store
    if ((op1 == 0b01 && BIT(op, 26)) || (op1 == 0b11 && !BIT(op, 26) && !BIT(op, 25)))
    {
        bool load = BIT(op, 20);
        int rn = (op >> 16) & 0xf;
        int rt = (op >> 12) & 0xf;
        int size = (op >> 21) & 3;
        static const char *const ldr_sz[4] = { "b", "h", "", "d" };
        if (rn == 15)
        {
            int32_t imm12 = op & 0xfff;
            if (!BIT(op, 23)) imm12 = -imm12;
            util::stream_format(stream, "ldr%s %s,[pc,#%d]", ldr_sz[size], reg_name(rt), imm12);
        }
        else if (BIT(op, 23))
        {
            util::stream_format(stream, "%s%s %s,[%s,#%d]",
                load ? "ldr" : "str", ldr_sz[size], reg_name(rt), reg_name(rn), op & 0xfff);
        }
        else
        {
            int rm = op & 0xf;
            int sh = (op >> 4) & 3;
            util::stream_format(stream, "%s%s %s,[%s,%s,lsl #%d]",
                load ? "ldr" : "str", ldr_sz[size], reg_name(rt), reg_name(rn), reg_name(rm), sh);
        }
        return 4 | SUPPORTED;
    }

    // LDM/STM
    if (op1 == 0b01 && !BIT(op, 26) && BIT(op, 23))
    {
        bool load = BIT(op, 20);
        int rn = (op >> 16) & 0xf;
        bool wb = BIT(op, 21);
        util::stream_format(stream, "%s%s %s%s,", load ? "ldm" : "stm",
            BIT(op, 24) ? "db" : "ia", reg_name(rn), wb ? "!" : "");
        print_reglist(stream, op & 0xffff);
        return 4 | SUPPORTED;
    }

    // MUL / MLA / MLS
    if (op1 == 0b11 && !BIT(op, 26) && !BIT(op, 25) && !BIT(op, 23))
    {
        int rn = (op >> 16) & 0xf;
        int rd = (op >> 8)  & 0xf;
        int rm = op & 0xf;
        int ra = (op >> 12) & 0xf;
        int opc = (op >> 4) & 0xf;
        if (opc == 0 && ra == 15)
            util::stream_format(stream, "mul %s,%s,%s", reg_name(rd), reg_name(rn), reg_name(rm));
        else if (opc == 0)
            util::stream_format(stream, "mla %s,%s,%s,%s", reg_name(rd), reg_name(rn), reg_name(rm), reg_name(ra));
        else if (opc == 1)
            util::stream_format(stream, "mls %s,%s,%s,%s", reg_name(rd), reg_name(rn), reg_name(rm), reg_name(ra));
        else
            util::stream_format(stream, "mul? %08x", op);
        return 4 | SUPPORTED;
    }

    // Long multiply
    if (op1 == 0b11 && !BIT(op, 26) && BIT(op, 25))
    {
        static const char *const lmul_ops[4] = { "smull","smlal","umull","umlal" };
        int rn   = (op >> 16) & 0xf;
        int rdlo = (op >> 12) & 0xf;
        int rdhi = (op >> 8)  & 0xf;
        int rm   = op & 0xf;
        int opc  = (op >> 4) & 3;
        util::stream_format(stream, "%s %s,%s,%s,%s", lmul_ops[opc], reg_name(rdlo), reg_name(rdhi), reg_name(rn), reg_name(rm));
        return 4 | SUPPORTED;
    }

    // MRS / MSR
    if ((op >> 20) == 0xf3e || (op >> 20) == 0xf38)
    {
        // MRS T1: HW1[7:5]=111, BIT(op,21)=1 → read special → mrs Rd, SYSm
        // MSR T1: HW1[7:5]=100, BIT(op,21)=0 → write special → msr SYSm, Rn
        bool write = !BIT(op, 21);
        int sysm = op & 0xff;
        static const char *const sysreg[32] = {
            "apsr","iapsr","eapsr","xpsr","???","ipsr","epsr","iepsr",
            "msp","psp","???","???","???","???","???","???",
            "primask","basepri","basepri_max","faultmask","control"
        };
        const char *sysreg_name = (sysm < 21) ? sysreg[sysm] : "??";
        if (write)
            util::stream_format(stream, "msr %s,%s", sysreg_name, reg_name((op >> 16) & 0xf));
        else
            util::stream_format(stream, "mrs %s,%s", reg_name((op >> 8) & 0xf), sysreg_name);
        return 4 | SUPPORTED;
    }

    // FPU (VSUB/VADD/VMUL etc. — simplified)
    if (op1 == 0b11 && BIT(op, 26))
    {
        int opc1 = (op >> 20) & 0xf;
        int sd = ((op >> 12) & 0xf) * 2 + BIT(op, 22);
        int sn = ((op >> 16) & 0xf) * 2 + BIT(op, 7);
        int sm = (op & 0xf) * 2 + BIT(op, 5);
        static const char *const fpu_ops[16] = {
            "vmul","???","vmov(f)","vsqrt","???","???","???","???",
            "vdiv","???","???","vcvt","???","???","???","???"
        };
        util::stream_format(stream, "%s s%d,s%d,s%d", fpu_ops[opc1 & 0xf], sd, sn, sm);
        return 4 | SUPPORTED;
    }

    util::stream_format(stream, "t32 %08x", op);
    return 4 | SUPPORTED;
}
