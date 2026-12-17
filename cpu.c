#include "cpu_common.h"

// 01 取指。pc 不动，valP 临时向前走，读完便得到顺序地址。
void fetch(CPU *cpu)
{
    uint64_t first = read_mem(cpu, cpu->pc, 1);
    if (cpu->stat != AOK) return;
    int op = cpu->icode = (int)(first >> 4);
    int f = cpu->ifun = (int)(first & 15);
    cpu->valP = cpu->pc + 1;
    cpu->rA = cpu->rB = RNONE;
    cpu->valC = 0;

    // ALU 有 4 种操作，传送和跳转各有 7 种条件，其他指令的低四位只能为 0。
    int max_f = (op == I_ALU) ? 3 : (op == I_RRMOVQ || op == I_JMP) ? 6 : 0;
    if (op > I_POPQ || f > max_f) { cpu->stat = INS; return; }
    if (op == I_HALT) { cpu->stat = HLT; return; }

    // 0x077 的 50 a7 ... 中，a 表示 %r10，7 表示 %rdi。
    if ((op >= I_RRMOVQ && op <= I_ALU) || op == I_PUSHQ || op == I_POPQ) {
        uint64_t pair = read_mem(cpu, cpu->valP, 1);
        if (cpu->stat != AOK) return;
        cpu->valP++;
        cpu->rA = (int)(pair >> 4);
        cpu->rB = (int)(pair & 15);
        // F 表示该位置没有寄存器，仅允许出现在规定位置。
        if ((cpu->rA == RNONE) != (op == I_IRMOVQ) ||
            (cpu->rB == RNONE) != (op == I_PUSHQ || op == I_POPQ)) {
            cpu->stat = INS;
            return;
        }
    }
    if (op == I_IRMOVQ || op == I_RMMOVQ || op == I_MRMOVQ ||
        op == I_CALL || op == I_JMP) {
        cpu->valC = read_mem(cpu, cpu->valP, 8);
        cpu->valP += 8;
    }
}

// 02 译码。先选编号，再取内容。call 不需要从寄存器读取返回地址。
void decode(CPU *cpu)
{
    int a = RNONE, b = RNONE;
    switch (cpu->icode) {
    case I_RRMOVQ: a = cpu->rA; break;
    case I_ALU: case I_RMMOVQ: a = cpu->rA; b = cpu->rB; break;
    case I_MRMOVQ: b = cpu->rB; break;  // rA 是写回目标
    case I_PUSHQ: a = cpu->rA; b = RSP; break;
    case I_CALL: b = RSP; break;
    case I_POPQ: case I_RET: a = b = RSP; break; // 留下旧栈顶供访存
    }
    cpu->valA = (a == RNONE) ? 0 : cpu->reg[a];
    cpu->valB = (b == RNONE) ? 0 : cpu->reg[b];
}

// 03 执行。valE 可能是数据、有效地址或新栈顶。只有 OPq 更新条件码。
void execute(CPU *cpu)
{
    uint64_t a = cpu->valA, b = cpu->valB;
    cpu->valE = 0;
    cpu->cnd = 0;
    switch (cpu->icode) {
    case I_RRMOVQ: case I_JMP:
        cpu->cnd = check_cond(cpu, cpu->ifun);
        if (cpu->icode == I_RRMOVQ) cpu->valE = a;
        break;
    case I_IRMOVQ: cpu->valE = cpu->valC; break;
    case I_RMMOVQ: case I_MRMOVQ: cpu->valE = b + cpu->valC; break;
    case I_PUSHQ: case I_CALL: cpu->valE = b - 8; break;
    case I_POPQ: case I_RET: cpu->valE = b + 8; break;
    case I_ALU: {
        // uint64_t 只保留低 64 位。subq rA,rB 的顺序为 B 减 A。
        switch (cpu->ifun) {
        case 0: cpu->valE = b + a; break;
        case 1: cpu->valE = b - a; break;
        case 2: cpu->valE = b & a; break;
        case 3: cpu->valE = b ^ a; break;
        }
        int sa = (int)(a >> 63), sb = (int)(b >> 63);
        cpu->zf = (cpu->valE == 0);
        cpu->sf = (int)(cpu->valE >> 63);
        // 加法同号或减法异号时，结果若与 B 异号就溢出。逻辑运算清 OF。
        cpu->of = (cpu->sf != sb) &&
            ((cpu->ifun == 0 && sa == sb) || (cpu->ifun == 1 && sa != sb));
        break;
    }
    }
}

// 04 访存。压栈写新栈顶，弹栈读旧栈顶。call 存的内容是顺序地址。
void memory_stage(CPU *cpu)
{
    cpu->valM = 0;
    switch (cpu->icode) {
    case I_RMMOVQ: case I_PUSHQ: write_mem(cpu, cpu->valE, 8, cpu->valA); break;
    case I_CALL: write_mem(cpu, cpu->valE, 8, cpu->valP); break;
    case I_MRMOVQ: cpu->valM = read_mem(cpu, cpu->valE, 8); break;
    case I_POPQ: case I_RET: cpu->valM = read_mem(cpu, cpu->valA, 8); break;
    }
}

// 05 写回。两个目的地分别对应 ALU 和内存，RNONE 代表这一条路径不写。
void write_back(CPU *cpu)
{
    int dstE = RNONE, dstM = RNONE;
    switch (cpu->icode) {
    case I_RRMOVQ: if (cpu->cnd) dstE = cpu->rB; break;
    case I_IRMOVQ: case I_ALU: dstE = cpu->rB; break;
    case I_MRMOVQ: dstM = cpu->rA; break;
    case I_POPQ: dstE = RSP; dstM = cpu->rA; break;
    case I_PUSHQ: case I_CALL: case I_RET: dstE = RSP; break;
    }
    if (dstE != RNONE) cpu->reg[dstE] = cpu->valE;
    if (dstM != RNONE) cpu->reg[dstM] = cpu->valM; // popq %rsp 时弹出的值优先
}

// 06 更新 PC。取指和访存均成功时，主循环才调用这里。
void update_pc(CPU *cpu)
{
    if (cpu->icode == I_RET) cpu->pc = cpu->valM;
    else if (cpu->icode == I_CALL || (cpu->icode == I_JMP && cpu->cnd))
        cpu->pc = cpu->valC;
    else cpu->pc = cpu->valP;
}
