# sCPU 异常/中断自检程序（RV32I，手写汇编）
# 验证：mtvec / mepc / mcause / mstatus / mie / mret / ECALL / EBREAK / 定时器中断
# 通过：DMEM[0] = 0xdeadbeef；失败：0x0bad0bad

_start:
    addi t0, zero, handler      # mtvec = handler（handler < 2KB，addi 直接可用）
    csrw mtvec, t0

    addi a0, zero, 0
    addi a1, zero, 0

    ecall                        # 异常 1：ECALL -> mcause=11
    ebreak                       # 异常 2：EBREAK -> mcause=3

    addi t1, zero, 1
    bne  a0, t1, fail
    bne  a1, t1, fail

    # mtimecmp = 200
    lui  t0, 0x20002             # 0x20002000
    addi t1, zero, 200
    sw   t1, 8(t0)
    sw   zero, 12(t0)
    addi s0, t1, 0               # s0 = 下一次的比较值

    addi t1, zero, 0x80          # mie.MTIE
    csrw mie, t1
    addi t1, zero, 0x8           # mstatus.MIE
    csrw mstatus, t1

    addi t0, zero, 2000          # 主循环：等若干次定时器中断
loop:
    addi t0, t0, -1
    bne  t0, zero, loop

    csrw mstatus, zero           # 关中断
    lui  t0, 0x10000             # DMEM 基址
    lw   t1, 4(t0)               # DMEM[1] = 中断次数
    beq  t1, zero, fail

    lui  t2, 0xdeadc             # 0xdeadbeef
    addi t2, t2, -273
    sw   t2, 0(t0)
    jal  zero, done

fail:
    lui  t0, 0x10000
    lui  t2, 0x0bad1             # 0x0bad0bad
    addi t2, t2, -1107
    sw   t2, 0(t0)
done:
    jal  zero, done

# ------------------------------------------------------------------
# trap handler
# ------------------------------------------------------------------
handler:
    csrr t1, mcause
    addi t2, zero, 11
    beq  t1, t2, do_ecall
    addi t2, zero, 3
    beq  t1, t2, do_ebreak

    lui  t2, 0x80000             # 0x80000007 = 定时器中断
    addi t2, t2, 7
    beq  t1, t2, do_timer
    jal  zero, fail              # 未知 trap -> 失败

do_ecall:
    addi a0, zero, 1
    jal  zero, ret_exc

do_ebreak:
    addi a1, zero, 1
    jal  zero, ret_exc

do_timer:
    lui  t3, 0x10000
    lw   t4, 4(t3)
    addi t4, t4, 1
    sw   t4, 4(t3)
    lui  t3, 0x20002
    sw   s0, 8(t3)
    sw   zero, 12(t3)
    addi s0, s0, 200
    mret

ret_exc:
    csrr t4, mepc
    addi t4, t4, 4
    csrw mepc, t4
    mret
