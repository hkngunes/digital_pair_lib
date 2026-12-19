/* Minimal setjmp/longjmp for the fault guard: r4-r11, sp, lr, d8-d15 (26 words). */
  .syntax unified
  .thumb
  .text
  .global dt_setjmp
  .thumb_func
dt_setjmp:
  mov ip, sp
  stmia r0!, {r4-r11, ip, lr}
  vstmia r0!, {d8-d15}
  movs r0, #0
  bx lr

  .global dt_longjmp
  .thumb_func
dt_longjmp:
  ldmia r0!, {r4-r11, ip, lr}
  vldmia r0!, {d8-d15}
  mov sp, ip
  movs r0, r1
  it eq
  moveq r0, #1
  bx lr
