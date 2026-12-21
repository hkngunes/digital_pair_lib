/* SPDX-License-Identifier: Apache-2.0
   CM test program for the F28388D emulator (plan step M4), built with arm-none-eabi-gcc and
   C2000Ware's driverlib_cm sources (ipc.c, uart.c, interrupt.c) unchanged.

   Follows driverlib/f2838x/examples/c28x_cm/ipc/ipc_ex1_basic_cm.c, plus:
   - UART0 at 115200 baud from CMCLK 125 MHz (UART_CLK_FREQ): start text, results, echo of every
     received character (RX / RX time-out interrupt, as uart_ex1_echoback.c)
   - SysTick every 1 ms from the core clock (counts in res.ticks)
   - a command in the other direction: CM -> CPU1 on IPC flag 1 with 4 words in the CM->CPU1
     message RAM (address correction on both sides), CPU1's reply 0x7777 expected. */
#include <stdbool.h>
#include <stdint.h>

#include "inc/hw_memmap.h"
#include "inc/hw_ints.h"
#include "inc/hw_nvic.h"
#include "inc/hw_types.h"
#include "interrupt.h"
#include "ipc.h"
#include "sysctl.h"
#include "uart.h"

#define CM_CLK_FREQ        125000000U
#define IPC_CMD_READ_MEM   0x1001
#define IPC_CMD_CM_DATA    0x3001
#define TEST_PASS          0x5555
#define TEST_FAIL          0xAAAA
#define CPU1_PASS          0x7777

/* vectorTableFlash: startup_cm_gcc.c (declared in driverlib_cm interrupt.h) */

struct results {
  uint32_t magic;        /* 0xC0DE when main finished */
  uint32_t command, addr, data, status, isr0_count;   /* from CPU1 (IPC_ISR0) */
  uint32_t send_ok, cpu1_resp;                        /* CM -> CPU1 command */
  uint32_t ticks;                                     /* SysTick, 1 ms */
  uint32_t echo_count;                                /* characters echoed */
  uint32_t vtor;
};
__attribute__((section(".results"))) volatile struct results res;
__attribute__((section("MSGRAM_CM_TO_CPU1"))) uint32_t cmData[4];

static void puts_uart(const char* s) {
  while (*s) UART_writeChar(UART0_BASE, (uint8_t)*s++);
}

static void put_hex(uint32_t v) {
  char b[9];
  for (int i = 7; i >= 0; --i) { uint32_t d = v & 15; b[i] = (char)(d < 10 ? '0' + d : 'A' + d - 10); v >>= 4; }
  b[8] = 0;
  puts_uart(b);
}

void IPC_ISR0(void) {
  uint32_t command, addr, data;
  bool status = false;
  IPC_readCommand(IPC_CM_L_CPU1_R, IPC_FLAG0, IPC_ADDR_CORRECTION_ENABLE, &command, &addr, &data);
  res.command = command;
  res.addr = addr;
  res.data = data;
  if (command == IPC_CMD_READ_MEM) {
    status = true;
    for (uint32_t i = 0; i < data; i++)
      if (*((uint32_t*)addr + i) != i) status = false;
  }
  res.status = status ? TEST_PASS : TEST_FAIL;
  IPC_sendResponse(IPC_CM_L_CPU1_R, res.status);
  IPC_ackFlagRtoL(IPC_CM_L_CPU1_R, IPC_FLAG0);
  res.isr0_count++;
}

void UART_ISR(void) {
  uint32_t st = UART_getInterruptStatus(UART0_BASE, UART_RAW_INT);
  UART_clearInterruptStatus(UART0_BASE, st);
  while (UART_isDataAvailable(UART0_BASE)) {
    UART_writeCharNonBlocking(UART0_BASE, UART_readCharNonBlocking(UART0_BASE));
    res.echo_count++;
  }
}

void SysTick_ISR(void) { res.ticks++; }

int main(void) {
  for (unsigned i = 0; i < sizeof(res) / 4; ++i) ((volatile uint32_t*)&res)[i] = 0;
  /* CM_init (C2000Ware cm.c): watchdog off, flash vector table */
  SysCtl_disableWatchdog();
  Interrupt_setVectorTableOffset((uint32_t)vectorTableFlash);
  res.vtor = HWREG(NVIC_BASE + NVIC_O_VTOR);

  UART_setConfig(UART0_BASE, CM_CLK_FREQ, 115200, UART_CONFIG_WLEN_8 | UART_CONFIG_STOP_ONE | UART_CONFIG_PAR_NONE);
  UART_enableFIFO(UART0_BASE);
  puts_uart("CM: hazir\r\n");

  IPC_clearFlagLtoR(IPC_CM_L_CPU1_R, IPC_FLAG_ALL);
  IPC_registerInterrupt(IPC_CM_L_CPU1_R, IPC_INT0, IPC_ISR0);
  UART_registerInterrupt(INT_UART0, UART_ISR);
  UART_setFIFOLevel(UART0_BASE, UART_FIFO_TX1_8, UART_FIFO_RX1_8);
  UART_clearInterruptStatus(UART0_BASE, UART_INT_RX | UART_INT_RT);
  UART_enableInterrupt(UART0_BASE, UART_INT_RX | UART_INT_RT);

  Interrupt_registerHandler(FAULT_SYSTICK, SysTick_ISR);
  HWREG(NVIC_BASE + NVIC_O_SYST_RVR) = CM_CLK_FREQ / 1000U - 1U;
  HWREG(NVIC_BASE + NVIC_O_SYST_CVR) = 0;
  HWREG(NVIC_BASE + NVIC_O_SYST_CSR) = NVIC_SYST_CSR_CLKSOURCE | NVIC_SYST_CSR_TICKINT | NVIC_SYST_CSR_ENABLE;

  IPC_sync(IPC_CM_L_CPU1_R, IPC_FLAG31);

  while (res.isr0_count == 0) {}
  puts_uart(res.status == TEST_PASS ? "CM: CPU1 komutu dogru\r\n" : "CM: CPU1 komutu hatali\r\n");

  for (uint32_t i = 0; i < 4; ++i) cmData[i] = 0x100 + i;
  res.send_ok = IPC_sendCommand(IPC_CM_L_CPU1_R, IPC_FLAG1, IPC_ADDR_CORRECTION_ENABLE, IPC_CMD_CM_DATA,
                                (uint32_t)cmData, 4);
  IPC_waitForAck(IPC_CM_L_CPU1_R, IPC_FLAG1);
  res.cpu1_resp = IPC_getResponse(IPC_CM_L_CPU1_R);
  puts_uart("CM: CPU1 yaniti ");
  put_hex(res.cpu1_resp);
  puts_uart(res.cpu1_resp == CPU1_PASS ? " dogru\r\n" : " hatali\r\n");
  res.magic = 0xC0DE;
  for (;;) __asm volatile("wfi");
}
