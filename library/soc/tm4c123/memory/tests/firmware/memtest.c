/* Test fixture for the TM4C123 memory model loader and for the CPU model later.
 * Runs unchanged on an EK-TM4C123GXL: programs one flash word, writes one EEPROM
 * word, then spins. Register addresses: TivaWare hw_flash.h / hw_eeprom.h. */
#include <stdint.h>
#define REG(a) (*(volatile uint32_t *)(a))
#define FLASH_FMA REG(0x400FD000)
#define FLASH_FMD REG(0x400FD004)
#define FLASH_FMC REG(0x400FD008)
#define FLASH_FCRIS REG(0x400FD00C)
#define FLASH_BOOTCFG REG(0x400FE1D0)
#define SYSCTL_RCGCEEPROM REG(0x400FE658)
#define EE_EEBLOCK REG(0x400AF004)
#define EE_EEOFFSET REG(0x400AF008)
#define EE_EERDWR REG(0x400AF010)
#define EE_EEDONE REG(0x400AF018)

extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
volatile uint32_t g_marker = 0xC0FFEE01u;   /* .data, initialiser in flash */
volatile uint32_t g_result;                 /* .bss */
const uint32_t g_table[4] = {1, 2, 3, 4};   /* .rodata */

int flash_write_word(uint32_t addr, uint32_t data) {
  uint32_t key = (FLASH_BOOTCFG & 0x10) ? 0xA4420000u : 0x71D50000u;
  FLASH_FMD = data;
  FLASH_FMA = addr;
  FLASH_FMC = key | 1u;
  while (FLASH_FMC & 1u) {}
  return (FLASH_FCRIS & 0x2400u) ? -1 : 0;
}

void eeprom_write_word(uint32_t block, uint32_t offset, uint32_t data) {
  SYSCTL_RCGCEEPROM = 1;
  while (EE_EEDONE & 1u) {}
  EE_EEBLOCK = block;
  EE_EEOFFSET = offset;
  EE_EERDWR = data;
  while (EE_EEDONE & 1u) {}
}

int main(void) {
  g_result = (uint32_t)flash_write_word(0x0003FC00u, g_marker + g_table[3]);
  eeprom_write_word(1, 2, 0xA5A5A5A5u);
  for (;;) {}
}

void reset_handler(void) {
  uint32_t *s = &_sidata, *d = &_sdata;
  while (d < &_edata) *d++ = *s++;
  for (d = &_sbss; d < &_ebss;) *d++ = 0;
  main();
}
void default_handler(void) { for (;;) {} }

__attribute__((section(".vectors"), used))
void (*const vectors[16 + 139])(void) = {
  (void (*)(void))&_estack, reset_handler,
  [2 ... 16 + 138] = default_handler,
};
