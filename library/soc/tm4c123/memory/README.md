# TM4C123GH6PM bellek ve flash yükleme modeli

EK-TM4C123GXL kartındaki TM4C123GH6PM'in bellek alt sistemi. Gerçek karta yüklenen
binary hiç değiştirilmeden çalışsın diye yazıldı.

## İçindekiler
| Parça | Ne yapar |
|---|---|
| Flash (256 KB) + denetleyici | FMA/FMD/FMC ile sözcük yazma, 1 KB silme, toplu silme, FMC2 ile 32 sözcük tampon yazma, FMPRE/FMPPE koruması, COMT ile kalıcı register'lar, WRKEY (0xA442 / 0x71D5), kesme (FCRIS/FCIM/FCMISC) |
| SRAM (32 KB) | DMI destekli düz bellek |
| EEPROM (2 KB) | 32 blok × 16 sözcük, EERDWR/EERDWRINC, WORKING süresi, parola/koruma, gizleme, toplu silme, ortak flash kesmesi |
| ROM (0x01000000) | `trap` (varsayılan): ROM_APITABLE taklidi, her ROM_ fonksiyonu BKPT tuzağı + `rom_api_call` olayı; `image`: kendi kartınızın ROM dökümü; `none` |
| Bit-banding | 0x22000000 (SRAM) ve 0x42000000 (çevre birimleri) takma adları |
| Yükleyici | flash klasöründen ELF (.out/.elf/.axf), Intel HEX, S-record, TI-TXT, .bin; biçim içerikten tanınır; ELF sembolleri gözlem için saklanır |
| Kalıcılık | flash ve EEPROM `<flash_dir>/.dt_state/` altında; firmware'in çalışırken yazdığı her şey sonraki açılışta yerinde |

## Açılışta ne olur
1. `flash_dir` içinde firmware aranır (tek dosya, birden çoksa ELF tercih edilir,
   aynı türden birden çok dosya varsa `flash_file` istenir).
2. Dosya aynıysa kayıtlı flash kullanılır; değiştiyse dokunduğu 1 KB bloklar silinip
   yazılır (`reprogram: all` tüm flash'ı siler). EEPROM'a dokunulmaz.
3. ROM boot dizisi: flash 0x4'teki sözcük 0xFFFFFFFF ise ya da BOOTCFG boot pini
   etkinse ROM boot loader seçilir (trap modunda taklit edilmez, `boot` olayı hata
   seviyesinde söyler); değilse CPU vektör tablosunu flash'tan okur.

## Kullanım (SystemC)
```cpp
#include "dt/soc/tm4c123/memory/tm4c123_memory_sc.hpp"
using namespace dt::soc::tm4c123::memory;
MemoryParams p;
p.flash_dir.dir = "boards/ek_tm4c123gxl/flash";
Tm4c123Memory mem("mem", p);
bus.map(0x00000000, 0x40000,   mem.flash,          "flash");
bus.map(0x01000000, 0x100000,  mem.rom,            "rom");
bus.map(0x20000000, 0x8000,    mem.sram,           "sram");
bus.map(0x22000000, 0x2000000, mem.bitband_sram,   "bb_sram");
bus.map(0x42000000, 0x2000000, mem.bitband_periph, "bb_periph");
bus.map(0x400AF000, 0x1000,    mem.eeprom,         "eeprom");
bus.map(0x400FD000, 0x1000,    mem.flash_ctrl,     "flash_ctrl");
mem.bitband_bus.bind(bus.target);
mem.flash_irq.bind(nvic_irq[29]);
mem.eeprom_clk_en.bind(sysctl_eeprom_clk_en0);
```
BOOTCFG, USER_REG, FMPRE/FMPPE ve RMCTL System Control penceresindedir (0x400FE000);
sysctl modelinin `nv_forward` soketi bu ofsetleri `mem.sysctl_nv`'ye iletir:
`sysctl.nv_forward.bind(mem.sysctl_nv);` (`library/common/PROPOSALS_memory.md` P-1).

## Derleme ve test
```sh
sudo apt install libsystemc-dev          # SystemC 2.3.4
cmake -S . -B build && cmake --build build -j && ctest --test-dir build
build/tm4c123_imginfo firmware.out       # dosyada yükleyicinin ne gördüğünü gösterir
```
Testler: `tests/test_core.cpp` (21 test: flash, EEPROM, ROM, bit-band, yükleyici,
kalıcılık), `tests/test_sc.cpp` (bus üzerinden CPU gibi senaryo). Test firmware'i
`tests/firmware/` içinde; `sh tests/firmware/build.sh` arm-none-eabi-gcc ile yeniden üretir.

## Doğrulanmayanlar
Veri sayfası PDF'i bu oturumda okunamadı. Register adresleri ve bitleri TI başlık
dosyalarından doğrulandı; davranış ayrıntıları (COMT kodları, süreler, EEPROM parola
kuralları, ROM boot dizisi) `VERI_SAYFASI_NOTLARI.md` içinde A-1..A-27 olarak işaretli.
