# Cortex-M4F çekirdek modeli (`cortex_m4f`)

TM4C123GH6PM (EK-TM4C123GXL LaunchPad) için, gerçek karta yüklenen binary'yi değiştirmeden çalıştıran komut seviyesi Cortex-M4F simülatörü.

**İçerik:** ARMv7E-M Thumb/Thumb-2 + DSP komutlarının tamamı, FPv4-SP tek hassasiyetli FPU (yuvarlama kipleri, FZ/DN/AHP, bayraklar), NVIC (139 kesme, 3 öncelik biti, PRIGROUP), SysTick, MPU (8 bölge), SCB/hata register'ları, istisna giriş/dönüşü, tembel FP yığınlama, bit-band, LDREX/STREX, WFI/WFE, semihosting (isteğe bağlı).

## Klasör
| Yol | Ne |
|---|---|
| `include/dt/cpu/cortex_m4f/core.hpp` | SystemC'siz çekirdek (`Core`, `MemoryPort`, `Config`) |
| `include/dt/cpu/cortex_m4f/cortex_m4f_sc.hpp` | SystemC/TLM-2.0 bileşeni (`CortexM4F`) |
| `src/` | çözücü ve yürütücü (`thumb16/32.cpp`), `exceptions.cpp`, `scs.cpp` (NVIC/SCB/SysTick/MPU), `fpu.cpp` |
| `manifest.yaml` | parametreler, portlar, örnek (şema: `library/common/manifest.schema.json`) |
| `tests/` | birim testleri, referans çıktılı (golden) programlar, QEMU fark testi |
| `tools/m4f_run.cpp` | ELF'i düz bellekte çalıştıran komut satırı aracı |
| `DOGRULAMA_NOTLARI.md` | kaynaklar, ne doğrulandı, varsayımlar A-1..A-15 |

## Derleme ve test
```bash
sudo apt install libsystemc-dev cmake g++          # SystemC 2.3.4
cmake -S . -B build && cmake --build build -j
ctest --test-dir build                              # çekirdek + SystemC testleri (QEMU gerekmez)
```
Fark testi (isteğe bağlı, `gcc-arm-none-eabi` ve `qemu-system-arm` gerekir):
```bash
python3 tests/difftest/difftest.py --runner build/m4f_run --count 500 --seed 9
```

## Karta bağlama (SystemC)
```cpp
dt::cpu::cortex_m4f::Params p;            // varsayılanlar TM4C123 için
dt::cpu::cortex_m4f::CortexM4F mcu("mcu", p);
mcu.bus.bind(router.target);              // library/common BusRouter
mcu.clk_hz.bind(sysclk_hz);               // sysctl bileşeninden (Hz)
mcu.irq[5].bind(uart0_irq);               // TM4C Tablo 2-9: UART0 = kesme 5
```
Çekirdek 0xE0000000-0xE00FFFFF (PPB) ve bit-band alanlarını kendisi işler; geri kalan her erişim `bus` soketinden gider. Flash/RAM ve çevre birimleri diğer bileşenlerdir.

## Hız
DMI açıkken ana bilgisayarda yaklaşık 50-100 milyon komut/saniye (gerçek 80 MHz kartın ~1 katı civarı).

## Kart entegrasyonu eklemesi (2026-12-18)

`sync_on_periph_write` (varsayılan açık): 0x40000000-0x5FFFFFFF bölgesine her yazmadan sonra
çekirdek o komutun sonunda durur ve SystemC ile eşitlenir. Böylece kesmeyi temizleyen yazmanın
etkisi (çevre biriminin IRQ hattının düşmesi) istisna dönüşünden önce görülür. Olmadan, işleyici
bir olay için iki kez çalışıyordu (EK-TM4C123GXL ikizinde timer, GPIO, PWM). Testi:
`tests/test_periph_sync.cpp` (5 kesme: eşitlemeyle 5, eşitlemesiz 15 işleyici çalışması).
Hız etkisi: çevre birimine yazmanın sık olduğu kodda birkaç kat yavaşlama olabilir; test yazılımı
3.4 s simülasyonu ~6 s'de bitiriyor.

## Debugger eklemesi (2026-12-19)

`core.hpp` "debugger": `debug_halt`, `debug_continue`, `debug_step(n)`, `debug_step_range(lo, hi, over)`,
`debug_set_breakpoint` (16), `debug_halted/reason/halt_count`. Durum reset'ten etkilenmez (reset öncesi istenen
durdurma reset vektöründe durur). Kullanılmıyorken `run()` eski döngüsünü koşar; sarmalayıcının durma işi ayrı
bir fonksiyonda (`debug_stop`), test yazılımında hız farkı ölçüm gürültüsü içinde. Sarmalayıcı durunca
`debug_hold_hook`'u çağırır (canlı izleme tüm simülasyonu orada bekletir; `library/monitor/README.md` "Debug").
Test: `test_core` `debugger_halt_step_breakpoint_range`.

## F28388D CM eklemesi (2026-12-21)

F28388D'nin CM çekirdeği bu modeli `fpu = false`, `num_irq = 64` ile kullanır (`library/soc/f28388d/cm`).
FPU'suz çekirdekte FP komutu artık UsageFault **NOCP** verir (önce UNDEFINSTR'di; ARMv7-M'de uygulanmamış
yardımcı işlemci NOCP'dir); FPU'lu TM4C davranışı aynı. `m4f_run --no-fpu --num-irq N` ve
`difftest.py --cm` bu ayarı QEMU'ya karşı dener (yalnız tamsayı/DSP komutları).

## Lisans
Apache-2.0. QEMU yalnızca test kâhini olarak kullanılır, koda bağlı değildir.
