# TM4C123 GPTM modeli (timer0..5, wtimer0..5)

EK-TM4C123GXL LaunchPad'deki TM4C123GH6PM'in genel amaçlı zamanlayıcıları. Gerçek kart için
derlenmiş, TivaWare `TimerConfigure/TimerLoadSet/TimerEnable` kullanan ya da registerlara doğrudan
yazan yazılım değişmeden çalışacak şekilde register düzeyinde modellendi.

**Kapsam:** 16/32-bit ve 32/64-bit geniş bloklar; birleşik (32/64-bit), RTC ve bölünmüş (16+8 /
32+16 bit) yapılandırmalar; tek atış, periyodik (yukarı/aşağı), eşleşme kesmesi, anlık görüntü, tetik
bekleme ve papatya zinciri; kenar sayma, kenar zamanı yakalama, PWM (TnPWML, TnPLO, TnPWMIE,
TnMRSU, TnILD); NVIC'e A/B kesmeleri, ADC tetiği, µDMA isteği, GPTMSYNC ile bloklar arası eşitleme;
saat kapısı, reset ve hata ayıklayıcı durdurması (TnSTALL, RTCEN).

**Zamanlama:** sayım sistem saatine göre çevrim hassasiyetinde. Saat `sysclk_hz` portundan (sysctl)
gelir; değişim anında uygulanır, PLL kilitlenince periyot kendiliğinden kısalır. Model olay
güdümlüdür: her çevrimde değil, yalnız bir sonraki zaman aşımı/eşleşme/PWM kenarı anında uyanır.

## Dosyalar
| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/timer/gptm_regs.hpp` | Ofsetler, bitler, 12 bloğun adres/IRQ tablosu |
| `include/.../gptm_core.hpp`, `src/gptm_core.cpp` | SystemC'siz davranış modeli (`Core`) |
| `include/.../gptm_sc.hpp`, `src/gptm_sc.cpp` | SystemC/TLM-2.0 bileşeni (`Gptm`) |
| `manifest.yaml` | Parametreler, portlar, registerlar (şemaya göre doğrulandı) |
| `example_board.yaml` | LaunchPad bağlantı örneği |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar ve varsayımlar T-1..T-14 |
| `tests/` | Çekirdek testleri, SystemC senaryosu, sysctl + watchdog entegrasyonu |

## Derleme ve test
```sh
sudo apt install libsystemc-dev          # SystemC 2.3.4
cmake -S library/soc/tm4c123/timer -B build && cmake --build build && (cd build && ctest)
```
Sonuç (2026-12-18): 17 çekirdek testi, SystemC senaryosu ve sysctl entegrasyon testi geçiyor.

## Kullanım
```cpp
dt::soc::tm4c123::timer::Params p; p.index = 0;           // timer0
dt::soc::tm4c123::timer::Gptm timer0("timer0", p);
router.map(0x40030000, 0x1000, timer0.bus, "timer0");
timer0.sysclk_hz.bind(sysclk);  timer0.irq_a.bind(nvic_irq19);
timer0.clk_en.bind(rcgc_timer0); timer0.reset.bind(sr_timer0);
timer1.sync_in.bind(sync_bus);  timer0.sync_out.bind(sync_bus);
```
PWM ve yakalama pinleri GPIO modeline bağlanır: `ccp_out_a` → `gpio.bind_alt(pin, 7, ...)`,
GPIO `din[pin]` → `ccp_in_a`.

## Açık konular
- TI veri sayfası PDF'i yüklenirse T-1..T-14 doğrulanmalı (özellikle ön bölücü biçimi, RTC başlangıcı, kenar sayma yukarı).
- Ortak katmanda değişiklik gerekmedi (`PROPOSALS_timer.md` yok).
