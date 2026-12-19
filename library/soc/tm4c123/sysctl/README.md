# tm4c123_sysctl: TM4C123GH6PM sistem kontrol ve saat modeli

EK-TM4C123GXL LaunchPad'deki TM4C123GH6PM'in System Control bloğu (0x400FE000). Gerçek kart için
derlenmiş ikili dosyanın saat ve çevre birimi açma kodu değiştirilmeden çalışır: PLL kilidi,
MOSC açılışı ve PRx hazır bitleri simülasyon zamanıyla gelir, yoklama döngüleri biter.

## Ne var

| Parça | Dosya |
|---|---|
| Register haritası ve alanlar | `include/dt/soc/tm4c123/sysctl/sysctl_regs.hpp` |
| SystemC'siz çekirdek (`Core`) | `sysctl_core.hpp`, `src/sysctl_core.cpp` |
| SystemC/TLM bileşeni (`Sysctl`) | `sysctl_sc.hpp`, `src/sysctl_sc.cpp` |
| Manifest | `manifest.yaml` (şemaya göre geçerli) |
| Örnek kart parçası | `example_board.yaml` |
| Kaynaklar, varsayımlar (A-1..A-15) | `VERI_SAYFASI_NOTLARI.md` |
| Testler | `tests/test_core.cpp`, `tests/test_sc.cpp`, `tests/firmware_sequences.hpp` |

## Modellenenler

- **Osilatörler:** MOSC (kart kristali, varsayılan 16 MHz), PIOSC 16 MHz, PIOSC/4, LFIOSC 30 kHz, 32.768 kHz.
- **PLL:** 400 MHz VCO, PLLFREQ0/1 XTAL'dan hesaplanır, kilit süresi sonra PLLSTAT.LOCK ve RIS.PLLLRIS.
- **Sistem saati:** RCC/RCC2 (USERCC2, DIV400, SYSDIV2LSB, BYPASS, USESYSDIV), PWM bölücü, uyku ve derin uyku saati.
- **Saat kapıları:** RCGC/SCGC/DCGC ve eski RCGC0-2, ACG ile uyku kapıları, her çevre birimi için `clk_en` çıkışı.
- **Hazır ve reset:** PRx (gecikmeli), SRx yazılım reseti, her çevre birimi için `rst` çıkışı.
- **Reset:** RESC nedenleri (POR, EXT, SW, WDT0/1, MOSCFAIL), `sys_reset` çıkışı, RST pini, CPU'nun SYSRESETREQ darbesi.
- **Kesme:** RIS/IMC/MISC, `irq` çıkışı.
- **Gözlem:** `clock_change`, `pll_lock`, `system_reset`, `periph_ready`, `config_warning` ve diğer olaylar (`manifest.yaml` → `events`).

## Diğer bileşenler sistem saatini nasıl alır

Ortak katman kuralı C1: `sysclk_hz` bir `sc_signal<double>`'dır. UART, zamanlayıcı ve CPU bu sinyali
okur, `value_changed_event()` ile yeni frekansa geçer. Çevre biriminin saat kapısı `<sınıf>_clk_en[i]`,
reseti `<sınıf>_rst[i]` (ör. `gpio_clk_en[5]` = port F). C++ içinden `core().add_clock_listener(fn)`.

## Flash kalıcı register'ları (nv_forward)

RMCTL (0x0F0), BOOTCFG (0x1D0), USER_REG0..3 (0x1E0..0x1EC), FMPRE0..3 (0x200..0x20C) ve
FMPPE0..3 (0x400..0x40C) bu pencerededir ama değerlerini flash denetleyicisi saklar. `nv_forward`
initiator soketi bağlıysa bu ofsetlere erişim, ofset değişmeden bellek modelinin `sysctl_nv`
soketine gider (`library/soc/tm4c123/memory`). Bağlı değilse önceki gibi adres hatası verir.
EEPROM için `eeprom_clk_en[0]` ve `eeprom_rst[0]` bellek modelinin `eeprom_clk_en` ve
`eeprom_reset` girişlerine bağlanır. Bu ekleme bellek iş parçacığından (2026-12-18), testi
`tests/test_nv_forward.cpp`.

## Derleme ve test

```bash
sudo apt install libsystemc-dev   # SystemC 2.3.4
cmake -S . -B build && cmake --build build -j && (cd build && ctest)
```

Testler TivaWare `SysCtlClockSet/SysCtlClockGet` ve Valvano `PLL_Init` register dizilerini aynen
çalıştırır: 80, 50, 40, 16 ve 4 MHz yapılandırmaları, GPIOF açma ve PRGPIO yoklama, yazılım,
watchdog ve RST pini resetleri, MOSC hatası, uyku kapıları. Durum: 16 çekirdek testi ve SystemC
senaryosu geçiyor.

## Doğrulanmamış olanlar

TI veri sayfası PDF'i bu ortamdan indirilemedi. Register yapısı TI'ın SVD dosyası ve TivaWare ile
doğrulandı; reset değerleri, PLL kilit süresi, MOSC açılış süresi ve DID/DC değerleri doğrulanmadı.
Kartınızdan okunacak adresler `VERI_SAYFASI_NOTLARI.md` içindeki tabloda.

Dikkat: varsayılan DC1 ile TivaWare `SysCtlClockGet()` 80 MHz'de 66666666 döndürür (A-7).

## Kart entegrasyonu eklemeleri (2026-12-18)

- `adc_clk_hz` (saat çıkışı): ADCCC.CS = 0 saati; PLL çalışıp kilitliyse VCO / 25 = 16 MHz, değilse sistem saati. `adc.cs0_clk_hz`'ye.
- `usbpll_hz` (saat çıkışı): USB PLL kilitliyse 60 MHz, değilse 0. `usb0.usbclk_hz`'ye.
- `por` (reset girişi): true iken sistem resette, bırakılınca RESC = POR (hibernation `sys_por`).
- Zamanlayıcı son tarihi 1 ps'den yakınsa artık sıfıra yuvarlanmıyor (`dt::common::time_until`); yazılım resetinden sonra model aynı anda sonsuz döngüye giriyordu.
- Testi: `tests/test_board_ports.cpp`.
