# TM4C123 watchdog modeli (WDT0, WDT1)

TM4C123GH6PM'in iki watchdog zamanlayıcısı: WDT0 sistem saatinde, WDT1 PIOSC'de (16 MHz).
Kesme (NVIC 18) veya NMI, ikinci zaman aşımında sistem reset isteği, WDTLOCK kilidi, yapışkan
INTEN, hata ayıklayıcıda STALL ve WDT1'in WRC yazma senkron bayrağı modellendi. Reset isteği
sysctl'in `wdt0_reset` / `wdt1_reset` girişine gider; sysctl RESC'de nedeni kaydeder ve
her şeyi sıfırlar.

## Dosyalar
| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/watchdog/wdt_core.hpp`, `src/wdt_core.cpp` | SystemC'siz davranış modeli |
| `include/.../wdt_sc.hpp`, `src/wdt_sc.cpp` | SystemC/TLM bileşeni `Watchdog` ve `IrqOr2` (WDT0 + WDT1 → NVIC 18) |
| `manifest.yaml` | Şemaya göre doğrulandı |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar ve varsayımlar W-1..W-9 |
| `tests/` | Çekirdek testleri ve SystemC senaryosu |

## Derleme ve test
```sh
cmake -S library/soc/tm4c123/watchdog -B build && cmake --build build && (cd build && ctest)
```
Sonuç (2026-12-18): 8 çekirdek testi ve SystemC senaryosu geçiyor. sysctl ile birlikte reset yolu
`../timer/tests/test_board_sysctl.cpp` içinde test edildi.

## Dikkat
Kilitli watchdog'a ICR dahil hiçbir yazma etki etmez (W-8). Besleyen kod önce `WatchdogUnlock`
çağırmalı; aksi hâlde model, gerçek kart gibi, reset üretir.
