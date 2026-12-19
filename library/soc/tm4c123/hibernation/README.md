# TM4C123 hibernation modeli

TM4C123GH6PM'in pille beslenen hibernation modülü: RTC (saniye + alt saniye, RTCLD ile yükleme,
RTCM0 + RTCSSM eşleşmesi, 64 saniyede bir trim), 16 sözcük pille korunan bellek, 32.768 kHz
osilatör (CLK32EN), yazma tamamlanma zamanlaması (HIBCTL.WRC, RIS.WC), hibernate isteği (HIBREQ),
WAKE pini / RTC / düşük pil ile uyanma, VDD3ON ve pil denetimi (BATCHK).

Güç durumu modellenir: HIBREQ yazımı tamamlanınca `vdd_on` düşer ve `sys_por` çipin geri kalanını
resette tutar. Uyanınca `sys_por` kısa bir süre sonra bırakılır, yazılım baştan başlar ve uyanma
nedenini `HIBRIS`'ten okur; RTC, registerlar ve HIBDATA korunur. Sistem reseti bu durumu silmez,
yalnız `power_on_vbat()` (pil takıldı) siler.

## Dosyalar
| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/hibernation/hib_core.hpp`, `src/hib_core.cpp` | SystemC'siz davranış modeli |
| `include/.../hib_sc.hpp`, `src/hib_sc.cpp` | SystemC/TLM bileşeni `Hibernation` |
| `manifest.yaml` | Şemaya göre doğrulandı |
| `example_board.yaml` | LaunchPad bağlantıları (WAKE = SW2 teli) |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar ve varsayımlar H-1..H-11 |
| `tests/` | Çekirdek testleri ve SystemC senaryosu |

## Derleme ve test
```sh
cmake -S library/soc/tm4c123/hibernation -B build && cmake --build build && (cd build && ctest)
```
Sonuç (2026-12-18): 11 çekirdek testi (WRC zamanlaması, RTC sayımı ve eşleşmesi, alt saniye eşleşmesi,
RTC ve pin ile uyanma, trim, pil denetimi, meşgulken yazma, 10 günlük sıçrama, VBAT POR) ve SystemC
senaryosu (TivaWare sırasıyla RTC kesmesi, hibernate + SW2 ile uyanma ve POR, sistem resetinde
korunan veri, saat kapısı) geçiyor; 20 tekrarda kararlı.

## Dikkat
- TivaWare'in `HibernateRTCSet` gibi işlevleri TM4C129'a özgü HIBLOCK (0x360) registerına da yazar;
  `reserved_access: raz` (varsayılan) bunu gerçek çip gibi zararsız yapar.
- Uyanıştaki güç açılış reseti için sysctl'de `por` girişi önerildi (P-3); şimdilik `ext_reset`'e bağlanır.
