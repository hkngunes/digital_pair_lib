# TM4C123GH6PM PWM modeli (PWM0, PWM1)

EK-TM4C123GXL dijital ikizi için PWM modülü. Gerçek kart için derlenmiş, değiştirilmemiş
programların (TivaWare `PWMGen*`, `PWMPulseWidthSet`, doğrudan register erişimi) çalışması hedeflenir.

## Neler var
- Modül başına 4 üreteç: aşağı ya da yukarı/aşağı sayan 16 bit sayaç, CMPA/CMPB, GENA/GENB eylemleri.
- Yerel ve genel senkron güncelleme (LOAD, CMP, GEN, DB, ENABLE), `PWMCTL.GLOBALSYNC`, `PWMSYNC`.
- Ölü bant (DBRISE/DBFALL), arıza girişleri (pin, ADC dijital karşılaştırıcı, FLTSEN, LATCH, MINFLTPER),
  `PWMFAULT`/`PWMFAULTVAL`, `PWMINVERT`.
- Kesmeler (üreteç başına + arıza) ve ADC tetikleri (`adc_trig[n]`).
- Gözlem: her pin kenarı (`pwm[8]`), ayrıca görev oranı ve frekans (`duty[8]`, `freq_hz[8]`, `pwm_output` olayı).

## Kullanım
```cpp
#include "dt/soc/tm4c123/pwm/pwm_sc.hpp"
dt::soc::tm4c123::pwm::Pwm pwm1("pwm1", {/*index*/1});
router.map(0x40029000, 0x1000, pwm1.bus);
pwm1.pwm_clk_hz.bind(sysctl_pwm_clk_hz);          // RCC.PWMDIV sysctl modelinde
gpiof.bind_alt(1, 5, pwm1_pin5);                   // M1PWM5 -> PF1 (kırmızı LED)
```
`output_mode: summary` seçilirse pinler her kenarda değişmez, yalnız `duty`/`freq_hz` güncellenir
(yüksek PWM frekansında çok daha hızlı). Kart bağlantıları: `example_board.yaml`.

## Derleme ve test
```
cmake -S . -B build && cmake --build build && (cd build && ctest)
```
Testler: 16 çekirdek testi, SystemC senaryosu (PWM1 ile RGB LED, arıza, kesme, ADC tetiği, reset)
ve GPIO + RGB LED entegrasyonu (`test_launchpad_led`, kardeş GPIO modeli varsa derlenir).

## Doğrulanmamış noktalar
Veri sayfası PDF'i bu ortamdan okunamadı; adresler ve bitler TivaWare başlıklarından. Davranış
varsayımları `VERI_SAYFASI_NOTLARI.md` dosyasında P-1..P-19 olarak listelenir.
