# TM4C123GH6PM ADC ve sıcaklık sensörü

TI TM4C123GH6PM'nin iki 12 bit ADC modülünün (ADC0, ADC1) register seviyesinde modeli. Her modül
ayrı bir örnektir. Gerçek kart için derlenmiş binary ADC'ye değişiklik gerekmeden erişir: aynı
adresler, aynı register davranışı, aynı kesme hatları.

## Ne yapar

- **Örnekleme dizileri:** SS0 (8 adım), SS1 ve SS2 (4 adım), SS3 (1 adım); her birinin kendi FIFO'su, SSFSTAT işaretçileri, taşma (OSTAT) ve boşalma (USTAT) bayrakları.
- **Adım denetimi:** kanal (SSMUX), END, IE, TS (sıcaklık sensörü), D (diferansiyel), SSOP/SSDC ile örneği dijital karşılaştırıcıya yönlendirme.
- **Tetikler:** işlemci (ADCPSSI), analog karşılaştırıcı, GPIO, zamanlayıcı, PWM (ADCTSSEL ile modül seçimi) ve sürekli örnekleme. SYNCWAIT/GSYNC iki ADC'yi birlikte başlatır.
- **Zamanlama:** ADCPC örnek hızı (125k..1M örnek/s), ADCCC saat kaynağı (PLL/25 veya PIOSC), ADCSAC donanım ortalaması (2x..64x), ADCSPC faz gecikmesi, ADCSSPRI önceliği. Bus erişimi LT yerel zamanına kadar ilerletir, böylece bir quantum içindeki yoklama döngüsü biter.
- **Kesmeler:** SS başına NVIC hattı (ADC0 14..17, ADC1 48..51), RIS/IM/ISC, dijital karşılaştırıcı kesmesi (DCONSS). µDMA istek darbesi.
- **Dijital karşılaştırıcılar:** 8 adet; düşük/orta/yüksek bant, her zaman / bir kez / histerezis modları, kesme ve PWM tetik çıkışı, DCRIC ile sıfırlama.
- **Sıcaklık sensörü:** veri sayfası formülü VTSENS = 2.7 - (T + 55) / 75. Sıcaklık `die_temp` analog girişinden (degC) gelir, iki ADC ortak.
- **Analog girişler:** AIN0..AIN11 `sc_signal<double>` (V); test sistemi sürer. İsteğe bağlı Gauss gürültüsü (`noise_lsb`).
- **Saat ve reset:** sysctl'nin `adc_clk_en[i]`, `adc_rst[i]`, `piosc_hz` çıkışlarına bağlanır. Saat kapalıyken erişim bus fault olur.
- **Gözlemlenebilirlik:** tetik, dizi başı/sonu, dönüşüm, kesme, taşma, karşılaştırıcı ve bus hatası olayları (`dt::obs::Hub`).

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, register haritası, olaylar, örnek (şemaya göre doğrulandı) |
| `example_board.yaml` | EK-TM4C123GXL'de ADC0/ADC1 bağlantıları (sysctl, NVIC, GSYNC, tetikler, AIN pinleri) |
| `include/dt/soc/tm4c123/adc/adc_core.hpp` | SystemC'siz model çekirdeği (`Core`, `Config::tm4c123`) |
| `include/dt/soc/tm4c123/adc/adc_sc.hpp` | SystemC/TLM-2.0 bileşeni (`Adc`) |
| `tests/test_core.cpp` | 19 çekirdek testi |
| `tests/test_sc.cpp` | ADC0 + ADC1 senaryosu: BusRouter, TivaWare tarzı register dizileri, yoklama, kesme, zamanlayıcı tetiği, GSYNC, saat kapısı |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar (K-1..K-3) ve varsayımlar (V-1..V-30), kartla doğrulama önerisi |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

`library/common` otomatik eklenir. SystemC 2.3.4 + g++ ile iki test de geçti; UBSan ve (çekirdekte) ASan temiz.

## Kullanım (C++)

```cpp
using namespace dt::soc::tm4c123::adc;
Params p; p.core = Config::tm4c123(0);
Adc adc0("adc0", p);
bus.map(0x40038000, Adc::kWindow, adc0.bus, "adc0");
adc0.clk_en(adc0_clk_en);         // sysctl.adc_clk_en[0]
adc0.rst(adc0_rst);               // sysctl.adc_rst[0]
adc0.piosc_hz(piosc_hz);          // sysctl.piosc_hz
adc0.ain[0](pot_pe3);             // sc_signal<double>, volt
adc0.die_temp(die_temp);          // sc_signal<double>, degC
for (int s = 0; s < 4; ++s) adc0.irq[s](nvic_irq[14 + s]);
adc0.gsync_out(g01); adc1.gsync_in(g01);
```

## Koordinasyon

- **Zamanlayıcı:** model henüz yok. ADC tarafı `timer_trig[0..11]` bool girişinin yükselen kenarında tetiklenir (Timer0..5 = 0..5, WideTimer0..5 = 6..11). Zamanlayıcı modeli GPTMCTL.TnOTE açıkken zaman aşımında `adc_trigger` çıkışını en az bir delta yüksek tutmalı (I2).
- **Sysctl:** ADCCC.CS = 0 kaynağı (PLL VCO / 25 = 16 MHz; PLL atlanınca sistem saati) için sysctl'de çıkış yok; `cs0_clk_hz` bağlı değilken 16 MHz varsayılır. PLL kapalı çalışan yazılımlar için sysctl'ye böyle bir saat çıkışı eklenmesi önerilir.
- **Ortak katman:** değişiklik gerekmedi (PROPOSALS_adc.md yok).

## Bilinen sınırlar

- Veri sayfası PDF'i okunamadı; register haritası TI `hw_adc.h`'dan, davranış ayrıntıları varsayım (`VERI_SAYFASI_NOTLARI.md`).
- İdeal dönüştürücü: ofset, kazanç ve doğrusallık hatası yok; örnek-tut süresi ve kaynak empedansı modellenmedi.
- GPIO'daki AMSEL/AFSEL ayarı denetlenmez; analog değer pin ayarından bağımsız okunur.
- Örnek, adımın sonundaki analog değerdir; LT modelde örnekleme anı en çok bir örnek süresi kayabilir.
