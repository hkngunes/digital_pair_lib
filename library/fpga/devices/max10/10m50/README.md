# Intel (Altera) MAX 10 10M50 (`intel_max10_10m50`)

MAX 10 aile katmanı (`library/fpga/devices/max10`) üzerine 10M50 aygıtı. Davranış 10M16 ile aynı aile
kodundan gelir (yapılandırma, dual boot, UFM, ADC, PLL, I/O); bu klasör yalnız aygıt verisini ve kart tipini ekler.
DE10-Lite kartındaki parça: `10M50DAF484C7G`.

## Dosyalar
| Yer | İçerik |
|---|---|
| `device.yaml` | 10M50 verisi (tek kaynak; derlemede C++'a çevrilir, şema `../device.schema.json`) |
| `manifest.yaml` | Kart tipi `intel_max10_10m50` (`library/common/manifest.schema.json`'a göre doğrulandı) |
| `../examples/f28379d_emif_10m50.yaml` | F28379D EMIF1 → 10M50: FFT bloğu, 64 KiB tampon, iki ADC, 736 KiB UFM. 10M50'ye sığar |
| `../examples/f28379d_emif_10m50_on_10m16.yaml` | Aynı yapılandırma 10M16'da: reddedilir (LE, M9K, çarpıcı, ADC2) |
| `../examples/oversized_10m50.yaml` | 10M50 sınırlarını aşan yapılandırma: reddedilir |
| `../tests/test_max10_10m50.cpp`, `test_max10_10m50_sc.cpp` | Aygıt verisi, sıra kodu, flash haritası, paket ADC'si, sınırlar; SystemC'de iki ADC ve UFM |

## 10M50 sınırları (denetleyici bunları uygular)
| Kaynak | 10M50 | (10M16) |
|---|---|---|
| LE | 49760 (OV: 50K) | 15840 |
| M9K | 182 blok (1638 Kb) | 61 |
| 18x18 çarpıcı | 144 | 45 |
| PLL | 4 | 4 |
| Kullanıcı G/Ç | E144 101, F256 178, F484 360, B610 485, F672 500 | en çok 320 |
| ADC | F256/F484/F672 ve çift beslemeli B610: 2 blok, her biri ANAIN + 8 çift işlevli; E144 ve tek beslemeli B610: 1 blok + 8 | 1 blok + 8/16 |
| Flash | sayfa 8 KiB; UFM single_compressed 736 KiB, single_uncompressed 448 KiB, dual 64 KiB | 4 KiB; 296 KiB |
| Yapılandırma süresi | 6.9 ms (meminit 9.8 ms), şifresiz tablo maksimumu | 3.7 ms |

Sıra kodu: `10M50` + `SC/SA/DC/DF/DA` + paket (`E144` yalnız S; `F256 F484 F672` yalnız D; `B610` S ve D) + `C/I/A` + `6/7/8` + `G`.

## İki ADC
- `adc_in[k]`, k = adc x 17 + kanal: `adc_in[0]` ANAIN1, `adc_in[1..8]` ADC1IN1..8, `adc_in[17]` ANAIN2, `adc_in[18..25]` ADC2IN1..8.
- Her ADC'ye bir `ip_max10_adc_sequencer` (`adc: 0` / `adc: 1`) ve kendi `ip_max10_adc_sample_store`'u.
- Denetleyici pakette olmayan ADC'yi ve kanalı reddeder (ör. ADC2'de kanal 9, ADC2'de sıcaklık sensörü 17).
- Modular **Dual** ADC core (iki ADC'yi eşzamanlı örnekleyip tek kayda yazan) yok; iki sequencer bağımsız çalışır.

## Kullanım
```cpp
dt::fpga::max10::Max10Config c;
c.part = "10M50DAF484C7G";
c.images[0].blocks = {{"seq2", "ip_max10_adc_sequencer", 0x300, {{"adc", "1"}, {"slots", "0,8"}, {"sample_store", "st2"}}, -1},
                      {"st2", "ip_max10_adc_sample_store", 0x600, {}, 1}};
dt::fpga::max10::Max10Fpga fpga("fpga", c);   // 10M50'ye sığmazsa std::invalid_argument
fpga.adc_in[17].bind(anain2_volts);
```
Derleme ve test: `cmake -S library/fpga -B build && cmake --build build -j && ctest --test-dir build`
(10M50 testleri `max10_10m50_*` ve `max10_check_10m50_*`).

Kaynaklar ve doğrulanmamış varsayımlar (M-18..M-22): `../MAX10_NOTLARI.md`, "10M50" bölümü.
