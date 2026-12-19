# AS5048A emülatörü

ams AS5048A 14 bit manyetik döner konum sensörünün davranışsal modeli. Kartın yazılımı sensörü gerçek çip gibi SPI üzerinden okur; test sistemi mekanik açıyı aynı simülasyon saatinde verir.

## Ne yapar

- **SPI:** 16 bit çerçeve, çift parite, yanıt bir sonraki çerçevede. NOP, Clear Error Flag, Programming Control, OTP sıfır konumu, Diagnostics+AGC, Magnitude ve Angle registerları.
- **Hata bayrağı:** parite hatası, yanlış saat sayısı ve geçersiz komut EF'yi kurar; Clear Error Flag hata registerını döndürür ve temizler.
- **Sıfır konumu ve OTP:** sıfır konumu yazılabilir, OTP yalnızca bir kez yakılır, Verify OTP'yi yeniden yükler.
- **Açı uyarıcısı:** sabit açı, sabit hız veya zaman profili; `angle_in` analog portu da kullanılabilir. Yön ve Gauss gürültüsü ayarlanabilir.
- **Hata enjeksiyonu:** zayıf/güçlü alan (COMP high/low), AGC, büyüklük, CORDIC taşması (COF).
- **PWM çıkışı:** 4119 saatlik çerçeve, 1 kHz.
- **Gözlemlenebilirlik:** her çerçeve, hata, register yazma, OTP işlemi ve zamanlama ihlali olay olarak yayınlanır.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, test kancaları ve örnek |
| `example_board.yaml` | Kart dosyasında kullanım örneği |
| `include/dt/sensors/as5048a/as5048a_core.hpp` | SystemC'siz model çekirdeği |
| `include/dt/sensors/as5048a/as5048a_sc.hpp` | SystemC/TLM-2.0 bileşeni |
| `include/dt/iface/spi_frame.hpp` | Çerçeve seviyesi SPI önerisi (geçici) |
| `include/dt/obs/event.hpp` | Olay tipi (geçici) |
| `tests/` | Çekirdek ve SystemC testleri |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri (sayfa/şekil numaralarıyla) ve varsayımlar (A-1..A-12) |
| `docs/AS5048A_datasheet_rev1.3.pdf` | Resmi veri sayfası (başvuru kaynağı) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. `SYSTEMC_HOME` ile SystemC yeri gösterilebilir. Testler SystemC 2.3.4 ve g++ ile geçti (20 çekirdek testi, 1 SystemC senaryosu).

## Kullanım (C++)

```cpp
using namespace dt::sensors::as5048a;
Params p;
p.angle_mode = "constant_speed";
p.speed_dps = 360.0;               // 60 rpm
As5048a enc("enc_motor", p);
mcu_spi_socket.bind(enc.spi);      // çerçeve seviyesi SPI
enc.set_field_state(FieldState::Weak);   // test sisteminden hata enjeksiyonu
```

Yazılım tarafında açı okuma: MOSI `0xFFFF` gönder, bir sonraki çerçevede (ör. NOP `0x0000`) yanıtı al. 90° için yanıt `0x9000`. SPI modu 1 (CPOL=0, CPHA=1).

## Açık noktalar

- SPI'ın sinyal mi çerçeve seviyesinde mi bağlanacağı mimaride açık soru. Model ikisini de sunar; kartta biri seçilmeli.
- `spi_frame.hpp` ve `event.hpp` kütüphanenin ortak arayüzleri yazılınca onlara uyarlanmalı.
- Mimari belgesindeki örnek yol `components/sensors/...`, bu bileşen `library/sensors/as5048a/` altında. Kütüphane düzeni netleşince taşınabilir.
- Veri sayfasında olmayan davranışlar varsayımdır ve `VERI_SAYFASI_NOTLARI.md` içinde listelidir. Model rev 1.3 PDF'iyle kontrol edildi; değişenler aynı dosyanın sonunda.
