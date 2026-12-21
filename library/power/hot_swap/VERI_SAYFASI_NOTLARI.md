# TPS2420 veri sayfası notları

Kaynak: **[DS]** TI, *TPS2420 3-V to 20-V Integrated FET Hot Swap Controller*, SLUS903F (revizyon Ocak 2014). Kartın parçası TPS2420RSAT (VQFN-16, 4 x 4 mm). Metin TI'ın yayınladığı kopyadan okundu (WebFetch); bazı denklemler metinde bozuk çıktı, Tablo 2'deki tasarım örnekleriyle doğrulandı. PDF depoda yok.

## Veri sayfasından alınan değerler

| Konu | Değer | Kaynak |
|---|---|---|
| Pinler | 1-4 VIN, 5 GND, 6 LTCH, 7 IMAX, 8 IFLT, 9 CT, 10-12 VOUT, 13 IMON, 14 PG, 15 FLT, 16 EN | DS Terminal Functions |
| EN | Düşükken çalışır; eşik 1 V tipik (0.8..1.5), histerezis 150 mV; içeride VIN'e 10 MΩ, GND'ye 16.8 MΩ | DS EC ENABLE, Pin Description |
| PG | Aktif düşük, açık akaçlı; VIN - VOUT 0.5 V tipik altındayken (pin tablosu 300 mV diyor) | DS EC POWERGOOD |
| FLT | Açık akaçlı, hata süresi dolup anahtar kapanınca ya da ısıl kapanmada düşük | DS Pin Description |
| UVLO | VIN yükselirken 2.85 V tipik (2.6..2.9), histerezis 150 mV | DS EC UVLO |
| Anahtar | 30 mΩ; VOUT = VIN - 0.04 x I (denklem 5, en kötü) | DS, eq. 5 |
| Akımlar | IFAULT = 200 kΩ / R_IFLT (en az 1 A); IMAX = 201 kΩ / R_IMAX; hızlı kesme 1.6 x IMAX | DS eq. 3, 4 |
| Hata süresi | T_FAULT = CT x 38.9e3 s/F (100 nF -> 3.89 ms) | DS eq. 1, Tablo 2 |
| Retry | T_SD = CT x 1e6 s/F; görev oranı %3.7 tipik; sonraki denemeler ilkin yaklaşık %85'i | DS eq. 2, EC |
| LTCH | Düşük (< 0.8 V) = retry; boş ya da yüksek (> 2 V) = latch; latch EN ya da VIN çevrimiyle temizlenir | DS LTCH |
| IMON | Yük / IMON akımı 61 A/mA tipik; sınır 2.5 V (EC 2.6..2.9 V) | DS EC IMON |
| Isı | 160 °C kapanma, 10 °C histerezis | DS EC |
| Kalkış | Kalkışta güç sınırı ve hata zamanlayıcısı çalışır; zamanlayıcı kapasitörün dolma süresinden uzun olmalı | DS Application Information, Startup |

## Model varsayımları

- **H-1** EN teli kimse tarafından sürülmüyorsa (Floating) parça kapalı sayılır. Gerçekte EN içeride VIN'e 10 MΩ / GND'ye 16.8 MΩ bölücüyle bağlıdır; düşük VIN'de bu bölücü eşiğin yakınındadır, belirsiz bölge modellenmedi.
- **H-2** Kalkış sabit `start_time_s` (varsayılan 1 ms) sürer; çıkış kapasitörü ve güç sınırı hesaplanmaz. Kalkışta VOUT VIN'in yarısı gösterilir (PG eşiğinin altında herhangi bir değer).
- **H-3** Yük `imax_a`'yı geçerse akım sınırdadır ve ray, dirençli yük gibi `VIN x IMAX / I` değerine çöker. Hızlı kesme ve güç sınırı ayrı modellenmedi.
- **H-4** Yük `ifault_a`'nın altına inince zamanlayıcı hemen sıfırlanır (gerçekte CT 1.4 µA ile yavaş boşalır).
- **H-5** IMON direnci kartın değeri olarak 10 kΩ varsayıldı; kartın gerçek direnci girilmeli.
- **H-6** Isıl kapanma test kancasıyla verilir ve aşırı akım hatası gibi davranır (latch / retry kuralı aynı).
- **H-7** Retry kipinde yeniden deneme başlarken FLT kalkar; sonraki denemelerin %85 kısalığı modellenmedi.
