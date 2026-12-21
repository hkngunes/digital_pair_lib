# XO32 (XO32025UITA) veri sayfası notları

Kaynak: **[DS]** Euroquartz, *XO32 3.2 x 2.5 mm SMD Clock Oscillator*, issue 5. Kartın parçası XO32025UITA. Metin Euroquartz'ın yayınladığı kopyadan okundu (WebFetch); PDF depoda yok.

## Veri sayfasından alınan değerler

| Konu | Değer | Kaynak |
|---|---|---|
| Parça numarası | XO32 + kararlılık (025 = ±25 ppm, 050, 100) + ... + sıcaklık (C = -10..70, I = -40..85) + besleme kodu (A = 3.3 V ±%10); frekans ayrıca eklenir (ör. -25.000) | DS Part numbering |
| Pinler | 1 Enable/Disable, 2 GND, 3 Output, 4 VDD | DS Outline |
| Frekans aralığı | 1.8..3.3 V için 0.625..160 MHz | DS |
| Kararlılık | ±25 / ±50 / ±100 ppm sıcaklık aralığında; yaşlanma ±3 ppm/yıl | DS |
| Çıkış | CMOS; yüksek ≥ %90 VDD, düşük ≤ %10 VDD; yükselme/düşme ≤ 6 ns (15 pF) | DS |
| Görev oranı | %50 ±10 (S eki: ±5) | DS |
| Başlama süresi | 1..32 MHz: en çok 5 ms; 32.1..160 MHz: en çok 10 ms | DS |
| Enable/Disable | Pad 1'de standart | DS |

Belgede tanımlanmayanlar: parça numarasındaki `U` ve `T` harflerinin anlamı (T büyük olasılıkla tri-state), pad 1'in mantık seviyeleri, boş bırakılınca davranışı, açılma / kapanma süreleri.

## Model varsayımları

- **O-1** Frekans parça numarasında yok; model 25 MHz varsayar. Kartın gerçek frekansı şemadan ya da BOM'dan alınıp `freq_hz`'e yazılmalı.
- **O-2** Pad 1 yüksek ya da boşken çıkış açık, düşükken kapalı (bu sınıf osilatörlerde yaygın kural; XO32 belgesi seviyeleri vermiyor).
- **O-3** Pad 1 tri-state'dir: kristal çalışmaya devam eder, çıkış 100 ns içinde açılır / kapanır. Standby davranışlı parçalar için `enable_mode: standby`.
- **O-4** Besleme `vdd_min_v` (3.3 V -%10 = 2.97 V) altında saat yok; besleme dönünce başlama süresi yeniden işler.
