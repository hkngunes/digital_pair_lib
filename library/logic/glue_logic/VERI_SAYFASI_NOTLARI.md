# Glue logic veri sayfası notları

Kaynaklar (bu ortamdan okunan metin; PDF'ler depoya konmadı):
- **[DS-AC08]** TI, *SN74AC08-EP Quadruple 2-Input Positive-AND Gate*, SCAS718A (Haziran 2023), ti.com ürün sayfası. TI ürünü eskimiş (obsolete) olarak gösteriyor.
- **[DS-244]** Fairchild/onsemi, *74LCX244 Low Voltage Buffer/Line Driver with 5V Tolerant Inputs and Outputs*, Rev 1.12.2 (Aralık 2013).
- **[DS-2T45]** TI, *SN74LVC2T45 Dual-Bit Dual-Supply Bus Transceiver*, SCES516 (J revizyonu PDF; güncel N revizyonu Haziran 2024).
- **[DS-FXL]** onsemi/Fairchild, *FXL4T245 Low Voltage Dual Supply 4-Bit Signal Translator*, metin kopyası. Tablo başlıkları metinde bozuk çıktı.

## Veri sayfasından alınan değerler

| Parça | Konu | Değer | Kaynak |
|---|---|---|---|
| SN74AC08 | İşlev | 4 x Y = A AND B | DS-AC08 |
| SN74AC08 | VCC | 2..6 V | DS-AC08 |
| SN74AC08 | tpd | en çok 7.5 ns (5 V). 3.3 V değeri sayfada yok | DS-AC08 |
| 74LCX244 | OE | 1OE ve 2OE düşükte etkin; OE yüksek: çıkış Z | DS-244 |
| 74LCX244 | Gruplar | 1OE: 1Y1..1Y4 (pin 18, 16, 14, 12); 2OE: 2Y1..2Y4 | DS-244 |
| 74LCX244 | VCC | çalışma 2.0..3.6 V | DS-244 |
| 74LCX244 | Ioff | besleme yokken giriş ve çıkışlar yüksek empedans | DS-244 |
| 74LCX244 | tpd / tPZx / tPxZ | en çok 6.5 / 8.0 / 7.0 ns (3.3 ± 0.3 V, 50 pF) | DS-244 |
| SN74LVC2T45 | Yön | DIR düşük: B'den A'ya; yüksek: A'dan B'ye. OE pini yok | DS-2T45 |
| SN74LVC2T45 | VCC yalıtımı | VCCA ya da VCCB toprakta: iki port da yüksek empedans | DS-2T45 |
| SN74LVC2T45 | VCCA/VCCB | 1.65..5.5 V | DS-2T45 |
| SN74LVC2T45 | tpd | A->B en çok 5.6 / 5.0 ns, B->A 5.8 / 5.0 ns (tPLH/tPHL, 3.3 V) | DS-2T45 |
| SN74LVC2T45 | DIR -> çıkış | açılma en çok 15.8 ns, kapanma en çok 10.8 ns (3.3 V, en kötü kenar) | DS-2T45 |
| SN74LVC2T45 | Pinler (DCT) | 1 VCCA, 2 A1, 3 A2, 4 GND, 5 DIR, 6 B2, 7 B1, 8 VCCB | DS-2T45 |
| FXL4T245 | Yön ve OE | OE yüksek: iki port 3 durumlu; OE düşük: T/R yüksek A'dan B'ye, düşük B'den A'ya. Tek T/R dört kanal | DS-FXL |
| FXL4T245 | Besleme | VCCA/VCCB 1.1..3.6 V; biri topraktaysa 3 durumlu | DS-FXL |
| FXL4T245 | tpd / açılma / kapanma | en çok 3.5 / 4.0 / 3.8 ns (3.0..3.6 V) | DS-FXL |
| FXL4T245 | Pinler (DQFN-14) | 1 VCCA, 2..5 A0..A3, 6 T/R, 7-8 GND, 9 OE, 10..13 B3..B0, 14 VCCB | DS-FXL |

## Model varsayımları

Kodda `[G-n]` diye geçer.

| No | Varsayım |
|---|---|
| G-1 | `part: custom` varsayılanları (tpd 5 ns, VCC eşiği 1.65 V, besleme yokken HiZ) veri sayfasından değil, ortalama LVC/LCX değerleridir. Bilinen bir parça için veri sayfası değerini yazın. |
| G-2 | Gecikme pin başına taşıma gecikmesidir (transport). tpd'den kısa giriş darbeleri çıkışta da görünür; gerçek parça çok kısa darbeleri yutabilir. HiZ'e geçişte tdis, HiZ'den çıkışta ten, veri değişiminde tpd kullanılır; kenara göre (tPLH/tPHL) ayrım yok, büyük olan alındı. |
| G-3 | SN74AC08 için 3.3 V tpd bulunamadı; 5 V'taki 7.5 ns kullanıldı. 3.3 V'ta gerçek gecikme daha uzundur (AC ailesinde tipik olarak yaklaşık 1.5 kat). Yazılım testinde bu fark önemsizdir. |
| G-4 | SN74AC08'de Ioff yok; besleme yokken çıkış düşük modellenir (giriş koruma diyotları ve çıkış transistörleri üzerinden). Gerçekte belirsizdir. |
| G-5 | Boşta (Floating) ya da çakışmalı (Conflict) giriş düşük okunur ve bir kez `input_floating` uyarısı yayınlanır. OE için de aynı: active-low OE boşta ise etkin sayılır. |
| G-6 | Kart dosyasında bağlanmayan giriş portu toprağa bağlı sayılır (gerçek kartta kullanılmayan girişler bağlanır). Bağlanmayan `oe` portu etkin, bağlanmayan `dir` A'dan B'ye, `sel` düşük. |

## Kapsam dışı

- Giriş/çıkış gerilim seviyeleri ve eşikleri (VIH/VIL), 5 V toleransı, çıkış akımı. Teller mantık seviyesindedir.
- 74LCX244'ün ve FXL4T245'in açılışta OE'yi besleme ile çekme önerisi: kart dosyasında OE teline pull-up gerekiyorsa ayrı yazılır.
- Sıcaklık ve yüke bağlı gecikme değişimi.
