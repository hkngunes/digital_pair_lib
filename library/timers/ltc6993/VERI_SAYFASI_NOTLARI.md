# LTC6993 veri sayfası notları

Kaynak: Analog Devices (Linear Technology), *LTC6993-1/LTC6993-2/LTC6993-3/LTC6993-4 TimerBlox: Monostable Pulse Generator (One Shot)*, Rev. F. Ürün sayfası: https://www.analog.com/en/products/ltc6993-1.html. Tablo ve bölüm adları bu revizyona göredir; sayfa numarası verilmedi. PDF depoya konmadı; değerler veri sayfasının metninden alındı ve iki ayrı kopyada karşılaştırıldı. Bir sonraki adımda PDF `docs/` altına eklenip değerler sayfa numaralarıyla yeniden kontrol edilmeli.

## Veri sayfasından alınan değerler

| Konu | Değer | Kaynak |
|---|---|---|
| Pinler (S6, TSOT-23-6) | 1 TRIG, 2 GND, 3 SET, 4 DIV, 5 V+, 6 OUT | Pin Configuration |
| Sürümler | -1 yükselen kenar, yeniden tetiklenmez; -2 yükselen, yeniden tetiklenir; -3 düşen, tetiklenmez; -4 düşen, tetiklenir | Description, Timing Diagrams |
| Darbe süresi | tOUT = NDIV x (RSET / 50 kOhm) x 1 us. Genel hali NDIV x (1 us / 50 kOhm) x VSET/ISET | Operation |
| tMASTER | 1 us x RSET / 50 kOhm (= tOUT / NDIV) | Operation, Electrical Characteristics |
| NDIV | 1, 8, 64, 512, 4096, 2^15, 2^18, 2^21 | Table 1 |
| DIVCODE | 0..15; bit 3 = POL. 0..7: NDIV 8^kod, POL 0. 8..15: NDIV ters sırada (15 = 1), POL 1 | Table 1 |
| DIV oranı | VDIV/V+ = (kod + 0.5)/16, ±1.5 %. Önerilen R1/R2: kod 5 = 1M/523k, kod 10 = 523k/1M | Table 1 |
| Önerilen tOUT | kod 5 ve 10: 32.77 ms .. 524.3 ms | Table 1 |
| NDIV seçimi | tOUT/16 us <= NDIV <= tOUT/1 us | Operation |
| RSET | 50 kOhm .. 800 kOhm (ISET 1.25..20 uA). ISET 500 nA altına inerse osilatör durur, süren darbe ISET geri gelene kadar sürer | Electrical Characteristics, Operation |
| VSET | 1.00 V (0.97..1.03 V) | Electrical Characteristics |
| Doğruluk (tOUT hatası) | NDIV >= 512: ±1.7 % tipik, ±2.3 % en çok; 8..64: ±2.4 / ±3.4 %; NDIV = 1 (-1/-2): ±3.6 / ±4.9 % | Electrical Characteristics |
| tSTART | 500 x tMASTER tipik (yaklaşık 0.5..8 ms). Bu sürede OUT düşük tutulur, TRIG yok sayılır | Electrical Characteristics, Operation |
| Açılış sonu | DIVCODE açılışın sonunda okunur. POL = 1 ise OUT o anda yükselir, POL = 0 ise düşük kalır | Operation |
| tPD (TRIG -> OUT) | 11 ns (5.5 V), 17 ns (3.3 V), 28 ns (2.25 V) | Electrical Characteristics |
| tWIDTH | Tanınan en kısa TRIG darbesi 5 ns (3.3 V) | Electrical Characteristics |
| tRETRIG (-2/-4) | 10 ns (NDIV = 1), 50 ns (NDIV > 1), 3.3 V | Electrical Characteristics |
| Yeniden tetikleme (-2/-4) | OUT, en son tetik kenarından tOUT sonrasına kadar etkin kalır | Timing Diagrams |
| tARM (-1/-3) | -4 ns (darbe biter bitmez yeniden kurulur) | Timing Diagrams |
| DIV değişimi | Pin sürekli izlenir; yeni kod tDIVCODE = 16 x (ΔDIVCODE + 6) x tMASTER sonra geçerli olur, ara kodlardan geçmez. Süren darbenin genişliği eskiyle yeni arasında kalabilir | Operation |
| RSET değişimi | Osilatör ISET değişimine hemen uyar; 2x ya da 0.5x adımdan sonra yaklaşık 6 tMASTER içinde %1'e oturur | Operation |
| Besleme | 2.25..5.5 V. Açılış sıfırlaması tipik 1.95 V | Electrical Characteristics |
| TRIG eşikleri | VIH en az 0.7 x V+, VIL en çok 0.3 x V+, histerezisli | Electrical Characteristics |
| Uygulamalar | Bekçi köpeği zamanlayıcısı, kayıp darbe algılayıcı (-2 ile, ters çıkışlı örnek devre) | Applications, Typical Applications |

## Model varsayımları

Veri sayfasının açıkça söylemediği ya da modelin bilerek basitleştirdiği yerler. Kodda `[L-n]` diye geçer.

| No | Varsayım |
|---|---|
| L-1 | Kartın gerçek SET/DIV dirençleri bilinmiyor; listede "yaklaşık 100 ms" yazıyor. Varsayılan: DIVCODE 5 (1M/523k) ve RSET 154k (E96 %1), tOUT = 100.9 ms. Kart şeması gelince `rset_ohm`, `div_r1_ohm`, `div_r2_ohm` güncellenmeli. |
| L-2 | `vplus` bağlı değilse besleme t=0'da gelir ve tSTART o anda başlar. |
| L-3 | OUT güçlü itme-çekme çıkış olarak teli High/Low sürer; yük ve akım sınırı (20 mA) modellenmedi. |
| L-4 | TRIG'in ilk okunan seviyesi kenar sayılmaz. Açılış bittiğinde TRIG zaten yüksekse darbe başlamaz; bir sonraki kenar gerekir. |
| L-5 | tWIDTH'ten kısa TRIG darbesi modelde yine kabul edilir, yalnızca `trig_too_short` uyarısı verilir. Gerçek parça böyle bir darbeyi kaçırabilir. |
| L-6 | RSET değişimi osilatöre hemen yansır; veri sayfasındaki yaklaşık 6 tMASTER'lık oturma süresi yok sayıldı. Süren darbenin kalan kısmı yeni hızla sayılır. |
| L-7 | Darbe sürerken DIVCODE değişirse darbenin tamamlanan oranı korunur, kalanı yeni NDIV ile sayılır. Veri sayfası yalnızca "eskiyle yeni arasında kalabilir" diyor. |
| L-8 | tPD, veri sayfasında TRIG -> OUT için verilmiş; model bütün OUT değişimlerine (darbe başı ve sonu, açılış sonu, POL değişimi) aynı gecikmeyi uygular. Böylece OUT'taki darbe genişliği tam tOUT olur. |
| L-9 | Besleme yokken OUT düşük sürülür. |
| L-10 | Besleme eşiği iki yönde de 1.95 V (histerezis yok). 1.95..2.25 V arası çalışır sayılır ama `supply_out_of_range` uyarısı verilir. |
| L-11 | tARM (-4 ns) sıfır alındı: -1/-3 darbe bittiği anda yeniden tetiklenebilir. |
| L-12 | SET açıkken (osilatör durmuş) açılış süresi yine normal tMASTER ile hesaplanır; açılışın takılması modellenmedi. |
| L-13 | `tout_s` verilirse RSET ve SET'in durma koşulu yok sayılır; tMASTER = tout_s / NDIV. |
| L-14 | TRIG eşikleri ve histerezis modellenmedi; telin çözülmüş seviyesi kullanılır. Boşta ya da çakışan tel `trig_floating` uyarısı verir ve telin boşta seviyesiyle (varsayılan düşük) okunur. |
| L-15 | Darbe süresi hatası sabit bir yüzdedir (`tout_error_pct`); sıcaklık, besleme ve titreşim etkisi yok. |
| L-16 | Açılış bitmeden istenen DIVCODE açılış sonunda geçerli olur (veri sayfası: kod açılış sonunda okunur). Besleme kesilince bekleyen değişim iptal olur. |
| L-17 | tPD, tWIDTH ve tRETRIG beslemeye göre kendiliğinden değişmez; varsayılanlar 3.3 V değerleridir, başka besleme için parametreyle verilir. |

## Kapsam dışı

- SET pininin gerilimle ya da akımla sürülmesi (VCO gibi kullanım): yalnızca direnç ve `set_rset()` ile değişim var.
- DFN (DCB) kılıf, akım tüketimi, çıkış sürme gücü.
- LTC6990/6991/6992/6994 gibi diğer TimerBlox parçaları. Ortak osilatör ve DIV mantığı bu çekirdekten çıkarılabilir.
