# TPS3808G01 veri sayfası notları

Kaynaklar:
- **[DS]** TI, *TPS3808-EP Low Quiescent Current, Programmable-Delay Supervisory Circuit*, SBVS103D (Nisan 2008, revizyon Aralık 2014). Kartın parçası TPS3808G01MDBVTEP bu belgenin parça listesinde.
- **[DS-N]** TI, *TPS3808 Low Quiescent Current, Programmable-Delay Supervisory Circuit*, SBVS050N (revizyon Ağustos 2026). G01 eşiği (0.405 V) ve CT denklemi buradan; N revizyonu 180 nF satırını denkleme uyacak şekilde düzeltmiş.

PDF depoya konmadı: bu ortamdan TI'ın yayınladığı metin okundu, bazı tablo satırları metinde bozuk çıktı (aşağıda işaretli). Bir sonraki adımda PDF `docs/` altına eklenip değerler sayfa sayfa yeniden kontrol edilmeli.

## Veri sayfasından alınan değerler

| Konu | Değer | Kaynak |
|---|---|---|
| Pinler (DBV) | 1 RESET (açık akaçlı çıkış, 10 kΩ..1 MΩ pull-up), 2 GND, 3 MR (iç 90 kΩ pull-up), 4 CT, 5 SENSE, 6 VDD | DS 5 |
| Besleme | 1.7..6.5 V | DS 6.3 |
| G01 eşiği | SENSE düşen eşiği 0.405 V; ray eşiği = 0.405 x (1 + R1/R2) | DS-N Tablo 4-1, DS 8.1 |
| Eşik doğruluğu | VIT ≤ 3.3 V: ±0.5 % tipik, ±1.7 % en çok (DS-N: ±1 / ±2 %) | DS 6.5 |
| Histerezis | G01: 1.5 % ve 3 % (iki değer, metinde sütunlar belirsiz; tipik/en çok okundu) | DS 6.5 |
| SENSE giriş akımı | ±25 nA (G01) | DS 6.5 |
| MR | VIL ≤ 0.3 VDD, VIH ≥ 0.7 VDD; iç pull-up 70..90 kΩ | DS 6.5 |
| RESET düşük çıkış | ≤ 0.4 V (1 mA, VDD ≥ 1.8 V) | DS 6.5 |
| Geçerli RESET için en düşük VDD | 0.8 V (VPOR); altında çıkış belirsiz | DS 6.5, 8.2 |
| tpHL (SENSE → RESET) | 20 µs | DS 6.6 |
| MR → RESET | 150 ns | DS 6.6 |
| En kısa darbe (tw) | SENSE 20 µs (0.95/1.05 VIT ile), MR 1 µs (metinde birimi bozuk) | DS 6.6 |
| tD, CT açık | 12 / 20 / 29 ms (DS-N: 12 / 20 / 28) | DS 6.6 |
| tD, CT = VDD | 180 / 300 / 440 ms (DS-N: en çok 420) | DS 6.6 |
| tD, CT kapasitörü | CT(nF) = (tD(s) − 0.5 ms) x 175; 130 pF → 1.25 ms, 180 nF → 0.62 / 1.03 / 1.44 s. CT en az 100 pF, tD 1.25 ms..10 s | DS-N 7.3.2 Denklem 1, 6.6 |
| Doğruluk tablosu | MR düşük → RESET düşük; MR yüksek ve SENSE < VIT → düşük; MR yüksek ve SENSE > VIT → yüksek (tD sonra) | DS-N Tablo 7-1, DS Şekil 1 |
| Düşük VDD | VDD(min) altında VPOR üstünde RESET SENSE'ten bağımsız tutulur | DS-N 7.4.2 |
| Gecikme | RESET tutulunca CT kapasitörü boşaltılır; koşullar temizlenince sayım baştan başlar | DS-N 7.3.2 |

## Model varsayımları

Veri sayfasının açıkça söylemediği ya da modelin bilerek basitleştirdiği yerler. Kodda `[V-n]` diye geçer.

| No | Varsayım |
|---|---|
| V-1 | Besleme simülasyonun başında (t = 0) gelir. RESET hemen tutulur; ray o anda VIT + histerezisin üstündeyse tD sonra bırakılır. VDD'nin 0'dan yükselişi (rampası) modellenmedi; `vdd` portuyla verilebilir. |
| V-2 | Koşulun temizlenmesi için SENSE'in VIT x (1 + hys) üstüne çıkması gerekir (DS-N 7.3.4). Doğruluk tablosu yalnızca VIT diyor; histerezisli okuma seçildi. Histerezis varsayılanı 1.5 % (tipik okundu). |
| V-3 | Süzgeç sabit: SENSE VIT'in altına indikten sonra 20 µs (tpHL) içinde VIT'e dönerse reset yok (`glitch_rejected`). Gerçek parçada süre aşırı sürüşe bağlıdır (veri sayfası şekil 5); model bunu izlemez. MR'de aynı mantık 150 ns ile. |
| V-4 | Kapasitörlü gecikmenin tipik değeri DS-N Denklem 1'den; en kısa/en uzun köşe, DS-N'in 180 nF satırının oranlarıyla (0.62/1.03, 1.44/1.03) bütün kapasitörlere uygulanır. EP belgesinin (DS) 180 nF satırı (0.7 / 1.2 / 1.8 s) kendi denklemiyle uyuşmuyor; TI bunu N revizyonunda düzeltti. Açık ve VDD bağlantısında EP belgesinin değerleri kullanılır. |
| V-5 | Aynı anda düşen bir reset koşulu ile gecikmenin bitişi çakışırsa önce reset koşulu işlenir (RESET bırakılmaz). |
| V-6 | VDD < VPOR iken gerçek çıkış belirsizdir; model RESET'i tutulu gösterir ve `output_undefined` uyarısı yayınlar. |
| V-7 | VDD, VDD(min) altına inip geri gelince parça yeniden açılıyormuş gibi davranır: SENSE karşılaştırıcısı ve MR durumu yeniden okunur, her şey temizse tD sayılır. VDD düşükken gelen SENSE değişimleri yalnızca saklanır. |
| V-8 | MR teli `Low` çözüldüğünde (bir sürücü toprağa çekiyorsa) etkin sayılır. `Conflict` (biri Low biri High sürerse) etkin sayılmaz. Gerilim eşikleri (0.3/0.7 VDD) modellenmedi; tel mantık seviyesindedir. |
| V-9 | TPS3808G01MDBVTEP (EP, -55..125 °C) ile ticari TPS3808G01 arasında işlev farkı yok; yalnızca sıcaklık aralığı ve bazı sınır değerleri ayrı. Model sıcaklığa bağlı değişimi içermez. |

## Kapsam dışı

- Sabit eşikli sürümler (G15, G18, G25, G30, G33, G50 ...): yalnızca `vit_v` ve `hysteresis_pct` (1 %) değişir, `r1_ohm: 0` ile aynı model kullanılabilir.
- Akım tüketimi, RESET çıkışının sürme gücü ve VOL, SENSE giriş akımının bölücüye etkisi (±25 nA, MΩ'luk bölücülerde birkaç mV).
- CT'nin 40..200 kΩ aralığı dışındaki dirençlerle davranışı.
