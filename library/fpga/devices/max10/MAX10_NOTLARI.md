# MAX 10 notları: kaynaklar ve varsayımlar

## Okunan kaynaklar (Intel HTML belgeleri, 2026-12-18)
| Kod | Belge | Ne alındı |
|---|---|---|
| OV | MAX 10 FPGA Device Overview (683658), "Device Maximum Resources", sıra kodu, paket planı | LE (K), M9K Kb, UFM Kb, 18x18 çarpıcı, PLL, GPIO, LVDS, iç imaj sayısı, ADC sayısı; SC/SA/DC/DF/DA, paket kodları, C/I/A, 6/7/8; 10M16 paket GPIO (E144 101, U169 130, U324 246, F256 178, F484 320), tek/çift besleme paketleri; ADC 12 bit 1 MSPS, 17 giriş, sıcaklık sensörü 50 kSPS |
| UFM | MAX 10 User Flash Memory UG (683180) "UFM and CFM Array Size", "On-Chip Flash IP Core Registers", "Parameters" | 10M16: sayfa 32 Kb; UFM1 4, UFM0 4, CFM2 38, CFM1 28, CFM0 66 sayfa; azami UFM 2368 Kb; yapılandırma belleği 4224 Kb. CSR: status@0 (busy, rs, ws, es, sp), control@1 (pe 19:0, se 22:20, wp 27:23), silme yalnız IDLE'da. Tek sıkıştırılmamış = CFM2 UFM; tek sıkıştırılmış = CFM1+CFM2 UFM. Paralel arayüz en çok 116 MHz |
| ADC | MAX 10 ADC UG (683596) sequencer ve sample storage register tabloları, driver API | cmd bit 0 run, 3:1 mode (run iken yok sayılır); slot 11:0 örnek; IER bit 0 M_EOP reset 1; ISR bit 0 EOP 1 yazınca temizlenir; en çok 64 slot |
| CFG | MAX 10 Configuration UG (683865) "Dual Configuration IP Avalon-MM Address Map", "Internal Configuration Time" | Ofset 0-7 alanları, busy en çok 531 saat; 10M16 şifresiz 1.1/3.7 ms, bellek başlatmalı 1.4/4.5 ms |
| UART | Embedded Peripherals IP UG (683130) UART core register map ve status register | Ofset 0-5, status/control bitleri, status yazması hataları temizler |

Okunamayanlar: MAX 10 veri sayfası (PLL sınırları, flash silme/yazma süreleri, POR), ADC register ofsetleri ve mode kodları, dual config "previous state" alanları, paket bacak listeleri.

## Varsayımlar (doğrulanmadı)
- **M-1** 10M16 LE sayısı 15840 (Quartus raporlarındaki kesin sayı, bellekten). OV yalnız "16K" der. Kaynak denetimi 15840 kullanır.
- **M-2** Hangi sıcaklık/hız kombinasyonlarının 10M16 için satıldığı denetlenmez (aile listesi kabul edilir).
- **M-3** Paket başına PLL sayısı her pakette 4. (ADC çift işlevli giriş sayısı E144 ve U169'da 8, diğerlerinde 16: ADC UG "ADC Channel Counts" ile doğrulandı, 10M50 iş parçacığı.)
- **M-4** CONFIG_SEL ezme (dual boot ofset 1) yalnız dual boot IP tetiğinde uygulanır ve sonra silinir; nCONFIG ile yeniden yapılandırma CONFIG_SEL pinini kullanır. Bozuk imaj denemesi bir yapılandırma süresi sürer, sonra diğer imaj denenir.
- **M-5** Kompakt (C) parçalarda kullanıcı flash'ı yok (UFM sektörleri erişilemez sayılır).
- **M-6** Flash adres sırası UFM1, UFM0, CFM2, CFM1, CFM0 ve sektör kimlikleri 1-5 bu sırada; başlangıç adresleri sayfa sayılarından hesaplandı (10M16: 0x00000, 0x04000, 0x08000, 0x2E000, 0x4A000, son 0x8BFFF). Bellek başlatmalı ve dual modlarda CFM kullanımı: tek sıkıştırılmış+meminit CFM2 UFM; tek sıkıştırılmamış+meminit ve dual hiç CFM UFM değil.
- **M-7** PLL sınırları: giriş 5-472.5 MHz, PFD 5-325 MHz, VCO 600-1300 MHz, çıkış en çok 472.5 MHz, N/M/C 1-512, 5 çıkış.
- **M-8** PLL kilitlenme süresi varsayılan 1 ms; kumaş saati kilitlenene kadar 0, PLL kullanıcı modunda kilitlenir.
- **M-9** Güç açılış gecikmesi varsayılan 0. Kullanıcı modu dışında I/O pinleri zayıf pull-up (CFG: "pulled up weakly or tri-stated, ICB ayarına göre"; model pull-up seçti).
- **M-10** ADC referansı 2.5 V (iç), kod = V / vref x 4095, 0-4095 arası kırpılır.
- **M-11** Flash süreleri: sayfa silme 15 ms, sektör silme 350 ms, 32 bit kelime yazma 30 us. pe alanı 32 bit kelime adresi (bayt / 4). Silme başlatılınca pe/se 1 olarak okunur. Meşgulken veri erişimi bekler (gecikmeye eklenir).
- **M-12** Dual boot önceki durum register'ı: 3:0 yeniden yapılandırma kaynağı (bit 0 nCONFIG, 1 tetik, 2 watchdog, 3 CRC/yedek imaj, güç açılışı 0), 7:4 msm_cs; msm_cs = yüklenen imaj + 1. Kullanıcı watchdog'u modellenmedi.
- **M-13** ADC: mode 0 sürekli, 1 tek dizi, 7 yeniden kalibrasyon (1 ms); sequencer cmd ofset 0; sample store slot k = 0x000 + 4k, IER 0x100, ISR 0x104 (Intel HAL başlıklarından, bellekten). Örnekler dizinin sonunda topluca yazılır.
- **M-14** UART: divisor = int(clk / baud + 0.5), bit süresi = (divisor + 1) / clk.
- **M-15** CSR control register'ı en üst baytı (31:24) yazıldığında işlenir; EMIF16'nın iki 16 bitlik yazmasında ikinci yazma.
- **M-16** Sıcaklık sensörü kodu tablonun iki ucundan doğrusal: -40 C -> 3798, 125 C -> 3431 (ADC UG tablosu, bellekten). Gerçek tablo doğrusal değildir.
- **M-17** Pin adları serbest metin; paket bacak listesine, bank/IO standardına ve ADC'ye ayrılmış pinlere göre denetlenmez, yalnız sayı denetlenir.

## Kaynak tahminleri (MODEL, kaba)
LE: ip_regbank 100 + 20 x scratch_count; ip_scratch_ram 30 (+ M9K = tavan(bit / 8192)); ip_avalon_pio 30 + 8 x width;
ip_avalon_uart 200; ip_max10_onchip_flash 350; _csr 40; ip_max10_adc_sequencer 300 (+ ADC bloğu); sample_store 60 + 1 M9K;
ip_max10_dual_boot 200. Bilinmeyen tip: `res_le`/`res_m9k`/`res_mult` ya da `BlockTraitsRegistry::add`. Gerçek değerler
Quartus raporundan `res_*` ile verilmeli.

## 10M50 (10m50/, 2026-12-18)

### Okunan kaynaklar (Intel HTML belgeleri)
| Kod | Belge | Ne alındı |
|---|---|---|
| OV | Device Overview 683658 "Device Maximum Resources", "I/O Resources Per Package" | 50K LE, 1638 Kb M9K (=182), UFM en çok 5888 Kb, 144 çarpıcı, 4 PLL, 500 GPIO, LVDS 30/241/241, 2 imaj, 2 ADC. Paket G/Ç: tablo 1 (tek besleme) E144 101, B610 485; tablo 2 (çift besleme) F256 178, B610 485, F484 360, F672 500. U169/U324 yok. B610'da G/Ç yerleşim kısıtı |
| UFM | UFM UG 683180 "UFM and CFM Array Size" | Sayfa 64 Kb; UFM1 4, UFM0 4, CFM2 48, CFM1 36, CFM0 84 sayfa; UFM en çok 5888 Kb; yapılandırma belleği 10752 Kb (10M40 ile aynı) |
| CFG | Configuration UG 683865 "Internal Configuration Time" | Şifresiz 2.6/6.9 ms, bellek başlatmalı 3.2/9.8 ms; şifreli 41.5/112.1 ve 51.7/139.6 ms |
| ADC | ADC UG 683596 "ADC Channel Counts", "ADC Block Counts", "Single or Dual ADC Devices" | E144 1 ayrık + 8 çift işlevli, 1 ADC; F256/F484/F672 2 + 16, 2 ADC; B610 tek besleme 1 + 8, çift besleme 2 + 16. Çift ADC'de her blok 1 ayrık + en çok 8 çift işlevli. Eşzamanlı ölçüm yalnız ayrık girişlerle, Modular Dual ADC core ile |

Okunamayanlar: paket başına PLL sayısı (Clocking UG'de şekil), 10M50 için satılan seçenek/sıcaklık/hız kombinasyonları (sıra kodu şekli), tam LE sayısı, sıcaklık sensörünün hangi ADC'de olduğu.

### Aile katmanına eklenenler (eklemeli; 10M16 davranışı aynı)
- `device.schema.json`: paket kodunda B ve Y harfleri (B610, Y180); pakete `adc_blocks` ve tek besleme ezmesi `single_supply_adc`.
- `PackageInfo` / `PartInfo`: paket ve besleme tipine göre ADC blok ve çift işlevli giriş sayısı (`decode_part` doldurur).
- `check()`: ADC varlığı artık paket ve beslemeye göre; sequencer `slots` kanalları pakette bağlı mı denetlenir
  (0 ANAIN, 1..n ADCIN, 17 TSD yalnız ADC1). 10M16'da n = 16 (U169/E144'te 8); U169'da kanal 9-16 artık reddedilir.

### Varsayımlar (doğrulanmadı)
- **M-18** Sıcaklık sensörü (kanal 17) yalnız ADC1'de; ADC2'nin sequencer'ında 17 reddedilir.
- **M-19** 10M50 LE sayısı 49760 (Quartus raporlarındaki kesin sayı, bellekten). OV yalnız "50K" der.
- **M-20** Yapılandırma süresi sayfadaki ilk (şifresiz) tablodan: 6.9 / 9.8 ms. Aynı sayfadaki ikinci, birleşik tablo
  (2.6/66.1 ve 3.2/82.2 ms) şifreli imajı da kapsayan üst sınır olarak okundu; şifreli imaj modellenmedi.
- **M-21** Besleme tipi: OV G/Ç tablosu 1 tek, tablo 2 çift besleme kabul edildi (sayfa tablo başlığında bunu yazmıyor;
  ADC UG'nin "E144 (Single), F256/F484/F672 (Dual)" ve "B610 SPS/DPS" satırlarıyla tutarlı).
- **M-22** Çift ADC'de çift işlevli girişler ADC başına 8, kanal 1..8 (ADC1IN1..8, ADC2IN1..8); `adc_in[k]`, k = adc x 17 + kanal
  (kanal 9-16 bu aygıtta bağlı değil). Paket başına PLL her pakette 4 (M-3 ile aynı; E144'te daha az olabilir).
- 10M50 için hangi SC/SA/DC/DF/DA, C/I/A, 6/7/8 kombinasyonlarının satıldığı denetlenmez (M-2 ile aynı).

### Açık noktalar
- Modular Dual ADC core (iki ADC'yi aynı anda örnekleyip tek kayda yazan) yok.
- 10M16'nın Y180 (WLCSP, 125 G/Ç) paketi OV tablosunda var, `10m16/device.yaml`'da yok (bu iş parçacığında değiştirilmedi).
