# TM4C123GH6PM GPIO ve EK-TM4C123GXL: kaynaklar ve varsayımlar

Bu ortamdan TI veri sayfası PDF'ine erişilemedi (ti.com, keil.com, mouser.com proxy tarafından engellendi; web okuyucu yalnızca içindekiler kısmını getirdi). Bu yüzden değerler ikincil kaynaklardan alındı. Veri sayfası PDF'i (SPMS376E, bölüm 10, s. 649-701) yüklenirse G maddeleri tek tek doğrulanmalı.

## Kaynaklar (S)

| No | Kaynak | Ne alındı |
|---|---|---|
| S-1 | Air Supply Lab, "Tiva Lesson 09: GPIO Ports and Configurations" (airsupplylab.com) | APB/AHB taban adresleri, port başına pin sayısı (A-D 8, E 6, F 5), GPIOHBCTL 0x06C, kilitli pinler PC0-3/PD7/PF0, kilidin yalnız AFSEL/PUR/PDR/DEN'i etkilediği, DIR'in korunmadığı, LOCK okuma 1=kilitli 0=açık, maskeli DATA (adres bit 9:2), LaunchPad LED/buton pinleri |
| S-2 | TI hw_gpio.h (SimpleLink MSP432E4 SDK 3.10 belgesi; aynı GPIO bloğu) | Register ofsetleri 0x000-0x534, GPIO_LOCK_KEY 0x4C4F434B, LOCKED=1/UNLOCKED=0. 0x538 ve sonrası (SI, DR12R, WAKE*, PP, PC) TM4C129'a özgü, burada ayrılmış sayıldı |
| S-3 | J. Valvano, EE445L "Appendix T. TM4C123 I/O Registers" (utexas.edu) | NVIC IRQ: A 0, B 1, C 2, D 3, E 4, F 30; RCGCGPIO 0x400FE608, PRGPIO 0x400FEA08 |
| S-4 | TI E2E SSS "How to get locked GPIO pins on TM4C123 devices to work" | Kilitli pinler PC0-3, PD7, PF0; LOCK + CR açma sırası |
| S-5 | EK-TM4C123GXL kullanıcı kılavuzu SPMU296 (farnell.com kopyası) | PF1 kırmızı, PF2 mavi, PF3 yeşil (Tablo 2-2); D1 ortak anot, Q1-Q3 DTC114EET1G NPN, 330 Ω; PF4 = USR_SW1 (R13), PF0 = USR_SW2/WAKE (R1); R9 = PD0-PB6, R10 = PD1-PB7 (0 Ω); PA0 U0RX, PA1 U0TX; 16 MHz ve 32.768 kHz kristal |

## Varsayımlar (G: GPIO, B: kart parçaları)

| No | Varsayım | Neden / risk |
|---|---|---|
| G-1 | Tablo 10-1 sıfırlama değerleri: PC[3:0] AFSEL=DEN=PUR=1, PCTL=1; PA[1:0] PCTL=1, PA[5:2] PCTL=2, PB[3:2] PCTL=3 ama AFSEL=0; diğer her şey 0 | **Kartta doğrulandı (2026-12-25)**: A..F portlarının DIR, AFSEL, DEN, PUR, PDR, ODR, DR2R, PCTL, LOCK, CR, AMSEL, SLR değerleri |
| G-2 | DR2R sıfırlama 0xFF. DRxR'den birine 1 yazmak diğer ikisindeki biti temizler; PUR'a 1 yazmak PDR bitini, PDR'ye 1 yazmak PUR bitini temizler | DR2R 0xFF ve PUR/PDR'nin birbirini silmesi **Kartta doğrulandı (2026-12-25)**. DRxR'lerin birbirini silmesi bakılmadı (veri sayfası açıklamalarıyla tutarlı) |
| G-3 | Alternatif fonksiyon pini yalnız AFSEL=1, DEN=1 ve PCTL kodu eşleşirken sürer; çıkışın açık-akaçlı (ODR) olması da uygulanır | Model kararı |
| G-4 | DEN=0 iken pin ne dijital giriş ne çıkış olarak çalışır (giriş 0 okunur, pin sürülmez). Çıkış pininde GPIODATA okuması pin değil, veri registerını döndürür | Veri sayfasındaki "digital input or output" ifadesine dayanır, doğrulanmadı |
| G-5 | RCGCGPIO biti 0 iken erişim slave hatası (TLM_GENERIC_ERROR -> bus fault) | Yaygın bilinen davranış; PRGPIO gecikmesi modellenmedi |
| G-6 | GPIOHBCTL ile seçilmeyen açıklıktan erişim slave hatasıdır | Doğrulanmadı. Gerçek çip farklıysa (ör. yok sayma) değiştirilmeli |
| G-7 | Hiç sürülmeyen ve pull'u olmayan giriş 0 okunur (floating_reads_high ile 1 yapılabilir) | Gerçekte belirsiz |
| G-8 | PUR/PDR, DEN'den bağımsız çalışır ve pin güçlü sürülmüyorsa tele zayıf sürücü olarak verilir | Model kararı |
| G-9 | ADC tetiği ve µDMA isteği = GPIORIS & ADCCTL/DMACTL seviyesi | Ayrıntı doğrulanmadı; ADC/µDMA modelleri gelince gözden geçirilmeli |
| G-10 | Ayrılmış ofsetler varsayılan olarak 0 okunur, yazma yok sayılır (uyarı olayı); reserved_access_faults ile bus fault | Değişmemiş binary'leri bozmamak için |
| G-11 | PeriphID/PCellID: 00 00 00 00 61 00 18 01 0D F0 05 B1 | Hafızadan |
| G-12 | Seviye kesmesinde RIS pini izler, ICR etkisizdir; IS/IBE/IEV değişimi kendi başına kenar üretmez. Kenar algılama DEN sonrası girişten yapılır | Veri sayfası seviye kesmesinin kaynak bırakınca temizlendiğini söyler; config değişimindeki sahte kesme (veri sayfası uyarısı) modellenmedi |
| G-13 | DR2R/DR4R/DR8R ve CR her portta 8 bit tutar; port E ve F'de olmayan pinlerin bitleri de vardır | **Kartta doğrulandı (2026-12-25)**: PE DR2R 0xFF, CR 0xFF; PF DR2R 0xFF, CR 0xFE, kilit açılıp PF0 işlenince 0xFF. DR4R/DR8R'nin üst bitleri aynı sayıldı |
| B-1 | Floating veya çakışan tel LED'i söndürür (DTC114E'nin baz-emetör direnci tabanı kapalı tutar) | S-5 parçasından çıkarım |
| B-2 | SW1/SW2 basılınca pini toprağa çeker, kartta harici pull-up yok; GPIOPUR gerekir | Kılavuz metni bunu açık söylemiyor; S-1 ve TivaWare örnekleri pull-up açıyor |
| B-3 | Sıçrama: hedef duruma geç, bounce_edges kez rastgele aralıklarla değiştir, hedefte kal | Model kararı, tohumlu ve tekrarlanabilir |

## Modellenmeyenler
- JTAG/SWD (PC0-3) ve NMI (PD7/PF0) işlevleri: pinler yalnız register olarak var.
- Analog (AMSEL) yolu: AMSEL saklanır ama pin seviyesine etkisi yok; ADC girişleri analog arayüzden ayrı bağlanmalı.
- Sürüş gücü ve slew rate (DR2R/4R/8R, SLR) yalnız saklanır; elektriksel etkisi yok (kapsam dışı).
- 5 V toleransı ve elektriksel sınırlar.
