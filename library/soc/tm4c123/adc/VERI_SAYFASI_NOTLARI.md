# TM4C123GH6PM ADC: kaynaklar ve varsayımlar

TI TM4C123GH6PM veri sayfası PDF'i (SPMS376E, bölüm 13 "Analog-to-Digital Converter") bu ortamdan
okunamadı. Aşağıda **K** doğrulanan kaynak, **V** veri sayfasına karşı kontrol edilmesi gereken
varsayımdır. Kodda `[K-n]` / `[V-n]` olarak geçer.

## Kaynaklar

| No | Kaynak | Ne alındı |
|---|---|---|
| K-1 | TI `hw_adc.h` (StellarisWare/TivaWare 2012, BSD lisanslı; RIOT OS deposundaki kopya `cpu/stellaris_common/include/hw_adc.h`, LM4F120 = TM4C123 ailesi) | Tüm register ofsetleri, ACTSS/RIS/IM/ISC/PSSI/SAC/DCISC/CTL alanları, EMUX kodları (0 işlemci, 1..3 karşılaştırıcı, 4 harici GPIO, 5 zamanlayıcı, 6..9 PWM, F sürekli), TSSEL PSn (bit 4+8n), SSPRI, SSCTL adım düzeni (D bit 0, END 1, IE 2, TS 3), SSFSTAT (TPTR, HPTR, EMPTY bit 8, FULL bit 12), SSFIFO 12 bit, DCRIC (DCINT 0..7, DCTRIG 16..23), DCCTL (CIM, CIC, CIE, CTM, CTC, CTE ve kodları), DCCMP (COMP0 11:0, COMP1 27:16), PP alanları, PC SR kodları (1/3/5/7 = 125k/250k/500k/1M), CC CS (0 = PLL/25 veya PLL atlanmışsa sistem saati, 1 = PIOSC) |
| K-2 | Aynı başlık | SS FIFO derinliği adım sayısıyla aynı (SSCTL0 8 adım; SS1/SS2 4; SS3 1) |
| K-3 | TivaWare `driverlib/adc.c` kullanım biçimi (hafızadan) | ADCProcessorTrigger'ın SYNCWAIT/GSYNC kullanımı, ADCSequenceStepConfigure'un SSMUX/SSCTL/SSOP/SSDC yazma sırası |

## Varsayımlar

| No | Varsayım | Kartta nasıl kontrol edilir |
|---|---|---|
| V-1 | 12 kanal AIN0..AIN11; pinler AIN0 PE3, AIN1 PE2, AIN2 PE1, AIN3 PE0, AIN4 PD3, AIN5 PD2, AIN6 PD1, AIN7 PD0, AIN8 PE5, AIN9 PE4, AIN10 PB4, AIN11 PB5 | Bilinen gerilimi pine verip kanalı oku |
| V-2 | ADCACTSS.BUSY bit 16 (2012 başlığında yok) | Dönüşüm sırasında ACTSS oku |
| V-3 | Taban adresleri ADC0 0x40038000, ADC1 0x40039000 | PP'yi iki adresten oku (0xB020C7 beklenir) |
| V-4 | NVIC kesme numaraları ADC0 SS0..3 = 14..17, ADC1 SS0..3 = 48..51 | startup dosyasındaki vektör tablosu |
| V-5 | Referans VDDA = 3.3 V, tam ölçek 0..VREF | 0 V ve 3.3 V uygula |
| V-6 | ADC saati 16 MHz olmalı; dönüşüm süresi 16 MHz / saat oranında ölçeklenir. CS'nin 0/1 dışındaki değerleri 0 gibi | PIOSC ile ve PLL ile ölçüm süresi |
| V-7 | Ayrılmış ofset varsayılan olarak 0 okunur / yazma yok sayılır | 0x02C okuma: fault mu |
| V-8 | ADCPP = 0x00B020C7 (TS=1, RSL=12, SAR, DC=8, CH=12, MSR=1M). ADCPC.SR MSR'den büyük olamaz | PP **Kartta doğrulandı (2026-12-25)** (ADC0) |
| V-9 | RCGCADC kapalıyken erişim bus fault (GENERIC_ERROR); reset tutulurken de. Saat durursa dizi durur, gelince kaldığı yerden sürer | RCGCADC=0 iken ADCACTSS oku |
| V-10 | Sıcaklık sensörü: VTSENS = 2.7 - (T + 55) / 75; yazılım TEMP = 147.5 - 75 x VREF x kod / 4096 | Oda sıcaklığında oku (yaklaşık 2000..2050) |
| V-11 | İdeal aktarım: kod = floor(V / VREF x 4096), 0..4095'e kırpılır. Ofset, kazanç, INL/DNL hatası yok | Doğrulama için ADC'yi bilinen gerilimlerle tara |
| V-12 | ADCPSSI SSn, EMUX ayarına bakmadan tetikler. GSYNC, aynı ADC'de ve diğer ADC'de SYNCWAIT ile bekleyen dizileri başlatır (iki ADC arası sinyal) | EMUX=zamanlayıcı iken PSSI yaz |
| V-13 | Donanım ortalaması 2^AVG dönüşümün yuvarlanmış ortalaması; her dönüşüm bir örnek süresi; AVG=7 (ayrılmış) 64x sayılır; analog değer adım sonunda bir kez okunur (gürültü her dönüşümde ayrı) | Süre ölçümü (SAC=4 iken 16 µs) |
| V-14 | Dijital karşılaştırıcı bantları: düşük kod < COMP0, orta COMP0 ≤ kod < COMP1, yüksek kod ≥ COMP1 | Sınır değerlerde DCISC |
| V-15 | Histerezis modları yalnız düşük/yüksek bantta; karşı banda geçince silinir. Histerezis-her zaman: silinene kadar her örnekte; histerezis-bir kez: kuruluşta bir kez | Rampa ile DCISC |
| V-16 | INRDC, ADCISC.DCINSSn'e 1 yazınca ya da ADCDCISC'nin tümü temizlenince silinir | TivaWare DC örneği |
| V-17 | ADCCTL.VREF yalnız saklanır; dış referans modellenmedi (64 pin TM4C123GH6PM'de VREFA+ pini olmayabilir) | Veri sayfası |
| V-18 | ASEN temizlenince bekleyen ve çalışan dizi iptal; FIFO korunur | |
| V-19 | Aynı öncelik: düşük SS numarası önce | |
| V-20 | ADCSPC.PHASE ilk örneği PHASE/16 örnek süresi geciktirir | |
| V-21 | TS biti varken D yok sayılır | |
| V-22 | Diferansiyel: çift n = AIN(2n) - AIN(2n+1); kod = 2048 + (V+ - V-) / VREF x 2048; MUX > 5 ayrılmış | 0 V farkta 0x800 |
| V-23 | Taşma: yeni örnek atılır, FIFO değişmez. Boşalma: kuyruktaki eski değer okunur, işaretçi ilerlemez | |
| V-24 | µDMA isteği: IE biti olan her adımda bir darbe | |
| V-25 | END biti yoksa dizi son adımda biter (+ uyarı) | |
| V-26 | Zamanlayıcı tetiği: hangi zamanlayıcının tetikleyeceğini zamanlayıcıdaki GPTMCTL.TnOTE seçer; ADC 12 girişin herhangi birinin yükselen kenarında tetiklenir | Zamanlayıcı modeli ile birlikte |
| V-27 | Başlamadan gelen birden fazla tetik tek tetik sayılır; dizi kendi çalışırken tetiklenirse bittikten sonra bir kez daha çalışır | |
| V-28 | GPIO AFSEL/AMSEL/DEN ayarı denetlenmez; ADC ain sinyalini her zaman okur | |
| V-29 | Örnekleme anı adımın sonu (LT modelde en çok bir örnek süresi fark) | |
| V-30 | ADCSSEMUX (TM4C129) yok (ayrılmış); ADCTMLB saklanır ama döngü modu yok; PeriphID registerları uygulanmadı | |

## Kartla doğrulama önerisi

LaunchPad'de UART üzerinden şunları yazdıran küçük bir test yazılımı V maddelerinin çoğunu kapatır
(kart yazılımı görevine girdi olarak): ADC0/ADC1 PP; RCGCADC=0 iken erişim (fault yakalayıcı); oda
sıcaklığı kodu; PE3'e GND ve 3V3 bağlıyken kod; SAC=0/4 ile dönüşüm süresi (SysTick ile); DCCMP
sınırında DCISC; boş FIFO okuma sonrası USTAT; EMUX=zamanlayıcı iken PSSI.
