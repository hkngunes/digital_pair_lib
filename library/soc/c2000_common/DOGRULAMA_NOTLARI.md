# C2000 ortak katmanı doğrulama notları

## Kaynaklar
- **C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`): `hw_pie.h`, `hw_cputimer.h`,
  `hw_sci.h`, `hw_sysctl.h` (watchdog), `hw_gpio.h`, `hw_ints.h`. F2837xD ve F2838x için bu
  birimlerin adresleri, register düzeni ve kesme numaraları aynı (f2838x `hw_memmap.h`, `hw_ints.h`).
- TRM'ler (SPRUHM8, SPRUII0) okunamadı; aşağıdakiler bunlarla kontrol edilmeli.

## Varsayımlar
Numaralar F28379D notlarıyla aynı kalır (manifestlerdeki `source` etiketleri değişmesin diye).

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-B1 | Boot ROM'dan çıkış | OBJMODE=1, AMODE=0; diğer registerlar reset değerinde (SP=0x400, VMAP=1, INTM=1) | TRM boot ROM bölümü |
| A-B3 | PIE kapalıyken kesme | Boot ROM varsayılan ISR'si (`DeviceInfo::default_isr`); `unhandled_interrupt` olayı | |
| A-H1 | hex2000 otomatik algılama | Adres aralığı 0x100000..0x180000 ise bayt adresli; 0x080000'daki ilk kelime LB ise sıra doğru (F2837xD ve F2838x CPU1 flash'ı aynı yerde) | Gerçek hex2000 çıktısıyla |
| A-S1 | SCI BRR=0 | Baud = LSPCLK/16 | TRM |
| A-T1 | CPU timer reset | TCR=0: sayıyor, kesme kapalı, PRD=TIM=0xFFFFFFFF | TRM |
| A-W1 | WDOVERRIDE | 1 yazınca temizlenir | TRM |

Çipe özgü varsayımlar (saat, boot pinleri, MEMCFG, flash hazır bitleri) çip klasöründeki
`DOGRULAMA_NOTLARI.md` dosyasındadır.

## Taşıma doğrulaması (M0, 2026-12-20)
Kod F28379D modelinden davranışı değiştirmeden taşındı. Taşımadan önceki ve sonraki derlemeler
karşılaştırıldı: `test_f28379d` (71 kontrol) ve `test_f28379d_sc` çıktıları satır satır aynı;
`f28379d_run` ile aynı firmware'in olay kaydı (2 s, SCI girişiyle), komut izi (`--trace`),
`--boot debugger` çalıştırması ve `.dt_state` kalıcı flash dosyaları bayt bayt aynı.

## Kontrol birimleri (F28388D planı M6, 2026-12-21)
Kaynak: C2000Ware (main, 2026-10-01) f2838x ve f2837xd `driverlib`: `hw_epwm.h`, `epwm.h/.c`,
`hw_adc.h`, `adc.h/.c`, `hw_eqep.h`, `eqep.h`, `hw_cmpss.h`, `cmpss.h`, `hw_epwmxbar.h`,
`hw_inputxbar.h`, `xbar.h/.c`, `hw_gpio.h`, `pin_map.h`, `hw_memmap.h`, `hw_ints.h`, `hw_sysctl.h`.
Register ofsetleri, bit alanları, taban adresleri, kesme numaraları, ADC tetik numaraları, X-BAR mux
kodlaması ve pin mux tablosu buradan; F2837xD ile F2838x arasında bu birimlerde fark: ePWM sayısı
(12/16) ve sync düzeni (F2837xD `TBCTL.SYNCOSEL` + sabit zincir, F2838x `SYNCINSEL`/`SYNCOUTEN`),
eQEP'in F2838x'teki ek registerları (QEPSTROBESEL, QMACTRL, QEPSRCSEL: yalnız saklanır).
Elimizdeki tek TRM (SPRUHS1C) C28x komut setleri kitabı; çevre birimi TRM'leri (SPRUHM8, SPRUII0)
okunamadı. Aşağıdakiler bu yüzden varsayım; kart ya da TRM gelince önce bunlar kontrol edilmeli.

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-PWM1 | ePWM reset değerleri | TBCTL 0x0083 (sayaç durur, HSPCLKDIV /2), TBSTS CTRDIR=1, diğerleri 0; çıkışlar düşük | TRM register tabloları |
| A-PWM2 | Gölge yükleme anı | TBPRD CTR=0'da (PRDLDSYNC 0/1; 1/2'de sync ile de); CMPA-D LOADxMODE'a göre. Aynı TBCLK'taki karşılaştırma olayları yüklemeden önceki değerle değerlendirilir | TRM |
| A-PWM3 | AQ öncelikleri | Yukarı: PRD, CBU, CAU, ZRO; aşağı: ZRO, CBD, CAD, PRD; yukarı-aşağı artarken CBU, CAU, ZRO, CBD, CAD, azalırken CBD, CAD, PRD, CBU, CAU. "Bir şey yapma" olan olay alttakini engellemez. T1/T2 olayları yok | TRM AQ öncelik tablosu |
| A-PWM4 | Dead band | Gecikmeler TBCLK sayısı; HALFCYCLE'da (n+1)/2 TBCLK; gölge yükleme yok (anında) | TRM |
| A-PWM5 | Olay tetikleme | INT: sayaç INTPRD'de doyar, ETFLG.INT 1 iken yeni darbe yok; bayrak silinince sayaç PRD'deyse hemen yeni darbe. SOCA/SOCB bayrak 1 iken de darbe verir. INTPRD/SOCxPRD = 0 kapalı | TRM ET bölümü |
| A-PWM6 | Sync | Faz yüklemesi sync anında (TI'nin 2 TBCLK gecikmesi yok); F2838x'te SYNCINSEL reset değeri 1 (EPWM1SYNCOUT), SYNCOUTEN reset 0; F2837xD'de SYNCOSEL=0 gelen sync'i geçirir | TRM |
| A-PWM7 | Trip zone | OST yalnız TZCLR.OST ile biter; CBC, CBCPULSE noktasında (sıfır/periyot/ikisi) kaynak pasifse biter. Bayraklar (TZFLG, TZCBCFLG, TZOSTFLG) yazılımla silinir | TRM TZ bölümü |
| A-PWM8 | Trip çıkış önceliği | TZ (OST/CBC) eylemi önce, sonra DCxEVT1, sonra DCxEVT2; TZCTL2 (gelişmiş eylemler) yok. DC filtresi/pencere yok: DCxEVT doğrudan TRIPIN seviyesinden | TRM |
| A-PWM9 | EALLOW | HRPWM (0x20-0x2F), trip zone (0x80-0x9F), digital compare (0xC0-0xDF) registerları EALLOW ister | TRM register tabloları |
| A-PWM10 | AQCSFRC | Sürekli zorlama yazıldığı anda geçerli (RLDCSF gölgesi yok) | TRM |
| A-ADC1 | ADCCLK | PRESCALE 0 -> /1, n>=2 -> /(1 + n/2) (adc.h ADC_CLK_DIV) | TRM |
| A-ADC2 | Dönüşüm süresi | Örnekleme penceresi (ACQPS+1) SYSCLK, sonra 12 bitte 10.5, 16 bitte 29.5 ADCCLK; giriş pencerenin sonunda örneklenir; bir sonraki örnekleme dönüşüm bitince başlar (boru hattı yok) | Veri sayfası ADC zamanlama tablosu |
| A-ADC3 | Round robin | RRPOINTER resette 16 (ilk SOC0); SOCPRICTL yazılınca 16'ya döner | TRM |
| A-ADC4 | Sonuç kodu | Tek uçlu floor((V-VREFLO)/(VREFHI-VREFLO) x 2^N), 0..2^N-1; diferansiyel floor(((Vp-Vn)/(2 x span) + 0.5) x 2^N), çift = CHSEL çift (pozitif) ve tek (negatif). VREFHI varsayılan 3.0 V (controlCARD); ofset/INL trim yok | Veri sayfası, controlCARD şeması |
| A-ADC5 | PPB | OFFCAL (10 bit işaretli) sonuçtan çıkarılıp doyurulur; PPBxRESULT = sonuç - OFFREF (TWOSCMPEN: ters). PPB olayları yok | TRM |
| A-ADC6 | EALLOW | Ayar registerları EALLOW ister; INTFLGCLR, INTOVFCLR, SOCFRC1, SOCOVFCLR1 istemez | TRM |
| A-QEP1 | Dördün çözme | AB Gray sırası 00->10->11->01 yukarı (QA önde). XCR=0: dördün modunda her kenar (4x), XCR=1: yalnız QA kenarları; yön-sayım modunda QB yüksek = yukarı, XCR=1 yalnız yükselen kenar | TRM QDU bölümü |
| A-QEP2 | İndeks olayı | QEPI'nin (QIP sonrası) yükselen kenarı; PCRM 0/2 sıfırlaması ileri yönde 0, geri yönde QPOSMAX | TRM |
| A-QEP3 | QPEN | QPEN=0 iken sayım yok; QPEN 1->0'da QFLG, QEPSTS ve iç sayaçlar sıfırlanır, QPOSCNT kalır | TRM |
| A-QEP4 | Birim zamanlayıcı | QUTMR SYSCLK ile sayar, QUPRD'ye eşitlenince UTO; PCRM=3'te sayaç sıfırlanır | TRM |
| A-QEP5 | Konum karşılaştırma | QPOSCMP yazılınca hemen geçerli ve PCR bayrağı; gölge yükleme (PCSHDW/PCLOAD) ve sync çıkışı yok. Faz hatası (PHE) üretilmez: kart iki kanalı ayrı kenarlarla sürer | TRM |
| A-CMP1 | CMPSS DAC | 12 bit, VDDA ya da VDAC = 3.3 V; rampa yok | Veri sayfası |
| A-CMP2 | CMPSS EALLOW | COMPCTL, COMPHYSCTL, COMPDACCTL, filtre ve kilit registerları EALLOW ister; DACxVALS ve COMPSTSCLR istemez | TRM |
| A-CMP3 | Karşılaştırıcı ve filtre | Pozitif > negatif = 1, sonra COMPxINV; histerezis yok; dijital filtre gecikmesiz (async = sync = filtre); mandal karşılaştırıcı 1 iken kurulur | TRM |
| A-CMP4 | DAC yükleme | SWLOADSEL=0: DACxVALS hemen DACxVALA'ya; 1: EPWMSYNCPER'de | TRM |
| A-CMP5 | EPWMSYNCPER | ePWM'in CTR=PRD anı (HRPCTL.PWMSYNCSEL=0) ya da CTR=0 (1); CMPSS'te kaynak COMPDACCTL.RAMPSOURCE | TRM |
| A-XB1 | Giriş X-BAR | INPUT1-3 -> TZ1-3 (düşük aktif) ve TRIPIN1-3, INPUT6 -> TRIPIN6; INPUT4, 5, 6, 13, 14 -> XINT1-5 (`on_input_xbar`; bugün F28388D bağlıyor); ADC dış tetik ve eCAP yok | TRM X-BAR şeması |
| A-XB2 | ePWM X-BAR | MUX0-15: çift mux 0 = CMPSSn CTRIPH, 1 = CTRIPH veya CTRIPL; tek mux 0 = CTRIPL, 1 = INPUTXBARn; diğer seçimler ve MUX16-31 0 | xbar.h XBAR_EPWM_MUXxx (kodlama doğrulandı), TRM |
| A-XB3 | F2837xD sync zinciri | SYNCSELECT reset hali: 1->2->3, 1->4->5->6, 4->7->8->9, 7->10->11->12; SYNCSELECT registerı yalnız saklanır | TRM |
| A-XB4 | Pin mux | Mux değeri GPxMUX + 4 x GPxGMUX; ePWM çıkışı mux seçiliyken GPxDIR'den bağımsız sürer, Hi-Z trip'te pin bırakılır. Giriş nitelemesi (GPxQSEL), ters çevirme (GPxINV) ve çekirdek seçimi (GPxCSEL) bu sinyallere uygulanmaz | TRM GPIO bölümü |
| A-CU1 | ePWM saati | EPWMCLK = SYSCLK / (PERCLKDIVSEL.EPWMCLKDIV 0 -> 1, diğer -> 2); TBCLKSYNC = PCLKCR0 bit 18; PCLKCR2/4/13/14 saat kapıları uygulanmaz | TRM saat bölümü |
| A-CU2 | CPU2 sahipliği (F28388D) | CPUSEL0/2/11/12'ye göre CPU2 birimin registerlarına erişir ve kesmesini alır; birim CPU1'in zaman çizgisinde çalışır, CPU2 en çok bir buluşma aralığı (sync_s) farkla görür. CPU2 timer TINT'leri (ADC tetik 29-31) de bu farkla gelir | TRM |
| A-CU3 | CPU timer TINT | ADC tetiği TINT darbesiyle, TCR.TIE'den bağımsız | TRM |

## Dış kesmeler, XINT1-5 (2026-12-25)

Kaynak: C2000Ware driverlib API kılavuzu f2838x GPIO bölümü (`GPIO_IntType` 0x00 / 0x04 / 0x0C, XINT1-5, sayacın
SYSCLK ile saydığı), TMS320F2837xS veri sayfası Tablo 5-4 (giriş X-BAR hedefleri; F2838x için aynı kabul edildi).
TRM (SPRUII0) XINT ve giriş X-BAR bölümlerine bu ortamdan ulaşılamadı.

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-XI1 | Registerlar | XINT1-5CR 0x7070-0x7074 (ENABLE bit 0, POLARITY 3:2), XINT1-3CTR 0x7078-0x707A; EALLOW istemez (driverlib de açmaz); XINT4 ve XINT5'in sayacı yok | hw_xint.h, gpio.h (bu ortamda dosya yok, bilgiden yazıldı), TRM 3.16.22 |
| A-XI2 | POLARITY = 2 | Düşen kenar (0 gibi) | TRM |
| A-XI3 | Sayaç | 16 bit, SYSCLK; seçilen kenarda 0, kesme kapalıyken durur, yazılamaz | TRM |
| A-XI4 | Kenarın kaynağı | Kenar giriş X-BAR çıkışında aranır: INPUTnSELECT'i yüksek bir bacağa çevirmek de (kesme açıksa) kenardır. Giriş nitelemesi (GPxQSEL) ve GPxINV uygulanmaz, darbe ne kadar kısa olursa olsun görülür | TRM, veri sayfası XINT zamanlaması |

PIE hatları: XINT1 1.4, XINT2 1.5, XINT3 12.1, XINT4 12.2, XINT5 12.3 (hw_ints.h).

## I2C ve SPI (M8, 2026-12-21)

Kaynak: C2000Ware (github.com/TexasInstruments/c2000ware-core-sdk) f2838x ve f2837xd
`inc/hw_i2c.h`, `inc/hw_spi.h` (ikisinde aynı ofset ve bitler; F2838x'te ek olarak I2CSTR.BYTESENT ve
I2CEMDR.FCM), `i2c.h/.c`, `spi.h/.c`, `hw_ints.h`, `hw_memmap.h`, `sysctl.h` (CPUSEL6/7). TRM (SPRUII0)
okunamadı; davranış driverlib açıklamalarından ve bilinen C2000 I2C/SPI davranışından. TI'nin
`i2c.c` ve `spi.c`'si değiştirilmeden modellere karşı çalışır (`tests/test_i2c_spi_driverlib.cpp`).

| No | Konu | Varsayım | Doğrulanacak kaynak |
|---|---|---|---|
| A-I2C1 | Reset değerleri | I2CSTR 0x0410 (XSMT, XRDY), I2CSAR 0x03FF, I2CEMDR 0x0001, diğerleri 0. IRS = 0: I2CSTR reset değerine döner, aktarım bırakılır (hedef seçiliyse hatta STOP gönderilir), FIFO'lar kendi reset bitleriyle | TRM register tabloları |
| A-I2C2 | SCL hızı | Modül saati SYSCLK / (IPSC + 1); SCL periyodu = (IPSC + 1) x (ICCL + d + ICCH + d) / SYSCLK, d = 7 (IPSC 0), 6 (IPSC 1), 5 (diğer). 7-12 MHz modül saati sınırı denetlenmez | driverlib I2C_initController ile aynı formül |
| A-I2C3 | Faz süreleri | START + adres + ACK 10 SCL periyodu, veri baytı + ACK 9, STOP 1; tekrarlı START da 10. Hat işlemi fazın sonunda (i2c_link I2C3) | TRM zamanlama |
| A-I2C4 | ARDY ve bayrak silme | ARDY: tekrarsız kipte I2CCNT bayt bitince (STP olsun olmasın), tekrar kipinde her gönderilen bayttan sonra, NACK'te; yeni START ile silinir. 1 yazarak silinenler: ARBL, NACK, ARDY, RRDY, SCD, BYTESENT (F2838x), NACKSNT, SDIR, AAS. RRDY DRR okununca, XRDY DXR yazılınca silinir. BB STOP ile silinir | driverlib I2C_clearStatus; TRM |
| A-I2C5 | Temel kesme ve I2CISRC | Etkin bir bayrak yükselince bekleyen olur; ISRC bekleyenlerin en öncelikli kodunu (1 ARBL .. 7 AAS) okunana kadar tutar; okuma o kodu bırakır, ARBL/NACK/SCD bayrağını da siler; bekleyen kaldıysa hat yeniden darbe verir. Bayrak 1'de kalsa da (ör. ARDY) yeniden bekleyen olmaz: ancak silinip yeniden kurulursa | driverlib I2C_getInterruptSource |
| A-I2C6 | Dijital geri döngü (DLB) | Modül kendi hedefidir: her faz ACK alır, gönderilen baytlar DRR'ye / RX FIFO'ya döner, dış hatta işlem yok. Alıcı kipinde DLB okuması 0xFF | TRM; TI i2c_ex1_loopback |
| A-I2C7 | SCL tutma | Gönderecek bayt yoksa (DXR boş / TX FIFO boş) denetleyici SCL'yi tutar, XSMT = 0; yazılınca devam eder. Alınan bayt için yer yoksa (RRDY 1 / RX FIFO dolu) bayt kaydırma registerında bekler, RSFULL = 1, DRR okununca devam eder | TRM |
| A-I2C8 | Alıcı ACK'i | Tekrarsız kipte STP kuruluyken son bayta NACK; tekrar kipinde STP kurulduktan sonraki bayta NACK; NACKMOD sonraki bayta NACK verir ve silinir. NACK gönderilince NACKSNT | TRM |
| A-I2C9 | Tahkim kaybı | Hat (i2c_bus) arb_lost derse ARBL, MST ve STP silinir, aktarım biter. Hedef (slave) kipine geçiş modellenmez | i2c_link I2C6 |
| A-I2C10 | Hedeften NACK | Adres ya da veri NACK alırsa aktarım durur, NACK + ARDY; STP kuruluysa STOP üretilir, değilse hat tutulur (yazılım STP ya da STT yazar). MST STOP ile silinir: her yeni ileti için I2C_setConfig gerekir | TRM; TI EEPROM örnekleri NACK'te STOP gönderir |
| A-I2C11 | Pinler | I2C ve SPI çerçeve seviyesinde: GPIO pin mux'u (SDAx/SCLx, SPISIMO ...) denetlenmez, pin telleri sürülmez | Model kapsamı |
| A-I2C12 | Modellenmeyenler | Hedef (slave) kipi (STT + MST = 0 olay verir, aktarım başlamaz), 10 bit adres (XA: alt 7 bit kullanılır), FDF, STB, 8'den farklı BC (hatta tam bayt), EMDR'nin XRDY/ARDY etkisi, I2CA yüksek öncelikli kesme (PIE 1.9) | — |
| A-SPI1 | Reset değerleri | SPIFFTX 0xA000, SPIFFRX 0x201F, diğerleri 0. SPISWRESET = 0: OVERRUN, INT_FLAG, BUFFULL silinir, kaydırılan karakter bırakılır | TRM register tabloları; driverlib SPI_clearInterruptStatus INT_FLAG'i SPISWRESET'i 0/1 yaparak siler |
| A-SPI2 | Saat kipleri | Motorola kipi = (CLKPOLARITY << 1) \| !CLK_PHASE: POL0PHA1 = mod 0, POL0PHA0 = mod 1, POL1PHA1 = mod 2, POL1PHA0 = mod 3 (C2000 "gecikmeli" faz = örnekleme ilk kenarda) | TRM saat şeması tablosu |
| A-SPI3 | SPISTE ve cs_begin/cs_end | SPISTE, ardışık karakterler arasında boşluk olmadıkça (TXBUF'ta ya da TX FIFO'da bekleyen karakter, TXDLY = 0) aktif kalır: ilk karakter cs_begin, sırada karakter kalmayınca ya da TXDLY > 0 iken cs_end | TRM; spi_link SP2 |
| A-SPI4 | INT_FLAG | FIFO kapalıyken her karakter sonunda INT_FLAG; okunmamışken yeni karakter OVERRUN. SPIRXBUF okuması INT_FLAG'i siler, SPIRXEMU silmez. FIFO açıkken INT_FLAG kullanılmaz, kesme RXFFINT/TXFFINT'ten | driverlib spi.h |
| A-SPI5 | Kaydırma registerı | Gönderilen veri SPIDAT'ta sola dayalı, alınan bitler alttan girer: SPIRXBUF = (SPIDAT << n) \| MISO (n < 16 iken üst bitlerde gönderilen sözcüğün kalanı). TALK = 0'da SIMO sürülmez (hepsi 1) | TRM; driverlib SPI_pollingNonFIFOTransaction sola dayalı yazar |
| A-SPI6 | Hız ve FIFO | SPICLK = LSPCLK / (SPIBRR + 1), SPIBRR 0..2 -> LSPCLK / 4. TXDLY: FIFO'dan gelen ardışık sözcükler arasında TXDLY SPICLK. TXFFINT TXFFST <= TXFFIL, RXFFINT RXFFST >= RXFFIL; dolu RX FIFO'ya gelen sözcük kaybolur, RXFFOVF. FIFO bayrağı silinip koşul sürerse yeni kesme darbesi | driverlib SPI_setBaudRate, SPI_setFIFOInterruptLevel |
| A-SPI7 | Modellenmeyenler | Çevre (slave) kipi, 3 telli kip (TRIWIRE), yüksek hız kipi zamanlaması (HS_MODE), STEINV, emülasyon durdurma (FREE/SOFT saklanır), SPICLK kenar zamanlaması (çerçeve seviyesi) | — |
