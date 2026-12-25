# TM4C123GH6PM sistem kontrol: kaynaklar, doğrulama ve varsayımlar

## Kaynaklar

| Kısa ad | Belge | Ne alındı |
|---|---|---|
| SVD | TI CMSIS SVD `TM4C123GH6PM.svd` (sürüm 12591, cmsis-svd-data deposu) | Register listesi, ofsetler, bit alanları ve alan değer adları |
| TW | TivaWare 2.1.0.12573 `inc/hw_sysctl.h`, `driverlib/sysctl.c`, `driverlib/sysctl.h` | XTAL kod tablosu, `SysCtlClockSet/Get` dizileri, PLL formülü, `SysCtlPeripheralReady` (PR), `SysCtlReset` (AIRCR.SYSRESETREQ), DID sınıf/parça kodları, SLPPWRCFG/LDO ofsetleri |
| UG | EK-TM4C123GXL kullanıcı kılavuzu SPMU296, bölüm 2.2.3 ve 2.2.4 | 16 MHz ana kristal (Y2), 32.768 kHz hibernation kristali (Y1), reset kaynakları (güç, RESET düğmesi, ICDI) |
| DS | TM4C123GH6PM veri sayfası SPMS376E (Rev. E, 2014) | **Bu ortamdan indirilemedi** (ti.com proxy tarafından engelli). WebFetch yalnızca içindekiler tablosunu verdi: bölüm 5 register adları/ofsetleri ve tablo başlıkları SVD ile tutarlı |

Veri sayfasının gövdesi okunamadığı için aşağıdaki A-n maddeleri ya hafızadan ya da TivaWare
davranışından çıkarıldı. **Hepsi veri sayfasıyla veya kartın kendisiyle doğrulanmalı.**

## Kartla doğrulama (önerilen, 10 dakika)

LaunchPad'i CCS veya OpenOCD ile bağlayıp reset sonrası şu adresleri okuyun ve
`manifest.yaml` parametrelerini gerekirse güncelleyin:

| Adres | Register | Model varsayılanı | Parametre |
|---|---|---|---|
| 0x400FE000 | DID0 | 0x18050102 (kart) | `did0` |
| 0x400FE004 | DID1 | 0x10A1606E | `did1` |
| 0x400FE008, 0x400FE010..0x400FE02C, 0x400FE190 | DC0..DC9 | DC0 0x007F007F, DC1 0x13332FFF, DC2 0x030FF337, DC3 0xBFFF8FFF, DC4 0x0004F03F (kart); DC5..DC9 0 (okunmadı) | `dc0`..`dc9` |
| 0x400FE05C | RESC (güç verdikten hemen sonra) | 0x00000002 | `resc_after_por` |
| 0x400FE060 | RCC | 0x078E3AD1 | `rcc_reset` |
| 0x400FE070 | RCC2 | 0x07C06810 | `rcc2_reset` |
| 0x400FE144 | DSLPCLKCFG | 0x07800000 | `dslpclkcfg_reset` |
| 0x400FE06C | GPIOHBCTL | 0x00007E00 (kart) | `gpiohbctl_reset` |
| 0x400FE160/164 | PLLFREQ0/1 (XTAL=16 MHz yazıldıktan sonra) | 0x00000032 / 0x00000001 | model hesaplar (A-6) |

## Doğrulanmış davranış (kaynağıyla)

- Register ofsetleri ve alanlar: SVD. Kart başına modül sayıları (PP register'ları): veri sayfası özellik listesi (2 WDT, 6+6 zamanlayıcı, 6 GPIO portu, 8 UART, 4 SSI, 4 I2C, 2 CAN, 2 ADC, 1 ACMP, 2 PWM, 2 QEI, USB, uDMA, HIB, EEPROM).
- XTAL kodu → frekans: TW `g_pui32Xtals` (0x15 = 16 MHz).
- Sistem saati formülü: TW `SysCtlClockGet`: PLL kullanılırken bölücü her zaman uygulanır; DIV400=1 ise 400 MHz / ((SYSDIV2:LSB)+1), değilse 200 MHz / (SYSDIV+1); BYPASS iken osilatör / (SYSDIV+1) yalnız USESYSDIV=1 ise. RCC2.USERCC2=1 iken OSCSRC2/BYPASS2/PWRDN2/SYSDIV2 RCC'dekileri geçersiz kılar.
- PLL frekans formülü: fVCO = fXTAL / ((Q+1)(N+1)) × (MINT + MFRAC/1024), PLLFREQ0/1 salt okunur (TW).
- `SysCtlClockSet` sırası (MISC ile MOSCPUP/PLLL temizleme, RIS.MOSCPUPRIS ve PLLSTAT.LOCK yoklama) ve Valvano `PLL_Init` (RIS.PLLLRIS yoklama) değiştirilmeden modelde çalışıyor: `tests/firmware_sequences.hpp`.
- MISC: okuma RIS & IMC, 1 yazmak RIS bitini siler (TW kullanım şekli). RESC: TW `SysCtlResetCauseClear` `&= ~neden` yazar.
- PRx: `SysCtlPeripheralReady` PR tabanından bit okur.
- Yazılım sistem reseti: AIRCR.SYSRESETREQ (TW `SysCtlReset`); bu bit CPU'dadır, sysctl yalnız `sysresetreq` darbesini alır.
- LaunchPad: 16 MHz Y2, 32.768 kHz Y1, RST kaynakları (UG).

## Varsayımlar (A-n)

| No | Konu | Model ne yapıyor | Neden / doğrulama |
|---|---|---|---|
| A-1 | Reset değerleri | RCC 0x078E3AD1, RCC2 0x07C06810, DSLPCLKCFG 0x07800000, MOSCCTL 0, GPIOHBCTL 0x7E00, güç açılışında RESC = POR | **Kartta doğrulandı (2026-12-25)**, RESC dışında: kayıt RESET düğmesiyle alındı (RESC = EXT) |
| A-2 | PLL kilidi | Güç, referans kaynağı veya XTAL değişince kilit düşer, `pll_lock_s` (100 µs) sonra LOCK=1 ve RIS.PLLLRIS=1. PLLLRIS yalnız MISC ile silinir. USB PLL MOSC'tan beslenir | Süre doğrulanmadı (DS Tablo 24-13) |
| A-3 | Kilit öncesi PLL seçimi | BYPASS=0 ama kilit yoksa sistem PLL girişindeki osilatörle çalışır, `config_warning` olayı | Gerçek çip davranışı doğrulanmadı; normal firmware zaten kilidi bekliyor. MOSC açılış süresi `mosc_startup_s` (1 ms) yalnız MOSCPUPRIS'i geciktirir, saat hemen kullanılır |
| A-4 | Eski register'lar | RCGC0-2, SCGC0-2, DCGC0-2, SRCR0-2 yeni RCGCxxx/SRxxx bitlerinin görünümü (iki yönde). RCGC0 ADCxSPD ve COMP1 bitleri yalnız saklanır | DS bunları uyumluluk için tutar; COMP1'in karşılığı yok (tek ACMP modülü) |
| A-5 | PR gecikmesi | RCGC biti 1 → `pr_delay_cycles` (3) sistem saati sonra PR=1. RCGC 0 veya SR 1 → PR hemen 0. PR uyku kapılarını değil RCGC'yi izler | Çevrim sayısı doğrulanmadı |
| A-6 | PLLFREQ değerleri | 16 MHz için MINT=50, N=1 (yaygın bilinen değer). Diğer kristaller için N = ceil(fXTAL/8 MHz)−1, MINT/MFRAC 400 MHz'i verecek şekilde. XTAL kodu 0x06'dan küçükse PLL kilitlenmez | 16 MHz satırı **Kartta doğrulandı (2026-12-25)** (PLLFREQ0 0x32, PLLFREQ1 0x1). Diğer kristaller DS bölüm 5 PLL tablosu ile karşılaştırılmalı |
| A-7 | Kimlik ve yetenek register'ları | DID0, DID1, DC0..DC4 ve SYSPROP karttan; DC5..DC9, NVMSTAT = 0 | DID0, DID1, DC0..DC4, SYSPROP **Kartta doğrulandı (2026-12-25)**; DC5..DC9 ve NVMSTAT okunmadı. DID0'ın revizyon alanı (1.2) ilk sürümle aynıydı, fark bit 27'de; bu yüzden değerler kart dosyasında değil modelin varsayılanında. DID0 CLASS=0x05 ve DID1 PRTNO=0xA1 TW ile doğru. DC1.MINSYSDIV=2 olduğu için TivaWare `SysCtlClockGet()` 80 MHz'de 66666666 döner (TivaWare'in TM4C123'te bilinen davranışı olarak hatırlanıyor, doğrulanmadı) |
| A-8 | LFIOSC | Sabit 30 kHz | Gerçekte geniş tolerans; TW ±%30 diyor |
| A-9 | PIOSC kalibrasyonu | PIOSCCAL.CAL → 32.768 kHz varsa PIOSCSTAT.CR = geçti, yoksa başarısız; DT = 0x40. Frekans değişmez | Modelin sadeleştirmesi |
| A-10 | MOSC doğrulama hatası | MOSCCTL.CVAL=1 iken kristal yok/durdu → RIS.MOFRIS. MOSCIM=0 → RESC.MOSCFAIL ile sistem reseti; MOSCIM=1 → kesme ve MOSC yerine PIOSC | DS'deki tam sıra doğrulanmadı |
| A-11 | Derin uyku saati | DSLPCLKCFG.O (0 = çalışma osilatörü, PLL kapalı; 1 PIOSC; 3 LFIOSC; 7 32.768 kHz), D bölücü; ACG=1 ise uyku/derin uykuda SCGC/DCGC kapıları | Sadeleştirilmiş |
| A-12 | MOSCDIS | MOSC, MOSCDIS=0 olduğunda **veya** sistem/PLL kaynağı olarak seçildiğinde çalışır | Valvano `PLL_Init` MOSCDIS'i hiç silmiyor ve gerçek kartta 80 MHz veriyor; bu çalışan ikili dosyalar için gerekli |
| A-13 | Kesme numarası | Sistem kontrol kesmesi NVIC girişi 28 | Hafızadan; DS Tablo 2-9 ile doğrulanmalı |
| A-14 | Erişim genişliği | 8/16/32 bit erişim (RegTarget varsayılanı); ayrılmış ofsetler bus fault (`reserved_reads_zero` ile değiştirilebilir) | DS'de ayrılmış alan davranışı okunmadı |
| A-15 | Yalnız saklanan register'lar | PBORCTL, SLPPWRCFG, DSLPPWRCFG, LDOSPCTL, LDODPCTL değer tutar, etkisi yok. BOR ve VDDA olayları modellenmez | Kapsam dışı (güç) |
| A-16 | GPIOHBCTL üst bitleri | Reset değeri 0x7E00; bit 5:0 yazılabilir, üst bitler salt okunur sayılır | Reset değeri **Kartta doğrulandı (2026-12-25)**; üst bitlerin yazmaya tepkisi bakılmadı |
| A-17 | PP bloğundaki boşluklar | 0x300..0x35C arasında bu çipte olmayan modüllerin PP adresleri (PP4, 9, 11, 12, 18..21) 0 okunur, bus fault yok | **Kartta doğrulandı (2026-12-25)**. Öteki bloklardaki (SR, RCGC, PR ...) ayrılmış adresler hâlâ A-14 |

## Bilinen sınırlar

- Saat değişimleri işlevseldir (C1): frekans anında değişir, PLL geçiş titreşimi yok.
- Saati kapalı bir çevre birimine erişimin bus fault vermesi çevre biriminin işidir (GPIO bunu `clk_en` ile yapıyor). Sysctl yalnız `clk_en` çıkışını verir.
- Hibernation modülünün kendisi (RTC, HIB register'ları) bu bileşende değildir; OSCSRC2=7 için 32.768 kHz'nin her zaman var olduğu kabul edilir.
- AddressSanitizer ile SystemC iş parçacıkları (QuickThreads yığın değişimi) birlikte çalışmıyor; SystemC testi UBSan ile, çekirdek testleri ASan+UBSan ile temiz.
