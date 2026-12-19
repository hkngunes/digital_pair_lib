# Watchdog (WDT0, WDT1): kaynaklar ve varsayımlar

TI veri sayfası (SPMS376E) PDF'i bu ortamdan indirilemedi. Register haritası TivaWare'den; davranış
ayrıntıları veri sayfasının 12. bölümünün hatırlanan hâlidir (**W-n**).

## Kaynaklar (doğrulanan)
- TivaWare `inc/tm4c123gh6pm.h`: WDT0 0x40000000, WDT1 0x40001000; LOAD 0x000, VALUE 0x004, CTL 0x008
  (WRC bit 31, INTTYPE bit 2, RESEN bit 1, INTEN bit 0), ICR 0x00C, RIS 0x010, MIS 0x014, TEST 0x418
  (STALL bit 8), LOCK 0xC00 (anahtar 0x1ACCE551, okuma 1 = kilitli). `INT_WATCHDOG` = 34 → NVIC 18, iki
  watchdog ortak.
- TivaWare `driverlib/watchdog.c`: kesme temizleme ICR'ye yazarak, kilit açma anahtarı, STALL kullanımı.

## Varsayımlar
| No | Konu | Modeldeki davranış |
|---|---|---|
| W-1 | Yeniden yükleme | LOAD yazımı ve ICR'ye herhangi bir yazma sayacı LOAD değerine yükler |
| W-2 | Zaman aşımı | Sayaç 0'a ulaşınca: RIS temizse set edilir; RIS zaten set ve RESEN=1 ise reset isteği. Her iki durumda LOAD'dan yeniden yüklenip devam edilir |
| W-3 | LOAD = 0 | Her çevrimde zaman aşımı sayılır (en az 1 çevrim) |
| W-4 | INTEN | Bir kez 1 yazılınca yalnız resetle temizlenir; sayaç yalnız INTEN=1 iken çalışır. INTTYPE ve RESEN serbestçe yazılır |
| W-5 | NMI | INTTYPE=1 iken kesme NVIC yerine `nmi` seviye çıkışına gider |
| W-6 | WDT1 WRC | Her WDT1 yazmasından sonra `wrc_cycles` (varsayılan 4) WDT1 saat çevrimi WRC=0. Bu sürede gelen yazma kabul edilir ve uyarı olayı üretilir (`drop_busy_writes` ile atılabilir). Gerçek süre veri sayfasında sayı olarak verilmiyor |
| W-7 | Kimlik registerları | PeriphID4..7 = 0, ID0..3 = 05 18 18 01, PCellID = 0D F0 05 B1 |
| W-8 | Kilit | Kilitliyken LOCK dışındaki tüm yazmalar (ICR dahil) yok sayılır. Bu yüzden kilitli watchdog'u besleyen kod önce kilidi açmalıdır |
| W-9 | WDT0'da WRC | WDT0'da bit 31 her zaman 0 okunur |

## Değişiklik geçmişi
- 2026-12-18: ilk sürüm.
