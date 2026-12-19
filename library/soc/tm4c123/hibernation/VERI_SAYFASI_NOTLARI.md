# Hibernation: kaynaklar ve varsayımlar

TI veri sayfası (SPMS376E, bölüm 7) PDF'i bu ortamdan indirilemedi. Register haritası ve bit alanları
TivaWare'den; davranış ayrıntıları veri sayfasının hatırlanan hâlidir (**H-n**).

## Kaynaklar (doğrulanan)
- TivaWare `inc/tm4c123gh6pm.h`: taban 0x400FC000; RTCC 0x000, RTCM0 0x004, RTCLD 0x00C, CTL 0x010,
  IM 0x014, RIS 0x018, MIS 0x01C, IC 0x020, RTCT 0x024, RTCSS 0x028, DATA 0x030. HIBCTL: WRC 31,
  OSCDRV 17, OSCBYP 16, VBATSEL 14:13 (1.9/2.1/2.3/2.5 V), BATCHK 10, BATWKEN 9, VDD3ON 8, VABORT 7,
  CLK32EN 6, PINWEN 4, RTCWEN 3, HIBREQ 1, RTCEN 0. IM/RIS/MIS/IC: WC 4, EXTW 3, LOWBAT 2, RTCALT0 0.
  RTCSS: RTCSSM 30:16, RTCSSC 14:0. RTCT: TRIM 15:0. `INT_HIBERNATE` = 59 → NVIC 43.
- TivaWare `driverlib/hibernate.c`: her yazmadan sonra `_HibernateWriteComplete()` (WRC=1 bekle);
  `HibernateIsActive()` = CLK32EN; `HibernateRTCSet` yazımı RTCLD üzerinden; TM4C129'a özgü
  HIBLOCK (0x360) yazmaları TM4C123'te ayrılmış ofsete düşer (`reserved_access: raz` ile zararsız).

## Varsayımlar
| No | Konu | Modeldeki davranış |
|---|---|---|
| H-1 | HIBDATA | 16 sözcük (0x030..0x06F). VBAT güç açılışında 0 (gerçekte belirsiz) |
| H-2 | Yazma süresi | Her yazma 3 adet 32.768 kHz periyodu (≈91.6 µs) sürer; bu sürede WRC=0. Değer yazma anında uygulanır, HIBREQ ise yazma tamamlanınca. WRC=0 iken gelen yazma kabul edilir ve uyarı olayı üretilir (`drop_busy_writes` ile atılır). Süre CLK32EN'den bağımsız (nominal saat) |
| H-3 | HIBCTL reset | 0x80002000 (WRC=1, VBATSEL=2.1 V) |
| H-4 | Trim | Her 64 saniyenin sonuncusu RTCT+1 alt saniye sürer; 0x7FFF = trim yok. 64 saniyelik blok RTCLD ve RTCEN/CLK32EN değişiminde yeniden başlar |
| H-5 | Osilatör | CLK32EN'den `osc_startup_s` (varsayılan 0) sonra RTC sayar. OSCBYP/OSCDRV yalnız saklanır |
| H-6 | Pil | BATCHK yazılınca `bat_check_s` sonra VBAT < VBATSEL ise RIS.LOWBAT, BATCHK kendiliğinden temizlenir. Hibernate girişinde BATWKEN ve düşük pil → hemen uyanır. Hibernate sırasında periyodik pil denetimi modellenmedi |
| H-7 | VDD3ON | Hibernate'te `gpio_retain` = true; pin tutma GPIO modelinde henüz yok |
| H-8 | EXTW | WAKE pininin düşen kenarı PINWEN=1 iken RIS.EXTW set eder (çalışırken de); hibernate'teyse uyandırır. Seviye değil kenar |
| H-9 | RTCLD | Yazma RTCC'yi yükler ve alt saniye sayacını sıfırlar; RTCLD okuması 0 |
| H-10 | WAKE pull-up | Model WAKE teline zayıf pull-up sürer (LaunchPad'de SW2 basılınca tel GND'ye çekilir). Kartın harici direnci UG ile doğrulanmalı |
| H-11 | Reset | sysctl `hib_rst` (SRHIB / sistem reseti) pille korunan durumu silmez; yalnız olay üretir (`reset_clears: true` ile VBAT POR gibi davranır) |

## Modellenmeyenler
VABORT / güç kesintisi algılama (VDD modeli yok), hibernate sırasında GPIO tutma, RTC sayacının 2^32
taşması sonrası eşleşme, alt saniye registerının okuma kararlılığı (çift okuma gerekmez).

## Değişiklik geçmişi
- 2026-12-18: ilk sürüm.
