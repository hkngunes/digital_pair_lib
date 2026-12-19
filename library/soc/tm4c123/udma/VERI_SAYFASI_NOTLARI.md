# µDMA: kaynaklar ve varsayımlar

TI veri sayfası (SPMS376E, bölüm 9) PDF'i bu ortamdan indirilemedi. Register haritası, kontrol
sözcüğü alanları ve kanal eşleme tablosu TivaWare'den; davranış ayrıntıları veri sayfasının ve ARM
PL230 TRM'sinin hatırlanan hâlidir (**D-n**). Veri sayfası elde edilince bu maddeler gözden geçirilmeli.

## Kaynaklar (doğrulanan)
- TivaWare `inc/tm4c123gh6pm.h`: taban 0x400FF000; STAT 0x000 ... ERRCLR 0x04C, CHASGN 0x500, CHIS 0x504,
  CHMAP0..3 0x510..0x51C; STAT.DMACHANS [20:16], STATE [7:4], MASTEN 0; CTLBASE [31:10];
  CHCTL: DSTINC 31:30, DSTSIZE 29:28, SRCINC 27:26, SRCSIZE 25:24, ARBSIZE 17:14 (1..1024),
  XFERSIZE 13:4 (eksi 1), NXTUSEBURST 3, XFERMODE 2:0 (0 stop .. 7 alt. çevre birimi SG).
  `INT_UDMA` = 62 → NVIC 46, `INT_UDMAERR` = 63 → NVIC 47.
- TivaWare `driverlib/udma.c`: kontrol tablosu yerleşimi (birincil + 0x200 alternatif, kanal başına
  16 bayt), bitiş işaretçisi = başlangıç + bayt − 1, SG birincil yapısı (kaynak sonu = son görevin
  boş sözcüğü, hedef sonu = alternatif yapının boş sözcüğü, ARB 4, 4·görev − 1 sözcük),
  `uDMAChannelSizeGet` / `ModeGet`'in "bitti" yorumu (XFERSIZE ve XFERMODE ikisi de 0),
  `uDMAChannelAssign` (CHMAPn'de kanal başına 4 bit).
- TivaWare `driverlib/udma.h`: `UDMA_CHn_*` eşleme tablosu.

## Varsayımlar
| No | Konu | Modeldeki davranış |
|---|---|---|
| D-1 | Kanal eşleme | `udma.h` tablosu TM4C123 ve TM4C129'u birlikte veriyor. ETH, EPI, LPC, I2C, GPIO G..Q, Timer 6/7, AES/DES/SHA çıkarıldı; kod 4 her kanalda yalnız yazılım; kanal 31 ayrılmış. Kalan girişler veri sayfası Tablo 9-1 ile karşılaştırılmalı (özellikle kanal 2..7 kod 0 = USB0 EP2/EP3) |
| D-2 | Geçersiz yapı | XFERMODE = stop olan yapı istek alınca: aktarım yok, tamamlanma (done/CHIS) ve kanal kapanır. Ping-pong'da diğer yarı stop ise o yarı bitince kanal kapanır (`ping_pong_end` uyarısı) |
| D-3 | DMACHASGN | Eski görünüm: okuma bit n = CHMAP kodu 1; yazma bit n = 0/1 → kod 0/1 |
| D-4 | SWREQ | Kapalı (ENASET=0) kanala gelen yazılım isteği düşürülür ve uyarı olayı üretilir |
| D-5 | Scatter-gather | Birincil yapı her hakemlikte bir görevi (4 sözcük) alternatife kopyalar; hedef indeksi 4'te bir sarar. Bellek SG: tek istek tüm listeyi bitirir. Çevre birimi SG: kopyadan hemen sonra (yeni istek beklemeden) görev çalışır, sonraki görev için yeni istek gerekir |
| D-6 | DMASTAT.STATE | Hep 0 (idle) okunur; model hakemliği tek adımda yapar |
| D-7 | DMAWAITSTAT | Sabit 0x03C3CF00 (tekli istek destekleyen kanallar); davranışı etkilemez |
| D-8 | Kimlik registerları | PL230 değerleri: PeriphID4 0x04, ID0..3 30 B2 0B 00, PCellID 0D F0 05 B1 |
| D-9 | Zamanlama | Hakemlik süresi = veri yolu gecikmeleri + (arb_overhead_cycles + element_cycles·n) sistem saati. Varsayılan 4 + 1·n; gerçek değer ölçülmedi. CPU ile veri yolu çekişmesi modellenmedi |
| D-10 | Adres hizalama | Öğe adresi = bitiş − (kalan−1)·artış, öğe boyutuna hizalanır (TivaWare bitiş işaretçisini son bayta koyar) |
| D-11 | USEBURST otomatik temizleme | Basic/ping-pong'da kalan öğe sayısı 2^R'den azsa USEBURST kendiliğinden temizlenir (kalanlar tekli istekle gelebilsin) |
| D-12 | NXTUSEBURST | Çevre birimi SG'de alternatif görev biterken o görevin kontrol sözcüğünde NXTUSEBURST varsa USEBURST set edilir |

## İstek kuralı ve çevre birimleri
Kural R1..R6: `library/common/PROPOSALS_udma_hib.md` P-1, yerel kopya `include/dt/dma/dma_request.hpp`.
Var olan modellerin durumu (2026-12-18):

| Çevre birimi | Çıkış | Bağlantı | Eksik |
|---|---|---|---|
| ADC0/1 | `dma_req[0..3]` darbe (V-24) | `req[adcN_ssK]` | done girişi yok: kartta IrqMerge ile SS kesme hattına |
| GPTM / wide | `dma_req_a/b` darbe (T-12) | `req[timerNa]`, `req[wtimerNa]` | aynı |
| GPIO A..F | `dma_req` seviye (G-9) | `req[gpioX]` | aynı |
| UART0..7 | `dma_rx_req/dma_tx_req` seviye, tekli istek (U-13) | **`sreq[uartN_rx/tx]`** | burst isteği (IFLS eşiği) yok: USEBURST=1 ile kurulan kanal hiç çalışmaz; TivaWare varsayılanı (USEBURST kapalı) tekli isteklerle çalışır ama yavaştır |
| SSI0..3 | `dma_rx_req/dma_tx_req` seviye, tekli (S-13) | **`sreq[ssiN_rx/tx]`** | aynı (burst yok) |
| USB0 | model yok | — | — |
| I2C | TM4C123'te µDMA yok | — | — |

## Değişiklik geçmişi
- 2026-12-18: ilk sürüm.
