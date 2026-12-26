# GPTM (timer0..5, wtimer0..5): kaynaklar ve varsayımlar

TI veri sayfası (SPMS376E) PDF'i bu ortamdan indirilemedi (ti.com ve utexas.edu proxy 403).
Bu yüzden register haritası TivaWare başlıklarından alındı; davranış ayrıntıları veri sayfasının
11. bölümünün hatırlanan hâlidir ve aşağıda **T-n** ile işaretlidir. PDF yüklenirse önce bunlar
kontrol edilmeli.

## Kaynaklar (doğrulanan)
- **K-1** TivaWare `inc/tm4c123gh6pm.h` (GitHub aynası yuvadm/tiva-c): 12 bloğun taban adresleri,
  register ofsetleri, TM4C123'e özgü bit maskeleri (TCACT, TnCINTD, DMA-done, DMAEV/ADCEV/CC yok),
  `INT_x` vektör numaraları (IRQ = vektör - 16): T0A 19, T0B 20, T1A 21, T1B 22, T2A 23, T2B 24,
  T3A 35, T3B 36, T4A 70, T4B 71, T5A 92, T5B 93, WT0A 94 ... WT5B 105.
- **K-2** TivaWare `inc/hw_timer.h`: GPTMCFG değerleri (0 / 1 / 4), TnMR, CTL, SYNC alanları
  (timer0..5 bit 1:0 .. 11:10, wtimer0..5 bit 13:12 .. 23:22), PP.SIZE.
- **K-3** TivaWare `driverlib/timer.c`: 64-bit yükleme/eşleşme yazma sırası (önce TBILR/TBMATCHR,
  sonra TAILR/TAMATCHR), 64-bit okuma (TBR, TAR, TBR), `TimerSynchronize` yalnız TIMER0_BASE,
  PWM yapılandırması = TnMR periyodik + TnAMS.

## Varsayımlar (veri sayfasıyla doğrulanmalı)
| No | Konu | Modeldeki davranış |
|---|---|---|
| T-1 | Sıfırlama değerleri | TAILR/TAMATCHR/TAR/TAV 0xFFFFFFFF; TB* 0xFFFF (16/32) veya 0xFFFFFFFF (geniş); RTCPD 0x7FFF; diğerleri 0. **Kartta doğrulandı (2026-12-25)**: Timer0 CFG, TAMR, CTL, TAILR, TBILR, TAR ve WTimer0 TAILR, TBILR (2026-12-26). Ötekiler okunmadı |
| T-2 | Ön bölücü | Tek atış/periyodik **aşağı** sayımda gerçek bölücü (periyot = (ILR+1)*(PR+1)); yukarı sayım, kenar, PWM modlarında sayacın üst bitleri (uzatma). TnILD=0 iken aşağı sayımda ILR yazımı sayacı hemen yükler; TnILD=1 iken sonraki zaman aşımında |
| T-3 | TnR / TnV biçimi | 16-bit modda bit 23:16 = ön bölücü, 15:0 = sayaç; geniş bölünmüş modda TnR/TnV 32-bit sayaç, ön bölücü TnPV'de. TnV yazmak sayacı yükler. TnSNAPS: zaman aşımı anındaki değer TnR'ye kilitlenir. Birleşik 16/32'de TBR = sayacın üst 16 biti |
| T-4 | TnEVENT = 2 | Ayrılmış; pozitif kenar gibi davranır |
| T-5 | Kenar modları | Kenar sayma aşağı: eşleşmede CnMRIS, ILR yeniden yüklenir ve TnEN temizlenir. Yukarı: eşleşmede CnMRIS, sayaç 0'a döner ve devam eder. Kenar zamanı: serbest sayaç, sarmada TnTORIS de set olur |
| T-6 | RTC | TAEN ile sayaç 1'den başlar, 32768 giriş çevriminde 1 artar; eşleşmede RTCRIS. TAILR yazımı sayacı o değere yükler. RTCPD = 0x7FFF - ön bölücü konumu |
| T-7 | RTC saati | 32.768 kHz kare dalganın çift CCP pininden geldiği varsayılır; `rtc_clk_hz` saat portu olarak modellendi (pin seviyesinde değil) |
| T-8 | PWM | Aşağı sayım, yeniden yüklemede çıkış 1, MATCH'e girişte 0. MATCH = ILR: hep 0. MATCH > ILR: TnPLO=1 ise hep 1, değilse hep 0. TnPWML çıkışı tersler. TnPWMIE: TnEVENT'e uyan PWM kenarında CnERIS. Devre dışıyken ya da PWM dışı modda çıkış 0 |
| T-9 | Tetik bekleme / papatya zinciri | TnWOT=1: TnEN sonrası tetik beklenir. B, aynı bloğun A zaman aşımıyla; A, `trig_in` (önceki bloğun `trig_out`) ile başlar. `trig_out`: bölünmüşte B, birleşikte A zaman aşımı |
| T-10 | 64-bit yazma kilidi | Geniş birleşik modda TBILR/TBMATCHR yazımı bir tutma register'ına gider, ancak TAILR/TAMATCHR yazılınca uygulanır; arada başka register yazılırsa WUERIS set olur ve üst kelime uygulanmaz. **Kartta doğrulandı (2026-12-25)**: TAILR, TBILR, CTL sırasında üst kelime 0 okundu (0xF değil). 2026-12-26 kaydı (`timer.wtimer0_write_order`) ayrıntıyı da doğruladı: resetten sonra 0xFFFFFFFF olan TBILR, tek başına TAILR yazılınca 0 okunuyor (tutma register'ı 0), ardından yazılan TBILR geri okunmuyor ve WUERIS set oluyor. Kartta bakılmadı: eşleşme (TxMATCHR) tarafı |
| T-11 | WUE kesmesi | A hattına (irq_a) bağlı |
| T-12 | µDMA isteği | Her ham olayda (RIS biti set edilen her an) ilgili yarının `dma_req` darbesi; TM4C123'te ayrı DMA olay maskesi yok |
| T-13 | GPTMSYNC | Okuma 0. Seçili yarıda kesmesiz zaman aşımı eylemi: tek atış/periyodik/kenar modlarında sayaç başlangıç değerine yüklenir; PWM'de sayaç yüklenir, çıkış değişmez; RTC'de değişmez |
| T-14 | Saati kapalı blok | Erişim GENERIC_ERROR (diğer TM4C123 modelleriyle aynı); sayaçlar durur, durum korunur |
| T-15 | GPTMPP | Geniş bloklarda da 0 okunur. **Kartta doğrulandı (2026-12-25)**: WTIMER0 PP = 0 (ilk sürüm 1 veriyordu) |

Ayrıca: devre dışı bırakılıp yeniden etkinleştirilen zamanlayıcı kaldığı yerden **devam etmez**, başlangıç
değerinden yeniden başlar (veri sayfasındaki "etkinleştirmede sayaç değerleri" tablosuna göre).

## Değişiklik geçmişi
- 2026-12-18: ilk sürüm (çekirdek, SystemC sarmalayıcı, manifest, testler).
- 2026-12-25: gerçek kart kaydına göre T-10 (üst kelime yalnız TAILR ile) ve T-15 (PP = 0) düzeltildi.
