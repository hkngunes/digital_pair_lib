# f28388d_kart: keşif notları ve açık sorular (M7, 2026-12-21)

Kart dosyası: `f28388d_kart.yaml`. Kaynaklar: Hakan'ın parça listesi (fotoğraf, 16 madde; AD780BR
ayrı model değil, ADC referans parametresi), plan belgesi "F28388D emülatörü planı" (Kararlar),
parçaların manifestleri. Kartın şeması yok; TI TMDSCNCD28388D controlCARD temel alındı. Aşağıdaki
her K-xx satırı kart dosyasında `VARSAYILAN` ya da `CIKARIM` olarak işaretli yerin gerekçesidir.

## Varsayımlar

| No | Konu | Varsayım | Neden |
|---|---|---|---|
| K-01 | Kristal | 25 MHz (KESIN) | Hakan, plan Kararlar |
| K-02 | Flash klasörü | `f28388d_kart/flash/{cpu1,cpu2,cm}`; bugün M5 test programları | Kartın kendi `.out`'u yok (plan) |
| K-03 | ADC referansı | AD780BR 3.0 V (`adc_vrefhi_v: 3.0`) | AD780 pin 8 GND'de 3.0 V, boşsa 2.5 V; controlCARD 3.0 V |
| K-04 | Boot pinleri | GPIO72/84 = 1/1, flash'tan açılış | controlCARD boot anahtarı varsayılanı |
| K-05 | CM UART0 | Dışarı çıkan bir seri uç (`cm_uart`) | controlCARD'da yok; test için eklendi |
| K-06 | RS-485/422 | LTC2855 SCI-B, ADM2682E SCI-C, ADM2491E SCI-D; DE/RE sabit açık | Hangi SCI'a, DE/RE hangi GPIO'ya bağlı bilinmiyor |
| K-07 | TPS2420 | 3.3 V ray; IFAULT 2 A, IMAX 5 A, CT 100 nF; PG GPIO42, FLT GPIO43, IMON ADCINA3 (10 kΩ) | Direnç/kapasitör ve pinler bilinmiyor |
| K-08 | TPS3808G01 | Hot-swap çıkışını izler; R1 60.4 kΩ / R2 9.53 kΩ (eşik 2.97 V); CT boş (20 ms); RESET -> XRSn | Bölücü ve CT bilinmiyor |
| K-09 | LTC6993-2 | TRIG GPIO40; süre 100.9 ms; OUT -> MR bağlantısı kapalı | OUT açılışta düşük: MR'ye doğrudan bağlıysa kart hiç açılmaz (testte gösterildi) |
| K-10 | Reset düğmesi | TPS3808 MR'ye | controlCARD'da reset XRSn'e gider; denetleyicili kartlarda genelde MR'ye |
| K-11 | TLV3011 | REF IN-'ye, IN+ 3.3 V rayın yarısı; çıkış GPIO41 (güç düşüş uyarısı) | Görevi ve bağlantısı bilinmiyor |
| K-12 | TMP100 | Adres 0x48 (ADD0/ADD1 GND); CPU1'in I2C-A'sına doğrudan bağlı (M8: `mcu.i2c[0] -> temp.i2c`), hatta başka parça yok | Şema yok. controlCARD varsayımı: kart üstü I2C çevre birimleri SDAA/SCLA'da (I2C-A); TMP100 ADD0/ADD1 GND'de. Pin mux modelde denetlenmiyor (I2C/SPI çerçeve seviyesi). Soru 7 açık |
| K-13 | Cyclone V E | AS x4, MSEL 0x12, MT25QL256 AS flash'ı; auto_restart kapalı | Şema yok; flash içeriği için K-21 |
| K-14 | XO32025 | 25 MHz, FPGA saati | Frekans parça numarasında yok |
| K-15 | LED'ler | LED1 GPIO31, LED2 GPIO34, düşükte yanar | controlCARD |
| K-16 | Glue logic | SN74AC08, SN74LVC2T45, 74LCX244, FXL4T245 kartta, bağlantısız | Hangi sinyallerin geçtiği bilinmiyor |
| K-17 | SCI-A | USB sanal COM portuna (XDS100 FTDI), GPIO28/29 | controlCARD; kartta USB-seri çevirici varsa hangi SCI'a bağlı bilinmiyor |
| K-18 | DSP-FPGA veri yolu | EMIF1, CS2 (C28x kelime adresi 0x100000), 16 bit asenkron | Hakan EMIF1 dedi (2026-12-23); chip select ve genişlik söylenmedi. CS2 en büyük pencere, 16 bit köprünün desteklediği genişlik |
| K-19 | FPGA register haritası | Bayt 0x0000: `ip_regbank` (ID 0xC5A7, SCRATCH0-7), bayt 0x1000: 4 KB RAM | FPGA tasarımı elimizde yok; veri yolu bu örnek bloklarla deneniyor |
| K-20 | Adres hattı ve bekleme | DSP kelime adresi başına bir 16 bit FPGA register'ı (`addr_shift: 1`); FPGA EM1WAIT kullanmıyor (`fpga_wait_cycles: 0`) | 16 bit EMIF'in olağan bağlantısı (EM1BA1 en düşük adres biti); şema yok |
| K-21 | FPGA bitstream'i | `f28388d_kart/fpga/model_tasarim.bin`: modelin kendi biçimi, imaj 0 | Gerçek bitstream yok, olsa da kapı seviyesinde çalıştırılmaz: davranışı `blocks` anlatır, dosya yalnız açılışı (0.56 s) tetikler |
| K-22 | FPGA kesmesinin bacağı | Tek hat, `fpga.irq[0] -> GPIO60` | Şemada/depoda/parça listesinde bilgi yok. XINT her GPIO'dan alınabilir (giriş X-BAR). GPIO60, EMIF1'in 16 bitlik olağan bacaklarının (veri GPIO69-85, denetim/adres GPIO31-52, BA GPIO92-94) ve bu kart dosyasının kullandığı bacakların dışında |
| K-23 | Hangi XINT, hangi kenar | XINT1 (INPUT4, PIE 1.4), yükselen kenar; CPU1 ve CPU2 aynı hattı alır | Kart dosyasında değil, deneme yazılımında (`flash_kesme`) seçili; gerçek yazılım başka XINT ya da kenar seçerse model onu izler. TI örneklerinde ilk seçilen XINT1 |
| K-24 | FPGA tarafı | Aktif yüksek seviye: `IRQ_STATUS & IRQ_ENABLE` sıfır değilken 1; DSP biti silince iner | Örnek register bankasının (`ip_regbank`) davranışı. FPGA açılana kadar hat 0; gerçek FPGA'da bacak o sırada yüksek empedanstır, seviyeyi varsa direnç belirler |

## Modelde olmayanlar (kart dosyasında yorum olarak duruyor)

- I2C ve SPI artık var (M8, c2000_common): TMP100 I2C-A'dan okunuyor. SPI-A..D kartta bir parçaya
  bağlı değil; MT25QL256 FPGA'nın yapılandırma flash'ı olarak kalıyor (MCU'ya bağlıysa söyleyin).
  I2C/SPI çerçeve seviyesinde: GPIO pin mux'u bu birimler için denetlenmiyor.
- İşlemci penceresinde bacak tablosu yok; üç çekirdeğin registerları ve Debug (adım, kesme noktası) var.
- EMIF1: DSP'nin EMIF pinlerinin GPIO mux'u denetlenmiyor, DMA/CLA ile EMIF erişimi yok. Köprü 16 bit; kart 32 bit kullanıyorsa köprüye ek gerekir.
- RS-485 hatlarının karşı düğümü kartta yok; test, hatta ikinci bir düğüm ekleyerek dinliyor.

## İç LLM için: GUNCELLE işaretleri

Kart dosyasında şemasız konmuş her değerin yorumunda `GUNCELLE(K-xx, soru n)` işareti var
(`grep -n GUNCELLE boards/f28388d_kart.yaml`). Şema ya da Hakan'ın cevabı gelince: değeri düzelt,
etiketi `KESIN | <kaynak>` yap, işareti sil, buradaki K-xx satırını güncelle; soru kapandıysa aşağıdan
çıkar. Bütün işaretler silinince dosyanın ilk satırındaki TASLAK kalkar. Kural: `kart-kesif-rehberi.md` bölüm 1.

## Hakan'a sorular (cevaplar gelince kart dosyası düzeltilir)

1. AD780'in pin 8'i GND'de mi (3.0 V) yoksa boş mu (2.5 V)? (K-03)
2. LTC2855, ADM2682E, ADM2491E hangi SCI'lara bağlı; DE/RE pinleri hangi GPIO'lar? (K-06)
3. LTC6993 TRIG hangi GPIO, OUT nereye gidiyor (doğrudan MR mi, arada kapı var mı), RSET ve DIV dirençleri? (K-09)
4. TPS3808 SENSE bölücüsü (R1/R2) ve CT; hangi rayı izliyor? (K-08)
5. TPS2420: giriş rayı, IFLT/IMAX dirençleri, CT, PG/FLT/IMON nereye bağlı? (K-07)
6. TLV3011 neyi karşılaştırıyor, çıkışı hangi pine gidiyor? (K-11)
7. TMP100 adres pinleri ve hangi I2C (I2C-A/B ya da CM I2C)? Bugün: 0x48, I2C-A (K-12)
8. XO32025 frekansı ve neyi besliyor (FPGA saati mi)? (K-14)
9. Glue logic parçalarından hangi sinyaller geçiyor (ör. JTAG tamponu, seviye çevirme hatları)? (K-16)
10. CM UART0 karttan dışarı çıkıyor mu? (K-05)
11. FPGA EMIF1'in hangi chip select'inde (CS2/CS3/CS4), veri yolu 16 mı 32 bit, EM1BA1/EM1A0 FPGA'nın hangi adres bitine gidiyor, EM1WAIT bağlı mı? (K-18, K-20)
    Not (2026-12-25, F28388D veri sayfası Tablo 6-1): EM1WEn tabloda yalnız GPIO31'de; EM1CS2n GPIO34 (ya da 18, 28),
    EM1A2 GPIO40 (ya da 37), EM1A3 GPIO41 (ya da 38). Bugünkü LED1/LED2 (GPIO31/34, K-15), bekçi köpeği tetiği
    (GPIO40, K-09) ve güç düşüş uyarısı (GPIO41, K-11) varsayımları bu bacaklarla çakışıyor: EMIF1 gerçekten
    kullanılıyorsa LED1 GPIO31'de olamaz. Model pin mux'u denetlemediği için deneme yine de çalışır.
12. FPGA'nın register haritası (adres, ad, okuma/yazma, sıfır değeri)? (K-19)
13. FPGA yapılandırma flash'ında tek tasarım mı var, açılış süresi (AS genişliği ve saati) ne? (K-21)
14. FPGA'dan DSP'ye kaç kesme hattı var, hangi GPIO'lara gidiyor; aktif yüksek mi düşük mü, seviye mi
    darbe mi (darbeyse kaç ns)? Kesmeyi CPU1 mi, CPU2 mi, ikisi mi alıyor ve FPGA'da hangi register siliyor?
    Yazılımda `GPIO_setInterruptPin`, `XBAR_setInputPin`, `GPIO_setInterruptType` satırları yeter. (K-22, K-23, K-24)
