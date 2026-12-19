# AS5048A: veri sayfası notları ve model varsayımları

**Ana kaynak:** `docs/AS5048A_datasheet_rev1.3.pdf` — austriamicrosystems "AS5048A/AS5048B Magnetic Rotary Encoder", Revision 1.3 (20 Haziran 2012). Kapakta "teknik içerik hâlâ geçerli" notu var. Sayfa ve şekil numaraları bu PDF'e göredir.

**İkinci kaynak:** ams v1-11 (2018) sürümü, bir web okuyucusuyla okundu. İki sürüm aşağıdaki her noktada uyumlu; farklı olduğu yer ayrıca yazıldı.

## Veri sayfasından alınanlar

| Konu | Değer | Yer (rev 1.3) | Modelde |
|---|---|---|---|
| SPI çerçevesi | 16 bit, MSB önce, yalnızca slave | 4.2, s.10 | `kFrameBits = 16` |
| Kenarlar | MOSI düşen kenarda okunur, MISO yükselen kenarda yazılır | 4.2, s.10 | pin seviyesinde bu kenarlar |
| CLK boşta | CSn düşerken CLK düşük, ilk kenar yükselen → SPI mod 1 (CPOL=0, CPHA=1) | Şekil 5, s.11 | mod 1 test edildi |
| Komut paketi | MSB (bit 15) PAR çift parite, bit 14 RWn (1 = okuma), bit 13:0 adres | Tablo 8, s.13; "READ command (MSB-1 high)" s.16 | `make_command()` |
| Okuma paketi | bit 15 PAR, bit 14 EF, bit 13:0 veri | Tablo 9, s.14 | `make_read_package()` |
| Yazma paketi | bit 15 PAR, bit 14 R (0 olmalı), bit 13:0 veri | Tablo 10, s.14 | `make_write_data()` |
| İlk yanıt | İlk iletimde MISO 0x00 | Şekil 4, s.10 | `response_latch_ = 0` |
| Yanıt zamanı | Komutun yanıtı bir sonraki iletimde | Şekil 4 ve 9 | `response_latch_` |
| Yazma | N: yazma komutu, N+1: veri (MISO eski içerik), N+2: MISO yeni içerik | Şekil 10, s.16 | test `write_returns_old_then_new_content` |
| NOP | MOSI çerçevesi 0x0000 ("dummy write"), yanıtı 0x0000 (hata yoksa); art arda NOP'lar 0x0000 döner | Tablo 13, Şekil 12, s.18 | test `nop_frames_figure_12` |
| Clear Error Flag | Okuma komutu 0x4001 (PAR, 1, 0…0, 1); N+1'de "hata registerı + EF", N+2'de EF temiz | Tablo 12, Şekil 11, s.17 | test `parity_error_sets_ef_...` |
| 0x0001 hata registerı | bit 2 parite, bit 1 geçersiz komut, bit 0 çerçeve hatası; erişimle hepsi temizlenir | Tablo 11, s.15 | `error_reg_` |
| EF'yi kuranlar | Yanlış parite; yanlış saat sayısı (eksik veya fazla). v1-11 ayrıca geçersiz komut ve çerçeve hatası diyor | s.17 | `flag_error()` |
| 0x0003 Programming Control | bit 6 Verify, bit 3 Burn, bit 0 Programming Enable; yakmadan önce PE gerekli, yakmadan sonra doğrulama zorunlu | Tablo 11 | `write_register()` |
| 0x0016 / 0x0017 | Sıfır konumu <13:6> ve <5:0> | Tablo 11 | `zero_position()` |
| OTP yakma sırası | Açıyı oku, PE, açıyı sıfır registerına yaz, geri oku, Burn, açı = 0, Verify, açı = 0; yalnızca bir kez | 6.1.1–6.1.2, s.25 | test `otp_programming_sequence_rev_1_3` |
| 0x3FFD | bit 13:12 kullanılmıyor, bit 11 Comp High, bit 10 Comp Low, bit 9 COF, bit 8 OCF, bit 7:0 AGC (0 güçlü alan, 255 zayıf alan); varsayılan sütunu: OCF = 1, AGC bit 7 = 1, bit 0 = 0 | Tablo 11 | `diag_register()` |
| COF | Açı ve büyüklük geçersiz, çıkış son geçerli açıyı tutar (v1-11) | — | test `diagnostics_and_cordic_overflow` |
| 0x3FFE / 0x3FFF | Büyüklük / "ATAN hesabı ve sıfır konumu toplayıcısından sonra" açı, 14 bit | Tablo 11 | `read_register()` |
| Zamanlama | TCLK ≥ 100 ns, tCLKL/tCLKH ≥ 50 ns, tL ve TCSnH ≥ 350 ns (iç saat çalışırken; çalışmıyorsa 10 ns), tH ≥ tCLK/2 | Tablo 7, s.11 | `timing_violation` olayı |
| Açılış | tstartup 10 ms | s.8 | `startup_s` |
| PWM | 0.907–1.102 kHz; 4119 bit: Init 12 yüksek, Error_n 4 = not(system_error), Data 4095 (açı, hatada düşük), Exit 8 düşük; çözünürlük 4096 | 4.4, Şekil 14, Tablo 17, s.22–23 | `pwm_timing()` |
| PWM sıfır derece | Şekildeki "zero degree 16 clocks" = Init 12 + Error_n 4 | Şekil 14 | test `pwm_timing` |
| 3 telli mod | Yalnızca okuma | s.12 | MOSI sürekli 1 → her çerçeve 0xFFFF açı okur; modelde ayrıca bir şey gerekmez |

## Model varsayımları (veri sayfasında yok)

| No | Varsayım |
|---|---|
| A-1 | Reddedilen bir çerçeveden (parite, saat sayısı, geçersiz komut) sonraki yanıt EF=1 ve veri 0. (İlk yanıtın 0x0000 olması ve Clear Error Flag yanıtındaki EF artık veri sayfasından.) |
| A-2 | Açı registerı = (ham açı − sıfır konumu) mod 16384. Veri sayfası "sıfır konumu toplayıcısı" diyor; okunan açıyı yazınca açının 0 olması (6.1.2) bu yönü gösteriyor, formül açıkça yazmıyor. |
| A-3 | Geçersiz komut: tanımsız adresi okumak, yalnızca okunur registera yazmak (0x0000 hariç, o NOP), R=1 olan yazma paketi. 16'dan farklı saat sayısı çerçeve hatası (bit 0) olarak işaretlenir. 16'dan sonraki MISO bitleri 0. Papatya zinciri (Şekil 8) modellenmedi. |
| A-4 | Açılışta 0x0016/0x0017, OTP içeriğiyle yüklenir. |
| A-5 | Burn ve Verify hemen etkili olur ve geri okumada 0 görünür; yakılmamış OTP 0 okunur; yakmadan sonra sıfır registerları yine yazılabilir. |
| A-6 | tstartup dolmadan OCF=0, açı ve büyüklük 0 okunur. Tablo 11'in varsayılan sütununda OCF = 1 yazıyor; bu açılış tamamlandıktan sonraki değer olarak yorumlandı. |
| A-7 | PWM için system_error = COF veya Comp High/Low veya OCF=0 (veri sayfası tanımlamıyor). Data bölümünde açı registerının üst 12 biti kadar saat yüksek (4096 çözünürlükten çıkarım). |
| A-8 | Dönüş yönü: `cw` verilen açıyı aynen, `ccw` işaretini çevirerek ölçer. Veri sayfası yön tanımlamıyor. |
| A-9 | AGC varsayılanı 128 (Tablo 11'deki bit 7 = 1, bit 0 = 0 ile uyumlu; ara bitler tabloda yok). Büyüklük varsayılanı 4000 modelin. İkisi alan durumuyla otomatik bağlı değil, test sistemi ayrı verir. |
| A-10 | Veri sayfası mod 1'i gösteriyor. Model ayrıca CPOL=1 (mod 2) ustayı da kabul eder: CLK CSn düşerken yüksekse MSB o anda sürülür. CSn yüksekken MISO 0 sürülür (gerçek çipte yüksek empedans, tOZ; bool sinyal bunu taşıyamaz). |
| A-11 | Zamanlama ihlalleri yalnızca olay olarak bildirilir; çip davranışı değişmez. tL ve TCSnH için hep 350 ns sınırı kullanılır. |
| A-12 | Çerçeve seviyesi SPI (TLM b_transport + `SpiFrameExtension`) ve olay tipi (`dt::obs::Event`) kütüphanede ortak arayüz olmadığı için bu klasörde tanımlandı. Ortak arayüz yazılınca buraya uyarlanmalı. |

## PDF ile kontrolde değişenler (18 Aralık 2026)

- **NOP düzeltildi:** NOP çerçevesi 0x0000 (yazma biti 0, adres 0). Model bunu önce "yalnızca okunur registera yazma" sayıp geçersiz komut hatası veriyordu. Artık NOP olarak işleniyor ve art arda NOP'lar 0x0000 döndürüyor.
- **Bit düzeni doğrulandı:** PAR bit 15, RWn bit 14, adres bit 13:0. Değişiklik yok.
- **PWM Init doğrulandı:** 12 saat doğru. Şekildeki 16 saat, Init ile Error_n'nin toplamı ("zero degree"). Çelişki yok.
- **Varsayımdan veri sayfasına geçenler:** ilk yanıtın 0x0000 olması ve Clear Error Flag yanıtındaki EF (A-1'in bir kısmı), SPI mod 1 (A-10'un bir kısmı), AGC varsayılanı 128 (A-9'un bir kısmı).
- **tH sınırı:** 50 ns sabiti yerine tCLK/2 kullanılıyor (Tablo 7).
