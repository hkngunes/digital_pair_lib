# Cyclone V (5CEA7 / 5CEFA7U19I7N) model notları

## Kaynaklar
| Kod | Belge | Kullanılan |
|---|---|---|
| OV | Intel, *Cyclone V Device Overview* (cv_51001) | Kaynak tablosu (LE, ALM, M10K, DSP, PLL, GPIO, HMC), sıra kodu, paketler |
| CFG | Intel, *Configuration, Design Security, and Remote System Upgrades in Cyclone V Devices* (cv_52007) | MSEL tablosu, POR süreleri, AS x1/x4, nCONFIG/nSTATUS/CONF_DONE/INIT_DONE akışı, otomatik yeniden başlama |
| JTAG | Intel, *JTAG Boundary-Scan Testing in Cyclone V Devices* (cv_52009) | IR uzunluğu (10), komut kodları (IDCODE 0x006, BYPASS 0x3FF, USERCODE 0x007, PULSE_NCONFIG 0x001 ...) |

Belgeler bu oturumda açılıp sayfa sayfa doğrulanmadı; değerler bilinen tablolardan yazıldı. Doğrulanması gerekenler
aşağıda C-n olarak işaretli. Kesin değer Quartus / BSDL dosyasından alınınca `5cea7/device.yaml` güncellenir.

## Varsayımlar (C-n)
| No | Konu | Modeldeki değer | Not |
|---|---|---|---|
| C-1 | JTAG IDCODE | 0x02B130DD | Bellekten (açık kaynak programlayıcı tabloları). BSDL ile doğrulanmalı |
| C-2 | Sıkıştırılmamış .rbf boyu | 56,040,064 bit (7,005,008 bayt) | Yapılandırma süresi buradan gelir |
| C-3 | Satılan sıcaklık/hız kombinasyonları | C: 6/7/8, I: 7, A: 7 | OV sıra kodu; aygıt bazında doğrulanmadı |
| C-4 | U19 kullanıcı I/O | 240 | Paket başına PLL sayısı aygıtınkiyle aynı varsayıldı (7) |
| C-5 | MSEL kodları ve AS DCLK | AS 0x12/0x13, PS 0x10/0x11, FPP x8 0x14/0x18 (+0x15/16/19/1A), FPP x16 0x00/0x04 (+01/02/05/06); DCLK varsayılan 12.5 MHz, en çok 100 MHz | AS ve PS kodları bilinen; FPP sıkıştırma/AES kodları doğrulanmalı |
| C-6 | fPLL çıkış sayısı | 9 (c0..c8) | |
| C-7 | PLL sınırları | Referans 5-800 MHz, çıkış ≤ 550 MHz, kilit 1 ms (varsayılan) | Hız sınıfına göre değişir; kesin sayılar veri sayfasından |
| C-8 | Bitstream biçimi | Modelin kendi biçimi (`bitstream.hpp`): gerçek boyda dosya + başlık (IDCODE, imaj, USERCODE, CRC32) | Gerçek .rbf çözülemez; yazılımın gördüğü (süre, doğru/yanlış dosya, hangi tasarım) korunur |
| C-9 | Sıkıştırma oranı | 0.5 (`cv5_bitstream --ratio`) | Tasarıma bağlı; Quartus raporundan verilebilir |
| C-10 | JTAG PROGRAM veri sırası | Her bayt LSB önce | |
| C-11 | Kaynak çevirimi | ALM = ⌈LE / 2.65⌉, M10K = M9K, DSP = ⌈18x18 / 2⌉ | Kaba tahmin; `res_alm/res_m10k/res_dsp` ile ezilir |
| C-12 | Pin adları | Serbest metin, bacak listesine göre denetlenmez | MAX 10 M-17 ile aynı |
| C-13 | Hata sonrası | `auto_restart` varsayılan açık; nSTATUS 10 µs düşük, sonra flash yeniden okunur | Gerçek bekleme süresi doğrulanmadı |
| C-14 | Başlatma süresi | CONF_DONE -> INIT_DONE 1 ms | Gerçekte iç osilatörle birkaç bin saat |
| C-15 | Capture-IR değeri | 0b0101010101 | IEEE 1149.1 yalnız alt iki biti (01) şart koşar |
| C-16 | CHECK_STATUS | 32 bitlik model sözcüğü: bit0 CONF_DONE, bit1 nSTATUS, bit2 INIT_DONE, bit3 son yapılandırma hatalı, bit7:4 durum | Gerçek zincir aygıta özgü ve uzun |
| C-17 | STARTUP | Run-Test/Idle'da en az 1 TCK | Gerçek araçlar daha çok saat verir; model daha azını kabul eder |
| C-18 | AS çerçeveleri | Başlık ve gövde iki ayrı READ (0x0B, 3 bayt adres, 16 MiB üstü 0x0C); x4 veri x1 düzeninde, `sclk_hz` etkin hız | Gerçek aygıt tek sürekli okuma ve x4'te quad I/O okuma yapar; süre farkı birkaç komut baytı |
| C-19 | Yapılandırmada I/O | Zayıf pull-up, kullanıcı modunda bırakılır | MAX 10 M-9 ile aynı |

## Davranış özeti
1. Güç: `PowerUp`, POR (MSEL hızlı 12 ms / standart 300 ms ya da `por_delay_s`).
2. AS: `Configuring`, nSTATUS yüksek, `as_active` yüksek; başlık okunur, IDCODE ve imaj denetlenir, gövde okunur,
   CRC denetlenir. Sonra CONF_DONE yüksek (`Initializing`), `init_time_s` sonra INIT_DONE ve `UserMode`.
3. Hata: `Error`, nSTATUS/CONF_DONE düşük, `config_error` olayı. AS + `auto_restart`: `error_pulse_s` sonra yeniden.
   JTAG hatasında yeniden başlama yok.
4. nCONFIG düşük: `Reset`. Yükselince (POR beklemesi olmadan) MSEL şemasıyla yeniden.
5. JTAG PROGRAM her durumda (nCONFIG yüksekken) AS'yi keser; STARTUP ile veri denetlenir. PULSE_NCONFIG = nCONFIG darbesi.

## Ortak katman önerileri
- **P-1 `jtag_scan` protokolü** (`jtag_scan.hpp`, JS1..JS4): `spi_frame` gibi çerçeve seviyesi JTAG. Başka JTAG
  aygıtları (C2000, MAX 10) ve bir USB-Blaster/XDS benzeri usta için `library/common/include/dt/iface/`'e taşınabilir.
- **P-2 Pin bağlama ve aygıt servisleri**: `max10::Max10Block` / `DeviceServices` artık iki aile tarafından kullanılıyor
  (Cyclone V soft IP için uyguluyor). `library/common/PROPOSALS_max10.md`'deki genel konteynere taşıma önerisi
  bunu doğruluyor; taşınınca `Cyclone5Fpga` MAX 10 başlıklarına bağımlı olmaz.
- **P-3 Flash sözleşmesi**: AS okuması için flash modelinin `0x03/0x0B/0x13/0x0C` komutlarını tek çerçevede, yerinde
  veriyle desteklemesi yeterli (README "Flash modeliyle sözleşme").
