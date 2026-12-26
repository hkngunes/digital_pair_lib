# EK-TM4C123GXL keşif raporu

Rehber: `kart-kesif-rehberi.md` (adım 0-14). Kart dosyası: `boards/ek_tm4c123gxl.yaml`.
Yazan: kart entegrasyonu iş parçacığı (Claude), 2026-12-18. Rehberin ilk gerçek denemesi;
rehberle ilgili gözlemler ayrı dosyada: `kart-kesif-rehberi-geribildirim.md`.

## 1. Özet

| | |
|---|---|
| Kart | `ek_tm4c123gxl` (TI EK-TM4C123GXL LaunchPad, TM4C123GH6PM) |
| Durum | **HAZIR**: ENGELLEYİCİ soru yok |
| Doğrulama | `validate_board.py`: OK (56 bileşen, 414 bağlantı). `dt_board_sim` ile çalışıyor |
| Test yazılımı 1.1 (ikizde) | ana 68 PASS / 0 FAIL / 2 SKIP; tam 73/0/2; reset 69/0/2; kablolu 70/0/0 (bkz. bölüm 8) |
| Gerçek kart | sürüm 1.0, 2026-12-25: 65/2/2; sürüm 1.1, 2026-12-26: 68/0/2 (bkz. bölüm 9) |
| Açık soru | ENGELLEYİCİ 0, ÖNEMLİ 5, AYRINTI 8 |

## 2. Kaynak envanteri (adım 0)

| Kaynak | Tür | Not |
|---|---|---|
| `firmware/tm4c123gxl-tests/` (Makefile, link.ld, src/, include/) | kod | Karta yüklenen yazılım; tek derleme yapılandırması (`make`, `make RESET_TESTS=1`) |
| `firmware/tm4c123gxl-tests/include/tm4c123_regs.h` (REGS) | kod | Taban adresler, IRQ numaraları |
| `library/**/manifest.yaml` (MAN) | kütüphane | Port adları, pencere boyları, IRQ ve kaynak notları |
| EK-TM4C123GXL kullanıcı kılavuzu SPMU296 (UG) | belge | GPIO iş parçacığının okuduğu kopya: LED, düğme, kristal, R9/R10 |
| TivaWare `tm4c123gh6pm.h`, `pin_map.h` (TW) | belge | Birim iş parçacıklarının okuduğu GitHub kopyası; IRQ, taban, PCTL kodları |
| TM4C123GH6PM veri sayfası | belge | Bu ortamdan erişilemedi (ti.com 403). Veri sayfasına dayanan değerler birim notlarında işaretli |

Derleme tanımları: `-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16`, `-DFULL_SUITES` (tam), `-DRESET_TESTS`.

## 3. Kanıt tablosu

| No | Adım | Bulgu | Değer | Güven | Kaynak | YAML yolu |
|---|---|---|---|---|---|---|
| K-01 | 1 | Kart adı | ek_tm4c123gxl | KESIN | UG kapak, firmware README | board.name |
| K-02 | 2 | CPU | Cortex-M4F (TM4C123GH6PM) | KESIN | Makefile:12, REGS | components.mcu |
| K-03 | 3 | Kristal | 16 MHz (Y2) | KESIN | UG; src/board.c XTAL 16 MHz | sysctl.params.mosc_hz |
| K-04 | 3 | Sistem saati | 80 MHz, PLL (yazılım kurar) | KESIN | src/board.c clock_init_80mhz | (yazılım; sysctl modeli hesaplar) |
| K-05 | 3 | 32.768 kHz kristal | var (Y1) | KESIN | UG | sysctl.hib_osc_hz, hib.osc_hz |
| K-06 | 3 | FPU | FPv4-SP | KESIN | Makefile:12 | mcu.params.fpu |
| K-07 | 3 | SysTick CLKSOURCE=0 | PIOSC/4 = 4 MHz | CIKARIM | MAN cortex_m4f A-1 | mcu.params.systick_ref_hz (S-03) |
| K-08 | 4 | Flash | 0x00000000, 256 KB (yazılım 254 KB kullanır) | KESIN | link.ld:4 | mem.flash @0x0 |
| K-09 | 4 | SRAM | 0x20000000, 32 KB | KESIN | link.ld:5 | mem.sram |
| K-10 | 4a | Harici bellek | yok | KESIN | link.ld yalnız iç bellek; UG parça listesi | — |
| K-11 | 5 | Binary | ELF (`.bin`, `.hex` de var), giriş Reset_Handler | KESIN | link.ld ENTRY, Makefile | flash.dir |
| K-12 | 5 | Boot | flash'tan (BOOTCFG varsayılan), boot pini yok | KESIN | MAN tm4c123_memory | — |
| K-13 | 6 | FPGA | yok | KESIN | UG parça listesi, yazılımda FPGA erişimi yok | — |
| K-14 | 7 | DMA | µDMA yazılım kanalı 30 (yalnız tam sürüm) | KESIN | src/t_optional.c | udma bileşeni |
| K-15 | 8 | Kesmeler | GPIOF 30, UART1 6, TIMER0A 19, TIMER1A 21, WDT 18, PWM1 GEN2 136, COMP0/1 25/26 (yazılımla bekletilen) | KESIN | src/*.c nvic_enable | connections (bölüm 4.2) |
| K-16 | 9 | UART0 | 115200 8N1, PA0/PA1 -> ICDI | KESIN | README, src/report.c | uart0 <-> icdi |
| K-17 | 10 | RGB LED | PF1 kırmızı, PF2 mavi, PF3 yeşil, NPN sürücü | KESIN | UG | led_rgb |
| K-18 | 10 | Düğmeler | SW1 PF4, SW2 PF0 + WAKE, GND'ye | KESIN | UG | sw1, sw2 |
| K-19 | 10 | 0 ohm köprü | R9 PB6-PD0, R10 PB7-PD1 | KESIN | UG | net bağlantıları |
| K-20 | 11 | İsteğe bağlı kablo | PE1-PC5, PE2-PC6 (kartta yok) | KESIN | firmware README | yorum satırı |
| K-21 | 12 | USB aygıt portu | PD4/PD5 | KESIN | UG, MAN usb | usb0 <-> pc_usb |

## 4. Tablolar

### 4.1 Bellek ve pencereler (adım 4)

| Bölge | Taban | Boy | Bileşen.port |
|---|---|---|---|
| Flash | 0x00000000 | 256 KB | mem.flash |
| ROM | 0x01000000 | 1 MB pencere | mem.rom (trap, S-05) |
| SRAM | 0x20000000 | 32 KB | mem.sram |
| Bit-band takma adları | 0x22000000, 0x42000000 | 32 MB | CPU içinde (`bitband: true`) |
| Çevre birimleri | 0x40000000-0x400FFFFF | 4 KB'lık pencereler | bölüm 4.3 |

### 4.2 Kesmeler (adım 8)

Tam liste kart dosyasında ("kesmeler" bölümü, 75 hat). Kaynak: TW `INT_xxx` (vektör = IRQ + 16).
Yazılımın etkinleştirdikleri K-15'te. Ortak hat: WDT0 + WDT1 -> IRQ 18 (`via: irq_or`).

### 4.3 Çevre birimleri (adım 9)

| Birim | Yazılımda | Kartta |
|---|---|---|
| UART0..7 | UART0 konsol, UART1 iç geri döngü | 8 tane; UART1..7 RX/TX pinleri GPIO'ya bağlı |
| SSI0..3 | SSI0/SSI1 iç geri döngü | pin yönlendirmesi yok (S-12) |
| I2C0..3 | I2C0 iç geri döngü | pin yok (S-12) |
| GPTM 0..5, geniş 0..5 | Timer0/1/2, WTimer0 | hepsi; CCP'ler PF0..PF4'e |
| WDT0/1 | WDT0 kesme | ikisi |
| ADC0/1 | ADC0 sıcaklık, AIN0 | ain[] bağlı değil (S-13) |
| PWM0/1 | M1PWM5 (PF1) | M1PWM5..7 PF1..3, M0PWM0/1 PB6/7 |
| QEI0/1 | QEI0 register, QEI1 kablolu | girişler pinlerden (S-11) |
| µDMA, HIB, CAN0/1, USB0 | tam sürüm | hepsi; CAN hattı yok (S-12) |
| Analog karşılaştırıcı | yalnız NVIC hattı yazılımla | **model yok** (S-07) |

### 4.4 Test arayüzleri (adım 12)

| Port | Tip | Gerçek kartta |
|---|---|---|
| `icdi` (`icdi_vcp`) | seri, çerçeve | USB sanal COM portu (UART0) |
| `sw1`, `sw2` | düğme | USR_SW1/USR_SW2 |
| `led_rgb` | LED | D1 |
| `pc_usb` (`usb_host`) | USB host | PC'nin USB portu |
| `gpioX.pad[n]` | pin teli | BoosterPack başlıkları (kablolu test için) |

## 5. Varsayılanla doldurulanlar

Yazılımın davranışını değiştiren hiçbir alan VARSAYILAN değil. Yazılmayan parametreler manifest
varsayılanında (ör. `sysctl.did0`, `rcc_reset` "hafızadan" değerler, A-7; S-01). `mem.rom_mode: trap`
VARSAYILAN (ROM içeriği yok, S-05). `icdi.mode: test` simülatörün kendi ayarı.

## 6. Manifestte yeri olmayanlar

- Kartın donanım revizyonu (A/B) ve ICDI yazılım sürümü: YAML'da alanı yok.
- Pinlerin analog işlevi (AMSEL) ve elektriksel özellikler: kapsam dışı.
- BoosterPack başlık pin numaraları (J1..J4): yalnız UG'de; YAML'da pin teli adları kullanıldı.

## 7. Açık sorular

### S-01 · ÖNEMLİ · Onay: kimlik ve reset değerleri
- **2026-12-25: KAPANDI** (DC5..DC9 dışında). Kartın kaydı alındı, model varsayılanları karta göre düzeltildi (`logs/kart_core_2026-12-25_v1.0.log`).
- **Adım:** 2, 3
- **Ne arıyorum:** DID0/DID1/DC0-DC9, RCC/RCC2 reset değerleri, GPIO reset tablosu gerçek kartta ne okuyor.
- **Neden gerekli:** Modeller bu değerleri veri sayfası yerine hafızadan aldı; yazılım kimlik okursa fark görür.
- **Şu ana kadar bulduğum:** emülatör logunda `REG boot.*` satırları (`logs/emu_core.log`).
- **Hangi kaynak çözer:** Test yazılımının gerçek karttaki logu: `compare_logs.py kart.log logs/emu_core.log`.
- **Etkilenen YAML yolları:** `components[sysctl].params` (did0, did1, dc*, rcc_reset ...).

### S-04 · ÖNEMLİ · Mimari açık soru: seri protokol seviyesi
- **Adım:** 9, 11
- **Seçilen:** UART0 çerçeve seviyesinde ICDI'ye (MAN uart seçenek A, hızlı). Pin seviyesi (PA0/PA1 üzerinden) kart dosyasında bir değişiklikle seçilebilir. Mimari karar bekliyor.

### S-05 · ÖNEMLİ · ROM_ çağrıları
- **Adım:** 5
- **Durum:** `rom_mode: trap`; ROM_xxx çağrısı HardFault + `rom_api_call` olayı. Test yazılımı ROM_ kullanmıyor.
- **Hangi kaynak çözer:** Kartın ROM dökümü (OpenOCD, `library/sim/README.md`) -> `rom_mode: image`.

### S-07 · ÖNEMLİ · Kütüphane eksiği: analog karşılaştırıcı
- **Adım:** 9
- **Durum:** 0x4003C000 ve IRQ 25..27 için model yok; erişim bus fault verir. Test yazılımı yalnız IRQ 25/26'yı yazılımla bekletiyor (model gerekmiyor).

### S-09 · ÖNEMLİ · Kütüphane eksiği: GPIO reset girişi
- **2026-12-19: KAPANDI.** `tm4c123_gpio_port.reset` eklendi, kart dosyası `sysctl.gpio_rst[n]` -> `gpioX.reset` bağlıyor; RESET düğmesi (`sw_rst`, `reset_button`) `sysctl.ext_reset`'e bağlı.
- **Adım:** 9
- **Durum:** GPIO manifestinde `reset` portu yok; yazılım veya watchdog resetinden sonra GPIO register'ları ikizde korunur, gerçek çipte reset değerine döner. Reset testi yine de geçiyor (GPIO'yu baştan kuruyor).

### S-03 · AYRINTI · Onay: SysTick referans saati
- 2026-12-25: kartta STCALIB = 40000 okundu, 4 MHz'te tam 10 ms. Varsayımı destekliyor; saat doğrudan ölçülmedi.
- PIOSC/4 = 4 MHz varsayıldı (MAN cortex_m4f A-1). Test yazılımı SysTick'i sistem saatiyle kullanıyor; etkisiz.

### S-02 · AYRINTI · PP register boşlukları
- **2026-12-25: KAPANDI.** Kart bu adreslerde 0 okuyor, bus fault yok; sysctl modeli düzeltildi (A-17).
- Sistem kontrolde 0x34C, 0x350, 0x354 ikizde bus fault veriyor (`boot.ids` GOLD). Kart logu söyler.

### S-06 · AYRINTI · VBAT
- LaunchPad'de VBAT'ın 3.3 V'a bağlı olduğu varsayıldı (`hib.vbat_v` varsayılanı).

### S-08 · AYRINTI · USB VBUS ve ID
- PB1 (VBUS) ve PB0 (ID) bağlanmadı; USB modeli VBUS'u var sayıyor.

### S-10 · AYRINTI · µDMA tamamlandı sinyalleri
- `udma.done[]` çevre biriminin NVIC hattına OR'lanmadı; DMA'nın çevre birimi kesmesini tetiklemesini kullanan yazılım için gerekir (kart dosyasında `via: irq_or` ile eklenebilir).

### S-11 · AYRINTI · Girişlerin pin seviyesinden okunması
- QEI, CCP ve UART RX girişleri pin seviyesini AFSEL/PCTL'ye bakmadan okuyor (GPIO `din`). Yanlış pin ayarı ikizde fark edilmez.

### S-12 · AYRINTI · Mimari açık soru: SSI, I2C, CAN pinleri
- İşlem seviyesi bağlantılar; LaunchPad'de karşı tarafta çip yok, yazılım iç geri döngü kullanıyor. Bir BoosterPack takılınca o çipin modeli `spi_link`/`i2c_link` ile bağlanır.

### S-13 · AYRINTI · ADC analog girişleri
- `adc*.ain[]` bağlı değil (0 V). Gerçek kartta PE3 boşta. Test yazılımı yalnız değeri yazıyor (VAL).

## 8. Test yazılımı sonuçları (dt_board_sim; sürüm 1.1, 2026-12-25)

| Sürüm | Log | Sonuç | Simülasyon / duvar saati |
|---|---|---|---|
| ana (`tm4c123gxl_tests.elf`) | `ek_tm4c123gxl/logs/emu_core.log` | 68 PASS, 0 FAIL, 2 SKIP (kablo yok) | 3.4 s / ~6 s |
| tam (`_full.elf`: uDMA, HIB, CAN, USB) | `logs/emu_full.log` | 73 / 0 / 2 | 3.5 s / ~6 s |
| `RESET_TESTS=1` | `logs/emu_reset.log` | 69 / 0 / 2; SW reseti RESC=0x10, watchdog reseti RESC=0x08 | 3.5 s / ~7 s |
| ana + PE1-PC5, PE2-PC6 kabloları | `logs/emu_jumpers.log` | 70 / 0 / 0; QEI1 POS=100 | 3.4 s / ~6 s |

İlk koşuda (2026-12-18) 4 FAIL vardı; ikisi modelde, ikisi test yazılımında hataydı (README'lerde ayrıntılı):
1. **Model:** kesme işleyicisi iki kez çalışıyordu (timer 100/50, GPIO kenar 2/1). CPU, çevre birimine yazdıktan sonra quantum'unu sürdürüyor, kesmeyi temizleyen yazmayı istisna dönüşünde görmüyordu. Düzeltme: `cortex_m4f` `sync_on_periph_write` (varsayılan açık), test `test_periph_sync`.
2. **Test yazılımı:** PWM 1 kHz testi 80 MHz'te LOAD = 79999 yazıyordu; PWM sayacı 16 bit, değer 14463'e düşüyor, 5.5 kHz çıkıyordu (gerçek kartta da). Düzeltme: PWM saati sistem saati / 2.
3. **Test yazılımı:** µDMA testinde derleyici kontrol yapısını DMASWREQ yazmasından sonraya taşıyordu. Düzeltme: `volatile` + `dsb`.
4. **Model:** yazılım resetinden sonra sysctl ve bellek modelleri aynı anda sonsuz döngüye giriyordu (1 ps'den yakın son tarih sıfıra yuvarlanıyordu). Düzeltme: `dt::common::time_until`, testi `test_common`.

## 9. Gerçek kart ile karşılaştırma (2026-12-25 ve 2026-12-26)

Kart: EK-TM4C123GXL, üzerinde kablo yok. Yazılım: sürüm 1.0, ana. Kayıt: `ek_tm4c123gxl/logs/kart_core_2026-12-25_v1.0.log`.

İlk karşılaştırmada 27 fark vardı (2 test, 25 GOLD/REG). Düzeltmelerden sonra aynı ELF ikizde bütün GOLD/REG
satırlarını kartla aynı veriyor (GOLDCRC 0xA31D680D) ve `wtimer0_64bit` kartta olduğu gibi FAIL oluyor.

| Fark | Kart | Yapılan |
|---|---|---|
| DID0, DC2, DC3, DC4, SYSPROP, GPIOHBCTL | kayıttaki değerler | sysctl varsayılanları (A-7, A-16) |
| PP4, 9, 11, 12, 18..21 | 0 | bus fault kaldırıldı (A-17) |
| PE/PF DR2R ve CR, `gpio.cr_open` | 8 bit | GPIO (G-13) |
| STK_CALIB | 0x9C40 | kart dosyası `mcu.systick_calib` |
| FPCCR | 0xC0000000 | ayrı hata değil: PP okumalarının bus fault'u FP bağlamı itiyordu, onlar kalkınca düzeldi |
| `mem.faulted` (flash'a düz yazma) | yok sayılıyor | bellek modeli (A-3) |
| `i2c.mcs_nack` | 0xE | DATACK eklendi (I-13) |
| WT0_PP, UART PeriphID0 | 0, 0x11 | timer (T-15), uart |
| `timer.wtimer0_64bit` | üst kelime 0 | model (T-10) ve testin yazma sırası |
| `qei.qei0_registers` | TIME yukarı sayıyor; POS 123'te kalmıyor | TIME düzeltildi (Q-13). Sürüm 1.1 kaydı: ENABLE konumu 0'a siliyor; model düzeltildi (Q-14) |

İkinci kayıt (sürüm 1.1, `ek_tm4c123gxl/logs/kart_core_2026-12-26_v1.1.log`): kartta 68 PASS / 0 FAIL / 2 SKIP. Q-14 düzeltmesinden
sonra iki kaydın ikisi de ikizle farksız (GOLDCRC 0xA31D680D ve 0x4C67B25C).

`logs/emu_*.log` dosyaları sürüm 1.1'dir; yeni kart kaydını `logs/emu_core.log` ile karşılaştırın.
