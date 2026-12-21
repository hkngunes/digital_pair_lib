# Intel (Altera) Cyclone V ailesi: 5CEA7 (`intel_cyclone5_5cea7`), ör. 5CEFA7U19I7N

Genel FPGA konteyneri (`library/fpga/container`) üzerine Cyclone V E aygıtı. FPGA kapı kapı modellenmez: proje
konfigürasyonu IP bloklarını yerleştirir ("aynı FPGA, farklı işler"). Aygıt modeli yazılımın görebildiklerini ekler:
MSEL ile yapılandırma şeması, seri konfigürasyon flash'ından açılış (AS), nCONFIG / nSTATUS / CONF_DONE / INIT_DONE
pinleri, JTAG (IDCODE, USERCODE, JTAG'den yapılandırma, PULSE_NCONFIG), PLL'den kumaş saati, kullanıcı I/O pinleri
ve aygıt sınırlarına göre kaynak denetimi.

## Bir bakışta
- **Flash'tan açılış**: Güç gelince MSEL'e göre POR beklemesi (hızlı 12 ms), sonra FPGA flash'ı `as_spi` portundan
  okur. Okuma süresi bitstream boyundan ve AS ayarından gelir (x4, 12.5 MHz, sıkıştırılmamış 5CEA7: 1.12 s).
  Bitti mi CONF_DONE, 1 ms sonra INIT_DONE yükselir ve köprü cevap vermeye başlar.
- **Hangi tasarım çalışır**: Proje birden çok imaj (blok kümesi) tanımlar. Hangisinin çalışacağını flash'taki
  bitstream'in başlığı söyler. Kartta olduğu gibi: yazılım flash'a başka bitstream yazar, nCONFIG'i darbeler,
  FPGA diğer tasarımla açılır.
- **Hata**: Silinmiş flash, başka aygıtın bitstream'i, CRC hatası ya da projede olmayan imaj: nSTATUS düşer,
  `config_error` olayı çıkar. `auto_restart` açıksa (varsayılan) FPGA kısa bir darbeden sonra flash'ı yeniden okur;
  flash'a geçerli bitstream yazılınca kendiliğinden açılır.
- **JTAG**: `jtag` portu çerçeve seviyesinde TCK/TMS/TDI/TDO taşır. IDCODE 0x02B130DD, USERCODE (bitstream'den),
  PROGRAM + STARTUP ile JTAG'den yapılandırma (flash'ı ezmez; nCONFIG ya da PULSE_NCONFIG flash'tan yeniden açar),
  CHECK_STATUS.
- **Bloklar**: `ip_regbank`, `ip_scratch_ram` (konteyner) ve MAX 10 katmanının taşınabilir soft IP'leri
  `ip_avalon_pio`, `ip_avalon_uart` (pinleriyle). MAX 10'a özgü sert bloklar (`ip_max10_*`) reddedilir.
  Proje blokları (FFT ...) `res_alm` / `res_m10k` / `res_dsp` ile kaynak bildirir.

## Dosyalar
| Yer | İçerik |
|---|---|
| `5cea7/device.yaml` | 5CEA7 verisi (tek kaynak; C++ `tools/gen_device.py` ile üretilir) |
| `5cea7/manifest.yaml` | Kart tipi `intel_cyclone5_5cea7` |
| `as_flash_share/manifest.yaml` | Kart tipi `cyclone5_as_flash_share`: FPGA ve konak (C2000) aynı flash'ı paylaşır |
| `include/dt/fpga/cyclone5/device.hpp`, `config.hpp`, `bitstream.hpp`, `jtag_tap.hpp`, `jtag_scan.hpp` | SystemC'siz çekirdek: aygıt verisi ve sıra kodu, MSEL, `check()`, bitstream biçimi, JTAG TAP, `jtag_scan` çerçeve kuralı |
| `include/.../cyclone5_fpga.hpp`, `as_flash_share.hpp` | `Cyclone5Fpga` ve `AsFlashShare` SystemC/TLM modelleri |
| `tools/cv5_check`, `tools/check_cyclone5_config.py` | Kart dosyasındaki Cyclone V'i denetler (aynı C++ kuralları) |
| `tools/cv5_bitstream` | Bitstream üretir / inceler (flash modelinin başlangıç içeriği) |
| `examples/*.yaml` | C2000 EMIF örneği, iki imajlı paylaşılan flash örneği, bilerek sığmayan iki örnek |
| `CYCLONE5_NOTLARI.md`, `EXTENDING.md` | Kaynaklar, C-1..C-19 varsayımları, ortak katman önerileri; yeni aygıt eklemek |

## Derleme ve test
```sh
sudo apt install libsystemc-dev python3-yaml python3-jsonschema
cmake -S library/fpga -B build && cmake --build build -j && ctest --test-dir build -R cyclone5
```
Testler: çekirdek (11: parça kodu, MSEL, sınırlar, kaynak çevirimi, bitstream, JTAG TAP), SystemC senaryosu
(açılış zamanlaması, PLL, PIO pinleri, flash güncelleme + nCONFIG, silinmiş flash ve otomatik yeniden başlama,
yanlış aygıt / imaj, JTAG ile yapılandırma, PULSE_NCONFIG, PS modu, flash paylaşımı çakışması), dört kart dosyası
denetimi, bitstream aracı, manifestler.

## Kullanım
```cpp
dt::fpga::cyclone5::Cv5Config c;              // part, msel, as_width, as_dclk_hz, images[], plls ...
c.part = "5CEFA7U19I7N";
c.images[0].blocks = {{"regs", "ip_regbank", 0x0, {}, 0}, {"uart0", "ip_avalon_uart", 0x100, {{"baud", "115200"}}, 1}};
c.images[0].pins = {{"PIN_AA1", "uart0", "txd"}, {"PIN_AA2", "uart0", "rxd"}};
dt::fpga::cyclone5::Cyclone5Fpga fpga("fpga", c);   // sığmazsa tüm hatalarla std::invalid_argument
emif_bridge.fpga.bind(fpga.bridge);
fpga.as_spi.bind(flash.spi);                   // seri konfigürasyon flash'ı (spi_frame hedefi)
fpga.irq[0].bind(xint1);
```
Flash içeriği: `cv5_bitstream make --device 5CEA7 --image 0 --compressed -o fpga.bin` (flash modelinin
başlangıç dosyası olarak adres 0'a). Kart dosyası denetimi:
`python3 tools/check_cyclone5_config.py --checker build/cyclone5/cv5_check kart.yaml`.

## Flash modeliyle sözleşme (MT25QL256 ayrı görevde)
FPGA flash'ı `spi_frame` çerçeveleriyle okur: bir `b_transport` = bir chip-select dönemi, veri yerinde (MOSI gider,
MISO geri yazılır). Komutlar: `0x0B` FAST READ (3 bayt adres + 1 boş bayt) ya da `as_read: read` ile `0x03`;
16 MiB üstü için `0x0C` / `0x13`. Başlık (64 bayt) ve gövde iki ayrı çerçevedir. x4 okuma x1 düzeninde taşınır,
`SpiFrameExtension::sclk_hz` etkin hızdır (süre doğru çıkar). Bu komutları tek çerçevede destekleyen her flash
modeli çalışır; testte `tests/spi_nor_stub.hpp` kullanılır.

## Açık konular
- PS / FPP konak veri yolu yok (bu MSEL'lerde yalnız JTAG yapılandırır); şifreleme (AES) ve Remote System Update
  (fabrika + uygulama imajı) yok.
- Gerçek AS x4 dört hatlı (quad I/O) okuma kullanır; model x1 komutuyla eşdeğer süreyi verir (C-18).
- Sınır taraması (SAMPLE/EXTEST), USER0/USER1 (SLD hub, SignalTap) yok; BYPASS gibi davranır.
- Pin adları paket bacak listesine göre denetlenmez; IO standardı ve bank voltajı yok. Tek kumaş saati.
- HMC (sert bellek denetleyicisi) ve LVDS modellenmedi.
