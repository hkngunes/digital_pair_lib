# Intel (Altera) MAX 10 ailesi: 10M16 (`intel_max10_10m16`) ve 10M50 (`intel_max10_10m50`)

Genel FPGA konteyneri (`library/fpga/container`) üzerine MAX 10 aygıtı. FPGA kapı kapı modellenmez: proje
konfigürasyonu IP bloklarını yerleştirir ("aynı FPGA, farklı işler": bir projede FFT, diğerinde UART). Aygıt
modeli yazılımın görebildiklerini ekler: yapılandırma süresi ve pinleri, dual boot, kullanıcı flash'ı, ADC,
PLL, kullanıcı I/O pinleri ve aygıt sınırlarına göre kaynak denetimi.

## Dosyalar
| Yer | İçerik |
|---|---|
| `10m16/device.yaml` | 10M16 verisi (tek kaynak; C++ bundan üretilir) |
| `10m16/manifest.yaml` | Kart tipi `intel_max10_10m16` (şemaya göre doğrulandı) |
| `10m50/device.yaml`, `10m50/manifest.yaml`, `10m50/README.md` | 10M50 verisi, kart tipi `intel_max10_10m50`, iki ADC ve sınırları |
| `include/dt/fpga/max10/device.hpp`, `flash_map.hpp`, `pll.hpp`, `resources.hpp`, `config.hpp` | SystemC'siz çekirdek: aygıt verisi, sıra kodu çözümü, flash sektörleri, PLL çözücü, kaynak tahmini, `check()` |
| `include/.../max10_fpga.hpp` | `Max10Fpga` SystemC/TLM modeli |
| `include/.../max10_block.hpp`, `blocks.hpp` | `DeviceServices`, `Max10Block`, `RegBlock32`, `FlashCtrl`; bloklar |
| `blocks/*/manifest.yaml` | `ip_avalon_pio`, `ip_avalon_uart`, `ip_max10_onchip_flash(_csr)`, `ip_max10_adc_sequencer`, `ip_max10_adc_sample_store`, `ip_max10_dual_boot` |
| `tools/max10_check`, `tools/check_max10_config.py` | Kart dosyasındaki MAX 10'u denetler (aynı C++ kuralları) |
| `examples/f28379d_emif_10m16.yaml` | F28379D EMIF1 → 10M16 (register bankası, UART, LED, RAM, PLL) |
| `examples/f28379d_emif_10m50.yaml`, `..._on_10m16.yaml`, `oversized_10m50.yaml` | 10M50'ye sığan, 10M16'ya sığmayan, 10M50'ye de sığmayan örnek |
| `MAX10_NOTLARI.md`, `EXTENDING.md` | Kaynaklar, M-1..M-22 varsayımları; yeni aygıt eklemek |

## Derleme ve test
```sh
sudo apt install libsystemc-dev python3-yaml python3-jsonschema
cmake -S library/fpga -B build && cmake --build build -j && ctest --test-dir build
```
Testler: çekirdek (8), aygıt senaryosu, UART/PIO, F28379D EMIF uçtan uca örnek, manifestler, iki kart dosyası
denetimi (biri bilerek sığmıyor).

## Kullanım
```cpp
dt::fpga::max10::Max10Config c;                 // part, config_mode, images[].blocks/pins, plls ...
c.part = "10M16SAU169C8G";
c.images[0].blocks = {{"regs", "ip_regbank", 0x0, {}, 0}, {"uart0", "ip_avalon_uart", 0x100, {{"baud", "115200"}}, 1}};
c.images[0].pins = {{"PIN_M2", "uart0", "txd"}, {"PIN_M1", "uart0", "rxd"}};
dt::fpga::max10::Max10Fpga fpga("fpga", c);     // sığmazsa tüm hatalarla std::invalid_argument
emif_bridge.fpga.bind(fpga.bridge);
fpga.irq[0].bind(xint1);
fpga.io[fpga.io_index("PIN_M2")].bind(uart_tx_net);
```
Kart dosyası denetimi: `python3 tools/check_max10_config.py --checker build/max10/max10_check kart.yaml`

## Davranış
- **Yapılandırma**: açılışta ve nCONFIG yükselince `config_time_s` (10M16: 3.7 ms) boyunca CONF_DONE düşük,
  köprü erişimi GENERIC_ERROR (EMIF köprüsü 0xFFFF okur), pinler zayıf pull-up. Sonra CONF_DONE/INIT_DONE yüksek.
  Blok RAM ve register'lar her yapılandırmada sıfırlanır; flash içeriği kalır. DEV_CLRn düşükken kumaş resette.
- **Dual boot** (`dual_compressed`, iki imaj): CONFIG_SEL pini ya da `ip_max10_dual_boot` ile seçilen imaj yüklenir;
  bozuk imajda (`valid: false`) diğerine düşülür, ikisi de bozuksa nSTATUS düşük kalır.
- **UFM**: `ip_max10_onchip_flash` (veri) + `_csr`; sektör koruması, 1→0 programlama, sayfa/sektör silme ve meşgul süresi.
  `ufm_init_file` / `ufm_persist_file` ile dosyadan yüklenip kaydedilir.
- **ADC**: `ip_max10_adc_sequencer` + `ip_max10_adc_sample_store`; `adc_in[k]` (V) ve `die_temp` (°C). Analog (A) parça gerekir.
- **PLL**: `plls` + `fabric_clock: pll1.c0`; N/M/C çözülür, kilitlenince bloklara saat gelir.
- **Kaynak denetimi**: imaj başına LE, M9K, 18x18 çarpıcı; pin sayısı (paket), PLL sayısı, ADC/UFM/dual boot için
  parça seçeneği. Tahmini olmayan tip (ör. ip_fft) `res_le/res_m9k/res_mult` ister.

## Açık konular
- Pin adları paket bacak listesine göre denetlenmez (M-17); IO standardı ve bank voltajı yok.
- Tek kumaş saati: bloklar farklı PLL çıkışlarından saat alamaz.
- Kullanıcı watchdog'u (dual config IP), şifreli imaj süreleri, Modular Dual ADC paketlemesi yok.
- Bloklara pin bağlama arayüzü (`Max10Block::pin_port`) şimdilik bu klasörde; genel konteynere taşınması
  `library/common/PROPOSALS_max10.md`'de önerildi.
