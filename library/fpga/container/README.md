# FPGA konteyneri (`fpga_container`) — iskelet

Mimari belge bölüm 5'teki genel FPGA konteyneri. FPGA'nın içi bire bir modellenmez; takılan her
IP bloğu davranışsal bir modeldir. Konteyner şunları sağlar:
- **Adres haritası**: içte bir `dt::common::BusRouter`; bloklar kendi pencerelerinin ofsetini görür.
- **Köprü portu**: `bridge` TLM hedef soketi (EMIF16 köprüsü, ileride SPI köprüsü buraya bağlanır).
- **Saat**: `clock_hz` ya da `clk_in` portu; her bloğun `clk` portuna dağıtılır.
- **Kesmeler**: `irq[i]` çıkışları; aynı hatta bağlı blokların istekleri VEYA'lanır.
- **Reset**: `reset` yüksekken erişim GENERIC_ERROR, yükselen kenarda bütün bloklar `reset()`.

## Dosyalar
| Dosya | İçerik |
|---|---|
| `include/dt/fpga/container/ip_block.hpp` | Blok arayüzü `IpBlock`, `Params` okuyucuları, `BlockRegistry` |
| `include/.../fpga_container.hpp`, `src/fpga_container.cpp` | `FpgaContainer`, `ContainerConfig`, `BlockSpec` |
| `include/.../blocks.hpp`, `src/blocks.cpp` | Yerleşik bloklar `ip_regbank`, `ip_scratch_ram` |
| `manifest.yaml`, `blocks/*/manifest.yaml` | Konteyner ve blok manifestleri (doğrulandı) |
| `tests/test_container.cpp` | Kayıt, adres haritası, çakışma/hata mesajları, IRQ VEYA, saat, reset, raz |

## Kullanım
```cpp
dt::fpga::ContainerConfig c;
c.clock_hz = 100e6; c.irq_count = 2;
c.blocks = {{"regs", "ip_regbank", 0x0000, {{"id_value", "0x5A17"}}, 0},
            {"ram",  "ip_scratch_ram", 0x1000, {{"size_bytes", "4096"}}, -1}};
dt::fpga::FpgaContainer fpga("fpga", c);
bridge.fpga.bind(fpga.bridge);
fpga.irq[0].bind(xint1_signal);
```
Kurulum hataları (bilinmeyen tip, çakışan pencere, aralık dışı irq, bozuk parametre) blok adıyla
`std::invalid_argument` verir; ör. `fpga: block 'ovl': BusRouter fpga.router: window 'ovl' overlaps 'ram'`.

## Yeni blok eklemek (ip_uart, ip_gpio, ip_fft, ip_filter, ip_custom)
1. `IpBlock`'tan türet: `bus_socket()`, `window_size()`, `type_name()`, gerekiyorsa `reset()`.
   Register'lar için `dt::common::RegTarget` (32 bit) ya da `IpRegBank` gibi 16 bit banka kullanılabilir.
   EMIF16 köprüsü 16 bit ve byte enable'lı erişim yapar; byte enable desteklemeyen blok için köprü
   oku-değiştir-yaz yapar.
2. Kesme için `irq` portunu sür (I1 seviye). Pin/sinyal portlarını blok kendisi tanımlar.
3. `BlockRegistry::instance().add("ip_xxx", fabrika)` ile konteyner kurulmadan önce kaydet
   (yerleşikler `register_builtin_blocks()` içinde).
4. `blocks/ip_xxx/manifest.yaml` yaz ve `python3 library/common/tools/validate_manifest.py` ile doğrula.
Verilator RTL modeli de aynı `IpBlock` arayüzünün arkasına takılabilir.

## MAX 10 (10M16 / 10M50) işleri için
Aygıta özgü konteyner bu sınıfı sarmalı ya da ondan türemeli ve şunları eklemeli:
aygıt sınırları (kullanıcı I/O ve kesme pini sayısı → `irq_count`, M9K blok RAM toplamı →
`ip_scratch_ram` boyları toplamı kontrolü, PLL/saat kaynakları → `clk_in`), açılış davranışı
(yapılandırma süresi boyunca `reset` yüksek, CONF_DONE), UFM/CFM gibi aygıt blokları. Manifestte
`part_numbers` ve `kind: fpga`. Köprü tarafı değişmez.

## Açık konular
- Kart dosyası yükleyicisi henüz yok; `blocks` listesi doğrudan `ContainerConfig`'e çevrilecek.
- Bloklara özel sinyal portlarının (ör. FPGA pinleri) kart dosyasında nasıl adlandırılacağı mimaride tanımsız.

Not (MAX 10 iş parçacığı): 10M16 aygıt modeli ve aile katmanı `library/fpga/devices/max10/` altında.
