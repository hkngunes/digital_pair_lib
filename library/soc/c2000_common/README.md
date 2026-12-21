# C2000 ortak katmanı (`c2000_common`)

TI C2000 ailesindeki C28x çiplerinin ortak parçaları. F28379D modeli (`soc/f28379d`) ve F28388D'nin
CPU1 modeli (`soc/f28388d/cpu1`) bunların üstüne yalnız kendine özgü olanı ekler. Kart dosyasında kullanılan bir bileşen değildir, bu yüzden manifesti yoktur;
çipin manifesti çip klasöründedir (ör. `soc/f28379d/manifest.yaml`).

## Ne var

| Dosya | İçerik |
|---|---|
| `dt/soc/c2000/device_base.hpp` | `DeviceBase`: C28x çekirdeği, CPU veri yolu, çerçeve (frame) tablosu, cihaz başına bellek tablosu (RAM/ROM/OTP blokları, tek flash bankası), flash klasörü (en yeni firmware dosyası), kalıcı flash (`<flash_dir>/.dt_state/`), boot ROM çatısı (mod -> giriş noktası, nesne modu), zaman döngüsü (çevre birimleri CPU zamanına getirilir, IDLE atlanır, bekleyen reset), EMIF gibi dış pencereler. `CommonConfig`, `DeviceInfo`, `FlashSector` |
| `dt/soc/c2000/periph.hpp` | `Peripheral`, `BusCtx`, `RegBank16` (EALLOW korumalı register bankası), `StorageFrame` (modellenmemiş birim: yazılanı saklar, ilk erişimde olay), `IrqId` |
| `dt/soc/c2000/peripherals.hpp` | `Pie` (12x16 kesme, vektör tablosu, `PieVectorFrame`), `CpuTimer`, `Sci` (FIFO, kesmeler, baud zamanlaması), `Watchdog` |
| `dt/soc/c2000/gpio.hpp` | `Gpio` (pin sayısı parametre; F2837xD ve F2838x: 169 pin, A..F portları), `GpioCtrlFrame`, `GpioDataFrame`, `GpioDataReadFrame` (F2838x'in GPxDAT_R okuma registerları, 0x7F80) |
| `dt/soc/c2000/loader.hpp` | Yükleyici: TI ELF (EABI), TI COFF, hex2000 Intel HEX / S-record / TI-TXT, `.bin` |

Çipe özgü kalanlar çip klasöründedir: bellek haritası ve çevre birimi çerçeve listesi, saat ağacı
(F28379D: IMULT/FMULT PLL; F28388D'de farklı), CPUSYS, boot pinleri, MEMCFG RAM başlatma, flash
pompa semaforunun yeri, kesme bağlantıları.

## Yeni bir çip nasıl eklenir

`DeviceBase`'ten türetin ve yapıcıda:
1. `add_ram` / `add_rom` ile bellek bloklarını, `DeviceInfo` ile flash bankasını (taban, boyut,
   sektörler), olay kaynağı adını ve kalıcı flash dosya adını verin.
2. Çevre birimlerini `add_frame`, modellenmemiş çerçeveleri `add_storage` ile ekleyin; zamanla
   çalışanları `add_timed` ile kaydedin, CPU vektörleri için `set_vector_pie` çağırın.
3. `reset_hw()` içinde birimleri reset değerine getirip `cycle_ps_`'i (SYSCLK) ayarlayın.
   Gerekirse `boot_mode_from_pins()`, `boot_entry()` (flash/debugger dışındaki boot modları),
   `storage_write_hook()` ve `after_periph_write()` kancalarını yazın.
4. Birden çok çekirdekli çipte: başka nesnenin tuttuğu RAM'i `add_shared_ram` ile (yazma izni
   fonksiyonuyla) bağlayın; resette tutulan çekirdeğin zamanını `skip_to` ile ilerletin
   (örnek: `soc/f28388d/c28x_dual`).

Örnek: `soc/f28379d/src/device.cpp` ve `soc/f28388d/cpu1/src/cpu1.cpp`, en küçük örnek: `tests/test_common.cpp`.

## Derleme ve test

```sh
cmake -S library/soc/c2000_common -B build/c2000_common && cmake --build build/c2000_common -j
build/c2000_common/test_c2000_common
```

`soc/f28379d` derlenince bu katman da derlenir ve testi `ctest` ile birlikte koşar.
`tests/test_common.cpp` (33 kontrol): küçük bir örnek cihazla bellek tablosu, çerçeve tablosu,
saklama çerçeveleri, flash kuralları, boot çatısı, zaman döngüsü (CPU timer kesmesi) ve pin
sayısı parametreli GPIO. Ortak kodun asıl davranış testi F28379D'nin 71 cihaz testi ve SystemC testidir.

Varsayımlar: `DOGRULAMA_NOTLARI.md`.
