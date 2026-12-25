# C2000 ortak katmanı (`c2000_common`)

TI C2000 ailesindeki C28x çiplerinin ortak parçaları. F28379D modeli (`soc/f28379d`) ve F28388D'nin
CPU1 modeli (`soc/f28388d/cpu1`) bunların üstüne yalnız kendine özgü olanı ekler. Kart dosyasında kullanılan bir bileşen değildir, bu yüzden manifesti yoktur;
çipin manifesti çip klasöründedir (ör. `soc/f28379d/manifest.yaml`).

## Ne var

| Dosya | İçerik |
|---|---|
| `dt/soc/c2000/device_base.hpp` | `DeviceBase`: C28x çekirdeği, CPU veri yolu, çerçeve (frame) tablosu, cihaz başına bellek tablosu (RAM/ROM/OTP blokları, tek flash bankası), flash klasörü (en yeni firmware dosyası), kalıcı flash (`<flash_dir>/.dt_state/`), boot ROM çatısı (mod -> giriş noktası, nesne modu), zaman döngüsü (çevre birimleri CPU zamanına getirilir, IDLE atlanır, bekleyen reset), EMIF gibi dış pencereler (`add_ext_bus`: erişim süresi kadar CPU bekler). `CommonConfig`, `DeviceInfo`, `FlashSector` |
| `dt/soc/c2000/periph.hpp` | `Peripheral`, `BusCtx`, `RegBank16` (EALLOW korumalı register bankası), `StorageFrame` (modellenmemiş birim: yazılanı saklar, ilk erişimde olay), `IrqId` |
| `dt/soc/c2000/peripherals.hpp` | `Pie` (12x16 kesme, vektör tablosu, `PieVectorFrame`), `CpuTimer`, `Sci` (FIFO, kesmeler, baud zamanlaması), `Watchdog` |
| `dt/soc/c2000/gpio.hpp` | `Gpio` (pin sayısı parametre; F2837xD ve F2838x: 169 pin, A..F portları), `GpioCtrlFrame`, `GpioDataFrame`, `GpioDataReadFrame` (F2838x'in GPxDAT_R okuma registerları, 0x7F80) |
| `dt/soc/c2000/loader.hpp` | Yükleyici: TI ELF (EABI), TI COFF, hex2000 Intel HEX / S-record / TI-TXT, `.bin` |
| `dt/soc/c2000/epwm.hpp` | `Epwm` (M6): zaman tabanı (yukarı, aşağı, yukarı-aşağı, gölge TBPRD, faz/sync), karşılaştırma A-D (gölge yükleme), action qualifier (TI öncelikleri, yazılım zorlama), dead band (RED/FED, kutup, takas), trip zone (TZ1-6, DCAEVT1/2, DCBEVT1/2, OST/CBC, kesme), olay tetikleme (INT, SOCA/SOCB, ön bölücü). F2837xD ve F2838x sync düzeni |
| `dt/soc/c2000/adc.hpp` | `Adc` + `AdcResultFrame` (M6): 16 SOC, tetikler, öncelik/round robin, örnekleme penceresi + ADCCLK dönüşüm süresi, 12/16 bit, diferansiyel, ADCINT1-4 (bayrak, taşma, sürekli kip, SOC yeniden tetikleme), PPB ofsetleri |
| `dt/soc/c2000/eqep.hpp` | `Eqep` (M6): dördün / yön-sayım / yukarı / aşağı çözme, konum sayacı ve sıfırlama kipleri, indeks mandalı, birim zamanlayıcı, watchdog, yakalama birimi, konum karşılaştırma, kesmeler |
| `dt/soc/c2000/cmpss.hpp` | `Cmpss` (M6): yüksek/düşük karşılaştırıcı, iç 12 bit DAC'ler, CTRIPH/CTRIPL yolları, mandal |
| `dt/soc/c2000/i2c.hpp` | `I2c` (M8): denetleyici (master) gönderici/alıcı, 7 bit adres, tekrarsız (I2CCNT) ve tekrar kipi, tekrarlı START, NACK, NACKMOD, 16 sözcük TX/RX FIFO ve kesmesi, I2CISRC ve temel kesme, dijital geri döngü, veri beklerken SCL tutma (XSMT, RSFULL), IPSC/ICCL/ICCH'den SCL hızı ve faz süreleri. Hat: `on_bus` (faz başına bir çağrı, kartın i2c_link protokolü) |
| `dt/soc/c2000/spi.hpp` | `Spi` (M8): denetleyici kipi, 1-16 bit karakter, kaydırma registerı (sola dayalı gönderim, sağa dayalı alım), SPITXBUF çift tampon, INT_FLAG/OVERRUN, 16 sözcük FIFO'lar (seviye, kesme, taşma, TXDLY), iç geri döngü, TALK, SPIBRR/LSPCLK hızı, saat kutbu/fazı. Hat: `on_frame` (karakter başına, spi_frame/spi_link) |
| `dt/soc/c2000/xint.hpp` | `Xint`: dış kesmeler XINT1-5 (kutup, SYSCLK sayacı), giriş X-BAR girişi ve PIE hattı tabloları; hat `ControlUnits::on_input_xbar`'dan gelir. Bugün F28388D'nin iki C28x çekirdeği kullanır |
| `dt/soc/c2000/control.hpp` | `ControlUnits` (M6): yukarıdakilerin hepsi bir arada ve aralarındaki bağlar: veri yolu çerçeveleri, ePWM SOC ve CPU timer TINT -> ADC, ePWM sync zinciri, CMPSS -> ePWM X-BAR -> digital compare, giriş X-BAR -> TZ1-3, pin mux (ePWM çıkışları pinleri sürer, eQEP girişleri pinlerden), kesmeler. Cihaz tek bir zamanlı nesne olarak ekler |

I2C ve SPI (M8): F2837xD (I2CA-B, SPIA-C) ve F2838x (I2CA-B, SPIA-D) aynı blokları kullanır
(C2000Ware hw_i2c.h / hw_spi.h aynı; F2838x'te ek BYTESENT ve EMDR.FCM). Çerçeve tabanları I2CA 0x7300,
I2CB 0x7340 (0x40), SPIA 0x6100 + 0x10 x n; kesmeler I2Cx 8.1/8.2, 8.3/8.4, SPIA 6.1/6.2, SPIB 6.3/6.4,
SPIC 6.9/6.10, SPID 6.11/6.12. Cihaz yalnız ekler ve hattı bağlar:

```cpp
i2c_[0] = std::make_unique<c2000::I2c>('A', /*f2838x*/ true);
i2c_[0]->on_int1 = [this] { pie_.raise(8, 1); };  i2c_[0]->on_int2 = [this] { pie_.raise(8, 2); };
i2c_[0]->on_bus = [this](c2000::I2cXfer& x) { ...hedef ACK / veri verir... };
add_frame(0x7300, 0x40, i2c_[0].get());  add_timed(i2c_[0].get());
// saat: i2c set_sysclk_hz(SYSCLK), spi set_lspclk_hz(LSPCLK); reset_hw(): reset()
```

Örnekler: `soc/f28379d/src/device.cpp`, `soc/f28388d/cpu1/src/cpu1.cpp` (CPUSEL6/7 ile CPU2'ye verme).

Çipe özgü kalanlar çip klasöründedir: bellek haritası ve çevre birimi çerçeve listesi, saat ağacı
(F28379D: IMULT/FMULT PLL; F28388D'de farklı), CPUSYS, boot pinleri, MEMCFG RAM başlatma, flash
pompa semaforunun yeri, kesme bağlantıları.

GPIO'ya M6'da eklenenler: pin mux okuma (`mux()`), çevre biriminin pini sürmesi (`set_alt()`),
`on_pin` (cihazın sürdüğü seviye değişti), `on_input` (kart bir girişi değiştirdi), `on_ctrl_write`.
CPU timer'a `on_tint` (ADC tetiği, TIE'den bağımsız).

## Kontrol birimlerini bir cihaza bağlama (M6)

```cpp
c2000::ControlConfig cc;  cc.epwms = 16;  cc.f2838x = true;     // F2837xD: 12, false
control_ = std::make_unique<c2000::ControlUnits>(cc, gpio_);
for (const auto& f : control_->frames()) add_frame(f.base, f.size, f.p);   // eski saklama çerçeveleri yerine
add_timed(control_.get());          // CPU timer'lardan önce: aynı adımdaki TINT ADC'leri yerinde bulur
control_->on_irq = [this](auto, unsigned, unsigned g, unsigned b) { pie_.raise(g, b); };
timer_[i]->on_tint = [this, i] { control_->cpu_timer_tint(1, i); };
gpio_.on_pin = ...pin_changed(pin)...;  gpio_.on_input = ...;  gpio_.on_ctrl_write = ...remap_pins()...;
// saat: control_->set_clocks(SYSCLK, EPWMCLK, TBCLKSYNC); reset_hw(): control_->reset()
// kart: control_->set_analog(adc, kanal, volt), set_cmpss_input(n, Cmpss::HP, volt)
```

Örnekler: `soc/f28379d/src/device.cpp`, `soc/f28388d/cpu1/src/cpu1.cpp` (CPUSELx ile CPU2'ye verme:
`soc/f28388d/cpu2/src/cpu2.cpp`).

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
build/c2000_common/test_c2000_control
build/c2000_common/test_c2000_i2c_spi
# TI driverlib uyum testi: cmake -S ... -DDT_C2000WARE_DIR=<c2000ware-core-sdk>
```

`soc/f28379d` derlenince bu katman da derlenir ve testi `ctest` ile birlikte koşar.
`tests/test_control.cpp` (72 kontrol, M6): CPU'suz bir tezgâhta register yazarak: ePWM dalga
biçimi (periyot, doluluk, ilk periyot, gölge CMPA yüklemesi, durdurma, TBCLKSYNC), yukarı-aşağı sayım ve
dead band (RED/FED süreleri, çıkışlar hiç birlikte yüksek değil), ePWM SOCA -> ADC (dönüşümün bittiği
an, sonuç, ADCINT bayrağı/taşma, ePWM INT ön bölücü ve bayrak, ETFRC), ADC öncelik/round robin, 16 bit
diferansiyel, EALLOW, kapalı ADC, ADCINT2 yeniden tetikleme, eQEP (ileri/geri sayım, yön, indeks
mandalı, taşma, PCRM sıfırlama, 1 ms birim zamanlayıcı kesmesi ve mandal, yakalama periyodu), CMPSS ->
X-BAR -> DCAEVT1 OST trip ve kesmesi, TZCLR, giriş X-BAR'dan TZ1 CBC trip, F2838x SYNCINSEL ve F2837xD
zinciriyle faz kilidi, pin mux'un bırakılması, F2838x'e özgü ePWM13 pini. Beklenen değerler register
ayarlarından elle hesaplandı.

`tests/test_control_driverlib.cpp` (41 kontrol, yalnız `-DDT_C2000WARE_DIR=<C2000Ware>` ile): TI'nin
f2838x `epwm`, `adc`, `eqep`, `cmpss`, `xbar` sürücüleri değiştirilmeden ev sahibi için derlenir ve
modellerle çalışır (`soc/f28388d/common/tests` ara katmanı); adımlar C2000Ware örneklerini izler
(epwm_ex2, dead band + sync, adc_ex2, eqep_ex2, cmpss_ex1). driverlib ASSERT sayısı 0.

`tests/test_i2c_spi.cpp` (125 kontrol, M8): CPU'suz tezgâhta register yazarak: I2C reset değerleri ve
SCL hızı (d = 7/6/5), TMP100 tipi okuma (işaretçi yazma STOP'suz, ARDY, tekrarlı START, 2 bayt, son
bayta NACK, DRR okunmadan ikinci baytın beklemesi ve STOP'un gecikmesi; fazların zamanı µs'si µs'sine),
adres NACK'i ve ISRC sırası (NACK, ARDY, SCD), TX FIFO ile 3 bayt yazma ve FIFO kesmesi, TX boşalınca
SCL tutma, FIFO'lu dijital geri döngü, IRS reset, tekrar kipi; SPI 8 bit karakter, BUFFULL, INT_FLAG,
OVERRUN, kaydırma registerı, mod eşlemesi, 16 bit, TALK = 0, FIFO + TXDLY zamanlaması, RX FIFO kesmesi
ve taşması, iç geri döngü. Beklenen değerler register ayarlarından elle hesaplandı.

`tests/test_i2c_spi_driverlib.cpp` (35 kontrol, yalnız `-DDT_C2000WARE_DIR` ile): TI f2838x `i2c.c` ve
`spi.c` değiştirilmeden modellerle: i2c_ex1_loopback (DLB + FIFO), I2C_initController değerleri, TMP100
tipi okuma ve yazma, NACK'te STOP; spi_ex1/ex2 geri döngü, SPI_setConfig, SPI_pollingNonFIFOTransaction
ve SPI_pollingFIFOTransaction (12 bit, 20 sözcük) bir hedefe. driverlib ASSERT sayısı 0.

`tests/test_common.cpp` (33 kontrol): küçük bir örnek cihazla bellek tablosu, çerçeve tablosu,
saklama çerçeveleri, flash kuralları, boot çatısı, zaman döngüsü (CPU timer kesmesi) ve pin
sayısı parametreli GPIO. Ortak kodun asıl davranış testi F28379D'nin 71 cihaz testi ve SystemC testidir.

Varsayımlar: `DOGRULAMA_NOTLARI.md`.
