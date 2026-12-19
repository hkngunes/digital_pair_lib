# Ortak arayüzler (library/common)

Sahibi: Cortex-M4F çekirdek iş parçacığı. Bu katman artık yalnızca **eklemeli** değişir:
var olan tip, alan ve davranış silinmez ya da anlamı değiştirilmez. Bir ihtiyaç varsa yeni
başlık/alan ekleyin ve burada belgeleyin (diğer iş parçacıkları buna karşı kod yazıyor).

Mimari kaynak: Claude Doc "Dijital ikiz emülatörü mimari belgesi" bölüm 3, 4, 8.
SystemC 2.3.4 + TLM-2.0, loosely-timed (LT). C++17. Lisans: Apache-2.0.

## Kullanım

```cmake
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/../../common ${CMAKE_BINARY_DIR}/dt_common)
target_link_libraries(benim_hedefim PUBLIC dt_common)   # include yolu + SystemC
```
Ubuntu'da SystemC: `sudo apt install libsystemc-dev` (2.3.4). Başka yerde `SYSTEMC_HOME`.

## Başlıklar

| Başlık | İçerik |
|---|---|
| `dt/common/bus.hpp` | bus kuralları B1..B8, `BusAttr` uzantısı, `load_le/store_le`, `make_access` |
| `dt/common/bus_router.hpp` | `BusRouter`: adres çözücü, ofset çevirisi, DMI/dbg iletimi |
| `dt/common/reg_target.hpp` | `RegTarget`: register bankası + TLM hedef soketi (çevre birimleri için) |
| `dt/common/irq.hpp` | IRQ kuralları I1..I3, `IrqLine`, `IrqOutPort`, `IrqInPort`, `OptionalPort` |
| `dt/common/signal.hpp` | signal/analog kuralları S1..S3, A1 ve port tipleri |
| `dt/common/net.hpp` | `Net`: çok sürücülü pin teli (GPIO, buton, LED), pull-up/down, çakışma |
| `dt/common/clock.hpp` | saat/reset kuralları C1..C4, `ClockRate`, `ResetLine`, döngü/zaman çevirisi |
| `dt/obs/event.hpp` | `Event{time_s, source, type, data}`, `EventSink` (AS5048A ile aynı tanım) |
| `dt/obs/hub.hpp` | `Hub` (global olay dağıtıcı, bileşen başına seviye), `Publisher`, `Level` |
| `dt/iface/spi_frame.hpp` | Çerçeve seviyesi SPI kuralı ve `SpiFrameExtension` (AS5048A'dan taşındı) |
| `manifest.schema.json` | `manifest.yaml` için JSON Schema |
| `tools/validate_manifest.py` | Manifest doğrulayıcı (`python3 validate_manifest.py manifest.yaml`) |

## Kurallar (özet)

### bus
- **B1** Yalnız `b_transport` (+ yan etkisiz `transport_dbg`). nb_transport kullanılmaz.
- **B2** Hedef, kendi penceresinin başından **ofset** görür; tabanı `BusRouter` çıkarır.
- **B3** Little-endian. **B4** Byte enable isteğe bağlı; desteklemeyen hedef `TLM_BYTE_ENABLE_ERROR_RESPONSE` döner.
- **B5** Yanıtlar: OK; ADDRESS_ERROR (boş adres / ayrılmış register → CPU bus fault); GENERIC_ERROR (slave hatası, ör. saati kapalı çevre birimi); COMMAND_ERROR (ör. ROM'a yazma); BURST_ERROR (desteklenmeyen genişlik).
- **B6** Hedef gecikmeyi `delay`'e **ekler**, `wait()` çağırmaz. Senkronu initiator (quantum keeper) yapar.
- **B7** DMI yalnız düz bellekler için, isteğe bağlı. **B8** Initiator `BusAttr` ekler (master_id, privileged, instruction, exclusive, debug); hedef onsuz da çalışmalı.

### irq
- **I1** `sc_signal<bool>`, `true` = istek. Çevre birimi, maskelenmiş kesme durumu set olduğu sürece hattı yüksek tutar (seviye).
- **I2** Darbe veren kaynak en az bir delta yüksek tutar; denetleyici yükselen kenarı pending olarak kilitler (Cortex-M NVIC böyle).
- **I3** Kaynak kimliği = denetleyici giriş indeksi (ör. TM4C123'te NVIC `irq[5]` = UART0). Bir hatta tek kaynak.

### signal / analog / net
- **S1** Tek sürücülü sinyal `sc_signal<bool>`; çok bitli `sc_signal<uint32_t>` (+ manifestte `width`).
- **S2** Birden çok sürücülü kart teli (GPIO pini, buton, LED, I2C) `dt::common::Net`. Sürücü durumları: `HiZ, PullDown, PullUp, Low, High`. Güçlü > zayıf > HiZ; Low+High = `Conflict` (uyarı olayı).
- **S3** Değişim zamanı = yazma anının SystemC zamanı. Seri hatlar sinyal seviyesinde bit süresinde değişir.
- **A1** Analog `sc_signal<double>`, birim manifestte (SI temel birimi, aksi yazılmadıkça).

### saat / reset
- **C1** Saat **işlevseldir**: `sc_signal<double>` = frekans (Hz), 0 = durmuş. Kimse her çevrimde saat toggle etmez.
- **C2** Çevre birimi saat kapısı: ayrı `clk_en` (bool) ya da frekansı 0 yapmak; manifest hangisi olduğunu söyler.
- **C3** Reset `sc_signal<bool>`, `true` = resette. **C4** Yazılım sistem reset isteği `sysresetreq` çıkışı (darbe).

### gözlemlenebilirlik
- Her olay: `time_s, source (örnek kimliği), type, data{...}`; `Publisher` ayrıca `data["level"]` ekler.
- Bileşen `dt::obs::Publisher pub_{name()}` tutar ve `pub_.emit(...)` çağırır. Hub sink yoksa maliyet ~0.
- Seviye bileşen başına: `Hub::instance().set_level("uart0", Level::Debug)`. Varsayılan `Info`. Çok sık olaylar (`bus_access`, komut izi) `Trace` seviyesinde.
- Önerilen olay tipleri: `bus_access`, `irq_change`, `signal_change`, `net_change`, `net_conflict`, `analog_in`, `register_write`, `cpu_exception`, `cpu_lockup`, `test_result`.

### manifest (manifest.yaml)
Şema: `manifest.schema.json` (katı, `additionalProperties: false`). Zorunlu: `name, kind, description, params, ports, example`.
İsteğe bağlı: `part_numbers, model_level, implementation{cpp_class, core_class, header, cmake_target}, registers, test_hooks, events, verification`.
Parametre: `{type, unit, default, min, max, enum, items, doc, source}`. `source`: `DS` (veri sayfası + bölüm), `ARM` (mimari kılavuz), `A-n` (varsayım no), `MODEL`.
Port: `{iface: bus|irq|signal|analog|net|clock|reset, dir: initiator|target|in|out|inout, protocol, width, count, unit, window_size, optional, doc}`.
Not: mimari belgede 4 arayüz var; `net`, `clock`, `reset` bunların özel halleridir (net = çok sürücülü signal, clock/reset = signal üzerinde kural). Şemaya eklendi, mimari belgeye de eklenmesi önerilir.

## AS5048A ile ilişki
`library/sensors/as5048a/include/dt/obs/event.hpp` ve `dt/iface/spi_frame.hpp` buradakilerle aynı tanımlara sahip
(ODR gereği token düzeyinde aynı tutulur). İki include yolu birlikte kullanılabilir.

## Kart entegrasyonu eklemeleri (2026-12-18)

Sahip artık kart entegrasyonu iş parçacığı (çekirdek iş parçacığı bitti). Kural aynı: yalnız eklemeli.

| Eklenen | İçerik |
|---|---|
| `board.schema.json`, `tools/validate_board.py` | Kart dosyası (`boards/<kart>.yaml`) şeması ve anlam denetimi: tip ve parametre manifestte var mı, aralık/enum, port adı ve indeksi, yön, arayüz türü uyumu, tek sürücü, pencere çakışması |
| `bus_router/manifest.yaml` | `BusRouter` bir bileşen tipi olarak (`type: bus_router`). Kartta: `{ from: mcu.bus, to: bus }`, `{ from: bus, to: x.bus, at: 0x..., size: 0x... }` |
| `dt/common/irq_merge.hpp` | `IrqMerge`: N girişli VEYA (I3'te "bir hatta tek kaynak"; çipin kendisi OR'luyorsa kart `via: irq_or` yazar) |
| `dt/common/clock.hpp` `time_until()` | Mutlak son tarih için `notify` gecikmesi; çözünürlükten yakın gelecek sıfıra değil bir adıma yuvarlanır (sysctl ve bellek modelleri resetten sonra aynı anda sonsuz döngüye giriyordu) |
| `library/sim` | `dt_board_sim`: kart dosyasından SystemC netlist; bağlama kuralları `library/sim/README.md` |

### Bağlama kuralı (kart dosyası -> C++)

Manifest port adı = C++ nesnesinin SystemC adı; dizi portu `ad[i]` = `sc_vector` öğesi. Tür:
`clock`/`analog` -> `sc_signal<double>`, `irq`/`reset`/`signal` -> `sc_signal<bool>`
(`signal` + `width > 1` -> `uint32_t`), `net` -> `Net`, `bus` -> TLM soket. Bileşen yazarları
için: portu manifestteki adla oluşturun (`bus("bus")`, `irq("irq", n)`), isteğe bağlı portları
`OptionalPort`/`*_optional` soketle tanımlayın; böylece simülatöre ek kod gerekmez.

### Birimlerden gelen kurallar (kabul edildi; başlıklar yerinde kalır)

Aşağıdaki kurallar ortak kural sayılır. Başlıklar şimdilik birimin klasöründe, kendi ad
alanında durur (taşımak ODR ve include yollarını bozacağı için); yeni bir model aynı başlığı
include eder.

| Protokol (`ports.*.protocol`) | Kural | Başlık |
|---|---|---|
| `uart_frame` | U1..U4: bir `b_transport` = bir karakter/break, `SerialFrameExtension`, alıcı kendi baud'uyla örnekler | `soc/tm4c123/uart/include/dt/serial/serial_frame*.hpp` |
| `spi_link` | SP1..SP6 (spi_frame'e ek): `SpiLinkExtension`, master son kenarda çağırır, sürülmeyen MISO 1 | `soc/tm4c123/ssi/include/dt/iface/spi_link.hpp` |
| `i2c_link` | I2C1..I2C7: bir çağrı = bir evre (Start/Write/Read/Stop), slave `wait()` ile saat uzatabilir (B6 istisnası) | `soc/tm4c123/i2c/include/dt/iface/i2c_link.hpp` |
| `dma_req`, `dma_sreq`, `dma_done` | R1..R6: burst ve tekli istek ayrı bool hat, seviye ya da darbe, yükselen kenar kilitlenir | `soc/tm4c123/udma/include/dt/dma/dma_request.hpp` |
| `can_frame` | K1..K8: bir işlem = tam çerçeve, SOF'ta hakemlik, ACK yuvası | `soc/tm4c123/can/include/dt/can/can_frame*.hpp` |
| `usb_txn` | W1..W7: işlem seviyesi tam hız USB, tek host tek aygıt | `soc/tm4c123/usb/include/dt/usb/usb_txn*.hpp` |

Adlandırma: uyku çıkışları `sleeping`, `sleepdeep` (CPU -> sysctl); ADC tetikleri kaynakta
`adc_trig*`, ADC'de `timer_trig[n]`, `pwm0_trig[n]`, `pwm1_trig[n]`, `gpio_trig[n]`; DMA
istekleri çevre biriminde `dma_*_req` (tekli, `udma.sreq[]`) ve `dma_*_burst` (burst, `udma.req[]`);
boyutsuz analog oran `unit: "1"`.

### Öneri dosyalarının durumu

| Dosya | Durum |
|---|---|
| PROPOSALS_memory.md | P-1 uygulandı (sysctl `nv_forward`). P-2 CPU bit-band'i kendi yapıyor; bellek pencereleri kartta eşlenmez. P-3: ROM_ HLE yok, karar `library/sim/README.md`. P-4 tamam |
| PROPOSALS_sysctl.md | P-1/P-2 sysctl'in yerel çözümüyle çalışıyor, ortak `RegTarget` değişmedi. P-3 adlar yukarıda |
| PROPOSALS_uart.md | P-1 kural kabul (`uart_frame`), başlık yerinde. P-2 `icdi_vcp` olarak kullanılıyor. P-3 kartta çerçeve seviyesi seçildi (ek_tm4c123gxl S-04) |
| PROPOSALS_ssi_i2c.md | P-1, P-3 kural kabul. P-2 `spi_cs_demux` simülatörde. P-4 şema değişmedi. P-5 (GPIO'dan pin yönlendirme bilgisi) açık |
| PROPOSALS_udma_hib.md | P-1 kural kabul + `IrqMerge`. P-2 uygulandı: UART/SSI `dma_rx_burst`/`dma_tx_burst`. P-3 uygulandı: sysctl `por`. P-4 not |
| PROPOSALS_pwm_qei.md | P-2 adlar kartta kullanıldı (ADC `timer_trig`, `pwm*_trig`). P-1, P-3 not |
| PROPOSALS_can_usb.md | P-1, P-3 kural kabul. P-5 uygulandı: sysctl `usbpll_hz`. P-6 örnek dosyalar tırnaklandı |
| PROPOSALS_emif.md, PROPOSALS_c28x.md, PROPOSALS_max10.md | F28379D / MAX 10 iş parçacıklarının; bu entegrasyonda ele alınmadı |

## Canlı izleme eklemeleri (2026-12-19)

- `dt/obs/hub.hpp`: `Hub::generation()`; `Publisher` seviyesini önbelleğe alır (bileşen başına seviye
  verilince her `enabled()` çağrısındaki harita araması kalktı). Davranış aynı.
- `dt::sim::Board::object("bileşen.port[i]")`: bir uç adının SystemC nesnesi (genel sinyal probe'u için).
- Birim izleme sözleşmesi `<birim>/monitor/{monitor.yaml, probe.cpp, view.js}`: `library/monitor/README.md`.
- `tm4c123_gpio_port.reset` girişi ve `reset_button` kart parçası eklendi (kart keşfi S-09 kapandı).
