# library/sim: kart simülatörü (dt_board_sim)

Bir kart dosyasını (`boards/<kart>.yaml`) okur, kütüphanedeki modellerden kartı kurar,
flash klasöründeki binary'yi yükler ve çalıştırır. Kart dosyası dışında kart bilgisi yoktur:
yeni bir kart için C++ yazılmaz, yalnız YAML yazılır.

## Derleme

```sh
sudo apt install libsystemc-dev libyaml-cpp-dev cmake g++     # SystemC 2.3.4
cmake -S library/sim -B build/sim -DCMAKE_BUILD_TYPE=Release
cmake --build build/sim -j
(cd build/sim && ctest)                                        # test_sim
```

## Çalıştırma

```sh
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --press-on-prompt
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --flash başka/klasör --uart-log emu.log
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --set icdi.mode=tcp --set icdi.realtime=true --no-stop   # sonra: nc 127.0.0.1 5000
build/sim/dt_board_sim boards/f28388d_kart.yaml --time 0.1 --stop-on "CPU1: M5 bitti"   # F28388D kartı (M7)
```

F28388D kartının flash klasörü çekirdek başına alt klasör taşır (`cpu1/`, `cpu2/`, `cm/`); bugünkü
M5 test programları `END` satırı yazmaz, bu yüzden çıkış kodu 3'tür (sonuç `test_board_f28388d`'de).

| Seçenek | Anlamı |
|---|---|
| `--flash DIR` | Kart dosyasındaki `flash.dir` yerine bu klasör |
| `--time S` | En çok S saniye simülasyon zamanı (varsayılan 60) |
| `--uart-log FILE` | Seri uçların (`icdi_vcp`) aldığı metni dosyaya da yazar; ekrana her zaman yazar |
| `--stop-on TEXT`, `--no-stop` | `END ` ile başlayan satırdan 20 ms sonra durur (varsayılan) / durmaz |
| `--press-on-prompt` | `PROMPT press SW1 ...` satırında 0.3 s sonra `sw1` düğmesine basar |
| `--set ID.PARAM=DEĞER` | Bir bileşen parametresini ezer (ör. `--set mcu.trace_instructions=true`) |
| `--events FILE`, `--level L`, `--level-of ID=L` | Gözlem olayları (JSON satırları) ve seviyeleri |
| `--list-ports` | Her bileşenin bağlanabilir portlarını yazar ve çıkar |
| `--verbose` | Bağlantı raporu |
| `--monitor FILE\|auto`, `--shm`, `--speed X`, `--sample-hz N`, `--paused` | Canlı izleme (`library/monitor/README.md`); `auto` = `<kart>.monitor.yaml` |

Çıkış kodu: 0 = son `END` satırı PASS, 2 = FAIL, 3 = `END` yok, 1 = yapılandırma hatası.
Uyarı ve hata seviyesindeki olaylar her zaman stderr'e yazılır.

## Kart dosyası

Dört bölüm. Şema: `library/common/board.schema.json`; anlam denetimi:
`python3 library/common/tools/validate_board.py boards/<kart>.yaml` (simülatör aynı kuralları uygular).

```yaml
board: { name: ek_tm4c123gxl, description: ... }
flash: { dir: ek_tm4c123gxl/flash, target: mem }     # kart dosyasına göre göreli
components:
  - { id: mcu, type: cortex_m4f, params: { fpu: true } }   # type = bir manifest.yaml'ın name'i
connections:
  - { from: mcu.bus, to: bus }                                # initiator -> bus_router
  - { from: bus, to: uart0.bus, at: 0x4000C000, size: 0x1000 } # adres penceresi (size yoksa manifestteki window_size)
  - { from: sysctl.sysclk_hz, to: [uart0.sysclk_hz, mcu.clk_hz] }   # bir çıkış, çok giriş
  - { from: "sysctl.uart_clk_en[0]", to: uart0.clk_en }       # dizi portu: ad[i], TIRNAK İÇİNDE
  - { from: [wdt0.irq, wdt1.irq], to: "mcu.irq[18]", via: irq_or }  # çok kaynak tek hat
  - { from: mcu.emif1, to: fpga.bridge, via: emif_bridge, params: { base: 0x100000 } }  # DSP-FPGA veri yolu (C2000)
  - { from: "fpga.irq[0]", to: "mcu.gpio[60]" }              # FPGA kesmesi DSP'nin bacağına (XINT'i yazılım seçer)
  - { from: uart1.tx, to: "gpiob.alt[1]", pmc: 1 }           # pin çoklayıcı (GPIOPCTL kodu)
  - { from: sw1.out, to: "gpiof.pad[4]" }                     # pin teli (net): aynı grubun hepsi tek tel
```

**Dikkat:** `{ ... }` akış eşlemesinde köşeli parantez YAML sözdizimidir; `uart_clk_en[0]` gibi
uçları tırnaklayın (yoksa dosya hiç ayrıştırılmaz).

### Bağlama kuralları

Port adları manifestten gelir; simülatör aynı adı C++ nesne ağacında arar ve türüne göre bağlar:

| Manifest arayüzü | C++ | Bağlantı |
|---|---|---|
| `clock`, `analog` | `sc_signal<double>` | çıkış -> girişler (bir sürücü) |
| `irq`, `reset`, `signal` | `sc_signal<bool>` (`signal` + `width > 1`: `uint32_t`) | çıkış -> girişler; birden çok kaynak `via: irq_or` |
| `net` | `dt::common::Net` | bağlantıyla birleşen tüm uçlar tek tel; bool çıkış teli sürebilir, bool giriş teli okuyabilir |
| `bus` | TLM soket | initiator -> hedef ya da initiator -> `bus_router`; `bus_router` -> hedef `at:` ile; EMIF -> FPGA `via: emif_bridge` ile |

`via: emif_bridge`: bağlantı başına bir 16 bit EMIF köprüsü (`library/fpga/bridges/emif16`) kurulur.
`params` anahtarları köprünün manifestinden gelir; `base` chip select penceresinin C28x kelime adresidir.
FPGA bileşenlerinde `blocks`, `pins`, `images`, `plls` `params`'ın yanına yazılabilir (içine de).

Bağlanmayan isteğe bağlı portlar manifestteki "bağlı değilse" davranışını kullanır.
Bir girişi iki çıkış süremez; tür uyuşmazlığı, olmayan port, aralık dışı indeks ve çakışan
pencere kurulumda hata verir (hangi bağlantı olduğunu söyler).

Yeni bir bileşen tipi için `src/factories.cpp`'ye bir satırlık fabrika eklenir (manifest
parametresi -> C++ `Params` alanı). Manifesti olup fabrikası olmayan tip açık bir hata verir.

## ROM_ çağrıları (karar, 2026-12-18)

Bellek modeli varsayılan olarak `rom_mode: trap` ile çalışır: TivaWare `ROM_xxx()` çağrısı ROM
tablosundaki bir `BKPT` komutuna gider, CPU bunu gerçek çipte hata ayıklayıcı yokken olduğu gibi
HardFault'a çevirir ve `rom_api_call` olayı hangi fonksiyonun çağrıldığını söyler. ROM
fonksiyonları C++ ile taklit edilmiyor (HLE yok): TI'ın ROM kodunu davranışsal olarak yeniden
yazmak hem büyük hem de lisans açısından gereksiz bir iş.

ROM_ kullanan bir yazılımı çalıştırmanın yolu **kendi kartınızın ROM dökümü**: kartı OpenOCD ile
bağlayıp ROM bölgesini dosyaya yazın ve kart dosyasında `mem` için `rom_mode: image`,
`rom_image: <dosya>` verin:

```sh
openocd -f board/ek-tm4c123gxl.cfg -c "init; halt; dump_image tm4c123_rom.bin 0x01000000 0x10000; exit"
```

(Boyut kart ROM'unun boyutu olmalı; OpenOCD okunamayan adreste hata verirse daha küçük bir
boyutla deneyin. Döküm yalnız kendi kullanımınız içindir.) Test yazılımı ROM_ çağırmadığı için
bugünkü sonuçlar bundan etkilenmiyor.

## Dosyalar

| Yol | İçerik |
|---|---|
| `include/dt/sim/manifest.hpp`, `src/manifest.cpp` | Manifest okuma, parametre tür/aralık/enum denetimi |
| `include/dt/sim/board.hpp`, `src/board.cpp` | Kart dosyası -> SystemC netlist (port bulma, tür kontrolü, net birleştirme, OR kapısı) |
| `src/factories.cpp` | Tip -> model fabrikaları (TM4C123 birimleri, Cortex-M4F, kart parçaları, bağlantılar) |
| `tools/dt_board_sim.cpp` | Komut satırı programı |
| `tests/test_sim.cpp` | Hatalı kart dosyaları ve küçük bir kartın çalıştırılması |
| `tests/test_board_f28388d.cpp` | `boards/f28388d_kart.yaml` (M7): açılış zinciri (hot-swap -> TPS3808 -> XRSn), üç çekirdeğin raporu (SCI-A, RS-485 hattı, CM UART0), pinler, reset düğmesi; LTC6993 OUT -> MR bağlanırsa kartın açılmadığı; I2C/SPI (M8); EMIF1 veri yolu: CPU1 ve CPU2 programları FPGA'nın register ve RAM'ine erişir, FPGA'nın flash'ı boşsa 0xFFFF okunur, FPGA bekletirse erişim uzar ya da zaman aşımına uğrar; FPGA kesmesi: `fpga.irq[0]` -> GPIO60 -> XINT1, CPU1 ve CPU2'nin ISR'ı, ISR'da kesme noktası, reset düğmesi, tel yanlış bacaktaysa ISR'ın çalışmadığı |

C2000 ve FPGA tipleri (`ti_f28388d`, `intel_cyclone5_5cea7`) kendi CMake projelerinden gelir
(`add_subdirectory`); birim testleri bu ctest'e katılır. `mt25ql256` `DT_UNITS` içinde.
