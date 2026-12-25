# TMS320F28388D emülatörü: üç çekirdek birlikte (plan adımı M5, ilk teslim; M6 kontrol birimleri; M8 I2C ve SPI)

`dt::soc::f28388d::F28388d`: CPU1, CPU2 ve CM tek zaman çizgisinde. CPU1 açılışta CPU2'yi
(`Device_bootCPU2`) ve CM'i (`Device_bootCM`) başlatır; CPU1-CPU2 ve CPU1-CM IPC kanalları aynı anda
çalışır. Ara adımlar olduğu gibi duruyor: `../c28x_dual` (CPU1 + CPU2, M3), `../cpu1_cm` (CPU1 + CM, M4).
SystemC/TLM sarmalayıcı `F28388D` ve `manifest.yaml` (bileşen adı `ti_f28388d`) da burada.

M6'da kontrol birimleri eklendi: ePWM1-16, ADCA-D, eQEP1-3, CMPSS1-8, giriş ve ePWM X-BAR'ı
(`library/soc/c2000_common`, `ControlUnits`; F28379D de aynısını kullanır). Birimler CPU1'de durur,
DEVCFG CPUSEL0/2/11/12 ile CPU2'ye verilebilir. Kartın analog girişleri ve pinleri:

```cpp
auto& cu = dev.cpu1().control();
cu.set_analog(0, 2, 1.2);                          // ADCINA2 = 1.2 V
cu.set_cmpss_input(1, c2000::Cmpss::HP, 2.0);      // CMPSS1 pozitif giriş
dev.cpu1().gpio().set_input(20, true);             // eQEP1A (GPIO20, mux 1)
dev.cpu1().on_pin = [](unsigned pin, bool lv, bool drv) { ... };   // ePWM çıkışları dahil
```

```cpp
F28388dConfig cfg;
cfg.cpu1.flash_dir = "kart/flash/cpu1";
cfg.cpu2.flash_dir = "kart/flash/cpu2";
cfg.cm.flash_dir   = "kart/flash/cm";
F28388d dev(cfg);
dev.cpu1().on_sci_tx = ...;   // SCI A-D, hangi C28x çekirdeği sahipse (CPUSEL5)
dev.cm().on_uart_tx  = ...;   // CM UART0
dev.power_on();
dev.run_for(10 * kPsPerMs);
```

## Çalıştırıcı

```sh
f28388d_run <flash_klasörü> [-t saniye] [--sci ABCD|all|none] [--no-uart] [--events] [--sync us]
```

`<flash_klasörü>` içinde `cpu1/`, `cpu2/`, `cm/` (CPU2 ve CM klasörü olmayabilir). Seri hatlar satır
satır, başında hat adıyla yazılır. Testteki yazılımla örnek çıktı:

```
[CM UART0] CM: hazir
[SCI-B] CPU2: hazir
[CM UART0] CM: CPU1 komutu dogru
[SCI-B] CPU2: CPU1 komutu dogru
[SCI-A] CPU1: CPU2 yanit verdi
[CM UART0] CM: CPU1 yaniti 00007777 dogru
[SCI-A] CPU1: CM yanit verdi
[SCI-A] CPU1: CPU2 durdu, IPC zaman asimi
[SCI-A] CPU1: M5 bitti
```

## SystemC sarmalayıcı

`F28388D` (`f28388d_sc.hpp`), F28379D'ninki gibi gevşek zamanlı: cihaz `quantum` (varsayılan 10 µs)
kendi zamanını çalışır, sonra SystemC'de o kadar bekler. Portlar: `sci_tx[0..3]` / `sci_rx[0..3]`
(SCI-A..D, hangi C28x çekirdeği sahipse) ve `uart0_tx` / `uart0_rx` (CM UART0), hepsi
`SerialFrameExtension` karakter çerçeveleri (TM4C UART ile aynı protokol). Olaylar Hub'a çekirdek
başına kaynakla gider: `<ad>.cpu1`, `<ad>.cpu2`, `<ad>.cm` (ve `.cpu1_c28x`, `.cpu2_c28x`, `.cm_m4`,
`.cm_uart0`). Debug: `device().debug_halt(CoreId::Cpu2)`, `debug_hold_hook` gibi.
EMIF portları: `emif1` (CPU1 ve CPU2), `emif2` (yalnız CPU1), ayrıntı aşağıda "EMIF1: DSP-FPGA veri yolu".
M6 portları: `gpio[0..168]` (`dt::common::Net` kart telleri: cihaz pini GPIO çıkışı ya da mux ile
bir çevre birimi, ör. ePWM, sürüyorsa sürer, yoksa Hi-Z; bağlı her pinin seviyesi giriş olarak okunur;
çıkış kenarları tele kendi cihaz zamanlarında, girişler cihaza en çok bir quantum geç ulaşır),
`adcin[16 x adc + kanal]` (volt, ADCA..D), `cmpin[n]` (CMPSS(n+1) pozitif girişi, yüksek ve düşük
karşılaştırıcı).
M8 (I2C ve SPI): I2CA-B ve SPIA-D (`c2000_common` `I2c` / `Spi`; F28379D de aynısını kullanır) CPU1'de
durur, CPUSEL7 / CPUSEL6 ile CPU2'ye verilir. SystemC portları `i2c[0..1]` (i2c_link: faz başına bir
b_transport; TMP100'ün `i2c`'si ya da `i2c_bus.masters` bağlanır; bağlı değilse NACK, okuma 0xFF) ve
`spi[0..3]` (spi_frame + SpiLinkExtension: karakter başına bir b_transport, `cs_begin`/`cs_end`
modülün SPISTE'sini izler; GPIO ile çip seçimi için `spi_cs_demux`; bağlı değilse MISO hep 1).
SystemC'siz cihazda hat: `dev.cpu1().on_i2c = [](unsigned i2c, c2000::I2cXfer& x) { ... }`,
`on_spi`. Olaylar `i2c` ve `spi` (Debug), `i2c_not_modelled` / `spi_not_modelled`. Pin mux'u bu
birimler için denetlenmez (çerçeve seviyesi). Kartta TMP100 I2C-A'da (`boards/f28388d_kart.yaml`, K-12).
M7 (kart): `ext_reset` girişi (XRSn, C3 kutbu: true = düşük tutuluyor; TPS3808.rst gibi). Tutulurken
hiçbir çekirdek çalışmaz, zaman akar (`F28388d::skip_to`); bırakılınca CPU1 boot ROM'dan yeniden
başlar, CPU2 ve CM CPU1 açana kadar resette kalır. `adc_vrefhi_v` parametresi ADC VREFHI'yi verir
(harici referans, ör. AD780). Port dizileri artık adlı (`sc_vector`: `gpio_5` ...), böylece kart
dosyası `mcu.gpio[5]` diye bağlayabiliyor. İzleme: `monitor/` (üç çekirdeğin ana registerları,
çekirdek başına `halt` / `continue`). Kart: `boards/f28388d_kart.yaml`.

## EMIF1: DSP-FPGA veri yolu

Yazılımın EMIF penceresine yaptığı her okuma ve yazma gerçek yolu izler:

```
C28x komutu -> EMIF1 denetleyicisi (../emif) -> mcu.emif1 -> emif_bridge -> fpga.bridge -> FPGA bloğu
```

- Denetleyici chip select'i çözer, süreyi yazılımın yazdığı `ASYNC_CS2_CR` ve `ASYNC_WCCR` ile
  hesaplar; CPU erişim bitene kadar bekler (A-E3). FPGA'nın EMxWAIT isteği ve zaman aşımı
  (INT_RAW.AT) da buradadır. EMIF1CLK = SYSCLK / PERCLKDIVSEL bölücüsü (A-E2).
- EMIF1'i CPU1 ve CPU2 paylaşır: `EMIF1MSEL`'i tutan yazar, öteki yalnız okuyabilir (EM-8).
- FPGA henüz yapılandırılmadıysa ya da adreste blok yoksa veri yolu 0xFFFF okunur, CPU hata görmez.
- Kart dosyası: `{ from: mcu.emif1, to: fpga.bridge, via: emif_bridge, params: { base: 0x100000 } }`.
  Bellek gibi düz bir hedef için `mcu.emif1` bir `bus_router`'a bağlanır (bayt adresi = kelime x 2).
- Deneme yazılımı `tests/fw_emif.py` (elle kodlanmış; CPU1 ve CPU2). Kart üstünde:
  `dt_board_sim boards/f28388d_kart.yaml --flash boards/f28388d_kart/flash_emif --stop-on "EMIF: bitti"`.
- Yok: EMIF pinlerinin GPIO mux denetimi, DMA/CLA ile erişim.

## FPGA'dan DSP'ye kesme (XINT)

```
FPGA bloğu -> fpga.irq[0] -> kart teli -> mcu.gpio[60] -> giriş X-BAR INPUT4 -> XINT1 (CPU1 ve CPU2) -> PIE 1.4 -> ISR
```

- XINT1-5 (`c2000_common` `Xint`, 0x7070) her C28x çekirdeğinde ayrıdır; bacağı ikisi için de CPU1'in giriş
  X-BAR'ı seçer (INPUT4, 5, 6, 13, 14 -> XINT1-5). PIE hatları 1.4, 1.5, 12.1, 12.2, 12.3. Olay: `xint`.
- Kesmeyi **kenar** ister: kesme açılırken hat zaten etkinse ISR çalışmaz (gerçek çipteki gibi). Kenar
  yazılımdadır (`GPIO_setInterruptType`), kart dosyasında değil. Herhangi bir GPIO'ya gelen her tel aynı yolu
  kullanır (düğme, sensör uyarısı); CPU'nun kendi sürdüğü bacak da kesme üretir.
- Zaman: ISR FPGA'daki isteği EMIF'ten siler silmez hat düşer; bunun için bir EMIF erişimi kartta bir şeyi
  değiştirdiyse sarmalayıcı kartı çekirdeğin anına getirir, sonra çekirdek sıradaki komuta geçer
  (`request_sync` / `on_sync`, A-XI5). FPGA'nın kendiliğinden ürettiği kesme en çok bir quantum (10 µs) geç görülür.
- Kart dosyası: `{ from: "fpga.irq[0]", to: "mcu.gpio[60]" }` ve blokta `irq: 0`.
- Deneme yazılımı `tests/fw_irq.py` (elle kodlanmış; CPU1 ve CPU2). Kart üstünde:
  `dt_board_sim boards/f28388d_kart.yaml --flash boards/f28388d_kart/flash_kesme --stop-on "KESME: bitti"`.
- Yok: bacağın giriş nitelemesi (GPxQSEL) ve ters çevirmesi (GPxINV), XINT ile düşük güç kipinden uyanma ayarı, CLA/DMA
  tetiği olarak XINT, CM'e GPIO kesmesi.

## Modelde neler var

- **Zaman**: üç çekirdek sırayla `sync_ps` dilimleri çalışır (varsayılan 1 µs = 200 CPU çevrimi):
  önce CPU1, sonra CPU2, sonra CM. Bir çekirdeğin yazdığını öteki en geç bir dilim sonra görür.
  Testte 0.1, 1 ve 10 µs dilimlerle aynı sonuç alınıyor.
- **Açılış ve reset**: CPU2 ve CM cihaz resetinden sonra resette; CPU1 CPU2RESCTL / CMRESCTL ile
  bırakır, boot ROM modelleri CPU1'in yazdığı boot modunu okur. CPU1'in cihaz reseti (XRS, watchdog,
  açılış) ikisini de yeniden resete alır, IPC registerlarını ve sahiplik seçimlerini siler.
- **Saat**: CPU2 CPU1'in SYSCLK'ı, CM CPU1'in CMCLK'ı ile çalışır.
- **SCI sahipliği (CPUSEL5)**: SCI A-D tek takım (CPU1 içinde). DEVCFG CPUSEL5'in 3:0 bitleri (CPU1
  yazar, EALLOW) sahibi seçer: 0 CPU1, 1 CPU2. Registerlara yalnız sahibi erişir (öteki 0 okur,
  yazması etkisiz, `periph_owner_denied` olayı), kesmeler sahibinin PIE'sine gider. `sci_tx` olayında
  `cpu` alanı gönderen çekirdeği söyler. Bu artık `c28x_dual` içinde de geçerli.
- **GPIO çekirdek seçimi (GPxCSEL)**: CPU1'in GPIO kontrol registerlarında, pin başına 4 bit
  (0 CPU1, 1 CPU1.CLA1, 2 CPU2, 3 CPU2.CLA1, 4 CM). Bir çekirdeğin GPxDAT/SET/CLEAR/TOGGLE yazması yalnız
  kendisine seçilmiş pinleri değiştirir (`gpio_csel_denied` olayı); pin seviyelerini iki çekirdek de
  okur. GPIO kontrol registerları yalnız CPU1'in; CPU2'de yazılanı saklar.
- **Debug**: üç çekirdek de durdurulur, adım adım yürütülür, 16'şar kesme noktası alır. Durdurma
  `debug_halt(CoreId)` / `debug_continue(CoreId)` / `debug_halted(CoreId)`; adım ve kesme noktası
  `cpu1().cpu().debug_*`, `cpu2().cpu().debug_*`, `cm().core().debug_*` (aynı arayüz). Bir çekirdek
  durunca `on_debug_halt(çekirdek, zaman)` çağrılır: çağrı sürerken cihaz o komutta bekler, dönünce
  sürdürülmüş çekirdek aynı dilimde devam eder. SystemC sarmalayıcısı bunu `debug_hold_hook` ile verir
  (pinler ve SystemC zamanı çekirdeğin anına getirilir, `cpu_debug_halt` olayı); izleme ekranı bu
  kancayla bütün kartı dondurur. Kanca yoksa yalnız o çekirdek durur, ötekiler çalışır, duran çekirdeğin
  çevre birimleri için zaman geçer. İzleme eylemleri `monitor/monitor.yaml`'da: `step cpu1 1`,
  `bp_set cpu2 0x80010`, `continue all`, `hold all|core`.
- **Kontrol birimleri (M6)**: ePWM (zaman tabanı, karşılaştırma, AQ, dead band, trip zone, olay
  tetikleme, sync), ADC (16 SOC, ePWM/CPU timer tetikleri, ADCINT1-4, 12/16 bit, PPB ofseti), eQEP
  (dördün çözme, indeks, birim zamanlayıcı, yakalama), CMPSS (iç DAC, CTRIPH/L, mandal), giriş X-BAR
  (INPUT1-3 -> TZ1-3), ePWM X-BAR (CMPSS -> TRIP4..12 -> digital compare). Pin mux ile ePWM çıkışları
  GPIO pinlerini sürer, eQEP girişleri pinlerden gelir. Ayrıntılar ve varsayımlar:
  `../../c2000_common/README.md`, `../../c2000_common/DOGRULAMA_NOTLARI.md`.
- **Kontrol birimlerinin sahipliği (CPUSEL0/2/11/12)**: CPUSEL0 ePWM1-16, CPUSEL2 eQEP1-3, CPUSEL11
  ADCA-D, CPUSEL12 CMPSS1-8 (bit 1 = CPU2; CPU1 yazar, EALLOW). SCI'deki gibi registerlara yalnız
  sahibi erişir, kesmeler sahibinin PIE'sine gider; CPU2 timer TINT'leri ADC tetiği 29-31 olur. X-BAR
  registerları yalnız CPU1'in.
- **Olaylar**: `f28388d_cpu1` / `f28388d_cpu1_c28x`, `f28388d_cpu2` / `f28388d_cpu2_c28x`,
  `f28388d_cm` / `f28388d_cm_m4` / `f28388d_cm_uart0`. Yeni: `periph_owner`, `periph_owner_denied`,
  `gpio_csel_denied`.

## Bu adımda olmayanlar

- İşlemci penceresinde bacak tablosu (register paneli `monitor/view.js`'de var);
  üç çekirdek izleme ekranından adım adım yürütülür.
- Debug'da: veri izleme noktası (watchpoint), register / bellek yazma, çağrı yığını, durunca çevre
  birimi dondurma (FREE/SOFT) yok. Çekirdekler dilimle buluştuğu için, biri durduğunda ötekiler en çok
  `sync_ps` (1 µs) ileride ya da geridedir.
- I2C ve SPI'da: hedef (slave) / çevre kipi, 10 bit adres, FDF/STB, SPI 3 telli ve yüksek hız kipi
  (`c2000_common/DOGRULAMA_NOTLARI.md` A-I2C12, A-SPI7).
- Öteki CPUSELx birimleri (CAN, eCAP, SDFM, DAC ...): CPU2'de yazılanı saklar. CPUSEL kilidi
  (DEVCFGLOCK1), çevre birimi saat kapıları (PCLKCR; TBCLKSYNC dışında).
- Kontrol birimlerinde olmayanlar (yazılanı saklar): HRPWM, PWM chopper, valley, global load, DC
  filtresi/pencere/yakalama, ADC burst ve PPB olayları, eQEP strobe, CMPSS rampası, histerezis ve
  filtre gecikmesi, CLA tetikleri, DMA, eCAP/SDFM/DAC.
- CLA ve CM'in GPIO yolu: CLA'ya ya da CM'e seçilmiş pini hiçbir C28x çekirdeği süremez, CM'den de
  sürülmez. CM UART0'ın bacakları: hat doğrudan `on_uart_tx` / `uart_receive`.
- CPU2<->CM IPC (plan kapsamı dışında), DMA, DCSM, flash API.

## Testler

```sh
cmake -S library/soc/f28388d/device -B build/f28388d && cmake --build build/f28388d -j && ctest --test-dir build/f28388d
```

SystemC (2.3.x) bulunursa `test_f28388d_sc` de derlenir ve çalışır.

`tests/test_sc.cpp` (SystemC): üç flash klasöründen açılış, SCI-A, SCI-B ve CM UART0'a bağlı
terminaller her çekirdeğin raporunu alır, UART0'a yazılan "Ab7" CM'den geri gelir, olaylar Hub'a
çekirdek başına gider, CM debug ile durdurulunca SysTick sayımı durur ve devam edince sürer.

`tests/test_device.cpp`:
- **Üç çekirdek birlikte** (`tests/fw_m5.py` -> `fw_m5_cpu1.inc`, `fw_m5_cpu2.inc`; CM'de M4'ün
  `../cpu1_cm/tests/fw_cm.inc` programı değişmeden): C2000Ware'in `c28x_dual` ve `c28x_cm`
  `ipc_ex1_basic` örneklerinin birleşimi. CPU1 TI'nin `SysCtl_setClock` / `SysCtl_setAuxClock`
  koduyla 200/125 MHz'e çıkar, SCI-B'yi ve GPIO34'ü CPU2'ye, GS0'ı CPU2'ye verir, CPU2'yi ve CM'i
  flash sektör 0'dan açar, ikisiyle de IPC bayrağı 31 ile eşitlenir, **iki komutu da (TI'nin
  `IPC_sendCommand`'ı) yanıtları beklemeden gönderir**. CPU2 ve CM TI'nin `IPC_readCommand`'ı ile
  okuyup 0x5555 yanıtını verir; CM ayrıca CPU1'e kendi komutunu gönderir. Her çekirdek kendi seri
  hattından rapor verir: CPU1 SCI-A, CPU2 SCI-B, CM UART0.
- **IPC zaman aşımı**: CPU1 CPU2'yi yeniden resete alır, ona bayrak 2'yi kurar ve IPC sayacıyla en çok
  20000 sayım (200 MHz'de 100 µs) bekler; onay gelmez, "CPU2 durdu, IPC zaman asimi" yazar, bayrağı
  siler.
- **İki kanal aynı anda**: 0.1 µs dilimle dışarıdan bakılınca iki kanaldaki komut bayrağı birlikte
  kurulu görülür.
- **Debug**: CPU2 durdurulunca CM akışı biter, CPU1 CPU2'nin yanıtını bekler; devam edince akış
  tamamlanır. CPU1 ve CM için de ayrı ayrı.
- **CPUSEL5**: reset değeri, EALLOW, sahip değişince erişim, kesmelerin sahibin PIE'sine gitmesi,
  CPU2'nin DEVCFG'si etkisiz, dışarıdan gelen karakter, reset.
- **GPxCSEL**: SET/CLEAR/TOGGLE/DAT yalnız seçili pinlerde, CLA ve CM pinleri, ortak okuma, CPU2'nin
  GPIO kontrolü etkisiz, reset.
- **Flash klasörleri ve reset**: `cpu1/`, `cpu2/`, `cm/` klasörlerinden açılış, CPU1'in XRS'inden
  sonra üç çekirdek aynı sırayla yeniden açılır.

`tests/test_m6.cpp` (30 kontrol, M6; `tests/fw_m6.py` -> `fw_m6_cpu1.inc`, `fw_m6_cpu2.inc`):
CPU1 TI'nin `SysCtl_setClock`'u ile 200 MHz'e çıkar, ePWM2'yi CPUSEL0 ile CPU2'ye verir, GPIO0-3'ü
ePWM1A/B ve ePWM2A/B'ye, GPIO20/21/23'ü eQEP1'e bağlar; ePWM1 20 kHz (A %25, B %50), CTR=0'da ADCA
SOC0'ı tetikler, periyotta kesme verir; CMPSS1 -> X-BAR TRIP4 -> DCAEVT1 tek atımlık trip; eQEP1 10 ms
birim zamanlayıcı. CPU1 CPU2'yi açar, CPU2 ePWM2'yi 10 kHz kurup kendi kesmesini alır; ikisi hazır
olunca CPU1 TBCLKSYNC'i açar. Test: pinlerdeki dalga biçimleri, kesme sayıları (2 ms'de 40/40/20),
ADC sonucu (1.2 V -> 1638, 2.4 V -> 3276), CPU2'nin ePWM1'i okuyamaması (`periph_owner_denied`) ve
CPU1'in ePWM2'yi okuyamaması, 100 enkoder adımının 10 ms'deki mandalı, karşılaştırıcı girişi 2.0 V
olunca ePWM1 A/B'nin düşük kalması ve trip kesmesi (ePWM2 sürer), cihaz resetinde birimlerin dönüşü.

`tests/test_sc_m6.cpp` (SystemC, 15 kontrol, M6): aynı yazılım flash klasörlerinden; ePWM1A (GPIO0)
bir DC motor modelini (birinci derece, 4000 rpm, 2 ms) sürer, motor milini kütüphanedeki
`sensors/quadrature_encoder` parçası (256 çizgi) çevirir, enkoder GPIO20/21/23'e bağlı; analog kaynak
ADCINA2 ve CMPSS1'e bağlı. Teldeki PWM 20 kHz %25, motor ~1000 rpm, firmware'in 10 ms'de mandalladığı
sayım 170 (1024 x 1000 / 60 / 100), karşılaştırıcı girişi yükselince PWM durur, motor durur, ADC
teldeki değişikliği izler.

`tests/fw_m8.py` -> `fw_m8_cpu1.inc` (M8): CPU1 SYSCLK'i 10 MHz'e alır, I2CA'yı 100 kHz kurar (SCD
kesmesi PIE 8.1), TMP100'ü 12 bite ayarlar, SPIA ile bir MT25QL256'nın JEDEC kimliğini okur ve döngüde
sıcaklık registerını okur (işaretçi STOP'suz, ARDY, tekrarlı START, 2 bayt). Kart testi
`library/sim/tests/test_board_f28388d.cpp` "i2c_spi" senaryosu (12 kontrol) bu yazılımı Hakan'ın kart
dosyasında çalıştırır: 31.25 °C -> 0x1F40, -10.0625 °C -> 0xF5F0, JEDEC 20 BA 19, 0.7 s'de ~1445
okuma (döngü başına 480 µs hat süresi), I2CISRC = SCD.

Test girdilerini yeniden üretmek için: `python3 tests/fw_m5.py`, `python3 tests/fw_m6.py`, `python3 tests/fw_m8.py`.

Varsayımlar ve kaynaklar: `DOGRULAMA_NOTLARI.md`.
