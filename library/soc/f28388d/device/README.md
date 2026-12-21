# TMS320F28388D emülatörü: üç çekirdek birlikte (plan adımı M5, ilk teslim)

`dt::soc::f28388d::F28388d`: CPU1, CPU2 ve CM tek zaman çizgisinde. CPU1 açılışta CPU2'yi
(`Device_bootCPU2`) ve CM'i (`Device_bootCM`) başlatır; CPU1-CPU2 ve CPU1-CM IPC kanalları aynı anda
çalışır. Ara adımlar olduğu gibi duruyor: `../c28x_dual` (CPU1 + CPU2, M3), `../cpu1_cm` (CPU1 + CM, M4).
SystemC/TLM sarmalayıcı `F28388D` ve `manifest.yaml` (bileşen adı `ti_f28388d`) da burada.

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
`.cm_uart0`). Debug: `device().debug_halt(CoreId::Cpu2)` gibi. EMIF portu yok (karar gereği bağlanmaz).
Kart simülatörüne (`library/sim` fabrikası, kart dosyası, izleme ekranı) bağlanması M7'de.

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
- **Debug**: `debug_halt(CoreId)`, `debug_continue(CoreId)`, `debug_halted(CoreId)`: bir çekirdek
  durur, öteki ikisi çalışmaya devam eder; duran çekirdeğin çevre birimleri için zaman geçer.
- **Olaylar**: `f28388d_cpu1` / `f28388d_cpu1_c28x`, `f28388d_cpu2` / `f28388d_cpu2_c28x`,
  `f28388d_cm` / `f28388d_cm_m4` / `f28388d_cm_uart0`. Yeni: `periph_owner`, `periph_owner_denied`,
  `gpio_csel_denied`.

## Bu adımda olmayanlar

- Kart simülatörüne bağlanma (`library/sim` fabrikası, kart dosyası, izleme ekranındaki debug
  komutları): M7.
- Öteki CPUSELx birimleri (SPI, ePWM, I2C, CAN ...): CPU2'de yazılanı saklar. CPUSEL kilidi
  (DEVCFGLOCK1), çevre birimi saat kapıları (PCLKCR).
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

`tests/test_device.cpp` (355 kontrol):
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

Test girdilerini yeniden üretmek için: `python3 tests/fw_m5.py`.

Varsayımlar ve kaynaklar: `DOGRULAMA_NOTLARI.md`.
