# TMS320F28379D emülatörü (CPU1)

LAUNCHXL-F28379D kartına yüklenen binary'nin aynısını çalıştıran model. Odak yazılım testi:
CCS'in ürettiği `.out` dosyasını (ya da hex2000 çıktısını) **flash klasörüne koyun, kartı açın**,
program flash'tan çalışır.

## Nasıl kullanılır

```
cmake -S library/soc/f28379d -B build/f28379d && cmake --build build/f28379d -j
build/f28379d/f28379d_run kart/flash -t 2 --sci A          # SCI-A çıktısı ekrana
build/f28379d/f28379d_run kart/flash -t 2 --events          # olaylar (boot, kesmeler, uyarılar)
```

- Klasördeki en yeni `.out/.elf`, `.hex`, `.txt` (TI-TXT), `.s19/.mot` ya da `.bin` dosyası açılışta
  flash'a yazılır. Biçim içerikten tanınır; TI ELF (EABI) ve TI COFF desteklenir, semboller izlerde
  fonksiyon adı olarak görünür.
- Boot ROM modeli: boot pinleri GPIO72=1, GPIO84=1 (Get modu) -> flash girişi **0x080000**
  (C2000Ware bağlayıcı dosyasındaki `BEGIN`, codestart). `boot: debugger` RAM programlarını CCS gibi yükler.
- Flash içeriği `<flash_dir>/.dt_state/` altında saklanır; firmware dosyası değişince yenisi yazılır.
- SystemC: `dt::soc::f28379d::F28379D` (`sci_tx/sci_rx` çerçeve soketleri, `emif1/emif2` TLM),
  SystemC'siz kullanım: `dt::soc::f28379d::Device`. Kart parçası: `example_board.yaml`.

## Kod nerede
Bu klasör yalnız F28379D'ye özgü olanı tutar: bellek haritası ve çevre birimi çerçeve listesi
(`src/device.cpp`), saat ağacı ve CPUSYS (`src/peripherals.cpp`), boot pinleri, MEMCFG RAM başlatma,
flash pompa semaforu, SystemC sarmalayıcı. CPU veri yolu, flash klasörü, kalıcı flash, boot ROM çatısı,
zaman döngüsü, PIE, CPU zamanlayıcıları, SCI, watchdog, GPIO ve yükleyici F28388D ile paylaşılmak
üzere `library/soc/c2000_common` katmanındadır (`dt::soc::c2000`). Eski adlar (`dt::soc::f28379d::Pie`,
`Image`, `load_image` ...) aynen çalışır.

## Ne çalışıyor
- C28x + FPU32 + TMU0 çekirdeği (`library/cpu/c28x`), tüm RAM blokları, flash, OTP, boot ROM modeli.
- PIE (12x16 kesme, öncelik, PIEACK), CPU zamanlayıcıları 0-2 (Timer2 saat kaynağı seçimi dahil),
  SCI-A..D (FIFO, kesmeler, baud zamanlaması, geri döngü), saat ağacı (INTOSC/XTAL, PLL, bölücüler;
  driverlib `SysCtl_setClock` doğrulama döngüsü için gereken davranış), watchdog (anahtar, WDCHK,
  reset), GPIO veri (çıkış değişince olay), MEMCFG RAM başlatma, flash pompa semaforu, EALLOW koruması.
- EMIF1/EMIF2 pencereleri SystemC soketine çıkar (EMIF16 FPGA köprüsüne bağlanır, kelime x 2).
- Diğer çevre birimleri yazılanı saklar ve bir kez `unmodelled_peripheral` olayı verir; böylece
  bunları yalnız ayarlayan başlangıç kodu takılmadan çalışır.

Testler: `tests/test_device.cpp` (71 kontrol: flash klasöründen açılış, SCI çıkışı, 1 ms timer kesmesi,
GPIO, watchdog reseti, boot pinleri, kalıcı flash, hex/ELF yükleme, TI driverlib makine kodu) ve
`tests/test_sc.cpp` (SystemC, SCI soketi, EMIF1). `ctest` ortak katmanın testini
(`c2000_common`) ve C28x çekirdek testlerini de koşar.

## Sırada ne var
1. Flash API (F021) ile firmware'in kendi flash yazmaları: durum makinesi belgesi açık değil; API
   çağrılarını sembolden yakalamak (HLE) planlı. Şimdilik CPU'nun flash'a doğrudan yazması yok sayılır
   (gerçek çipteki gibi) ve olay verir; ev sahibi tarafı `flash_program/erase` ile yazabilir.
2. CAN, DMA, CLA, CPU2/IPC (bellek haritası ve yer tutucular hazır). ePWM1-12, ADCA-D,
   eQEP1-3, CMPSS1-8 ve X-BAR'lar F28388D'nin M6 adımında ortak katmanda yazıldı ve burada da bağlı
   (`device().control()`, `on_pin`; `../c2000_common/README.md`). SystemC sarmalayıcıda pin ve analog
   bacakları henüz yok. I2CA-B ve SPIA-C de ortak katmandan bağlı (M8; `device().i2c(i)`,
   `spi(i)`, hat `on_i2c` / `on_spi`); SystemC portları yok.
3. SCI/paralel/wait boot modları, DCSM güvenliği, ECC hataları.
4. Gerçek kartla ya da cl2000 çıktısıyla karşılaştırma: cl2000 bu ortamda kurulamadı (TI sunucuları
   erişilemiyor); bir C2000Ware örneğinin `.out` dosyası gelince uçtan uca denenmeli.

Varsayımlar ve kaynaklar: `DOGRULAMA_NOTLARI.md`.
