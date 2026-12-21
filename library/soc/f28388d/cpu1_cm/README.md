# TMS320F28388D emülatörü: CM, UART0 ve CPU1-CM IPC (ara adım M4)

F28388D planının dördüncü adımı: CM çekirdeği (Cortex-M4, FPU'suz) CPU1 ile aynı zaman çizgisinde
çalışır, CPU1 onu C2000Ware'deki `Device_bootCM` gibi açar, ikisi IPC ile mesajlaşır, CM UART0'dan
yazar ve okur. Hakan'ın kararıyla CM'de yalnız UART ve CPU1 ile senkron için IPC var; MCAN,
Ethernet ve EtherCAT kapsam dışı. Üç çekirdeğin (CPU1, CPU2, CM) birlikte çalıştığı tam F28388D,
SystemC sarmalayıcı ve manifest M5'te gelir.

| Klasör | İçerik |
|---|---|
| `cm/` | CM alt sistemi (`Cm`): Cortex-M4 (`library/cpu/cortex_m4f`, FPU kapalı, 64 dış kesme = 80 vektör, 3 öncelik biti), bellek haritası, boot ROM modeli, UART0 (TM4C123 UART modeli), CM'in IPC görünümü (`IpcCmView`, 0x400FD000) |
| `shared/` | M4'te eklenenler: CPU1<->CM mesaj RAM'leri ve IPC kanalı (`SharedC28x::cm_ipc`), `IpcCmView` |
| `cpu1/` | M4'te eklenenler: CPU1'in CM IPC görünümü (0x5CE40, PIE INT11.9-11.16), CMRESCTL (0x5DC00), CMCLK değişince haber (`on_cmclk`) |
| `cpu1_cm/` | `Cpu1Cm`: CPU1 + CM'i birlikte koşturan katman, çalıştırıcı `f28388d_cm_run`, testler |

## Nasıl kullanılır

```sh
cmake -S library/soc/f28388d/cpu1_cm -B build/f28388d_cm && cmake --build build/f28388d_cm -j
build/f28388d_cm/f28388d_cm_run kart/flash/cpu1 kart/flash/cm -t 2            # SCI-A ve UART0 ekrana
build/f28388d_cm/f28388d_cm_run kart/flash/cpu1 -t 2 --events --send 'merhaba\r\n'
```

- CPU1'in flash klasörü `cpu1/`, CM'inki `cm/` (ikinci klasör verilmezse `<cpu1 klasörü>/../cm`).
  CM klasöründeki `.out/.elf/.axf` (CCS ya da gcc), `.hex` ya da `.bin` (0x00200000'a) CM flash'ına
  yazılır. CM flash'ı kalıcı değil: her açılışta dosyadan yeniden yüklenir.
- Açılışta CM resette bekler. CPU1'in programı `Device_bootCM(...)` çağırınca (BOOTMODE, IPC bayrağı 0,
  CMRESCTL) CM'in boot ROM modeli modu okur ve CM flash'tan (sektör 0/4/8/13), S0 RAM'den ya da mesaj
  RAM'inden kopyalanan koddan başlar. Çıktı satır satır, başında `[CPU1 SCI-A]` ya da `[CM UART0]`.
  `--send` metni CM `--send-after` ms (varsayılan 10) çalıştıktan sonra UART0'ın alıcısına verir.
- C++ ile: `dt::soc::f28388d::Cpu1Cm` (`Cpu1CmConfig`: `cpu1`, `cm`, `sync_ps`); `cm().on_uart_tx`,
  `cm().uart_receive(...)`, `cm().core()` (debug), `cm().peek32/poke32`, `cm().symbol_at(pc)`.
- Eşitleme aralığı M3'teki gibi: varsayılan 1 µs, testler 10 ns, 1 µs ve 20 µs ile aynı sonucu alır.

## Modelde ne var

- **CM çekirdeği**: Cortex-M4 r0p1 (CPUID 0x410FC241), FPU yok (FP komutu UsageFault NOCP verir,
  CPACR yazılmaz), MPU 8 bölge, bit-band, SysTick. Saat CMCLK: CPU1'in saat ağacından (AUXPLL /
  CMCLKCTL), CPU1 değiştirince CM de değişir; açılışta 10 MHz, `Device_init` sonrası 125 MHz.
- **Bellek**: boot ROM 0x00000000 (model), flash 0x00200000 (512 KB, salt okunur), C1/C0 RAM
  0x1FFFC000, S0-S3 ve E0 RAM 0x20000000-0x20013FFF, mesaj RAM'leri: CPU1->CM 0x20080000 (CM için
  salt okunur; CPU1'de 0x39000), CM->CPU1 0x20082000 (CPU1'de 0x38000, CPU1 için salt okunur),
  CPU2<->CM 0x20084000/0x20086000 (yalnız CM tarafı, CPU2-CM IPC planın dışında). C28x'in 16 bitlik
  kelimesi w, CM'de taban + 2w baytındadır.
- **UART0** (0x4000C000, kesme 18 = INT_UART0): TM4C123 UART modeli; saat CMCLK (driverlib_cm
  `UART_CLK_FREQ`), UARTCC yok. Hat çerçeve düzeyinde (`dt::serial::SerialFrame`), bit zamanlaması
  baud'a göre.
- **IPC (CPU1<->CM)**: CPU1 0x5CE40 (C28x görünümü, PUMPREQUEST yok), CM 0x400FD000 (32 bit
  registerlar). 32 bayrak her yönde, komut (COM/ADDR/DATA) ve yanıt registerları, BOOTMODE/BOOTSTS.
  CPU1->CM bayrak 0-7 CM'de kesme 29-36 (INT_CPU1TOCMIPC0..7, bayrak seviyesinde), CM->CPU1 bayrak
  0-7 CPU1'de PIE INT11.9-11.16 (INT_CMTOCPUXIPC0..7). IPC sayacı cihazda tek; CM'in PUMPREQUEST'i
  C28x'lerin pompa semaforudur.
- **CM reset kontrolü**: CMRESCTL (anahtar 0xA5A5, EALLOW), RESETSTS. Cihaz reseti (XRS, CPU1
  watchdog'u, açılış) IPC registerlarını siler ve CM'i yeniden resette tutar. CM'in SYSRESETREQ'i
  yalnız CM'i boot ROM'a döndürür.
- **Diğer CM çevre birimleri** (SSI, I2C, CAN, MCAN, USB, EMAC, EtherCAT, CM timer'ları, watchdog,
  CMSYSCTL, flash denetleyicisi, uDMA ...): adresleri hw_memmap.h'den, yalnız yazılanı saklar ve ilk
  erişimde `unmodelled_peripheral` olayı verir. Haritada olmayan adres BusFault.
- **Olaylar**: kaynak `f28388d_cm` (`cm_reset`, `cm_boot`, `boot`, `cm_stopped`, `bus_error`,
  `ram_write_denied`, `ipc_write_denied`, `unmodelled_peripheral`, `cmclk`), çekirdeğin olayları
  `f28388d_cm_m4`, UART'ınkiler `f28388d_cm_uart0`. CPU1'de yeni: `cm_reset`.

## Bu adımda olmayanlar

- CPU2 ile birlikte (üç çekirdek), CPU2<->CM IPC: M5 (CPU2-CM IPC planın dışında).
- CM'in GPIO çekirdek seçimi (GPxCSEL) ve UART0 bacakları: hat doğrudan `on_uart_tx` / `uart_receive`.
- CM watchdog'u, CM CPU timer'ları, flash API'si (flash'a yazma etkisiz), DCSM, CM'in NMI'ı, uDMA.
- MCAN, Ethernet, EtherCAT, USB, SSI, I2C, AES, GCRC (karar gereği kapsam dışı).

## Testler

```sh
ctest --test-dir build/f28388d_cm      # test_f28388d_cpu1_cm, test_f28388d_cm + CPU1, ortak katman, çekirdekler
```

- `cm/tests/test_cm.cpp` (116 kontrol): bellek haritası ve yazma hakları, BusFault, saklayıcı
  pencereler, boot ROM vektör tablosu, çekirdek ayarı (CPUID, 64 kesme, 3 öncelik biti, FPU yok ->
  NOCP, bit-band), UART0 (115200 baud, iletim süresi, kesme 18, saat değişimi), boot ROM bekleme,
  SYSRESETREQ, cihaz reseti, 125 MHz'de 1 ms = 125000 çevrim, flash klasörü.
- `cpu1_cm/tests/test_cpu1_cm.cpp` (352 kontrol):
  - **IPC registerları** iki görünümden: bayraklar, kesme hatları (CM NVIC ve CPU1 PIEIFR11), komut
    ve yanıt registerlarının yazma hakları, BOOTMODE, pompa semaforu, ortak IPC sayacı.
  - **Mesaj RAM'leri**: yönler, adres eşlemesi (0x39000 -> 0x20080000, 0x20082000 -> 0x38000), MSGxINIT.
  - **CMRESCTL ve boot modları**: EALLOW ve anahtar, RESETSTS, flash sektör 0/4/8/13, güvenli mod,
    S0 RAM, mesaj RAM'inden kopyalama, modu sonradan yazılan boot, bilinmeyen mod, yanlış anahtar.
  - **ipc_ex1_basic (c28x_cm) akışı + UART0**: CPU1 (`tests/fw_cpu1_cm.py`) TI'nin `SysCtl_setClock`
    ve `SysCtl_setAuxClock` koduyla SYSCLK 200 MHz, CMCLK 125 MHz yapar, CM'i flash sektör 0'dan açar,
    IPC bayrağı 31 ile eşitlenir ve **TI'nin `IPC_sendCommand`** koduyla (IPC_CPU1_L_CM_R) komut
    gönderir. CM programı (`tests/fw_cm/main_cm.c`, **arm-none-eabi-gcc ile TI'nin driverlib_cm
    `ipc.c`, `uart.c`, `interrupt.c` kaynakları değiştirilmeden derlendi**) IPC kesmesinde TI'nin
    `IPC_readCommand`'ı ile adresi 0x20080000'e çevirir, 10 sayıyı doğrular, 0x5555 yanıtını verir;
    sonra kendi komutunu CPU1'e gönderir, CPU1 kesmede TI'nin `IPC_readCommand`'ı ile CM'in adresini
    0x38000'e çevirip 4 kelimeyi doğrular ve 0x7777 yanıtını verir. CM UART0'dan "CM: hazir", "CM: CPU1
    komutu dogru", "CM: CPU1 yaniti 00007777 dogru" yazar; CPU1 SCI-A'dan "CPU1: CM yanit verdi".
    UART0'a gönderilen karakterler kesmede geri yazılır; SysTick 1 ms sayar. Üç eşitleme aralığıyla
    aynı sonuç; flash klasörlerinden açılış ve CPU1'in cihaz resetinden sonra yeniden.
- **QEMU fark testi** (`library/cpu/cortex_m4f/tests/difftest/difftest.py --cm`): CM ayarındaki çekirdek
  (FPU yok, 64 kesme) rastgele tamsayı/DSP komut bloklarında QEMU ile aynı sonucu verir (500/500,
  2026-12-21).

Test girdilerini yeniden üretmek için: `python3 tests/fw_cpu1_cm.py` ve (arm-none-eabi-gcc ve
C2000Ware varsa) `python3 tests/build_fw_cm.py <c2000ware>`.

Varsayımlar ve kaynaklar: `DOGRULAMA_NOTLARI.md`.
