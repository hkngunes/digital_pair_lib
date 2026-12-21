# F28388D M4 (CM, UART0, CPU1-CM IPC) doğrulama notları

Bu dosya `cm/`, `cpu1_cm/` ve `shared/` ile `cpu1/`'e M4'te eklenenleri kapsar. M3'ün varsayımları
(`../c28x_dual/DOGRULAMA_NOTLARI.md`, A-IPC1..5, A-T2 ...) CPU1-CM kanalı için de geçerlidir; burada
yalnız farklar ve CM'e özgü olanlar var.

## Kaynaklar
- **C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`, main, 2026-12-21'de okundu):
  f2838x `driverlib_cm`: `inc/hw_memmap.h` (CM haritası), `inc/hw_ints.h` (NUM_INTERRUPTS 80,
  NUM_PRIORITY_BITS 3, INT_UART0 34, INT_CPU1TOCMIPC0..7 45-52), `inc/hw_ipc.h` (CM'in IPC ofsetleri),
  `ipc.c/ipc.h` (`IPC_Instance`, adres düzeltme MUL2), `uart.h` (`UART_CLK_FREQ` = CM_CLK_FREQ),
  `interrupt.c` (`Interrupt_registerHandler` RAM tablosu, VTOR), `sysctl.h`, `systick.h`; C28x
  `driverlib`: `inc/hw_ipc.h` (0x5CE40 görünümü), `inc/hw_memmap.h` (CMTOCPUXMSGRAM 0x38000,
  CPUXTOCMMSGRAM 0x39000, CMCONF 0x5DC00), `inc/hw_ints.h` (INT_CMTOCPUXIPC0..7 = INT11.9-11.16),
  `inc/hw_sysctl.h`, `sysctl.c` (`SysCtl_controlCMReset`, `SysCtl_isCMReset`, CMRESCTL bitleri),
  `ipc.c` (`IPC_CPU1_L_CM_R` = 1, DIV2 düzeltme); `device_support/f2838x/common`: `device.c/.h`
  (`Device_bootCM`, `CM_BOOT_FREQ_125MHZ`, `BOOTMODE_*`, `DEVICE_AUXSETCLOCK_CFG`), `cm.c` (`CM_init`),
  `startup_cm.c` (`.resetisr` -> `_c_int00`, vektör tabloları), `2838x_FLASH_lnk_cm.cmd`,
  `2838x_RAM_lnk_cm.cmd` (sektörler, BOOT_RSVD 0x20000000-0x7FF, S0RAM_RESETISR 0x20000800);
  örnekler `examples/c28x_cm/ipc/ipc_ex1_basic_c28x1.c`, `_cm.c`, `examples/cm/uart/uart_ex1_echoback.c`.
- **TI'nin kodu testte**: C28x tarafında M1/M3'te çıkarılan `SysCtl_setClock`, `SysCtl_setAuxClock`,
  `IPC_sendCommand`, `IPC_readCommand` makine kodu değiştirilmeden; CM tarafında `driverlib_cm`
  `ipc.c`, `uart.c`, `interrupt.c` arm-none-eabi-gcc 13.2 ile değiştirilmeden derlendi
  (`ti_cm_shim.h` yalnız TI derleyicisinin `__interrupt` anahtar kelimesini ve `cpu.h`'deki
  intrinsic'leri karşılar). TI'nin CCS ile derlediği `driverlib_cm.lib` kullanılmadı (TI ARM derleyici
  biçimi); fark: makine kodu gcc'nin.
- **QEMU** 8.2.2 (`mps2-an386`, cortex-m4): fark testinde kâhin (yalnız tamsayı/DSP komutları).
- **TRM (SPRUII0)**: bu ortamdan açılamadı (M3'te ti.com proxy 403). Proje klasöründeki
  `belgeler/spruhs1c.pdf` C28x komut eklerinin kılavuzu (FPU, VCU, TMU ...), CM'i anlatmıyor.
  Aşağıdaki varsayımlar TRM ile kontrol edilmeli.

## C2000Ware'den doğrulananlar
- CM haritası, mesaj RAM'leri ve CM'in IPC ofsetleri `hw_memmap.h` ve `hw_ipc.h` ile birebir.
- CPU1'in 0x5CE40 görünümü 0x5CE00 ile aynı kelime ofsetlerinde (SENDCOM 0x10 ... BOOTMODE 0x22),
  PUMPREQUEST yalnız 0x5CE24'te. Testte TI'nin `IPC_sendCommand`/`IPC_readCommand`'ı
  `IPC_CPU1_L_CM_R` ile çalıştı: CPU1'in gönderdiği 0x39000 CM'de 0x20080000 (MUL2), CM'in gönderdiği
  0x20082000 CPU1'de 0x38000 (DIV2) oldu.
- `Device_bootCM`: BOOTMODE = 0x5A000000 | 0x7D00 | mod, `IPC_setFlagLtoR(FLAG0)`, CMRESCTL'e
  anahtarla RESET=0, `SysCtl_isCMReset` (RESETSTS = 0) bitene kadar bekleme. Boot modu değerleri
  CPU2 ile aynı; S0 RAM girişi 0x20000800, flash girişi 0x00200000 (`.resetisr`, bir dallanma).
- CMCLK = AUXPLLCLK / 1 (`SysCtl_setCMClk(DIV_1, AUXPLL)`), 25 MHz kristalle 125 MHz; UART CMCLK ile.
- `Interrupt_registerHandler` VTOR'u 1 KB hizalı RAM tablosuna taşır (testte görüldü).

## Varsayımlar

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-CMC1 | CM çekirdeği | Cortex-M4 r0p1, CPUID 0x410FC241, MPU 8 bölge; FPU yok (C2000Ware CM projeleri float_support=none) | TRM CM bölümü |
| A-CMC2 | SysTick referans saati | CLKSOURCE=0 (dış referans) da CMCLK ile sayar; testler CLKSOURCE=1 kullanır | TRM |
| A-CMM1 | Mesaj RAM bayt düzeni | C28x kelimesi w CM'de taban + 2w, little endian; CPU1->CM ve CPU2->CM RAM'i CM için salt okunur (yazma etkisiz, `ram_write_denied`), CM->CPU1 RAM'i CPU1 için salt okunur | TRM |
| A-CMM2 | Bit-band | 0x22000000 ve 0x42000000 takma bölgeleri çekirdekte (Cortex-M4 seçeneği) açık | TRM |
| A-CMI1 | CM'deki IPC kesmesi | CPU1->CM bayrak 0-7'nin seviyesi NVIC hattıdır: bayrak kuruluyken kesme bekler, ACK/CLR ile düşer. (C28x tarafında M3'teki gibi 0->1 geçişi) | TRM IPC bölümü |
| A-CMI2 | IPC sayacı | Cihazda tek sayaç (SYSCLK ile), 0x5CE00, 0x5CE40 ve CM 0x400FD018 aynı değeri gösterir; her görünüm COUNTERL okumasında kendi tutma registerını doldurur | TRM |
| A-CMI3 | CM PUMPREQUEST | 0x400FD048, C28x'lerin 0x5CE24 semaforuyla aynı; üst yarıda anahtar 0x5A5A ile yazılır. Flash durum makinesine etkisi yok | TRM |
| A-CMR1 | CM açılışta | CMRESCTL.RESET = 1, RESETSTS = 0: cihaz resetinden sonra CPU1 bırakana kadar resette | `Device_bootCM` akışı |
| A-CMR2 | RESETSTS | CPU1 bıraktığı anda 1 (gecikme yok) | TRM |
| A-CMR3 | CMRESCTL | EALLOW ve anahtar 0xA5A5 ister; RESETSTS salt okunur. CMTOCPU1NMICTL, PALLOCATE0 ve kilit yalnız saklanır | `sysctl.c` |
| A-CMR4 | CM'in kendi reseti | SYSRESETREQ yalnız CM'i boot ROM'a döndürür; boot ROM yeniden BOOTMODE ve bayrak 0'ı bekler (CPU2'nin A-C2W1'i gibi). IPC registerları cihaz resetine kadar kalır; CM çevre birimleri resete döner | TRM |
| A-CMB1 | Boot ROM'un beklediği | BOOTMODE 31:24 = 0x5A ve CPU1->CM bayrak 0; yoksa bekler, CPU1 yazınca bir sonraki dilimde açılır | TRM boot bölümü |
| A-CMB2 | Bayrak 0 | Boot ROM modu okuyunca bayrak 0'ı onaylar; BOOTSTS'e yazmaz | TRM |
| A-CMB3 | Mesaj RAM'den kopyalama | Mod 0x0C: 19:16 alanı N ise CPU1->CM mesaj RAM'inin ilk N x 100 adet 16 bitlik kelimesi (N x 200 bayt) S0RAM 0x20000800'e kopyalanır, giriş 0x20000800 | TRM (birim belirsiz) |
| A-CMB4 | Boot ROM modeli | ROM'da yalnız vektör tablosu (SP 0x20000800, diğer her vektör 0x200'deki "b ." döngüsü); boot ROM'un süresi sıfır, giriş noktasına SP = 0x20000800 ve VTOR = 0 ile atlanır. Sektör 4/8/13 girişleri 0x210000/0x250000/0x27C000, güvenli modlar (0x0A ...) aynı sektörler (DCSM yok); user OTP (0x0B) ve bilinmeyen modlar `boot_mode_not_modelled`, bekler. Frekans alanı (15:8) yalnız olayda | TRM |
| A-CMB5 | Boot ROM boyu | 64 KB (0x0-0xFFFF) | TRM |
| A-CMF1 | CM flash klasörü | Tek ELF ya da tek başka dosya; `.bin` 0x00200000'a. Kalıcılık yok (flash API'si modellenmedi, program flash'a yazamaz) | |
| A-CMF2 | Flash/ROM'a yazma | Etkisiz, bölge başına bir kez `ram_write_denied` (BusFault yok) | TRM |
| A-CMU1 | UART0 | TM4C123 UART'ıyla aynı register seti; UARTCC (0xFC8) yok (0 okunur, yazma etkisiz); UARTPP TM4C değeri (0x3) | TRM UART bölümü |
| A-CMP1 | Diğer CM birimleri | hw_memmap.h pencereleri yalnız yazılanı saklar (CMSYSCTL, WD, CM timer, flash denetleyicisi ...); CM watchdog'u CM'i resetlemez. Haritada olmayan adres BusFault | |
| A-T2 | İki çekirdeğin zamanı | M3 ile aynı: sırayla `sync_ps` dilimleri, varsayılan 1 µs | Planın riski |

## Bilerek eksik
- CPU2 ile birlikte çalışma: M5 (`../device`); CPU2<->CM IPC (0x400FD080 yalnız saklar) planın dışında.
- GPIO çekirdek seçimi (GPxCSEL, UART0 bacakları), CM watchdog'u, CM timer'ları, CM NMI, flash API,
  DCSM, uDMA, PALLOCATE0 (paylaşılan birimlerin CM'e verilmesi).
- Çekirdek ayarı: `library/cpu/cortex_m4f/src/fpu.cpp`'de FPU'suz çekirdekte FP komutu artık
  UNDEFINSTR yerine NOCP veriyor (ARMv7-M: uygulanmamış yardımcı işlemci); FPU'lu TM4C davranışı
  değişmedi.
