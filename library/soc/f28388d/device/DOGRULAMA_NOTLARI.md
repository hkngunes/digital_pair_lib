# F28388D M5 (üç çekirdek birlikte) doğrulama notları

Bu dosya `device/` ile M5'te `shared/`, `cpu1/`, `cpu2/` içine eklenenleri (CPUSEL5, GPxCSEL, debug)
kapsar. Önceki adımlar: `../cpu1/DOGRULAMA_NOTLARI.md` (M1), `../c28x_dual/DOGRULAMA_NOTLARI.md` (M3),
`../cpu1_cm/DOGRULAMA_NOTLARI.md` (M4).

## Kaynaklar
- **C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`, main, 2026-12-21'de okundu): f2838x
  `hw_sysctl.h` (`SYSCTL_O_CPUSEL0` 0xD6 .. `CPUSEL5` 0xE0, DEVCFG tabanına göre; `DEVCFGLOCK1`),
  `sysctl.h` (`SysCtl_selectCPUForPeripheral`: register = CPUSEL0 + 2 x çevre birimi, bit = örnek - 1,
  `SYSCTL_CPUSEL_CPU2` = 1; `SYSCTL_CPUSEL5_SCI`), `gpio.h/gpio.c` (`GPIO_CoreSelect`: CPU1 0, CPU1_CLA1 1,
  CPU2 2, CPU2_CLA1 3, CM 4; `GPIO_setControllerCore`: pin başına 4 bit), `hw_gpio.h`
  (`GPIO_O_GPACSEL1` 0x28 .. 0x2E, portlar 0x40 arayla).
- **TI'nin derlenmiş kodu**: M3/M4'teki `SysCtl_setClock`, `SysCtl_setAuxClock`, `IPC_sendCommand`,
  `IPC_readCommand`; CM'de TI driverlib_cm'in `ipc.c`, `uart.c`, `interrupt.c` kaynakları (M4).
- **TRM (SPRUII0)** bu ortamda yok; `belgeler/spruhs1c.pdf` C28x ek komut kılavuzu, bu adımla ilgili
  bölüm yok. Aşağıdaki varsayımlar TRM ile kontrol edilmeli.

## C2000Ware'den doğrulananlar
- CPUSEL5 DEVCFG'de 0x5D0E0'da; SCI-A..D bit 0..3; 1 = CPU2. driverlib yazarken EALLOW kullanır.
- GPxCSEL pin başına 4 bit, 8 pin bir 32 bit register; GPIO34 için GPBCSEL1 (0x7C68) bit 11:8.
- CM için ayrı bir GPIO çekirdek değeri (4) var.

## Varsayımlar

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-SEL1 | CPUSEL5 | Yalnız CPU1'in DEVCFG'sinde, EALLOW ister; DEVCFGLOCK1 kilidi modellenmedi. CPU2'nin DEVCFG yazması sahibi değiştirmez. Cihaz resetinde 0 | TRM |
| A-SEL2 | Sahibi olmayan çekirdeğin erişimi | Okuma 0, yazma etkisiz, hata/kesme yok (olay `periph_owner_denied`, çekirdek ve birim başına bir kez). Debugger erişimi her zaman birime ulaşır | TRM CPUSELx tanımı |
| A-SEL3 | SCI kesmeleri | Sahibinin PIE'sine aynı hatla gider (SCI-A 9.1/9.2, SCI-B 9.3/9.4, SCI-C 8.5/8.6, SCI-D 8.7/8.8); sahip değişince bekleyen kesme taşınmaz | f2838x hw_ints.h, TRM |
| A-SEL5 | I2C ve SPI sahipliği (M8) | CPUSEL7 (I2CA-B bit 1:0) ve CPUSEL6 (SPIA-D bit 3:0) A-SEL1/A-SEL2 gibi; kesmeler sahibinin PIE'sine (I2CA 8.1/8.2, I2CB 8.3/8.4, SPIA 6.1/6.2, SPIB 6.3/6.4, SPIC 6.9/6.10, SPID 6.11/6.12); modüller CPU1'in zaman çizgisinde (A-SEL4 gibi). SystemC portları `i2c[0..1]`, `spi[0..3]` sahip kim olursa olsun aynı | sysctl.h SYSCTL_CPUSEL6_SPI / SYSCTL_CPUSEL7_I2C, f2838x hw_ints.h |
| A-SEL4 | SCI'ın zamanı | SCI nesnesi CPU1'in zaman çizgisinde ilerler; CPU2'nin yazdığı karakter en çok bir dilim geç gönderilmeye başlar, CPU2'nin okuduğu durum en çok bir dilim ileridedir | Planın zamanlama riski |
| A-CSEL1 | GPxCSEL | Bir çekirdeğin GPxDAT/SET/CLEAR/TOGGLE yazması yalnız kendisine seçilmiş pinleri değiştirir; öteki pinler için etkisiz (olay `gpio_csel_denied`). GPxDAT okuması ve GPxDAT_R her çekirdekte pin seviyesi | TRM GPIO bölümü |
| A-CSEL2 | GPIO kontrol registerları | Yalnız CPU1'in (yön, mux, CSEL); CPU2'nin 0x7C00 çerçevesi yazılanı saklar, pinleri etkilemez | TRM |
| A-CSEL3 | CLA ve CM'e seçilmiş pin | CLA ve CM'in GPIO yolu modelde yok: bu pinleri hiçbir çekirdek süremez | TRM |
| A-T3 | Üç çekirdeğin sırası | Her dilimde önce CPU1, sonra CPU2, sonra CM; varsayılan dilim 1 µs. IPC sayacı CPU1'in zamanıyla ilerler (A-IPC4) | Planın riski |
| A-TO1 | IPC zaman aşımı | Donanımda zaman aşımı yok; test yazılımı IPC sayacını (IPCCOUNTERL) okuyarak bekler. Resetteki CPU2'ye kurulan bayrak onaylanmaz, kurulu kalır; CPU1 temizler | TRM, `ipc.h` |
| A-DBG1 | Debug durdurma | Duran çekirdek bir sonraki komuttan önce durur, öteki çekirdekler çalışır; duran çekirdeğin çevre birimleri (timer, watchdog, SCI) için zaman geçer, emülasyon askıya alma (FREE/SOFT) modellenmedi. `on_debug_halt` / `debug_hold_hook` bekletirse (izleme ekranı) bütün kart o anda durur; gerçek çipte öteki çekirdekler çalışırdı | TRM |
| A-XRS1 | XRSn tutma (M7, `ext_reset`) | Tutulurken CPU1 resette ve hiçbir çekirdek çalışmaz, cihaz saatleri SystemC zamanıyla birlikte atlar (çevre birimleri sayılmaz, olay yok); bırakılınca CPU1 yeniden reset alır ve boot ROM'dan başlar. Giriş quantum sınırında (varsayılan 10 µs) görülür. XRSn açılışta tutuluyorsa CPU1 resetten önce komut yürütmez (0 anında birkaç delta beklenir). XRSn'in iki yönlü açık akaçlı çıkışı (watchdog resetinin dışarı sürülmesi) modellenmedi | TRM XRSn tanımı |
| A-DBG2 | Devam | C28x çekirdeği IDLE'deyken durdurulduysa devamda ya da adımda IDLE'den çıkar; CM'in WFI'ı sürer (cortex_m4f debug). ESTOP0/1 debug sırasında kesme noktası sayılır, devam onun arkasından sürer. Durdurma ve kesme noktaları üç çekirdekte de resetten sonra sürer: çekirdek ilk komutunda durur | |
| A-XI5 | EMIF erişimi ile kesme hattının sırası | Bir EMIF erişimi kartta bir şeyi değiştirdiyse (ör. FPGA kesme çıkışı) SystemC zamanı çekirdeğin anına getirilir ve teller oturur, çekirdek sıradaki komutu ondan sonra yürütür; böylece ISR'nin silmesi ile hemen ardından gelen yeni istek iki ayrı kenar olur. Bu eşitleme kapatılınca `fw_irq.py` ilk ardışık kesmede takılıyor (denendi). FPGA'nın kendi olayları en çok bir quantum, öteki C28x çekirdeği en çok bir dilim (A-T3) farkla görür; bir dilim içindeki birden çok kenar öteki çekirdekte tek kesme olur (PIEIFR tek bit) | Model kararı |

A-XI1..A-XI4 (XINT birimi): `../../c2000_common/DOGRULAMA_NOTLARI.md`.

## Bilerek eksik
- Kart simülatörüne bağlanma M7'de yapıldı (`library/sim/src/factories.cpp` `ti_f28388d`,
  `boards/f28388d_kart.yaml`). XRSn'in dışarı sürülmesi (A-XRS1) yok.
- Öteki CPUSELx birimleri, PCLKCR saat kapıları, DEVCFGLOCK1, CPU2<->CM IPC, CLA, DMA, DCSM.
- EMIF1/EMIF2 bağlı (varsayımlar: `../DOGRULAMA_NOTLARI.md` EM-1..EM-8, `../cpu1/DOGRULAMA_NOTLARI.md`
  A-E1..A-E3); pin mux denetimi ve DMA/CLA erişimi yok.
