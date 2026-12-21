# F28388D M3 (CPU2, CPU1-CPU2 IPC) doğrulama notları

Bu dosya `shared/`, `cpu2/`, `c28x_dual/` ve CPU1'e M3'te eklenenleri kapsar. CPU1'in kendi
varsayımları `../cpu1/DOGRULAMA_NOTLARI.md`, ortak olanlar `../../c2000_common/DOGRULAMA_NOTLARI.md`.

## Kaynaklar
- **C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`, main, 2026-12-21'de okundu):
  f2838x `hw_ipc.h` (register ofsetleri, iki çekirdeğin görünümü), `ipc.h/ipc.c` (`IPC_Instance`,
  bayrak/komut fonksiyonları, adres düzeltme), `hw_ints.h` (`INT_CIPC0..3` = INT1.13-1.16),
  `hw_memcfg.h/memcfg.h` (GSxMSEL, GSxINIT, MSGxINIT), `hw_sysctl.h/sysctl.c` (CPU2RESCTL 0x122,
  RSTSTAT 0x124, `SYSCTL_REG_KEY` 0xA5A50000, `SysCtl_controlCPU2Reset`, `SysCtl_isCPU2Reset`),
  `device.c/.h` (`Device_bootCPU2`, `BOOT_KEY`, `CPU2_BOOT_FREQ_200MHZ`, `BOOTMODE_*`),
  `2838x_FLASH_lnk_cpu2.cmd` (CPU2 haritası CPU1 ile aynı adreslerde), `examples/c28x_dual/ipc/
  ipc_ex1_basic_c28x1.c`, `_c28x2.c` (test akışı).
- **TI'nin derlenmiş kodu**: f2838x `driverlib.lib` içinden `IPC_sendCommand`, `IPC_readCommand`,
  `IPC_Instance` (cl2000 EABI) testte değiştirilmeden çalışır.
- **TRM (SPRUII0)**: ti.com bu ortamdan açılamıyor (proxy 403). Boot ROM ayrıntıları ve aşağıdaki
  varsayımlar TRM ile kontrol edilmeli.

## C2000Ware'den doğrulananlar
- IPC registerları iki çekirdekte aynı adreste (0x5CE00); ACK/STS/SET/CLR/FLG anlamı okuyan
  çekirdeğe göre değişir, komut registerları (0x10-0x1E) ve boot registerları ortaktır (`hw_ipc.h`
  iki görünümü ayrı tanımlar, `IPC_Instance` CPU1 ve CPU2 için farklı ofsetler kullanır).
- `IPC_readCommand` adres düzeltmesi: gönderen MSGRAM tabanını çıkarır, alan kendi görünümündeki
  tabanı ekler; CPU1-CPU2 için çarpan 2/2 (adres değişmez). Testte TI kodu 0x3A000'i geri verir.
- `Device_bootCPU2`: BOOTMODE = 0x5A000000 | 0xC800 | mod, `IPC_setFlagLtoR(FLAG0)`, CPU2RESCTL'e
  anahtarla RESET=0, RSTSTAT.CPU2RES 1 olana kadar bekleme.
- C ISR'si girişte `ASP`, çıkışta `NASP` kullanır: 32 bit yığın erişimleri çift adres ister. Test
  yazılımının ISR'si de böyle (yoksa `LCR`'nin yığına yazdığı RPC bir argümanın üstüne düşer).

## Varsayımlar

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-IPC1 | Bayrak kesmesi | Bayrak 0-3'ün 0->1 geçişi karşı çekirdeğin PIE'sinde INT1.13+n kurar; zaten kurulu bayrağı yeniden kurmak kesme vermez | TRM IPC bölümü |
| A-IPC2 | Yazma hakları | Komut/yanıt/boot registerlarını yalnız sahibi yazar; ötekinin yazması etkisiz (olay `ipc_write_denied`). STS/FLG/sayaç salt okunur | TRM |
| A-IPC3 | 32 bit yazma | SET/CLR/ACK her 16 bit yarıda hemen uygulanır; PUMPREQUEST alt kelimesi anahtar (üst kelime 0x5A5A) gelince yazılır | |
| A-IPC4 | IPC sayacı | SYSCLK ile sayar, cihaz resetinde 0; COUNTERL okuması 64 bitin tamamını tutar, COUNTERH tutulan değeri verir. Sayaç CPU1'in zamanıyla ilerler, CPU2 okuması en çok bir dilim geriden/ileriden olabilir | TRM |
| A-IPC5 | Reset | IPC registerları yalnız cihaz resetinde (XRS, CPU1 watchdog'u, açılış) silinir; CPU2 reseti silmez | TRM |
| A-GS1 | GS RAM sahibi olmayan çekirdek | Okur ve kod çalıştırır, yazması etkisiz (`ram_write_denied`, bölge başına bir kez). Erişim ihlali bayrağı/kesmesi yok | TRM GSxMSEL tanımı |
| A-GS2 | GSxMSEL | Yalnız CPU1'in MEMCFG'sinde, EALLOW ister; kilit/commit (GSxLOCK) modellenmedi. CPU2'nin yazması etkisiz | TRM |
| A-GS3 | GSxINIT | CPU1 her GS bloğunu, CPU2 yalnız sahibi olduğu bloğu siler | TRM |
| A-R1 | CPU2 açılışta | CPU2RESCTL.RESET = 1: CPU2 cihaz resetinden sonra CPU1 bırakana kadar resette | `Device_bootCPU2` akışı |
| A-R2 | RSTSTAT.CPU2RES | CPU1 bıraktığı anda 1 (gecikme yok); watchdog reset nedenleri (CPU2NMIWDRST) yok | TRM |
| A-R3 | CPU2RESCTL | EALLOW ve anahtar 0xA5A5 (üst kelime) ister; RSTSTAT/LPMSTAT salt okunur | `sysctl.c` |
| A-C2B1 | Boot ROM'un beklediği | BOOTMODE'un 31:24'ü 0x5A ve CPU1->CPU2 IPC bayrağı 0. İkisi yoksa boot ROM bekler; CPU1 yazınca (bir sonraki dilimde) açılır | TRM boot bölümü |
| A-C2B2 | Bayrak 0 | Boot ROM modu okuyunca bayrak 0'ı onaylar (temizler); BOOTSTS'e bir şey yazmaz | TRM |
| A-C2B3 | Mesaj RAM'den kopyalama | Mod 0x0C: 19:16 alanı N ise CPU1->CPU2 mesaj RAM'inin ilk N x 100 (ondalık) kelimesi M1'e (0x400) kopyalanır, en çok 0x400 kelime; giriş 0x400 | `device.h` LENGTH_100W..1000W |
| A-C2B4 | Diğer modlar | Sektör 0/4/8/13 -> 0x080000/0x088000/0x0A8000/0x0BE000, güvenli modlar aynı sektörler (DCSM yok), 0x05 M0 (0x000000). User OTP (0x0B) ve bilinmeyen modlar: `boot_mode_not_modelled`, bekler. Frekans alanı (15:8) yalnız olayda | TRM |
| A-C2B5 | Boot ROM süresi | Sıfır: CPU2 bırakıldığı anda giriş noktasında; boot ROM'un RAM başlatması ve yığın kullanımı yok | TRM |
| A-C2C1 | CPU2 saati | CPU1'in SYSCLK'ı; CPU2'nin CLKCFG çerçevesi yalnız yazılanı saklar, TMR2CLKSRCSEL modellenmedi (timer 2 SYSCLK ile) | TRM |
| A-C2W1 | CPU2 watchdog'u | Yalnız CPU2'yi resetler; boot ROM yeniden BOOTMODE ve bayrak 0 bekler | TRM |
| A-C2P1 | Paylaşılan çevre birimleri | M5'te SCI A-D CPUSEL5 ile (`../device/DOGRULAMA_NOTLARI.md` A-SEL1..4); SPI, ePWM ... CPU2'de yazılanı saklar | TRM |
| A-T2 | İki çekirdeğin zamanı | Sırayla `sync_ps` dilimleri; bir çekirdeğin yazdığını öteki en geç bir dilim sonra görür. Varsayılan 1 µs | Planın riski |

## Bilerek eksik
- CPU2<->CM IPC: çerçeve yalnız yazılanı saklar (CPU2-CM planın dışında). CPU1<->CM IPC M4'te eklendi
  (`../cpu1_cm/DOGRULAMA_NOTLARI.md`).
- (M5'te eklendi: GPxCSEL, CPUSEL5/SCI.) Öteki CPUSELx, DMA/CLA paylaşımı, DCSM bölgeleri, flash pompa semaforunun
  flash durum makinesine etkisi.
