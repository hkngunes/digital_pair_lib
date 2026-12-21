# TMS320F28388D emülatörü: CPU1 + CPU2 ve IPC (ara adım M3)

F28388D planının üçüncü adımı: iki C28x çekirdeği aynı zaman çizgisinde çalışır, CPU1 CPU2'yi
C2000Ware'deki `Device_bootCPU2` gibi açar ve ikisi IPC ile mesajlaşır. CM (Cortex-M4) M4'te,
üç çekirdeğin birlikte çalıştığı tam F28388D, SystemC sarmalayıcı ve manifest M5'te gelir.

| Klasör | İçerik |
|---|---|
| `shared/` | İki çekirdeğin ortak donanımı (`SharedC28x`): GS0-15 RAM ve sahiplik seçimi (GSxMSEL), CPU1->CPU2 (0x3A000) ve CPU2->CPU1 (0x3B000) mesaj RAM'leri, IPC kanalı (`IpcChannel`) ve C28x'in IPC register görünümü (`Ipc28View`, 0x5CE00) |
| `cpu2/` | CPU2 alt sistemi (`Cpu2`): kendi M0/M1, LS0-7, D0/D1, flash bankası (0x080000), boot ROM, PIE, CPU timer 0-2, watchdog, MEMCFG; boot ROM modeli |
| `cpu1/` | CPU1 (M1, M2); M3'te paylaşılan RAM'ler, IPC görünümü ve CPU2 reset kontrolü (CPU2RESCTL, RSTSTAT) eklendi |
| `c28x_dual/` | `C28xDual`: ikisini birlikte koşturan katman, çalıştırıcı `f28388d_dual_run`, testler |

## Nasıl kullanılır

```sh
cmake -S library/soc/f28388d/c28x_dual -B build/f28388d_dual && cmake --build build/f28388d_dual -j
build/f28388d_dual/f28388d_dual_run kart/flash/cpu1 kart/flash/cpu2 -t 2 --sci A
build/f28388d_dual/f28388d_dual_run kart/flash/cpu1 -t 2 --events --sync 0.1
```

- Her çekirdeğin kendi flash klasörü var: CPU1'inki `cpu1/`, CPU2'ninki `cpu2/` (ikinci klasör
  verilmezse `<cpu1 klasörü>/../cpu2` aranır). Kalıcı flash da çekirdek başına ayrı
  (`.dt_state/f28388d_cpu1_flash.bin`, `f28388d_cpu2_flash.bin`).
- Açılışta CPU2 resette bekler. CPU1'in programı `Device_bootCPU2(...)` çağırınca CPU2'nin boot ROM
  modeli CPU1'in yazdığı boot modunu okur ve CPU2 kendi flash'ından (ya da M0 RAM'den, mesaj RAM'inden
  kopyalanan koddan) başlar. CPU2'nin klasörü boşsa CPU1 yine çalışır; CPU2 silinmiş flash'a açılır.
- C++ ile: `dt::soc::f28388d::C28xDual` (`C28xDualConfig`: `cpu1`, `cpu2` ayarları ve `sync_ps`).
  `cpu1()`, `cpu2()` ile her çekirdeğe ayrı ulaşılır (`peek`, `poke`, `cpu()` ile debug).

### Eşitleme aralığı (`sync_ps`, `--sync`)

İki çekirdek sırayla, `sync_ps` uzunluğunda dilimlerle koşar: önce CPU1 bir dilim, sonra CPU2 aynı
dilim. Bir çekirdeğin yazdığını (IPC bayrağı, mesaj RAM'i, GS RAM) öteki en geç bir dilim sonra
görür. Varsayılan **1 µs** (200 MHz'de 200 çevrim). Küçük dilim çipe daha yakın, büyük dilim daha
hızlıdır. Testler 10 ns, 1 µs ve 20 µs ile aynı sonucu alır; yalnız bitiş anı birkaç µs kayar.
Çalışırken `set_sync_ps()` ile değişir.

## Modelde ne var

- **IPC (CPU1<->CPU2, 0x5CE00)**: 32 bayrak her yönde (SET, CLR, ACK, STS, FLG), bayrak 0-3 karşı
  çekirdekte PIE INT1.13-1.16 kesmesi (`INT_CIPC0..3`), komut registerları (COM, ADDR, DATA) ve
  yanıtlar, BOOTMODE/BOOTSTS, 64 bit IPC sayacı (SYSCLK ile sayar, COUNTERL okuması COUNTERH'yi
  tutar), flash pompa semaforu (iki çekirdek aynı registerı görür). Her çekirdek yalnız kendi
  yazdığı registerlara yazabilir; ötekine yazma etkisizdir ve bir kez `ipc_write_denied` olayı verir.
- **GS RAM**: GSxMSEL (CPU1'in MEMCFG'si, EALLOW ister) hangi bloğun CPU2'ye ait olduğunu seçer.
  Sahibi okur, yazar ve kod çalıştırır; öteki çekirdek okur, yazması etkisizdir (`ram_write_denied`).
- **Mesaj RAM'leri**: 0x3A000'e yalnız CPU1, 0x3B000'e yalnız CPU2 yazar; ikisi de ikisini okur.
- **CPU2 reset kontrolü**: CPU2RESCTL (anahtar 0xA5A5, EALLOW), RSTSTAT.CPU2RES. Cihaz reseti (XRS,
  CPU1 watchdog'u, açılış) IPC registerlarını ve GSxMSEL'i sıfırlar, CPU2'yi yeniden resette tutar.
- **CPU2 boot ROM modeli**: BOOT_KEY 0x5A ve IPC bayrağı 0 görülünce mod okunur: flash sektör 0/4/8/13
  (güvenli flash modları da aynı sektörlere), M0 RAM, mesaj RAM'inden M1'e kopyalama (N x 100 kelime).
  Mod yoksa boot ROM bekler ve CPU1 yazınca açılır. `boot = "debugger"` ile CPU2 serbest bırakılınca
  görüntünün giriş noktasından başlar.
- **Saat**: CPU2'nin saat ağacı yok, CPU1'in SYSCLK'ı ile çalışır (CPU1 saati değiştirince CPU2 de).
- **Olaylar**: kaynak `f28388d_cpu1`, `f28388d_cpu2`; çekirdeğin kendi olayları `f28388d_cpu1_c28x`,
  `f28388d_cpu2_c28x`. Yeni olaylar: `cpu2_reset`, `cpu2_boot`, `gs_owner`, `ram_write_denied`,
  `ipc_write_denied`.

## Bu adımda olmayanlar

- Paylaşılan çevre birimlerinin sahipliği (CPUSELx: SCI, SPI, ePWM ...) ve GPIO'nun çekirdek seçimi
  (GPxCSEL): CPU2'de bu çerçeveler yalnız yazılanı saklar, CPU2'nin SCI'ı bir şey göndermez (M5).
- CPU2<->CM IPC (plan kapsamı dışında); CPU1<->CM IPC ve CM ayrı ara adımda (`../cpu1_cm`, M4),
  üçü birlikte M5'te.
- IPC bayrağı yanlış çekirdekten erişim hataları, GS RAM erişim ihlali bayrakları/kesmesi,
  MEMCFG kilit/commit, DCSM, CLA ve DMA.
- Bir çekirdek durunca ötekinin IPC zaman aşımına düşmesi M5 testinde ele alınacak.

## Testler

```sh
ctest --test-dir build/f28388d_dual        # test_f28388d_c28x_dual + CPU1, ortak katman, çekirdek
```

`tests/test_dual.cpp` (373 kontrol):
- **IPC registerları**: iki çekirdekten bayrak SET/CLR/ACK/STS/FLG, kesme hatları (PIEIFR1),
  aynı bayrağı yeniden kurmak yeni kesme vermez, komut ve yanıt registerlarının yazma hakları,
  BOOTMODE/BOOTSTS, ortak pompa semaforu, IPC sayacı (1 ms'de 2500 sayım, 2.5 MHz), resetle silinme.
- **Paylaşılan RAM**: GSxMSEL (EALLOW, CPU2 değiştiremez), sahiplik değişince yazma hakları,
  GSxINIT (CPU2 yalnız kendi bloğunu siler), mesaj RAM'lerinin yönleri, yerel RAM'lerin ayrılığı.
- **CPU2 açılışı**: CPU2RESCTL anahtarı ve EALLOW, RSTSTAT, altı boot modu, bekleyen boot, mesaj
  RAM'inden M1'e kopyalayıp çalıştırma, CPU2'yi yeniden resete alma.
- **ipc_ex1_basic akışı** (`tests/fw_dual.py` -> `fw_dual_cpu1.inc`, `fw_dual_cpu2.inc`): C2000Ware'in
  `c28x_dual/ipc/ipc_ex1_basic_c28x1.c` ve `_c28x2.c` örneğinin akışı. CPU1 TI'nin `SysCtl_setClock`
  koduyla 200 MHz'e çıkar, GS0/GS1'i CPU2'ye verir, CPU2'yi flash sektör 0'dan açar, IPC bayrağı 31
  ile eşitlenir ve **TI'nin derlediği `IPC_sendCommand`** ile komut gönderir; CPU2 IPC kesmesinde
  **TI'nin `IPC_readCommand`** koduyla komutu okur, mesaj RAM'indeki 10 sayıyı doğrular, 0x5555
  yanıtını yazar, bayrağı onaylar ve CPU1'e bayrak 1 kesmesi gönderir. CPU1 SCI-A'dan
  "CPU1: CPU2 yanit verdi" yazar. CPU2'nin CPU timer 0'ı CPU1'in 200 MHz'i ile 1 ms'de keser.
  Üç eşitleme aralığıyla aynı sonuç; flash klasörlerinden açılış ve cihaz resetinden sonra yeniden.
- **TI makine kodu**: `tests/extract_ti_ipc.py`, C2000Ware f2838x `driverlib.lib` içindeki `ipc.obj`'den
  `IPC_sendCommand`, `IPC_readCommand` ve `IPC_Instance` tablosunu değiştirmeden bağlar
  (`ti_ipc_code.inc`, 226 kelime, iki çekirdekte de flash 0x090000). Çağırma kuralı TI kodunun
  kendisinden okundu (`fw_dual.py` başındaki not).

Test girdilerini yeniden üretmek için: `python3 tests/fw_dual.py` ve (C2000Ware indirilmişse)
`python3 tests/extract_ti_ipc.py <c2000ware>/driverlib/f2838x/driverlib/ccs/Release/driverlib.lib`.

Varsayımlar ve kaynaklar: `DOGRULAMA_NOTLARI.md`.
