# TMS320F28388D emülatörü: CPU1 (ara adımlar M1-M4)

F28388D planının ilk çekirdeği. Bu klasör çipin **CPU1** alt sistemini tek başına çalıştırır:
flash klasörüne konan program kart açılınca flash'tan çalışır. CPU2 ile birlikte çalıştırmak için
`../c28x_dual` (M3), CM ile birlikte `../cpu1_cm` (M4); son hedef üç çekirdeğin birlikte çalıştığı
tam F28388D'dir.
Kart dosyasına bağlanan bileşen ve manifest de o zaman (M5) eklenir; bu ara adımın manifesti yoktur.

## Nasıl kullanılır

```sh
cmake -S library/soc/f28388d/cpu1 -B build/f28388d_cpu1 && cmake --build build/f28388d_cpu1 -j
build/f28388d_cpu1/f28388d_cpu1_run kart/flash/cpu1 -t 2 --sci A     # SCI-A çıktısı ekrana
build/f28388d_cpu1/f28388d_cpu1_run kart/flash/cpu1 -t 2 --events    # olaylar (boot, DCC, kesmeler)
```

- Klasördeki en yeni `.out/.elf`, `.hex`, `.txt`, `.s19/.mot` ya da `.bin` açılışta flash'a yazılır
  (yükleyici ve flash klasörü F28379D ile ortak). Boot pinleri GPIO72=1, GPIO84=1 -> flash **0x080000**.
- Kristal varsayılanı **25 MHz** (Hakan'ın kartı, TI controlCARD ile aynı): `--xtal` ile değişir.
- C++ ile: `dt::soc::f28388d::Cpu1` (`Cpu1Config`: `flash_dir`, `xtal_hz`, `gpio72/84`, `boot` ...).
- C28x çekirdeği FPU64 açık çalışır (`fpu64 = true`): `double` kullanan, fpu64 ile derlenmiş kod
  çalışır (M2, `library/cpu/c28x`).

## F28379D'den farkı (bu klasörde olan)

| Konu | F28388D CPU1 |
|---|---|
| Bellek | LS0-7 0x8000-0xBFFF, D0/D1 0xC000, GS0-15 0xD000-0x1CFFF (CPU2 ile ortak, GSxMSEL ile sahiplik); mesaj RAM'leri CPU1->CM 0x39000, CPU1->CPU2 0x3A000 (yazılır), CM->CPU1 0x38000 ve CPU2->CPU1 0x3B000 (CPU1 için salt okunur) |
| IPC, CPU2 (M3) | CPU1<->CPU2 IPC registerları 0x5CE00 (`../shared`), CPU2RESCTL/RSTSTAT ile CPU2'yi resette tutma ve bırakma. Tek başına çalışırken CPU2 yoktur, CPU2'nin bayrakları gelmez |
| IPC, CM (M4) | CPU1<->CM IPC registerları 0x5CE40 (CM bayrak 0-7 -> PIE INT11.9-11.16), CPU1<->CM mesaj RAM'leri CM ile ortak, CMRESCTL (0x5DC00) ile CM'i resette tutma ve bırakma, CMCLK değişince `on_cmclk`. Tek başına çalışırken CM yoktur |
| PLL | IMULT (8 bit), REFDIV, ODIV; FMULT yok. SYSCLK = OSCCLK x IMULT / ((REFDIV+1)(ODIV+1)) / bölücü |
| Kristal | XTALCR (kapalı/tek uçlu), X1CNT yazılımla temizlenip yeniden sayar |
| DCC0-2 | Çift saat karşılaştırıcı (0x5E700/40/80): driverlib `SysCtl_setClock` PLL'i DCC ile doğrular |
| AUXPLL, CM saati | AUXPLL aynı biçimde; CMCLKCTL ile CM saati (CM çekirdeği `../cm`) |
| Pompa semaforu | 0x5CE24 (F28379D'de 0x50024) |
| GPIO | GPxDAT_R okuma registerları (0x7F80) eklendi |
| Yeni birimler | MCAN, EtherCAT, CMCONF (CMRESCTL dışı), ERAD, FSI, PMBus, BGCRC: yazılanı saklar, ilk erişimde olay verir |
| EMIF | EMIF1 ve EMIF2 denetleyicileri (`../emif`): registerlar, EMIFxCONFIG, CS pencereleri; erişim süresi kadar CPU bekler. Aygıt `emif(n).attach(cs, dev)` ile takılır; EMIF1 CPU2 ile ortak |

Ortak olanlar (`library/soc/c2000_common`): C28x veri yolu, flash klasörü ve kalıcı flash, boot ROM
çatısı, zaman döngüsü, PIE, CPU zamanlayıcıları, SCI-A..D, watchdog, GPIO, yükleyici. Kesme
numaraları F28379D ile aynı (timer0 -> PIE 1.7, SCI -> 9.x/8.x).

## Testler

`tests/test_cpu1.cpp` (306 kontrol), `ctest` ile ortak katmanın ve C28x çekirdeğinin testleri de koşar:

- **Test yazılımı** (`tests/fw_cpu1.py` -> `fw_cpu1.inc`, `asm28.py` ile elle kodlanmış): flash'tan açılır;
  bütün CPU1 RAM bloklarının ilk ve son kelimesine yazıp geri okur (41 nokta); TI'nin kendi derlediği
  `SysCtl_setClock` ile saati 25 MHz kristalden **200 MHz**'e çıkarır (PLL'i **DCC1** doğrular) ve
  `SysCtl_getClock` 200 000 000 döner; SCI-A'dan "Merhaba F28388D CPU1" yazar (LSPCLK 50 MHz,
  115741 baud); CPU timer 0 ile **1 ms** kesmesi, her kesmede GPIO31 değişir. Hem ELF hem hex2000 ile.
- **TI makine kodu**: `tests/extract_ti_code.py`, C2000Ware f2838x `driverlib.lib` içinden
  `SysCtl_setClock`, `SysCtl_getClock`, `SysCtl_setAuxClock`, `SysCtl_getAuxClock` ve çağırdıkları
  fonksiyonları (isPLLValid, selectXTAL, pollX1Counter ...) değiştirmeden bağlar
  (`ti_driverlib_code.inc`, 1231 kelime, flash 0x088000). Tek eksik çalışma zamanı kütüphanesindeki
  `__c28xabi_divf`: yerine TMU'nun `DIVF32` komutu konur. AUXPLL 125 MHz'e çıkar (DCC0), CM saati 125 MHz.
- FPU64: flash'tan `ADDF64` (0.1 + 0.2 = 0x3FD3333333333334).
- DCC: geçme, erken/geç hata, tek atış modları 0xA ve 0xB, sürekli mod, sayaçlar, EALLOW, KEY.
- X1 sayacı, watchdog reseti, boot pinleri, kalıcı flash, SCI alma ve PIE, pompa semaforu,
  MEMCFG RAM başlatma (yeni adresler), GPxDAT_R, bellek haritası (boşluklar, salt okunur mesaj RAM'leri).

Test girdilerini yeniden üretmek için: `python3 tests/fw_cpu1.py` ve (C2000Ware indirilmişse)
`python3 tests/extract_ti_code.py <c2000ware>/driverlib/f2838x/driverlib/ccs/Release/driverlib.lib`.

## Sırada ne var
1. M6 kontrol birimleri, M7 kart dosyası. (M2 FPU64, M3 CPU2 + IPC (`../c28x_dual`), M4 CM + UART0 +
   CPU1-CM IPC (`../cpu1_cm`) ve M5 üç çekirdek birlikte, SystemC sarmalayıcı ve manifest (`../device`):
   tamamlandı.)
2. Gerçek kartla ya da cl2000 ile derlenmiş bir `.out` ile uçtan uca karşılaştırma.

Varsayımlar ve kaynaklar: `DOGRULAMA_NOTLARI.md`.
