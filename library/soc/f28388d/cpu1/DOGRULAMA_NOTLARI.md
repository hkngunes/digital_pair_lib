# F28388D CPU1 doğrulama notları

## Kaynaklar
- **C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`, main, 2026-12-21'de okundu):
  f2838x `hw_memmap.h`, `hw_sysctl.h`, `hw_dcc.h`, `hw_memcfg.h`, `hw_gpio.h`, `hw_ints.h`,
  `sysctl.c/.h`, `dcc.c/.h`, `flash.c/.h`, `device.c/.h`, `2838x_FLASH_lnk_cpu1.cmd`. Bellek haritası,
  register ofsetleri ve bitleri, PLL formülü ve alan kodlaması, DCC kaynak numaraları, flash sektörleri
  buradan.
- **TI'nin derlenmiş kodu**: f2838x `driverlib/ccs/Release/driverlib.lib` (cl2000 EABI). `SysCtl_setClock`,
  `SysCtl_getClock`, `SysCtl_setAuxClock`, `SysCtl_getAuxClock` ve çağırdıkları 7 fonksiyon testte
  değiştirilmeden çalışır; çekirdek hepsini çözüyor (`cpu_unsupported` 0).
- **TRM (SPRUII0) ve veri sayfası**: okunamadı. Aşağıdaki varsayımlar bunlarla kontrol edilmeli.

## C2000Ware'den doğrulananlar
- PLL alan kodlaması (plandaki açık soru): `SYSCTL_REFDIV(x)` ve `SYSCTL_ODIV(x)` alana x-1 yazar,
  `SysCtl_getClock` (REFDIV+1)(ODIV+1) ile böler. Model aynı formülü kullanır; TI kodu 200 MHz okur.
- 25 MHz kristal ayarı (`device.h`, USE_25MHZ_XTAL değil varsayılan dal): **tek uçlu** XTAL
  (`SYSCTL_OSCSRC_XTAL_SE`), IMULT 32, REFDIV 2, ODIV 2, SYSDIV 1, doğrulama **DCC1** ile (planda
  DCC0 yazıyordu; model üç DCC'yi de içerir). AUXPLL: XTAL, IMULT 40, REFDIV 2, ODIV 4 -> 125 MHz, DCC0.
- X1CNT, `SysCtl_pollX1Counter` tarafından EALLOW olmadan yazılır; bu yüzden modelde korumasızdır.
- Pompa semaforu 0x5CE24 (`FLASHPUMPSEMAPHORE_BASE`), anahtar 0x5A5A üst kelimede.

## Varsayımlar
F28379D notlarıyla aynı numaralar aynı konuyu anlatır; ortak olanlar (A-B1, A-B3, A-H1, A-S1, A-T1,
A-W1) `../../c2000_common/DOGRULAMA_NOTLARI.md` dosyasındadır.

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-B2 | Boot pinleri | GPIO72/GPIO84: 1/1 Get modu (flash), 1/0 wait, 0/1 SCI, 0/0 paralel (F2837xD ile aynı) | TRM boot modu tablosu |
| A-B4 | Device_cal (0x070260) | Yalnız `LRETR` (analog trim modeli yok) | |
| A-B5 | Boot ROM yeri | 0x3F8000-0x3FFFFF, reset vektörü 0x3FFFC0 (yalnız vektörler ve varsayılan ISR modellenir) | TRM |
| A-C1 | Kristal reset durumu | XTALCR.OSCOFF=0, CLKSRCCTL1.XTALOFF=0: kristal açılışta çalışıyor. `Device_init` içindeki `Device_verifyXTAL` kristali `SysCtl_setClock`'tan önce DCC ile ölçtüğü için böyle seçildi | TRM |
| A-C2 | SYSCLKDIVSEL reset | /4 -> açılışta SYSCLK 2.5 MHz, LSPCLK 625 kHz | TRM |
| A-C3 | PLL kilidi | Anında (LOCKS = PLLEN) | |
| A-C4 | X1CNT | Resetten sonra 0x3FF (doymuş); CLR=1 sıfırlar ve tutar, CLR=0 kristal frekansıyla yeniden sayar | TRM |
| A-C5 | RESC | Güç açılışında POR+XRS; RESCCLR 1 yazılan biti temizler | |
| A-C6 | TMR2CLKSRCSEL | 0 SYSCLK, 1 INTOSC1, 2 INTOSC2, 3 XTAL; diğerleri SYSCLK | TRM |
| A-C7 | AUXCLKIN | Ayrı bir pin modeli yok, kristal frekansı kullanılır (AUXOSCCLK ve DCC kaynağı 0xA) | |
| A-C8 | CM saati | CMDIVSRCSEL=0 AUXPLLCLK, 1 SYSPLL çıkışı; CMCLK = kaynak / (CMCLKDIV+1). Reset 0 | TRM |
| A-D1 | PARTIDL | QUAL=3 (üretim), PIN_COUNT=7 (337 bacak, controlCARD'daki ZWT) | Kartın çipi |
| A-DCC1 | DCC reset ve koruma | GCTRL = 0x5555 (hepsi kapalı), diğerleri 0; bütün yazmalar EALLOW ister (driverlib hep EALLOW içinde yazar) | TRM |
| A-DCC2 | DCC kaynakları | Modelde saati olmayan kaynaklar (XBAR, Ethernet RX, EPWM, CAN bit saati, EtherCAT) 0 Hz sayar -> hata. CPU2 SYSCLK = CPU1 SYSCLK. WDCLK = INTOSC1/512 | TRM |
| A-DCC3 | DCC sayımı | Sayaçlar tam frekans oranıyla, titreşimsiz sayar; sayım sırasında saat değişirse başlangıçtaki frekanslar kullanılır. ERR/DONE sinyalleri kesme ya da NMI üretmez, yalnız `dcc` olayı | |
| A-DCC4 | DCC seed üst bitleri | 32 bitlik registerın üst kelimesi +1'de (CNT0 okuması gibi). driverlib `DCC_setCounterSeeds` üst 4 biti +2'ye yazıyor; testlerdeki seed'ler 16 bite sığdığı için fark görünmüyor | TRM register tablosu |
| A-E1 | EMIF pencereleri | F2837xD ile aynı adresler (EM-2). Chip select'te aygıt yoksa ya da yanıt vermiyorsa okuma 0xFFFF, seri başına bir `emif_open_bus` olayı | TRM bellek haritası |
| A-E2 | EMIF saati | EMIF1CLK = SYSCLK / (PERCLKDIVSEL bit 4 ? 2 : 1), EMIF2CLK bit 6; reset 0x0051: ikisi de /2. Bölücünün 1/2 anlamı driverlib `SYSCTL_EMIF1CLK_DIV_x`'ten, reset değeri varsayım. PCLKCR1.EMIF1 saat kapısı erişimi durdurmaz | TRM PERCLKDIVSEL |
| A-E3 | CPU'nun beklemesi | Dış pencereye erişim, EMIF çevrimi bitene kadar CPU'yu durdurur (yazma da: yazma tamponu yok). Süre SYSCLK'a yuvarlanmaz, komutun kendi çevrimlerine eklenir | TRM EMIF zamanlama şekilleri |
| A-FL1 | FBPRDY | 0x8001 (pompa ve bank hazır) | |
| A-M1 | MEMCFG xxINIT | RAM hemen sıfırlanır, INITDONE kurulur (f2838x bit atamaları: M0, M1, D0, D1; LS0-7; GS0-15; mesaj RAM'leri) | |
| A-M2 | CM->CPU1 ve CPU2->CPU1 mesaj RAM'leri | CPU1 yazamaz (yazma etkisiz). CPU2->CPU1'i M3'ten beri CPU2 yazar (`ram_write_denied` olayı); CM->CPU1 M4'te | TRM |

## Bilerek eksik (bu adımda)
- M3'te eklenenler (CPU1<->CPU2 IPC, GS RAM sahipliği, CPU2RESCTL/RSTSTAT) ve varsayımları:
  `../c28x_dual/DOGRULAMA_NOTLARI.md`. CM, CPU1<->CM IPC (0x5CE40 yazılanı saklar) ve çevre birimi
  sahipliği: M5'te SCI (CPUSEL5) ve GPxCSEL, `../device/DOGRULAMA_NOTLARI.md`.
- Çevre birimi saat kapıları (PCLKCR) saklanır ama birimleri durdurmaz (F28379D'deki gibi).
- Flash durum makinesi (F021 Flash API), DCSM güvenliği, ECC hataları.
- FPU64 (M2) artık çekirdekte: `Cpu1Config` varsayılanı `fpu64 = true` (C2000Ware f2838x projeleri
  `--float_support=fpu64 --tmu_support=tmu0` ile derleniyor). Kaynaklar ve varsayımlar:
  `library/cpu/c28x/DOGRULAMA_NOTLARI.md` (A-F6..A-F13). FINTDIV ve VCRC/VCU-II yok.
- `__c28xabi_divf` (TI çalışma zamanı kütüphanesi, C2000Ware'de yok): testte TMU `DIVF32` ile.
