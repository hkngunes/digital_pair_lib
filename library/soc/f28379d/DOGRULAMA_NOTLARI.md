# F28379D doğrulama notları

## Kaynaklar
- **C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`, okundu): `hw_memmap.h`, `hw_pie.h`,
  `hw_cputimer.h`, `hw_sci.h`, `hw_sysctl.h`, `hw_memcfg.h`, `hw_flash.h`, `hw_gpio.h`, `hw_ints.h`,
  `sysctl.c`, `flash.h`, `device.c`, `2837xD_FLASH_lnk_cpu1.cmd`. Bellek haritası, register ofsetleri,
  bit alanları, kesme numaraları, flash sektörleri ve 0x080000 giriş noktası buradan.
- **TRM SPRUHM8 / veri sayfası SPRS880**: indirilemedi (ti.com engelli). Aşağıdaki varsayımlar
  bunlarla kontrol edilmeli.

## Varsayımlar
A-B1, A-B3, A-H1, A-S1, A-T1 ve A-W1 ortak C2000 kodundadır (`../c2000_common/DOGRULAMA_NOTLARI.md`);
numaraları aynı kalsın diye burada da listeleniyor.

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-B1 | Boot ROM'dan çıkış | OBJMODE=1, AMODE=0; diğer registerlar reset değerinde (SP=0x400, VMAP=1, INTM=1) | TRM boot ROM bölümü |
| A-B2 | Boot pinleri | GPIO72/GPIO84: 1/1 Get modu (flash), 1/0 wait, 0/1 SCI, 0/0 paralel | TRM boot modu tablosu |
| A-B3 | PIE kapalıyken kesme | Boot ROM varsayılan ISR'si `SB $,UNC`; `unhandled_interrupt` olayı | |
| A-B4 | Device_cal (0x070260) | Yalnız `LRETR` (analog trim modeli yok) | |
| A-C1 | CLKSRCCTL1 reset | INTOSC2 seçili, XTALOFF=1 | TRM |
| A-C2 | SYSCLKDIVSEL reset | /4 -> açılışta SYSCLK = 2.5 MHz, LSPCLK = 625 kHz | TRM (önemli: timer/SCI zamanlaması) |
| A-C3 | PLL kilidi | Anında | |
| A-C4 | X1CNT | Kristal açıkken 0x3FF | |
| A-C5 | RESC | Güç açılışında POR+XRS | |
| A-C6 | TMR2CLKSRCSEL=4 | AUXPLLCLK | TRM |
| A-D1 | PARTIDL | QUAL=3 (üretim; Device_init TMX trim yapmaz) | |
| A-FL1 | FBPRDY | 0x8001 (pompa ve bank hazır) | |
| A-H1 | hex2000 otomatik algılama | Adres aralığı 0x100000..0x180000 ise bayt adresli; 0x080000'daki ilk kelime LB ise sıra doğru | Gerçek hex2000 çıktısıyla |
| A-M1 | MEMCFG xxINIT | RAM hemen sıfırlanır, INITDONE kurulur | |
| A-S1 | SCI BRR=0 | Baud = LSPCLK/16 | TRM |
| A-T1 | CPU timer reset | TCR=0: sayıyor, kesme kapalı, PRD=TIM=0xFFFFFFFF | TRM |
| A-W1 | WDOVERRIDE | 1 yazınca temizlenir | TRM |

## Bilerek eksik
- Flash durum makinesi (Flash API F021): TI register belgesi yayımlamıyor; CPU'nun flash'a doğrudan
  yazması gerçek çipte olduğu gibi etkisiz (olay verir).
- EMIF denetleyicisinin zamanlaması (bekleme durumları) modelde yok; erişimler doğrudan sokete gider.
- Cihaz içindeki zaman pikosaniye ile tutulur; çevre birimleri CPU'nun eriştiği anda güncellenir
  (eş zamanlı). SystemC tarafı varsayılan 10 µs quantum ile ilerler.
