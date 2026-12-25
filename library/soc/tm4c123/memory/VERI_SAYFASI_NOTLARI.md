# TM4C123GH6PM bellek modeli: kaynaklar, doğrulananlar, varsayımlar

## Kaynaklar ve durum
- **TIH**: TI'ın TivaWare ailesi başlık dosyaları `hw_flash.h`, `hw_eeprom.h`, `rom.h`
  (TI driverlib belgelerinden okundu: software-dl.ti.com, MSP432E4 SDK; aynı IP ailesi).
  Register adresleri, bit adları, FSIZE/SSIZE kodları, FLASH_ERASE_SIZE (1 KB),
  FLASH_PROTECT_SIZE (2 KB), ROM_APITABLE = 0x01000010 ve ROM tablo indeksleri buradan.
- **VAL**: J. Valvano, `tm4c123gh6pm.h` ve `FlashProgram.c` (TM4C123'e özel):
  FMA/FMD/FMC/FMC2/FWBn/BOOTCFG adresleri, WRKEY 0xA442 (BOOTCFG.KEY=1) ve 0x71D5
  (KEY=0), 1 KB silme bloğu, 32 sözcük yazma tamponu, `INT_FLASH = 45` (NVIC girişi 29).
- **Ürün sayfası** (ti.com/product/TM4C123GH6PM): 256 KB flash, 32 KB SRAM, 2 KB EEPROM, ROM'da TivaWare.
- **DS?**: TM4C123GH6PM veri sayfası (SPMS376E, Rev. E). PDF bu oturumda açılamadı
  (ti.com indirmesi ağ ayarlarınca engelli, web okuyucusu yalnız içindekiler sayfasını
  döndürdü). DS? ile işaretli maddeler hatırlanan bilgidir; **PDF'ten kontrol edilmeli**.
  Kontrol için bölümler: 2.4 (Tablo 2-4, 2-6, 2-7), 8.2.2 (ROM ve boot dizisi),
  8.2.3 (flash, COMT), 8.2.4 (EEPROM), 8.4–8.6 (register'lar), 24 (Tablo 24-27, 24-28).
- **ARM**: ARMv7-M Architecture Reference Manual, bit-banding (B3.5.3).

## Varsayımlar (A-n)
| No | Konu | Modelin seçimi | Kontrol |
|---|---|---|---|
| A-1 | Bellek haritası | flash 0x0–0x3FFFF, ROM 0x01000000, SRAM 0x20000000–0x20007FFF, bit-band 0x22000000 / 0x42000000 | DS? Tablo 2-4 |
| A-2 | Flash okuma bekleme | 0 gecikme (40 MHz üstü prefetch/bekleme durumları yok) | DS? 8.2.3 |
| A-3 | Flash dizisine doğrudan yazma | yok sayılır: bus fault yok, içerik değişmez, `flash_direct_write_ignored` uyarı olayı | **Kartta doğrulandı (2026-12-25)** (ilk sürüm bus fault veriyordu) |
| A-4 | COMT | FMA=0..7: FMPRE0/FMPPE0..FMPRE3/FMPPE3 (çift=PRE, tek=PPE), o anki register değeri; FMA=0x80000000+n: USER_REGn ← FMD; FMA=0x75100000: BOOTCFG ← FMD, NW temizlenir. Kalıcı bitler yalnız 1→0. Yeni KEY bir sonraki resette geçerli | DS? 8.2.3 |
| A-5 | MERASE + koruma | korumalı (FMPPE=0) bloklar atlanır, ARIS kurulur | DS? |
| A-6 | Flash süreleri | sözcük 30 µs, 1 KB silme 12 ms, toplu silme 16 ms, COMT 30 µs; tampon yazma = sözcük süresi × sözcük sayısı (parametre) | DS? Tablo 24-27. Kart ölçümü 2026-12-25: sözcük 66 µs, zaten silinmiş 1 KB blok 69 µs; tek ölçüm, model değiştirilmedi |
| A-7 | EEDBGME anahtarı | 0xE37B (TivaWare `EEPROM_MASS_ERASE_KEY`) | DS? 8.5 |
| A-8 | FMPRE | varsayılan yalnız olay; `enforce_read_protect` ile veri okuması slave hatası | DS? Tablo 8-1 |
| A-9 | EEPROM kesmesi | EEINT.INT=1 iken işlem bitince FCRIS.ERIS kilitlenir, FCMISC ile temizlenir; flash kesmesiyle ortak hat | DS? |
| A-10 | BOOTCFG'ye doğrudan yazma | yok sayılır; yalnız FMD + COMT ile değişir | DS? |
| A-11 | FMPRE/FMPPE yazma | yalnız bit temizler (1 yapılamaz), COMT olmadan reset ile geri gelir | DS? |
| A-12 | ROMSWMAP | 0 okunur | DS? |
| A-13 | Salt okunur register'a yazma | yok sayılır (hata değil) | DS? |
| A-14 | EERDWRINC | ofset 15'ten 0'a sarar, blok artmaz | Ofset sarması **Kartta doğrulandı (2026-12-25)**; bloğun artmadığına bakılmadı |
| A-15 | WORKING iken EEPROM yazma | yazma düşer, EEDONE.WRBUSY kurulur | DS? |
| A-16 | EEPROM parola | EEPASS0..2 her sözcük bir kez, kilit açıkken yazılır; EEUNLOCK'a sırayla yazılınca açılır; 0xFFFFFFFF yeniden kilitler (TivaWare EEPROMBlockLock); blok 0 parolası tümünü kilitler; reddedilen okuma 0 döner; EEPASS okuması 1 = parola var | DS? 8.2.4 |
| A-17 | EEPROM süreleri | sözcük yazma 50 µs, toplu silme 10 ms | DS? Tablo 24-28. Kart ölçümü 2026-12-25: sözcük 131 µs; model değiştirilmedi |
| A-18 | Geçersiz EEBLOCK (≥32) | yok sayılır + olay | DS? |
| A-19 | Tuzak ROM vektörü | SP=0x20008000, reset = ROM boot taslağı (BKPT) | MODEL |
| A-20 | ROM_VERSION | trap modunda 0 | — |
| A-21 | Bit-band 8/16 bit erişim | bölgede aynı genişlikte oku-değiştir-yaz | ARM |
| A-22 | TI COFF tanıma | ilk sözcük 0x00C1/0x00C2 | TI COFF belgesi |
| A-23 | Yeniden programlama | yalnız dokunulan 1 KB bloklar (CCS/UniFlash varsayılanı olarak bilinen) | — |
| A-24 | eeprom_clk_en bağlı değil | saat açık | — |
| A-25 | ROM penceresi | 1 MB eşlenir, görüntü dışı okuma ADDRESS_ERROR | DS? |
| A-26 | SRAM açılış içeriği | 0x00 (gerçekte belirsiz) | — |
| A-27 | ROM boot dizisi | reset: BA=1, ROM kodu BA'yı temizler; BOOTCFG.EN=0 ve pin POL seviyesindeyse ya da 0x00000004 = 0xFFFFFFFF ise ROM boot loader, değilse SP/PC flash'tan. rom_mode=image'da gerçek ROM kodu yapar; trap/none'da model C++ ile karar verir | DS? 8.2.2 |

## ROM API çağrıları (TivaWare `ROM_xxx()`)
ROM'un içeriği TI'ın kodudur, kütüphaneyle dağıtılamaz. Karar:
1. **trap (varsayılan)**: ROM_APITABLE taklidi; her fonksiyon ayrı bir `BKPT #0xF0`
   adresine gider. Firmware ROM_ çağırırsa CPU orada durur ve `rom_api_call` olayı
   tabloyu (ör. `ROM_GPIOTABLE`) ve fonksiyon indeksini söyler. Fonksiyon adı indeksten
   `rom.h` ile bulunur (indeksler cihaz revizyonuna göre değişir).
2. **image**: kullanıcı kendi kartından ROM dökümü alır (ör. OpenOCD
   `dump_image rom.bin 0x01000000 <boyut>`) ve `rom_image` ile verir. ROM_ çağrıları ve
   ROM boot dizisi gerçek kodla çalışır. Bu en doğru yoldur; dökümün kullanımı
   kullanıcının sorumluluğundadır.
3. İleride: seçili ROM fonksiyonlarının C++ taklidi (HLE). Ortak katmana CPU register
   erişimi gerekir (PROPOSALS_memory.md P-3).
Not: TivaWare'in `MAP_` makroları ve `ROM_` kullanmayan kod (driverlib flash'a bağlı)
ROM'a hiç dokunmaz; trap modunda sorunsuz çalışır.

## Bu oturumda gerçek araç zinciriyle doğrulananlar
- `tests/firmware/memtest.c` arm-none-eabi-gcc 13.2 ile derlendi; ELF, objcopy `.bin`,
  `.hex`, `.s19` çıktıları yükleyicide aynı flash içeriğini veriyor; `.data` başlangıç
  değeri yükleme adresinde (0x378) duruyor; giriş 0x319, semboller doğru.
