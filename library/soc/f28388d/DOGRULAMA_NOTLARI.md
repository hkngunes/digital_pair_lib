# F28388D birim modelleri: kaynaklar ve varsayımlar

## Okunan kaynaklar
- **C2KW**: TI C2000Ware (main dalı), `driverlib/f2838x/driverlib`: `can.c/can.h`, `mcan.c/mcan.h`,
  `emif.h`, `inc/hw_can.h`, `inc/hw_mcanss.h`, `inc/hw_emif.h`, `inc/hw_memmap.h`, `inc/hw_ints.h`,
  `inc/hw_types.h`, `inc/hw_memcfg.h`, `inc/hw_sysctl.h`; `device_support/f2838x` bağlayıcı dosyaları
  (`*_far.cmd`); örnekler `driverlib/f2838x/examples/c28x/can` (ex1, ex2, ex5, ex7, ex8),
  `.../mcan` (ex1, ex4, ex5, ex8, ex9), `.../emif` (ex1, ex3).
  Register ofsetleri, bit alanları, taban adresleri, kesme numaraları ve CS pencereleri buradan.
- **Bosch**: D_CAN ve M_CAN kullanıcı kılavuzlarındaki genel davranış (driverlib yorumlarında
  alıntılanan kısımlar). Kılavuzların kendisi ve F2838x TRM (SPRUII0) okunamadı; aşağıdaki
  maddeler bu yüzden açık. TRM gelirse önce bunlar kontrol edilmeli.
- Doğrulanan: EMIF16 köprüsünün E-1 (ASYNC_CSx_CR bit düzeni) ve E-2 (INT_RAW 0x20 vb. ofsetler)
  varsayımları f2838x `hw_emif.h` ile örtüşüyor.

## Ortak (BP)
| No | Konu | Modeldeki değer |
|---|---|---|
| BP-1 | C28x'ten DCAN/MCAN erişimi | CPU kelime ofseti = birim bayt ofseti; `HWREG_BP` 32 bit, `HWREGH` 16 bit, `HWREGB` 8 bit (C2KW hw_types.h) |
| BP-2 | DeviceBase'in 16 bit yolu | 32 bit erişim iki 16 bit erişime bölünür; okuma ile temizlenen register'lar ve 32 bit tetikleyiciler için cihaz `read32/write32/read8/write8` kullanmalı |

## DCAN (DC)
| No | Konu | Modeldeki değer |
|---|---|---|
| DC-1 | Reset değerleri | CTL 0x1401 (Init, kesmeler kapalı); test kipinden çıkınca TEST register'ı sıfırlanır |
| DC-2 | ES okuması | TXOK, RXOK, PER temizlenir, LEC 7 olur, durum kesmesi düşer |
| DC-3 | RAM_INIT | Başlatma anında biter; okuma DONE ile KEY2/KEY0 (0x5) döner, driverlib bunu bekler |
| DC-4 | IF1/IF2 aktarımı | Anında biter, BUSY hiç kurulmaz |
| DC-5 | Yazılım reseti (SWR) | Register'lar resete döner, mesaj RAM içeriği kalır |
| DC-6 | GLB_INT_FLG | 0'dan 1'e geçiş bir PIE isteği; CLR sonrası hat hâlâ etkinse bayrak yeniden kurulur |
| DC-7 | Dış geri döngü (EXL) | ACK hatası yok sayılır, düğüm kendi çerçevesini alır |
| DC-8 | Özet register'ları (TXRQ_X, NDAT_X, IPEN_X, MVAL_X) | Her bit 8 nesneyi özetler |
| DC-9 | Parite (PERR) | Parite hatası modellenmedi, 0 okunur |
| DC-10 | IF3 otomatik güncelleme | IF3UPD bayrağı, DATB'nin tamamı okununca temizlenir |
| DC-11 | Otomatik bus-on (ABO) | ABOTR saat çevrimi sonra hat yeniden açılır |

## MCAN (MC)
| No | Konu | Modeldeki değer |
|---|---|---|
| MC-1 | Reset değerleri | C2KW hw_mcanss.h ve driverlib'in beklediği değerler (CCCR Init, NBTP, DBTP, TSCC ...) |
| MC-2 | Mesaj RAM | 0x4400 bayt, resette sıfırlanır (MCANSS bellek başlatma) |
| MC-3 | MCANSS_STAT | Bellek başlatma hemen bitmiş, FD etkin bitleri okunur |
| MC-4 | PSR ve ECR okuması | PSR baytı okununca LEC/DLEC 7 olur, RESI/RBRS/RFDF/PXE temizlenir; ECR'nin 2. baytı okununca CEL temizlenir (driverlib alan alan okuduğundan CEL'i 0 görür) |
| MC-5 | Saat durdurma (CSR) | Anında kabul: INIT ve CSA kurulur |
| MC-6 | EOI | 1 yazmak MCAN hattı 0, 2 yazmak hat 1 için yeni darbeye izin verir; EOI gelmeden ikinci darbe yok |
| MC-7 | Zaman damgası ve zaman aşımı | TSS=1 iç sayaç (TCP ile), TSS=0 sıfırda kalır; zaman aşımı sayacı modellenmedi |
| MC-8 | Tx kuyruğu, dolgu | Kuyruk kipinde FFL/FGI 0 okunur; DLC'den kısa veri 0xCC ile doldurulur |
| MC-9 | ECC birleştirici | Register'lar yalnız saklanır, ECC hatası üretilmez |
| MC-10 | SFEC = 4 | Yalnız öncelik işareti (HPM), çerçeve saklanmaz |

## EMIF (EM)
| No | Konu | Modeldeki değer |
|---|---|---|
| EM-1 | Reset değerleri | ASYNC_CSx_CR 0x3FFFFFFD, WCCR 0x80 (köprünün E-3'üyle aynı); SDRAM_CR'nin BIT_11_9_LOCK biti 0 okunur |
| EM-2 | CS pencereleri (kelime adresi) | EMIF1 CS0 0x80000000, CS2 0x100000-0x2FFFFF, CS3 0x300000, CS4 0x380000; EMIF2 CS0 0x90000000, CS2 0x2000. 0x200000 penceresinin CS0'a gitmesi seçenekle (`cs0_window_at_0x200000`) |
| EM-3 | SDRAM | SDRAM_CR'nin üst yarısı yazılınca başlatma dizisi; açık satır zamanlaması, TOTAL_SDRAM_AR/ACTR sayaçları; öz yenilemeden çıkış SDRAM_EXT_TMNG alt alanı + 1 çevrim |
| EM-4 | EMIFxCONFIG | EALLOW korumalı; COMMIT ACCPROT0 ve MSEL'i dondurur, LOCK COMMIT'i dondurur; MSEL anahtarla (0x93A5CE70) 32 bit yazılır |
| EM-5 | Erişim koruması ihlali | Okuma 0 döner, yazma yapılmaz, olay verilir; cihaz yoksa veri yolu 0xFFFF |
| EM-6 | Kesme | C2000Ware'de EMIF için PIE hattı yok; `on_irq` yalnız INT_MSK durumunu bildirir |
| EM-7 | INT_MSK | Yazılan 1'ler maskeli ham bayrakları temizler |
| EM-8 | EMIF1'i tutmayan CPU | EMIF1MSEL başka CPU'dayken okuma serbest, yazma etkisiz (`emif_access_violation` olayı, `INT_RAW` değişmez). Kaynak: TI E2E 499299 (F28377D için); F28388D TRM'sinde doğrulanmadı |

## CAN hattı eki (K9)
TM4C123 CAN klasöründeki `dt::can` hattına CAN FD çerçevesi eklendi (fdf, brs, esi, 64 bayt veri,
iki hızlı süre). Klasik çerçeve hesapları değişmedi; TM4C testleri (17) geçiyor.
