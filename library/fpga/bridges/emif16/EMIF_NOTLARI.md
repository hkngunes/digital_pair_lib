# EMIF16 köprüsü: kaynaklar ve varsayımlar

## Okunan kaynaklar
- **DL**: TI C2000 driverlib API kılavuzu, f2837xd, EMIF modülü
  (software-dl.ti.com/C2000/docs/C2000_driverlib_api_guide/f2837xd/.../emif.html).
  Doğrulanan: `EMIF_ASYNC_CS2/3/4_OFFSET` = 0x8 / 0xA / 0xC (16 bit kelime ofseti);
  EMIF1'de CS2-CS4, EMIF2'de yalnız CS2; `EMIF_ASYNC_DATA_WIDTH_8/16/32` = 0/1/2 (ASIZE);
  `EMIF_ASYNC_STROBE_MODE` = 0x80000000 (SS); `EMIF_ASYNC_WAIT_POLARITY_HIGH` = 0x10000000 (WP0);
  `EMIF_setAsyncMaximumWaitCycles` 0..255; kesme bayrakları AT, LT, WR.
- **F29H85x SDK emif.h kaynağı**: `EMIF_setAsyncTimingParams` alan adları (TA, R/W SETUP/STROBE/HOLD),
  EW ayrı bit (`EMIF_enableAsyncExtendedWait`). Sayısal bit konumları sayfada yoktu.
- **AEMIF** (Linux `ti-aemif.h`): zaman alanları "döngü sayısı - 1".
- **Okunamadı**: F2837xD TRM (SPRUHM8) EMIF bölümü. Aşağıdaki E maddeleri bu yüzden açık.
  PDF yüklenirse E-1..E-6 ve E-11 kontrol edilmeli.

## Varsayımlar
| No | Konu | Modeldeki değer |
|---|---|---|
| E-1 | ASYNC_CSx_CR bit konumları | TI AEMIF düzeni: ASIZE 1:0, TA 3:2, R_HOLD 6:4, R_STROBE 12:7, R_SETUP 16:13, W_HOLD 19:17, W_STROBE 25:20, W_SETUP 29:26, EW 30, SS 31 (SS ve ASIZE kodları DL ile doğrulandı) |
| E-2 | Diğer register ofsetleri ve tabanlar | RCSR 0x0, ASYNC_WCCR 0x2, INT_RAW 0x20, INT_MSK 0x22, INT_MSK_SET 0x24, INT_MSK_CLR 0x26 (kelime); EMIF1 0x47000, EMIF2 0x47800. Köprü bunları kullanmaz, CPU tarafı EMIF denetleyici modeli için not |
| E-3 | Reset değerleri | ASYNC_CSx_CR 0x3FFFFFFD (bütün süreler en büyük, ASIZE 16 bit, TA 3); ASYNC_WCCR 0x80 |
| E-4 | Uzatılmış bekleme zaman aşımı | EMxWAIT (MAX_EXT_WAIT + 1) x 16 EMxCLK'ten uzun etkin kalırsa erişim biter, AT kurulur; okuma verisi tanımsız (model: float_value), yazma FPGA'ya gitmiş sayılır |
| E-5 | CS pencereleri (C28x kelime adresi) | EMIF1 CS2 0x100000-0x2FFFFF, CS3 0x300000-0x37FFFF, CS4 0x380000-0x3DFFFF; EMIF2 CS2 0x2000-0x2FFF |
| E-6 | 16 bit modda adres pinleri | EMxBA1 = kelime adresi A0, EMxA[n] = A(n+1); EMIF1 21 bit (EM1A[19:0]+BA1), EMIF2 13 bit |
| E-7 | Cevap vermeyen adres | Asenkron EMIF'te hata sinyali yok; okuma 0xFFFF (hat yukarı çekilmiş), CPU hata görmez |
| E-8 | EMxWAIT ile uzama | Strobe, FPGA'nın beklettiği çevrim kadar uzar; WAIT senkronlama gecikmesi ve "strobe bitmeden önce en az n çevrim" koşulu modellenmedi |
| E-9 | 32 bit CPU erişimi | İki 16 bit çevrim, alt yarım alt adreste ve önce (C28x little-endian) |
| E-10 | EMxCLK | Varsayılan 100 MHz (EMIF1CLK, 200 MHz SYSCLK / 2). Gerçek değer CPU modelinin saatinden gelmeli |
| E-11 | Turnaround | Yalnız aynı CS'de okuma ve yazma yön değişiminde TA + 1 çevrim. Gerçek EMIF farklı CS'ler arasında da ekler; köprü yalnız kendi CS'ini görür |
| E-12 | CPU bayt erişimi | C28x bayt yazmasının EMIF'te DQM'li kısmi yazma mı, 16 bit oku-değiştir-yaz mı olduğu CPU modelinin kararı; köprü ikisini de destekler |
