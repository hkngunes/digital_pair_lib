# C28x doğrulama notları

## Kaynaklar
- **SPRU430** (C28x CPU and Instruction Set), **SPRUEO2** (FPU), **SPRUHS1** (TMU): TI PDF'leri bu
  ortamdan indirilemedi (ti.com engelli). Bilgiye, bu belgelerden yazılmış iki Apache-2.0 Ghidra
  SLEIGH modülü üzerinden ulaşıldı: `mwdmwd/ghidra-c28x` ve `outlandnish/ghidra-tms320c28x`
  (test fikstürlerinin bir kısmı TI dis2000 ile üretilmiş). Kod kopyalanmadı; kodlama tabloları
  `src/opcodes.def` ve `src/fpu_opcodes.def` olarak yeniden yazıldı (NOTICE).
- **TI C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`): `driverlib_eabi.lib` (TI'nin
  cl2000 ile derlediği gerçek makine kodu) kod çözücüyü ve anlamları sınamak için kullanıldı.
- `marsemu` (GPLv2 C28x emülatörü) yalnız okundu; kodu kullanılmadı, çalıştırılmadı. Karşılaştırmalı
  test kahini olarak çalıştırmak Hakan'ın onayına bağlı.

## Doğrulananlar
| Ne | Nasıl | Sonuç |
|---|---|---|
| Tamsayı kodlamaları | `tests/vectors/decode_vectors.txt`, 212 vektör (dis2000 kaynaklı fikstürler) | 212/212 |
| Gerçek derleyici çıktısı | driverlib_eabi.lib'deki 265 .text bölümü, 8126 komut | hepsi çözülüyor (tanımsız 0) |
| Gerçek kod anlamı | TI `SysCtl_getClock` (IMPYL, ADDUL, RPT SUBCUL) ve `SCI_setBaud` (FPU32) | doğru sonuç |
| Kesme bağlamı | SPRU430 sırası (T:ST0, ACC, P, AR1:AR0, DP:ST1, DBGSTAT:IER, PC) | test geçiyor |

Kod çözücüde dışarıda bırakılan 23 fikstür satırı yalnız biçim farkıdır (göreli hedef yazımı,
`<<#0` eki, `*,ARP2` yazımı) ya da fikstür yazım hatasıdır (TBIT `4f41`).

## Varsayımlar
| No | Konu | Model |
|---|---|---|
| A-K1 | Çevrim sayıları | Komut başına sabit (çoğu 1, dallanma 4, kesme 8, TMU 2-5). Boru hattı yok |
| A-I1 | INTR INTx | IER bitini de temizler (donanım kesmesi gibi) |
| A-F1 | FPU denormal | Girişte ±0 sayılır, sonuç denormal ise ±0 ve LUF=1 |
| A-F2 | FPU taşma | Sonuç ±sonsuz ve LVF=1; NaN üretimi IEEE gibi |
| A-F3 | EINVF32/EISQRTF32 | Tam sonuç verir (donanım ~8 bit tahmin verir; Newton adımları sonrası fark son bitte olabilir) |
| A-F4 | DIVF32/SQRTF32 hatası | 0'a bölme LVF=1, negatif karekök 0 ve LVF=1 |
| A-F5 | F32TOI16/UI16/I32 | Aralık dışı değerler doyurulur |
| A-R1 | RPTB ve kesmeler | Kesme girişinde RPTB durumu saklanır, IRET geri yükler (RB.RAS/RA davranışının modeli) |
| A-M1 | MACF32 R7H,R3H,mem,*XAR7++ RPT altında | R3H/R2H ile R7H/R6H çiftleri sırayla kullanılır |
