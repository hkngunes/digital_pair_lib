# C28x doğrulama notları

## Kaynaklar
- **SPRU430** (C28x CPU and Instruction Set), **SPRUEO2** (FPU), **SPRUHS1** (TMU): TI PDF'leri bu
  ortamdan indirilemedi (ti.com engelli). Bilgiye, bu belgelerden yazılmış iki Apache-2.0 Ghidra
  SLEIGH modülü üzerinden ulaşıldı: `mwdmwd/ghidra-c28x` ve `outlandnish/ghidra-tms320c28x`
  (test fikstürlerinin bir kısmı TI dis2000 ile üretilmiş). Kod kopyalanmadı; kodlama tabloları
  `src/opcodes.def` ve `src/fpu_opcodes.def` olarak yeniden yazıldı (NOTICE).
- **TI C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`): `driverlib_eabi.lib` (TI'nin
  cl2000 ile derlediği gerçek makine kodu) kod çözücüyü ve anlamları sınamak için kullanıldı.
- **SPRUHS1C** (TMS320C28x Extended Instruction Sets TRM, Kasım 2019): Hakan'ın verdiği PDF. FPU64
  kodlamaları ve anlamları 2. bölümden (s.143-337). Belge depoda yok (TI telifli); yalnız opcode bitleri
  ve sözdizimi test vektörüne çevrildi (`tests/gen_spruhs1c_vectors.py`).
- **TI fpu64 kütüphaneleri** (C2000Ware `c28x_fpu64_dsp_library.lib`, `rts2800_fpu64_fast_supplement.lib`):
  lisansları (TI TSPA) derlenmiş kodun çözülmesini (disassembly) yasaklıyor; bu yüzden **çözülmedi**.
  Kaynak .asm dosyaları yalnız hangi komutların kullanıldığını görmek için okundu, depoya alınmadı.
  BSD lisanslı f2838x `driverlib.lib` (fpu64 ile derlenmiş, 399 bölüm, 13733 komut) çözüldü: hepsi
  tanınıyor, ama içinde FPU64 komutu yok (double kullanmıyor).
- `marsemu` (GPLv2 C28x emülatörü) yalnız okundu; kodu kullanılmadı, çalıştırılmadı. Karşılaştırmalı
  test kahini olarak çalıştırmak Hakan'ın onayına bağlı.

## Doğrulananlar
| Ne | Nasıl | Sonuç |
|---|---|---|
| Tamsayı kodlamaları | `tests/vectors/decode_vectors.txt`, 212 vektör (dis2000 kaynaklı fikstürler) | 212/212 |
| Gerçek derleyici çıktısı | driverlib_eabi.lib'deki 265 .text bölümü, 8126 komut | hepsi çözülüyor (tanımsız 0) |
| Gerçek kod anlamı | TI `SysCtl_getClock` (IMPYL, ADDUL, RPT SUBCUL) ve `SCI_setBaud` (FPU32) | doğru sonuç |
| Kesme bağlamı | SPRU430 sırası (T:ST0, ACC, P, AR1:AR0, DP:ST1, DBGSTAT:IER, PC) | test geçiyor |
| FPU32 + FPU64 kodlamaları | SPRUHS1C 2. bölümün her komut sayfasındaki LSW/MSW satırı PDF metninden okunup çözücüye verildi (`tests/vectors/spruhs1c_fpu.txt`, 125 vektör, 61'i FPU64); FPU64 satırları fpu64 kapalıyken tanımsız | 125/125 |
| FPU64 aritmetik ve dönüşümler | Python `Fraction` ile tam rasyonel IEEE 754 referansı, en yakına ve sıfıra yuvarlama (`tests/vectors/fpu64_golden.txt`, 1284 vektör: MPY/ADD/SUB, #16F biçimleri, EINVF64, tamsayı<->double, double<->single, FRACF64, ABS/NEG, CMP/MAX/MIN) | 1284/1284 |
| FPU64 programları | MACF64 ∥ MOV32 nokta çarpımı, EINVF64 + Newton-Raphson bölme (RPTB), MOVDD32 gecikme hattı, koşullu MOV64/NEGF64, MAXF64 ∥ MOV64; ev sahibinin aynı sırayla yaptığı double işlemleriyle bit bit | test geçiyor |

### Düzeltilen FPU32 hatası
`F32TOI16R` ve `F32TOUI16R` tabloda MSW `0000 0010 00bb baaa` idi; SPRUHS1C ve iki SLEIGH modülü
`1000 0000 00bb baaa` diyor. Düzeltildi. Eski kodlama hiçbir TI kütüphanesinde çıkmadığı için
F28379D testleri etkilenmedi; yalnız `tests/core_progs.inc` yeniden üretildi.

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

### FPU64 (Config::fpu64, F2838x)
| No | Konu | Model |
|---|---|---|
| A-F6 | Belgede çakışan/eksik kodlama | SPRUHS1C `F64TOI64`'ü `F64TOI32` ile aynı MSW ile basmış (`0000 ...`); diğer bütün 64 bit tamsayı biçimleri MSW bit 15 = 1 olduğundan `F64TOI64` = `E684 / 8xxx` alındı. `UI32TOF64 Ra,RbH` belgede yok; aynı düzenle `E687 / 0xxx` alındı (`I32TOF64 Ra,RbH` = `E685 / 0xxx`) |
| A-F7 | `ZERO Ra` (64 bit) | TI'nin fpu64 asm kaynaklarında geçiyor (`ZERO R3`), belgede yalnız `ZERO RaH` var. `E598+a` (bit 3 = 1) olarak eklendi, iki yarıyı da sıfırlar. Doğrulanamadı: TI derleyicisi bunu `ZERO RaH` olarak da kodluyor olabilir; o durumda da sonuç doğru (üs 0 olan double sıfır sayılır, A-F1) |
| A-F8 | Yuvarlama, denormal, taşma | FPU32 modeliyle aynı (A-F1/A-F2): MPY/ADD/SUB/MAC/EINV/EISQRT ve I64/UI64TOF64 için STF.RND64 (bit 10) 1 ise en yakına, 0 ise sıfıra; F64TOF32 STF.RND32'ye uyar. Sıfıra yuvarlamada taşma en büyük sonlu değeri verir, LVF kurulmaz. F64TOF32 denormal sonucu ±0 yapar, bayrak değiştirmez. EINVF64/EISQRTF64 tam (doğru yuvarlanmış) değer verir; donanım tahmin verir, TI'nin Newton adımlarından sonra fark son bitte olabilir |
| A-F9 | `MOV32 RaL,mem32` / `MOVDD32 RaL` bayrakları | Belgedeki satırlar harfiyen: ZF/NF 64 bit değerin işareti ve 11 bit üssünden; ZI yalnız RaL ≠ 0 ise temizlenir, NI değişmez |
| A-F10 | `MOVDD32` | Belgede RaL sayfasının açıklaması "RaH = [mem32]" diyor (yazım hatası; TI'nin FIR/IIR kodu RaL'ye yüklüyor). Model: RaL (ya da RaH) = [mem32], [mem32+4] = [mem32] (double gecikme hattı). `F32DTOF64`: [mem32+2] = [mem32] |
| A-F11 | SAVE/RESTORE, ZEROA | Belge yalnız R0H-R7H ve STF'yi gölgeler/sıfırlar diyor; RnL'ye dokunulmaz |
| A-F12 | Boru hattı | 2p/3p gecikmeleri modellenmedi: sonuç hemen yazılır, komut 1 çevrim (A-K1) |
| A-F13 | Kapsam dışı | FINTDIV (SPRUHS1C 6. bölüm; `SWAPF Ra,Rb` 64 bit biçimi yalnız orada kullanılıyor) ve VCU-II/VCRC eklenmedi. C2000Ware f2838x projeleri `--float_support=fpu64 --tmu_support=tmu0` ile derleniyor, `--idiv_support` ve `--vcu_support` yok; TMU tip 1 komutları (LOG2F32, IEXP2F32) bu yüzden gerekmiyor |
