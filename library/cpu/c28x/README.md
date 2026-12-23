# C28x CPU modeli (TMS320C28x + FPU32 + FPU64 + TMU0)

TI C2000 ailesinin C28x çekirdeği için komut seviyesi simülatör. Tam TMS320F28379D (bellek
haritası, boot, flash klasörü, çevre birimleri) `library/soc/f28379d` içinde; bu klasör yalnız
çekirdektir.

## Ne çalışıyor

- **Tamsayı komut seti (nesne modu, AMODE=0):** TI derleyicisinin ürettiği her şey; RPT, MAC/DMAC/
  QMACL/IMACL, 64 bit kaydırmalar, SUBCU/SUBCUL bölme, OVC/OVM, PM çarpım kaydırması, dairesel ve
  bit-ters adresleme, bayt erişimleri.
- **FPU32 + TMU0:** MPYF32/ADDF32/SUBF32/MACF32 (paralel MOV32 biçimleri dahil), dönüşümler, CMPF32/
  MIN/MAX, MOVST0, SAVE/RESTORE/SETFLG, RPTB, PUSH/POP RB, DIVF32, SQRTF32, SINPUF32/COSPUF32/ATANPUF32,
  MPY2PIF32/DIV2PIF32. STF.RND32 yuvarlama kipine uyulur.
- **FPU64 (çift hassasiyet, `Config::fpu64`, F2838x):** R0-R7 64 bit (RnH:RnL); MPYF64/ADDF64/
  SUBF64 (paralel MOV32 RaH/RaL ve MPYF64 ∥ ADDF64/SUBF64 biçimleri dahil), MACF64 ∥ MOV32,
  #16F biçimleri, CMPF64/MAXF64/MINF64 (∥ MOV64), ABSF64, NEGF64 ve MOV64 (koşullu), EINVF64,
  EISQRTF64, FRACF64, F64<->F32, F64<->I32/UI32/I64/UI64, MOV32/MOVDD32 RaL, MOVIX/MOVXI RaL,
  F32DTOF64. STF.RND64 yuvarlama kipine uyulur. Kapalıyken (F28379D) bu kodlar tanımsızdır.
- **Kesmeler:** INT1..14, DLOGINT, RTOSINT, NMI, TRAP/INTR, tanımsız komutta ITRAP; otomatik bağlam
  saklama/IRET SPRU430'daki sırayla.
- **Disassembler:** `tools/c28x_dis` (TI dis2000 biçimine yakın; `--fpu64` ile FPU64 de çözülür).
- **Debug:** `Core::debug_halt / continue / step / step_range / set_breakpoint` (Cortex-M4F çekirdeğindekiyle
  aynı arayüz): komut sınırında durma, `n` komut adım, adres aralığı adımı (`over` = LCR/LC/FFC/TRAP/INTR
  çağrılarının üstünden), 16 kesme noktası. Kesmeler varsayılan olarak adımın içinde biter; RPT ve
  tekrarladığı komut tek adımdır; ESTOP0/1 yazılım kesme noktasıdır; durma ve kesme noktaları resetten
  sonra da sürer. Kullanılmıyorken normal döngüye bir şey eklenmez. F28379D ve F28388D modelleri
  (`c2000::DeviceBase::run_for`) bunu kendiliğinden kullanır.
- **SystemC:** `dt::cpu::c28x::C28x` (TLM bayt adresi = kelime adresi x 2).

Doğrulama: 212 referans kodlama birebir; TI SPRUHS1C'nin FPU32/FPU64 komut sayfalarındaki 125
kodlama birebir; FPU64 sonuçları 1284 tam rasyonel IEEE 754 vektörüyle birebir; C2000Ware
`driverlib_eabi.lib` içindeki TI derlemesi 8126 komutun ve f2838x `driverlib.lib` (fpu64) 13733 komutun
hepsi çözülüyor; TI'nin derlenmiş `SysCtl_getClock` ve FPU kullanan `SCI_setBaud` kodu doğru
sonuç veriyor (`soc/f28379d/tests`). Ayrıntı: `DOGRULAMA_NOTLARI.md`.

## Derleme ve test

```
cmake -S library/cpu/c28x -B build/c28x && cmake --build build/c28x -j && (cd build/c28x && ctest)
build/c28x/c28x_dis program.bin 0x080000
build/c28x/c28x_dis --fpu64 program.bin 0x080000      # F2838x (double precision) kodu
python3 library/cpu/c28x/tools/scan_ti_lib.py build/c28x/c28x_dis driverlib.lib --fpu64   # bir .lib'i tara
```

Test girdilerini yeniden üretmek: `python3 tests/gen_core_progs.py`, `python3 tests/gen_fpu64_progs.py`,
`python3 tests/gen_fpu64_golden.py`, `python3 tests/gen_spruhs1c_vectors.py s.txt > tests/vectors/spruhs1c_fpu.txt`
(`s.txt` = `pdftotext -layout spruhs1c.pdf`).

## Sırada ne var

- Çevrim sayıları şimdilik basit (komut başına sabit); boru hattı ve bekleme durumları yok.
- VCU-II/VCRC, FINTDIV, CLA, AMODE=1 (C2xLP) adresleme, OBJMODE=0 ve QUADF32 yok (çalışırsa `cpu_unsupported` olayı).
- cl2000 burada kurulamadı: TI'nin sunucuları bu ortamdan erişilemiyor. Komut kodlamaları TI
  belgelerinden türetilmiş açık kaynak tablolarla ve TI'nin derlenmiş kütüphanesiyle doğrulandı.
