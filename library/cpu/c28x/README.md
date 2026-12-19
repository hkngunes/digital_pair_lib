# C28x CPU modeli (TMS320C28x + FPU32 + TMU0)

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
- **Kesmeler:** INT1..14, DLOGINT, RTOSINT, NMI, TRAP/INTR, tanımsız komutta ITRAP; otomatik bağlam
  saklama/IRET SPRU430'daki sırayla.
- **Disassembler:** `tools/c28x_dis` (TI dis2000 biçimine yakın).
- **SystemC:** `dt::cpu::c28x::C28x` (TLM bayt adresi = kelime adresi x 2).

Doğrulama: 212 referans kodlama birebir; C2000Ware `driverlib_eabi.lib` içindeki TI derlemesi 8126
komutun hepsi çözülüyor; TI'nin derlenmiş `SysCtl_getClock` ve FPU kullanan `SCI_setBaud` kodu doğru
sonuç veriyor (`soc/f28379d/tests`). Ayrıntı: `DOGRULAMA_NOTLARI.md`.

## Derleme ve test

```
cmake -S library/cpu/c28x -B build/c28x && cmake --build build/c28x -j && (cd build/c28x && ctest)
build/c28x/c28x_dis program.bin 0x080000
```

## Sırada ne var

- Çevrim sayıları şimdilik basit (komut başına sabit); boru hattı ve bekleme durumları yok.
- VCU-II, CLA, AMODE=1 (C2xLP) adresleme, OBJMODE=0 ve QUADF32 yok (çalışırsa `cpu_unsupported` olayı).
- cl2000 burada kurulamadı: TI'nin sunucuları bu ortamdan erişilemiyor. Komut kodlamaları TI
  belgelerinden türetilmiş açık kaynak tablolarla ve TI'nin derlenmiş kütüphanesiyle doğrulandı.
