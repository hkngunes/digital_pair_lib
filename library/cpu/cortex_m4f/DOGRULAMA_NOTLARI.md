# Cortex-M4F modeli: doğrulama notları ve varsayımlar

## Kaynaklar
- **[ARM]** ARMv7-M Architecture Reference Manual, DDI 0403E (komut anlamları, istisna modeli, SCS register haritası).
- **[TRM]** Cortex-M4 Technical Reference Manual r0p1, DDI 0439B (ID register değerleri, çevrim sayıları, MVFR).
- **[DS]** TI TM4C123GH6PM veri sayfası SPMS376E. Bu oturumdan PDF indirilemedi (ti.com ağ ayarlarında kapalı);
  yalnızca TI'ın çevrimiçi içindekiler metni okundu: NVIC öncelik register'ları PRI0..PRI34 ve "Interrupt 136-138 Priority (PRI34)" → 139 kesme girişi.
- **[TW]** TI TivaWare/MSP432E4 `hw_nvic.h` (TI'ın sitesinden okundu): `NVIC_VTABLE_OFFSET_M 0xFFFFFC00`,
  `NVIC_PRI0_INT0_M 0x000000E0` (3 öncelik biti), `NVIC_ST_CTRL_CLK_SRC 0x4`, `NVIC_CPUID_PARTNO_CM4 0xC240`.
- **Referans emülatör:** QEMU 8.2 `mps2-an386` (Cortex-M4F). Yalnızca test kâhini olarak kullanıldı, koda bağlı değil (GPL).

## Neden kendi ISS'imiz
Unicorn (QEMU tabanlı) değerlendirildi ve seçilmedi: lisansı GPL-2.0 (kütüphane Apache-2.0) ve M profili istisna
modelini (NVIC, EXC_RETURN, yığınlama, tembel FP) sağlamıyor. Bunların hepsi zaten bizim yazmamız gereken kısımdı.
Çekirdek bu nedenle sıfırdan C++17 ile yazıldı (~3.500 satır).

## Ne doğrulandı
| Alan | Yöntem | Sonuç |
|---|---|---|
| Tamsayı, DSP, doygunluk, paralel toplama, çarpma/bölme, bit alanları, IT blokları, yükle/sakla | QEMU'ya karşı rastgele blok (tests/difftest) | 2.500+ blok bit bit aynı |
| FPU: aritmetik, kaynaşık çarpma-toplama, karşılaştırma, dönüşümler (int, sabit nokta, half), 4 yuvarlama kipi, FZ, DN, AHP, bayraklar | aynı | aynı |
| SVC, NVIC öncelik/iç içe geçme, PRIGROUP alt öncelik, PRIMASK/BASEPRI, PendSV, NMI, SysTick, ICSR/IABR/ICPR, VTOR | tests/programs/exc_test*.c QEMU ile | aynı çıktı |
| UsageFault (UDF, DIV0, hizasız), HardFault FORCED, ayrıcalıksız PPB erişimi BusFault, MPU MemManage + MMFAR, PSP/CONTROL, tembel FP yığınlama, EXC_RETURN 0xFFFFFFE9, LDREX/STREX, bit-band | aynı | aynı |
| newlib ile derlenmiş C (printf float, libm, malloc, qsort, 64 bit) | QEMU ile | aynı çıktı |
| Seviye kesme yeniden pending, ICPR, WFI uyanma, SysTick referans saati, kilitlenme, BKPT→HardFault, XN'den komut çekme, NOCP, SYSRESETREQ | C++ birim testleri | geçiyor |
| F28388D CM ayarı (FPU yok, 64 kesme): tamsayı/DSP komutları (`difftest.py --cm`, `m4f_run --no-fpu --num-irq 64`) | QEMU'ya karşı rastgele blok | 500/500 aynı (2026-12-21) |
| SystemC: TLM üzerinden (DMI açık/kapalı), IRQ zamanı ≤ 1 quantum, clk_hz değişimiyle SysTick | test_sc | geçiyor |

## Varsayımlar ve doğrulanmamış noktalar
- **A-1** CLKSOURCE=0 iken SysTick saati PIOSC/4 = 4 MHz. TM4C123 kartında STCALIB = 40000 okundu (2026-12-25); 4 MHz'te tam 10 ms, yani değerle tutarlı, ama saat doğrudan ölçülmedi. TivaWare belgelerinde böyle; veri sayfası metni okunamadı. `systick_ref_hz` ile değiştirilebilir.
- **A-2** STCALIB çipe göre değişir (`systick_calib`, varsayılan 0). TM4C123'te 0x00009C40: **Kartta doğrulandı (2026-12-25)**, değer `boards/ek_tm4c123gxl.yaml` içinde.
- **A-3** Reset saati 16 MHz PIOSC; asıl değer sistem kontrol (sysctl) bileşeninden `clk_hz` ile gelir.
- **A-4** Store bus hataları kesin (precise) modellenir; gerçek M4 yazma tamponu nedeniyle IMPRECISERR verebilir.
- **A-5** Çevrim sayıları TRM tablosundan yaklaşık (çoğu 1, yükleme +1, alınan dal +2, bölme 2..12, VDIV/VSQRT 14, istisna girişi 12 / dönüşü 10). Flash bekleme durumları bellek bileşeninin TLM gecikmesiyle eklenir.
- **A-6** Geçersiz EXC_RETURN (INVPC): yeni çerçeve itilerek UsageFault alınır; ARM sözde kodu bazı durumlarda itmeden alır. Yalnız hatalı yazılımda görülür.
- **A-7** Tembel FP kaydında hata (MLSPERR/LSPERR) basitleştirilmiş: LSPERR + BusFault pending.
- **A-8** VFMA/VFMS ailesinde underflow (UFC) için ana bilgisayarın yuvarlama sonrası küçüklük algısı kullanılır; diğer işlemler ARM'ın yuvarlama öncesi kuralıyla. Çok nadir bir köşe durumunda UFC farklı olabilir.
- **A-9** Sabit noktadan float'a VCVT her zaman en yakına yuvarlar (QEMU ile aynı, ARM VCVT (fixed) tanımıyla uyumlu).
- **A-10** Hata ayıklama birimleri (FPB, ITM, TPIU, DWT'nin CYCCNT dışı) okumada 0, yazmada yok sayılır. GDB bağlantısı yok.
- **A-11** VTOR hizası tablo boyutundan türetilir (155 vektör → 1024 bayt), TivaWare maskesi 0xFFFFFC00 ile aynı.
- **A-12** Özel erişim monitörü yalnız yerel; adres karşılaştırılmaz (Cortex-M4 yerel monitörü gibi).
- **A-13** WFE/SEV: tek çekirdek olay register'ı; SEVONPEND her yeni pending'de uyandırır.
- **A-14** Geç varış (late arrival) ve kuyruk zincirleme işlevsel sırayla doğru, zamanlamaları ayrıca modellenmedi.
- **A-15** SysTick gibi çekirdek içi zamanlayıcılar quantum içinde çekirdek saatini kullanır; dış kesmeler en çok bir quantum geç görülür.

## Bilinen kapsam dışı
Çift hassasiyetli FP veri işleme (FPv4-SP'de yok → UNDEFINED, gerçek çiple aynı), ETM/iz, güç modları (uyku derinliği sysctl bileşeninin işi), çok çekirdek.
