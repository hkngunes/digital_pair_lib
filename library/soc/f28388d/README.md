# TMS320F28388D çevre birimi modelleri

F28388D çipinin modelleri: çekirdek alt sistemleri (CPU1, CPU2, CM, ara adım birleşimleri ve üçü birlikte `device/`) ve birim modelleri. Kontrol birimleri (ePWM, ADC, eQEP, CMPSS; plan adımı M6) ve I2C/SPI (M8) F28379D ile ortak katmandadır (`library/soc/c2000_common`). Her klasör kendi başına
derlenir ve test edilir. Kart simülatörüne `device/` bağlıdır (`ti_f28388d`). Ortak C2000 katmanı `library/soc/c2000_common` kullanılır.

| Klasör | Birim | Durum |
|---|---|---|
| `cpu1/` | CPU1 alt sistemi (plan adımı M1): bellek haritası, PLL + DCC, boot, PIE, timer, SCI, WD, GPIO; ayrı çalıştırıcı `f28388d_cpu1_run` | 306 kontrol geçiyor; EMIF1/EMIF2 denetleyicileri bağlı; DCAN/MCAN çerçeveleri orada şimdilik yazılanı saklar (kendi README'si) |
| `cpu2/` | CPU2 alt sistemi (M3): kendi RAM'leri ve flash'ı, PIE, timer, WD, boot ROM modeli | `c28x_dual` testleriyle |
| `shared/` | Çekirdeklerin ortak donanımı: GS RAM ve sahipliği, CPU1<->CPU2 mesaj RAM'leri ve IPC (M3), CPU1<->CM mesaj RAM'leri ve IPC (M4) | `c28x_dual` ve `cpu1_cm` testleriyle |
| `c28x_dual/` | CPU1 + CPU2 tek zaman çizgisinde (M3), çalıştırıcı `f28388d_dual_run` | 373 kontrol geçiyor; TI'nin IPC koduyla ipc_ex1_basic akışı |
| `cm/` | CM alt sistemi (M4): Cortex-M4 (FPU'suz, 80 vektör), harita, boot ROM modeli, UART0, CM'in IPC görünümü | 116 kontrol geçiyor |
| `cpu1_cm/` | CPU1 + CM tek zaman çizgisinde (M4), çalıştırıcı `f28388d_cm_run` | 352 kontrol geçiyor; TI'nin IPC koduyla (iki tarafta) c28x_cm ipc_ex1_basic akışı, UART0 |
| `device/` | Üç çekirdek birlikte (M5, ilk teslim): CPU1 + CPU2 + CM tek zaman çizgisinde, iki IPC kanalı aynı anda, SCI sahipliği (CPUSEL5), GPIO çekirdek seçimi (GPxCSEL), FPGA kesmesi (XINT1-5), çekirdek başına debug durdurma; çalıştırıcı `f28388d_run`, SystemC sarmalayıcı `F28388D`, manifest `ti_f28388d` | 355 kontrol + SystemC testi geçiyor; üç çekirdek seri hatlarından rapor verir, IPC zaman aşımı. M6: kontrol birimleri (ePWM1-16, ADCA-D, eQEP1-3, CMPSS1-8, X-BAR'lar; `c2000_common`), CPUSEL0/2/11/12 ile CPU2'ye verme, SystemC'de GPIO/analog bacaklar: `test_m6` 30 kontrol, `test_sc_m6` 15 kontrol (motor + enkoder parçası). M8: I2CA-B ve SPIA-D (CPUSEL7/CPUSEL6), SystemC `i2c[0..1]` ve `spi[0..3]` portları; kart testi `i2c_spi` (TMP100 + MT25QL256, `tests/fw_m8.py`) 12 kontrol. EMIF1: DSP-FPGA veri yolu, SystemC `emif1`/`emif2` portları, `test_emif_bus` 60 kontrol, kart testleri `emif_bus`, `emif_wait`, `emif_timeout`, `fpga_erased` 29 kontrol. FPGA kesmesi (GPIO -> giriş X-BAR -> XINT1-5 -> CPU1 ve CPU2): `test_irq` 82 kontrol, kart testleri `fpga_irq`, `fpga_irq_unwired` 60 kontrol |
| `common/` | Bayt çevre birimi arabirimi (`BytePeripheral`, `BytePeripheralFrame`) ve driverlib test ara katmanı | Birim modellerinin ortak parçası |
| `dcan/` | CAN-A, CAN-B (Bosch D_CAN, klasik CAN) | 14 birim testi + 8 TI driverlib senaryosu geçiyor |
| `mcan/` | MCAN-A (Bosch M_CAN + TI MCANSS, CAN FD) | 16 birim testi + 5 TI driverlib senaryosu geçiyor |
| `emif/` | EMIF1, EMIF2 (asenkron CS2-CS4, SDRAM CS0, EMIFxCONFIG); `cpu1/` ve `cpu2/` içinde kullanılıyor | 9 birim testi + 4 TI driverlib senaryosu geçiyor |

EMIF1, kart dosyasında FPGA'ya bağlı (`boards/f28388d_kart.yaml`, K-18..K-21). CAN hattı plan gereği
kartta kullanılmıyor; DCAN ve MCAN modelleri ileride gerekirse hazır dursun diye eklendi.

## Derleme ve test

```
cmake -S library/soc/f28388d/dcan -B build/dcan && cmake --build build/dcan -j && ctest --test-dir build/dcan
cmake -S library/soc/f28388d/mcan -B build/mcan && cmake --build build/mcan -j && ctest --test-dir build/mcan
cmake -S library/soc/f28388d/emif -B build/emif && cmake --build build/emif -j && ctest --test-dir build/emif
```

TI driverlib uyum testleri için C2000Ware'in yolu verilir (yoksa bu testler atlanır):
`-DDT_C2000WARE_DIR=<C2000Ware>` (içinde `driverlib/f2838x/driverlib` olmalı). driverlib'in
`can.c`, `mcan.c` ve `emif.h` kaynakları değiştirilmeden C++ olarak derlenir; `common/tests/c2kw_shim`
içindeki ara başlıklar `HWREG*` / `HW_RD_REG32` erişimlerini modele yönlendirir. driverlib'in kendi
`ASSERT` denetimleri de açıktır (`DEBUG`) ve sayılır; hepsi 0 olmalı.

## Çip modeline bağlarken (entegrasyon notları)

1. **Bayt çevre birimleri (BP-1, BP-2)**: DCAN ve MCAN C28x'ten "byte peripheral" olarak görünür:
   CPU kelime ofseti birimin bayt ofsetine eşittir. driverlib 32 bit erişimde `HWREG_BP`, 8 bit
   erişimde `HWREGB` kullanır. `c2000::DeviceBase` çevre birimlerine yalnız 16 bit kelime erişimi
   verdiği için `BytePeripheralFrame` iki yol sunar: 16 bit yol (`read/write`, 32 bit erişim
   alt/üst yarıya bölünür) bugün çalışır; tam register ve bayt erişimi için cihaz `read32/write32/
   read8/write8` çağırmalıdır (okuma-temizleme register'ları ve tetikleyen yazmalar bunu ister).
2. **Kesmeler**: CAN-A 9.5/9.6, CAN-B 9.7/9.8, MCAN-A 9.9/9.10 (`kInstances`, `mcan_regs.hpp`).
   EMIF'in PIE hattı yok (EM-6).
3. **CAN hattı**: DCAN ve MCAN `dt::can::BusCore`'a `attach()` ile bağlanır; TM4C C_CAN ile aynı
   hatta konuşur. Hatta CAN FD çerçeve desteği eklendi (K9); klasik düğümler FD çerçevesini Form
   hatası olarak görür. SocketCAN köprüsü FD çerçevelerini Linux'a aktarmaz (C-10).
4. **EMIF** (yapıldı): CS pencereleri `Emif::cpu_access()` ile `c2000::DeviceBase::add_ext_bus`
   üzerinden bağlı; SystemC'de `F28388D::emif1/emif2` (`device/README.md`). Köprüye canlı register
   değerleri ve saat her erişimle gider (`emif_cycle_tlm.hpp`), bekleme çevrimleri geri gelir.
5. **SystemC ve manifest**: DCAN ve MCAN çip içi olduğu için (c2000_common gibi) kendi
   `manifest.yaml`'ları ve SystemC sarmalayıcıları yok; portlar çip modelinin manifestinde olacak.

Varsayımlar ve kaynaklar: `DOGRULAMA_NOTLARI.md`.
