# F28388D EMIF1, EMIF2

TI EMIF denetleyicisi: asenkron CS2-CS4 (zamanlama, veri genişliği, uzatılmış bekleme ve zaman
aşımı, yön değişimi), SDRAM CS0 (açık satır, yenileme, başlatma, sayaçlar), kesme register'ları
ve EMIFxCONFIG (EALLOW, LOCK, COMMIT, MSEL anahtarı, ACCPROT0).

- Sınıf: `dt::soc::f28388d::emif::Emif` (`c2000::Peripheral`) ve `EmifConfig`. Dış aygıtlar
  `ExtDevice` arabirimiyle bağlanır (örnek: `SramDevice`). CPU erişimi `cpu_access()`.
- EMIF16 FPGA köprüsü ile ortak türler: `library/fpga/bridges/emif16` (`emif_async.hpp`).
- Testler: `tests/test_emif.cpp` (9), `tests/test_driverlib.cpp` (TI emif.h ile ex1 asenkron SRAM,
  kesme API'si, ex3 SDRAM, EMIF2 yapılandırma). Derleme: `../README.md`.
- Çipte: `Cpu1` iki denetleyiciyi tutar, `Cpu2` EMIF1'i `EmifRegsPort` / `EmifConfigPort` görünümüyle
  paylaşır; EMIF1'i tutmayan CPU okuyabilir, yazması etkisizdir (EM-8). `ExtDevice::debug()` hata
  ayıklayıcı okuması içindir (çevrim yok).
- Varsayımlar EM-1..EM-8: `../DOGRULAMA_NOTLARI.md`.
