# F28388D MCAN (MCAN-A, CAN FD)

Bosch M_CAN ve TI MCANSS kabuğu: 0x4400 baytlık mesaj RAM, standart ve genişletilmiş filtreler,
Rx FIFO 0/1 (engelleyen ve üzerine yazan), ayrılmış Rx tamponları, Tx tamponları, FIFO ve kuyruk,
iptal, Tx olay FIFO'su, CAN FD ve bit hızı değişimi, korumalı register'lar (INIT + CCE), iç ve dış
geri döngü, hata durumları, iki kesme hattı ve EOI, zaman damgası.

- Sınıf: `dt::soc::f28388d::mcan::Core` (`BytePeripheral`), taban 0x58000 (mesaj RAM; MCANSS
  0x5C400, M_CAN 0x5C600, ECC 0x5C800). Varsayılan saat 40 MHz. `attach()` ile CAN hattına bağlanır.
- Testler: `tests/test_core.cpp` (16), `tests/test_driverlib.cpp` (TI mcan.c ile ex1, ex4/ex8,
  ex5, ex9 64 bayt FD, hata sayaçları ve iptal). Derleme: `../README.md`.
- Varsayımlar MC-1..MC-10: `../DOGRULAMA_NOTLARI.md`.
