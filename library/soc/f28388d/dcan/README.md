# F28388D DCAN (CAN-A, CAN-B)

Bosch D_CAN tabanlı klasik CAN denetleyicisi: 32 mesaj nesnesi, IF1/IF2/IF3, maske ve FIFO,
uzak çerçeve yanıtı, hata sayaçları ve bus-off, test kipleri (iç ve dış geri döngü, sessiz),
C2000 kabuğu (INT0/INT1, IP_MUX21, GLB_INT_EN/FLG/CLR, RAM_INIT, saat kaynağı).

- Sınıf: `dt::soc::f28388d::dcan::Core` (`BytePeripheral`), örnekler `kInstances` (CAN-A 0x48000,
  CAN-B 0x4A000). `attach(bus, "cana")` ile `dt::can::BusCore` hattına bağlanır.
- Testler: `tests/test_core.cpp` (14), `tests/test_driverlib.cpp` (TI can.c ile ex1, ex2, ex5, ex7,
  ex8, hata sayaçları, kesme hattı 1, saat kaynağı). Derleme: `../README.md`.
- Varsayımlar DC-1..DC-11: `../DOGRULAMA_NOTLARI.md`.
