# F28388D: çekirdeklerin ortak donanımı (M3, M4)

`SharedC28x` (GS0-15 RAM ve GSxMSEL, CPU1<->CPU2 mesaj RAM'leri ve IPC kanalı; M4'ten beri CPU1<->CM
mesaj RAM'leri ve `cm_ipc` kanalı), `IpcChannel` (iki taraf arasındaki IPC donanımı), `Ipc28View` (bir
C28x çekirdeğinin 0x5CE00 ya da 0x5CE40'taki IPC register görünümü) ve `IpcCmView` (CM'in 0x400FD000
görünümü). M5'te: SCI A-D sahipliği (CPUSEL5), GPIO çekirdek seçimi (GPxCSEL) ve bunların veri yolu
çerçeveleri (`owned.hpp`: `OwnedFrame`, `CselGpioDataFrame`). `Cpu1`, `Cpu2` ve `Cm` bunları kendi veri yollarına bağlar.
Anlatım ve testler: `../c28x_dual/README.md` (M3), `../cpu1_cm/README.md` (M4); varsayımlar:
`../c28x_dual/DOGRULAMA_NOTLARI.md`, `../cpu1_cm/DOGRULAMA_NOTLARI.md`, `../device/DOGRULAMA_NOTLARI.md`.
