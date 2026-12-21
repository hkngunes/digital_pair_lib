# F28388D: iki C28x çekirdeğinin ortak donanımı (M3)

`SharedC28x` (GS0-15 RAM ve GSxMSEL, CPU1<->CPU2 mesaj RAM'leri, IPC kanalı), `IpcChannel` (iki taraf
arasındaki IPC donanımı; M4/M5'te CPU1-CM için de kullanılacak) ve `Ipc28View` (bir C28x çekirdeğinin
0x5CE00'daki IPC register görünümü). `Cpu1` ve `Cpu2` bunları kendi veri yollarına bağlar.
Anlatım ve testler: `../c28x_dual/README.md`; varsayımlar: `../c28x_dual/DOGRULAMA_NOTLARI.md`.
