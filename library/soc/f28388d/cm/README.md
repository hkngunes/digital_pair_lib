# F28388D: CM alt sistemi (M4)

`Cm`: Cortex-M4 (FPU'suz, 80 vektör, 3 öncelik biti) + CM bellek haritası + boot ROM modeli + UART0
(TM4C123 UART modeli) + CM'in CPU1<->CM IPC görünümü (`IpcCmView`). Tek başına da çalışır (testler);
CPU1 ile birlikte `../cpu1_cm`. Anlatım ve testler: `../cpu1_cm/README.md`; varsayımlar:
`../cpu1_cm/DOGRULAMA_NOTLARI.md`.
