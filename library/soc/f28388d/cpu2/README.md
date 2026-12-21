# TMS320F28388D emülatörü: CPU2 (ara adım M3)

F28388D'nin ikinci C28x çekirdeği (`dt::soc::f28388d::Cpu2`). Tek başına değil, CPU1 ile birlikte
`../c28x_dual` içindeki `C28xDual` ile çalıştırılır; anlatım, testler ve varsayımlar orada
(`../c28x_dual/README.md`, `../c28x_dual/DOGRULAMA_NOTLARI.md`).

- Kendi belleği: M0/M1, CLA mesaj RAM'leri, LS0-7, D0/D1, flash bankası 0x080000 (CPU1'inkiyle aynı
  sektör düzeni, ayrı içerik), boot ROM, TI OTP.
- CPU1 ile ortak (`../shared`, `SharedC28x`): GS0-15 (GSxMSEL ile sahiplik), mesaj RAM'leri
  (0x3B000'e yazar, 0x3A000'i okur), IPC registerları 0x5CE00.
- Kendi çevre birimleri: PIE, CPU timer 0-2, watchdog, MEMCFG. M5'ten beri CPU1 ile ortak: SCI A-D
  (CPUSEL5 ile sahibi olunca) ve GPIO veri registerları (GPxCSEL ile seçili pinler); ötekiler yazılanı saklar.
- Boot: CPU1'in yazdığı CPU1TOCPU2IPCBOOTMODE ve IPC bayrağı 0 ile (C2000Ware `Device_bootCPU2`).
