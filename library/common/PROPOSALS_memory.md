# Bellek iş parçacığından öneriler (library/soc/tm4c123/memory)

Bu dosyayı bellek/flash modeli yazdı. `library/common` içinde hiçbir şey değiştirilmedi;
aşağıdakiler sahibi (Cortex-M4F iş parçacığı) ve System Control iş parçacığı için öneridir.

## P-1 System Control penceresindeki kalıcı register'lar (sysctl iş parçacığı) — UYGULANDI
Durum (2026-12-18): sysctl modeline `nv_forward` initiator soketi eklendi (eklemeli,
bağlı değilse eski davranış), testi `soc/tm4c123/sysctl/tests/test_nv_forward.cpp`.
TM4C123'te flash'ın kalıcı register'ları System Control penceresinde (0x400FE000) durur:
RMCTL 0x0F0, BOOTCFG 0x1D0, USER_REG0..3 0x1E0..0x1EC, FMPRE0..3 0x200..0x20C,
FMPPE0..3 0x400..0x40C (TI hw_flash.h). Değerlerini flash denetleyicisinin COMT komutu
yazar ve bellek modeli saklar (dosyaya kalıcı). `BusRouter` örtüşen pencerelere izin
vermediği için öneri:
- Sysctl modeli bu ofsetlerdeki erişimi kendi `nv_forward` initiator soketinden
  **ofseti değiştirmeden** `Tm4c123Memory::sysctl_nv` hedef soketine iletir
  (b_transport ve transport_dbg). Diğer ofsetler sysctl'de kalır.
- Alternatif (ortak katmana eklemeli): `BusRouter::map_priority(base, size, socket)`
  ile büyük bir pencerenin içine öncelikli alt pencere. Bellek modeli iki yolla da çalışır.
- `RCGCEEPROM` bit 0 → `eeprom_clk_en` (bool), `SREEPROM` bit 0 → `eeprom_reset`
  (true = resette) sinyalleri. `PPEEPROM` sysctl'de kalır.

## P-2 Bit-banding (Cortex-M4F iş parçacığı)
Bellek modeli 0x22000000 ve 0x42000000 takma adları için bir köprü sunar
(`bitband_sram`, `bitband_periph`, `bitband_bus`). CPU modeli bit-banding'i kendi
içinde yapıyorsa bu pencereler eşlenmez; ikisinden yalnız biri kullanılmalı.
Adres hesabı `dt/soc/tm4c123/memory/bitband.hpp` içinde, CPU modeli de kullanabilir.

## P-3 ROM API tuzağı (Cortex-M4F iş parçacığı)
`rom_mode: trap` iken her ROM_xxx() fonksiyon işaretçisi 0x01000000 üstünde ayrı bir
`BKPT #0xF0` (0xBEF0) komutuna gider. Öneri: CPU modeli bu adreste BKPT görünce
`Tm4c123Memory::rom_core().decode_stub(pc - 0x01000000)` ile tablo/fonksiyon
indeksini alıp `cpu_exception` olayına eklesin. İleride bir HLE (C++ ile ROM
fonksiyonu taklidi) istenirse ortak katmana küçük bir "CPU register erişimi"
arayüzü gerekir (r0..r3, lr, pc oku/yaz). Şimdilik gerekmiyor.

## P-4 BusAttr.instruction
Bellek modeli `BusAttr.instruction` alanını FMPRE (salt çalıştırma) denetimi için
okuyor (`enforce_read_protect: true` iken). CPU modelinin komut getirmede bu alanı
doldurması yeterli; ek bir şey gerekmez.
