# TM4C123GH6PM I2C modeli (I2C0..I2C3) ve ortak I2C hattı

Gerçek karta yüklenen binary'nin I2C'yi değiştirilmeden kullanabilmesi için register seviyesinde model. Her modülde bir master ve bir slave var, çipteki gibi.

## Ne var

| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/i2c/i2c_regs.hpp` | Ofsetler, bitler, SCL formülü sabitleri, tabanlar, IRQ'lar, pinler |
| `i2c_core.hpp`, `src/i2c_core.cpp` | SystemC'siz çekirdek: MCS komut tablosu, hatalar, arbitrasyon, zaman aşımı, yüksek hız, slave RREQ/TREQ |
| `i2c_sc.hpp`, `src/i2c_sc.cpp` | SystemC/TLM bileşeni `I2c`: bus, irq, saat, saat kapısı, reset, master/slave hat soketleri, pin denetimi |
| `include/dt/iface/i2c_link.hpp` | İşlem seviyesi I2C kuralı I2C1..I2C7 ve `I2cExtension` (ortak katmana öneri) |
| `include/dt/i2c/i2c_bus.hpp`, `i2c_bus/manifest.yaml` | Çok master / çok slave I2C hattı |
| `include/dt/i2c/i2c_mem_slave.hpp`, `i2c_mem_slave/manifest.yaml` | Genel register dosyası slave'i (EEPROM, henüz modeli olmayan sensörler, testler) |
| `manifest.yaml`, `example_board.yaml` | Bileşen tarifi ve LaunchPad bağlantısı |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar ve varsayımlar (I-1..I-12) |
| `tests/` | 14 çekirdek testi, 5 SystemC senaryosu |

## Hat

Bir TLM çağrısı = bir hat evresi: Start (adres + R/W), Write, Read, Stop. Slave, firmware hazır olana kadar `wait()` ile saati uzatabilir (yalnız bu hatta izinli). `I2cBus` START'ı her slave'e iletir, ACK veren slave'i STOP'a kadar tutar, hat meşgulken başlayan ikinci master'a arbitrasyon kaybı döner. Yeni bir I2C sensörü yalnız `i2c` hedef soketi açıp `I2cExtension`'ı işleyerek takılır.

Hızlar: standart 100 kHz, hızlı 400 kHz, hızlı artı 1 MHz (TPR ile), yüksek hız (master kodu, `I2CPC.HS` ve `I2CMTPR.HS` gerekir).

## Derleme ve test

```sh
cmake -S library/soc/tm4c123/i2c -B build && cmake --build build && (cd build && ctest)
```
Senaryolar: register slave'e burst yazma/okuma ve tekrarlanan START, adres NACK, I2C0 master ile I2C1 slave (saat uzatmalı), ikinci master'ın arbitrasyon kaybı ve yeniden deneme, geri döngü, saat düşük zaman aşımı, GPIO ayarı unutulunca NACK, saat kapısı.

## Gözlemlenebilirlik

Önemli olaylar: `scl_config` (gerçek SCL ve sınıfı), `start`/`stop`/`tx_byte`/`rx_byte` (Debug), `address_nack`, `data_nack`, `arbitration_lost`, `clock_timeout`, `pins_not_routed`, `slave_addressed`, `slave_abort`, `access_clock_gated`. Hat da kendi olaylarını yayınlar (`address_conflict` dahil).

## Sınırlar

- TI veri sayfası PDF'i okunamadı; SVD dışındaki değerler `VERI_SAYFASI_NOTLARI.md`'de işaretli.
- Pin seviyesinde SCL/SDA yok; GPIO ayarı yalnız `scl_ok`/`sda_ok` girişleriyle denetleniyor. 10 bit adres ve genel çağrı yok.
