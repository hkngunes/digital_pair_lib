# TMP100 emülatörü

TI TMP100 dijital sıcaklık sensörünün davranışsal modeli. Kartın yazılımı sensörü gerçek çip gibi I2C üzerinden okur; test sistemi sıcaklığı aynı simülasyon saatinde verir.

## Ne yapar

- **I2C:** kütüphanenin ortak `i2c_link` hattına (TM4C123 I2C modülü, `i2c_bus`) slave olarak bağlanır. İşaretçi registerı, iki baytlık sıcaklık/TLOW/THIGH, bir baytlık yapılandırma. İşaretçi yeni bir yazmaya kadar saklanır.
- **Adres:** ADD0 ve ADD1 pinleri `low`, `high` veya `float`; sekiz adres 0x48..0x4F.
- **Dönüşüm:** 9..12 bit çözünürlük, veri sayfasının tipik ya da en uzun dönüşüm süreleri. İlk dönüşüme kadar sıcaklık 0 °C okunur.
- **Kapatma ve tek atış:** SD=1 süren dönüşümden sonra durdurur; SD=1 iken OS=1 tek dönüşüm başlatır.
- **ALERT işlevi:** karşılaştırıcı ve kesme modu, THIGH/TLOW, hata kuyruğu (1/2/4/6), POL. TMP100'de ALERT pini olmadığı için durum OS/ALERT bitinden ve SMBus uyarı yanıtından (adres 0x0C) okunur; test sistemi `alert_active()` ile görür.
- **Genel çağrı:** 0x06 registerları açılış değerlerine döndürür.
- **Sıcaklık uyarıcısı:** sabit, rampa ya da zaman profili; `temp_in` analog portu da kullanılabilir. Ölçüm hatası (`offset_c`) ve Gauss gürültüsü eklenebilir.
- **Gözlemlenebilirlik:** her dönüşüm, uyarı değişimi, register yazma ve hatalı kullanım (salt okunur registera yazma, yarım limit yazma, geçersiz işaretçi, hızlı SCL) olay olarak yayınlanır.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar, test kancaları ve örnek |
| `example_board.yaml` | Kart dosyasında kullanım örneği |
| `include/dt/sensors/tmp100/tmp100_core.hpp` | SystemC'siz model çekirdeği |
| `include/dt/sensors/tmp100/tmp100_sc.hpp` | SystemC/TLM-2.0 bileşeni |
| `tests/test_core.cpp` | Çekirdek testleri (15) |
| `tests/test_sc.cpp` | I2C hattı senaryosu: TM4C123 I2C0 → `i2c_bus` → iki TMP100 ve bir register slave'i |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri (bölüm/tablo numaralarıyla) ve varsayımlar (T-1..T-22) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. Testler SystemC 2.3.4 ve g++ 13 ile geçti (15 çekirdek testi, 5 adımlık SystemC senaryosu, `-Wall -Wextra` uyarısız). Model `library/sim` simülatörüne `tmp100` tipiyle kayıtlıdır.

## Kullanım (C++)

```cpp
namespace tmp = dt::sensors::tmp100;
tmp::Params p;
p.core.add0 = tmp::Pin::High;          // ADD1=GND, ADD0=V+ -> 0x4A
p.temp_c = 25.0;
tmp::Tmp100 sens("tsens", p);
i2cbus.slaves.bind(sens.i2c);          // ya da tek master'dan doğrudan
sens.set_temperature(85.0);            // test sistemi, aynı simülasyon saatinde
bool alert = sens.alert_active();
```

## Yazılım tarafında okuma

Sıcaklık: işaretçiye `0x00` yaz, tekrarlı START ile 2 bayt oku. Değer = `(int16_t)((b0 << 8) | b1) / 256.0` °C. 25 °C için `0x19 0x00`.

TivaWare ile (I2C0, adres 0x48):

```c
I2CMasterSlaveAddrSet(I2C0_BASE, 0x48, false);
I2CMasterDataPut(I2C0_BASE, 0x00);                         // işaretçi: sıcaklık
I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_SEND_START);
while (I2CMasterBusy(I2C0_BASE)) {}
I2CMasterSlaveAddrSet(I2C0_BASE, 0x48, true);
I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_RECEIVE_START);
while (I2CMasterBusy(I2C0_BASE)) {}
uint8_t msb = I2CMasterDataGet(I2C0_BASE);
I2CMasterControl(I2C0_BASE, I2C_MASTER_CMD_BURST_RECEIVE_FINISH);
while (I2CMasterBusy(I2C0_BASE)) {}
uint8_t lsb = I2CMasterDataGet(I2C0_BASE);
```

12 bit için yapılandırmaya `0x60` yazın; bir ölçüm 320 ms sürer.

## Açık noktalar

- Kart dosyasında `i2c_bus.slaves[n]` bağlantısı şu an kurulamıyor: `i2c_bus` manifesti `slaves` ve `masters` için `count: 32` diyor, C++ tarafında ise tek bir çoklu soket var, yükleyici `slaves_0` gibi bir nesne arıyor. TMP100 tek slave olarak bir I2C modülüne doğrudan bağlanabiliyor (`example_board.yaml`); birden çok cihaz için C++ testindeki gibi bağlanmalı. Düzeltme `i2c_bus` tarafında (manifestte dizi yerine çoklu bağlantı ya da yükleyicide çoklu soket desteği).
- `i2c_link.hpp` ve `i2c_bus.hpp` hâlâ TM4C123 I2C klasöründe (öneri P-3). Ortak katmana taşınınca CMake'teki yol güncellenmeli.
- Veri sayfası PDF'i bu ortamdan indirilemediği için depoda yok; değerler TI'ın veri sayfası metninden alındı. PDF `docs/` altına eklenip değerler sayfa numaralarıyla yeniden kontrol edilmeli.
- Canlı izleme ekranı için bir prob (`monitor/`) yazılmadı.
