# MT25QL256 emülatörü

Micron MT25QL256ABA8ESF-0SIT, 256 Mb (32 MB) 3 V seri NOR flash'ın davranışsal modeli. Kartın yazılımı ya da FPGA'nın yapılandırma denetleyicisi flash'ı gerçek çip gibi SPI/QSPI komutlarıyla okur, yazar ve siler; içerik bir dosyadan yüklenir ve istenirse bir sonraki çalıştırmaya saklanır.

## Ne yapar

- **SPI hattı:** kütüphanenin ortak `spi_frame` + `spi_link` hattına slave olarak bağlanır. Bir S# düşük dönemi birden çok çağrıya yayılabilir (`cs_begin`/`cs_end`, SP6 bitiş işareti), bu yüzden TM4C123 SSI'si gibi kelime kelime gönderen master'lar `spi_cs_demux` üzerinden çalışır.
- **Dual, quad, DTR:** 2/4 hat ve çift kenar için yeni `SpiLanesExtension` önerisi (`include/dt/iface/spi_lanes.hpp`, kurallar QS1..QS6). Genişletilmiş SPI'de 1-1-2, 1-2-2, 1-1-4, 1-4-4 komutları; dual ve quad protokol (EVCR ya da 35h/F5h); DTR okumalar. Hat sayısı komutun beklediğine uymazsa komut yok sayılır ve `io_width_mismatch` olayı yayınlanır.
- **Komut seti:** veri sayfasının Table 19'undaki okuma (03h..EEh), yazma (02h, A2h, D2h, 32h, 38h, 12h, 34h, 3Eh), silme (4/32/64 KB, toplu), register, askıya alma/sürdürme, 3/4 bayt adres (B7h/E9h, NVCR, EAR), OTP, kilit bitleri, SFDP, derin uyku, 66h/99h sıfırlama. Parola, CRC, global freeze modellenmedi (`not_modeled` olayı).
- **Zamanlama:** yazma ve silme gerçek sürelerinde sürer (tipik ya da en uzun); bu sürede WIP = 1 ve dizi okunamaz. `timing: instant` hızlı simülasyon içindir. SCLK ve dummy sayısı veri sayfasının sınırlarına göre denetlenir.
- **Koruma:** BP3..0/TB tablosu, SRWD + W#, uçucu ve kalıcı kilit bitleri. Korunan sektöre yazma FSR'de koruma hatası verir.
- **XIP:** VCR bit 3 = 0 iken onay biti 0 verilirse sonraki S# dönemi doğrudan adresle başlar; NVCR ile açılışta XIP.
- **Kalıcılık:** `image_file` (ham ikili, ör. FPGA bit akışı) açılışta yüklenir; `state_file` verilirse simülasyon sonunda dizi ve kalıcı registerlar yazılır, bir sonraki açılışta okunur.
- **Arka kapı:** `mem` soketi diziyi protokolsüz okur/yazar (yükleyici, izleme, test sistemi).
- **Gözlemlenebilirlik:** her komut, okuma, yazma/silme sonu, koruma hatası, hatalı kullanım ve zamanlama uyarısı olay olarak yayınlanır.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar, test kancaları ve örnek |
| `example_board.yaml` | Kart dosyasında kullanım örneği (FPGA yapılandırma flash'ı ve SSI'ye bağlı veri flash'ı) |
| `include/dt/memory/mt25ql256/mt25ql256_core.hpp` | SystemC'siz model çekirdeği |
| `include/dt/memory/mt25ql256/mt25ql256_sc.hpp` | SystemC/TLM-2.0 bileşeni |
| `include/dt/iface/spi_lanes.hpp` | Çok hatlı SPI önerisi (ortak katmana taşınmak üzere) |
| `tests/test_core.cpp` | Çekirdek testleri (23) |
| `tests/test_sc.cpp` | İki senaryo: TM4C123 SSI0 → `spi_cs_demux` → flash; QSPI denetleyici → flash |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri (tablo numaralarıyla), okunamayan süreler ve varsayımlar (F-1..F-22) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. Testler SystemC 2.3.4 ve g++ 13 ile geçti (23 çekirdek testi, 2 SystemC senaryosu, `-Wall -Wextra` uyarısız).

## Kullanım (C++)

```cpp
namespace fl = dt::memory::mt25ql256;
fl::Params p;
p.image_file = "top.rbf";               // FPGA bit akışı, 0 adresine
p.state_file = ".dt_state/cfgflash.bin"; // yazılanlar sonraki çalıştırmaya kalır
fl::Mt25ql256 flash("cfgflash", p);
ssi0.spi_out.bind(demux.spi_in);         // tek hatlı master: GPIO çip seçimiyle
demux.spi_out.bind(flash.spi);           // demux Params::end_marker = {true}
// ya da QSPI denetleyici doğrudan: qspi.sock.bind(flash.spi);
flash.fail_next_operation();             // test sistemi: sonraki yazma başarısız olsun
```

## FPGA (Cyclone V E) için arayüz

FPGA modeli bu flash'tan açılacak. Model FPGA'ya bağımlı değil; FPGA tarafının bilmesi gerekenler:

- Bağlantı: FPGA'nın active serial / QSPI denetleyicisi bir TLM initiator soketiyle `spi`'ye bağlanır. Her çağrı bir S# dönemi parçasıdır: `SpiFrameExtension{bits, sclk_hz}`, `SpiLinkExtension{cs_begin, cs_end}`, çok hatlı parçalarda `SpiLanesExtension{lanes, dtr}`.
- Bit akışı `image_file` ile 0 adresine (ya da `image_offset`'e) yüklenir. 128 Mb'ın üstü için 4 bayt adres (B7h ya da 13h/0Ch/ECh) ya da EAR gerekir.
- Örnek okuma (tek hat): `[03h, A23..A0]` sonra veri. Quad I/O: `[EBh]` 1 hatta, sonra 4 hatta `adres (3/4 bayt) + 5 bayt dummy (10 saat) + veri`. Okuma sürekli; S# kalkana kadar istenen kadar bayt.
- Hızlı yükleme gerekirse `mem` arka kapısından tüm görüntü protokolsüz okunabilir (gerçek zamanlama olmaz).

## Yazılım tarafında örnek (TivaWare, SSI0, CS = GPIO)

```c
// JEDEC kimliği: 20 BA 19
GPIOPinWrite(GPIO_PORTA_BASE, GPIO_PIN_3, 0);
SSIDataPut(SSI0_BASE, 0x9F); SSIDataGet(SSI0_BASE, &d);   // MISO yüksek (FFh)
for (i = 0; i < 3; i++) { SSIDataPut(SSI0_BASE, 0); SSIDataGet(SSI0_BASE, &id[i]); }
GPIOPinWrite(GPIO_PORTA_BASE, GPIO_PIN_3, GPIO_PIN_3);
// Yazma: 06h (WREN), sonra 02h + 3 bayt adres + veri; 05h ile WIP = 0 olana kadar bekle
```

## Ortak katmana öneri

- **QS1..QS6, `SpiLanesExtension`:** `spi_frame`'e çok hat ve DTR ekler, mevcut iki başlığı değiştirmez. Kabul edilirse `library/common/include/dt/iface/spi_lanes.hpp`'ye aynen taşınır. Önemli not: `spi_cs_demux` bu uzantıyı slave'e iletmiyor (yalnız `SpiFrameExtension` ve `SpiLinkExtension`); çok hatlı bir master'ı demux üzerinden bağlamak için demux'a iletme eklenmeli.

## Açık noktalar

- Model kart simülatörüne (`library/sim`, `factories.cpp`) henüz kayıtlı değil. Kayıt için yaml-cpp gerekiyor; FPGA modeli de kayıt olunca birlikte bağlanması uygun.
- Yazma/silme süreleri, askıya alma gecikmesi ve derin uyku süreleri veri sayfasının tablosundan okunamadı (`[DM]`, notlarda). PDF `docs/` altına eklenip Table 37, 40 ve 49 ile karşılaştırılmalı.
- Pin seviyesinde SPI (SCLK/DQ0..3 telleri) ve HOLD# ile duraklatma yok; yalnız çerçeve seviyesi.
- Canlı izleme ekranı için bir prob (`monitor/`) yazılmadı.
