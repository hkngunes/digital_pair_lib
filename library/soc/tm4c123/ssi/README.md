# TM4C123GH6PM SSI modeli (SSI0..SSI3, SPI uyumlu)

Gerçek karta yüklenen binary'nin SSI'yi değiştirilmeden kullanabilmesi için register seviyesinde davranışsal model. Master ve slave, Freescale SPI (mod 0-3), TI SSF ve Microwire; 4-16 bit; 8 girişli FIFO'lar; kesmeler; uDMA istekleri; geri döngü.

## Ne var

| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/ssi/ssi_regs.hpp` | Ofsetler, bitler, reset değerleri, 4 SSI'nin tabanı, IRQ'su ve pinleri |
| `ssi_core.hpp`, `src/ssi_core.cpp` | SystemC'siz çekirdek: FIFO, bit hızı, çerçeve zamanlaması, kesmeler, slave yolu |
| `ssi_sc.hpp`, `src/ssi_sc.cpp` | SystemC/TLM bileşeni `Ssi`: bus, irq, saat, saat kapısı, reset, SPI hattı, pinler |
| `include/dt/iface/spi_link.hpp` | `spi_frame` üstüne SPI hattı kuralları SP1..SP5 ve `SpiLinkExtension` (ortak katmana öneri) |
| `include/dt/spi/spi_cs_demux.hpp`, `spi_cs_demux/manifest.yaml` | GPIO ile seçilen birden çok SPI slave'i için çoklayıcı |
| `manifest.yaml`, `example_board.yaml` | Bileşen tarifi (şemaya uygun) ve LaunchPad + AS5048A bağlantısı |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar ve varsayımlar (S-1..S-15) |
| `tests/` | 16 çekirdek testi, 6 SystemC senaryosu |

## Hat bağlama

- **Çerçeve seviyesi (`spi_out` / `spi_in`, protokol `spi_frame`)**: kelime başına bir TLM çağrısı, kelime bitince. AS5048A'nın `spi` soketi doğrudan bağlanır. `SpiLinkExtension` mod, format ve Fss'nin kelimeden sonra kalkıp kalkmadığını taşır; bilmeyen slave her çağrıyı ayrı çerçeve sayar.
- **Pin seviyesi (`clk_out`, `fss_out`, `tx`, `rx`, slave'de `clk_in`, `fss_in`)**: her saat kenarı ayrı. GPIO alt fonksiyonu üzerinden bağlanırsa pin ayarını unutan yazılım gerçek kartta olduğu gibi çalışmaz. AS5048A'nın pin portlarıyla da çalışır.
- **GPIO ile çip seçimi**: `spi_cs_demux` kelimeyi cs_n pini düşük olan slave'e iletir.

## Derleme ve test

```sh
sudo apt install libsystemc-dev          # SystemC 2.3.4
cmake -S library/soc/tm4c123/ssi -B build && cmake --build build && (cd build && ctest)
```
SystemC senaryoları AS5048A modelini (`library/sensors/as5048a`) kaynaktan derler. Senaryolar: AS5048A açısını çerçeve ve pin seviyesinde okuma, SSI1 master ile SSI3 slave, GPIO çip seçimiyle iki sensör, zaman aşımı kesmesi, geri döngü, pinden pine mod 3.

## Gözlemlenebilirlik

Kaynak adı bileşen örneğinin adıdır (ör. `ssi0`). Önemliler: `line_config` (format, mod, bit, gerçek bit hızı), `tx_word`/`rx_word` (Debug), `rx_overrun`, `invalid_prescale`, `config_while_enabled` (yazılım SSE açıkken ayar değiştirdi), `slave_clock_too_fast` (SysClk/12 sınırı), `mode_mismatch`, `access_clock_gated`. Tam liste manifestte.

## Sınırlar

- TI veri sayfası PDF'i okunamadı; değerler SVD ile doğrulandı, geri kalanı `VERI_SAYFASI_NOTLARI.md`'de işaretli.
- Pin seviyesinde slave yalnız Freescale formatında. uDMA burst istekleri 2026-12-18'de eklendi: `dma_rx_burst` (RX FIFO >= 4), `dma_tx_burst` (TX FIFO <= 4) -> `udma.req[]`.
- Gerçek binary ile uçtan uca: EK-TM4C123GXL ikizinde test yazılımının SSI0/SSI1 geri döngü testleri geçiyor (2026-12-18).
