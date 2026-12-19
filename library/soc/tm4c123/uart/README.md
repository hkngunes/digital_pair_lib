# TM4C123GH6PM UART modeli (UART0..UART7) ve sanal COM portu

Gerçek karta yüklenen binary'nin UART'ı değiştirilmeden kullanabilmesi için register seviyesinde davranışsal model. EK-TM4C123GXL'de UART0, kart üstündeki hata ayıklayıcının (ICDI) USB sanal COM portuna gider; bu taraf `icdi_vcp` bileşeniyle modellenir.

## Ne var

| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/uart/uart_regs.hpp` | Register ofsetleri, bitler, reset değerleri, 8 UART'ın taban adresi ve IRQ numarası |
| `include/.../uart_core.hpp`, `src/uart_core.cpp` | SystemC'siz çekirdek: FIFO'lar, baud, parite, kesmeler, hatalar, 9 bit mod, CTS/RTS |
| `include/.../uart_sc.hpp`, `src/uart_sc.cpp` | SystemC/TLM bileşeni `Uart`: bus, irq, saat, saat kapısı, reset, hat portları |
| `include/dt/serial/serial_frame.hpp`, `serial_frame_tlm.hpp` | Çerçeve seviyesi seri hat tipi (`uart_frame` kuralı U1..U4); ortak katmana önerildi |
| `include/dt/serial/serial_endpoint.hpp`, `src/serial_endpoint.cpp` | Sanal COM portu: test sistemi API'si, pty ve TCP köprüsü |
| `manifest.yaml`, `icdi_vcp/manifest.yaml` | Zayıf modelin kart dosyası yazması için bileşen tarifleri (şemaya göre doğrulandı) |
| `example_board.yaml` | LaunchPad'de UART0 + ICDI bağlantısı (çerçeve ve sinyal seviyesi) |
| `VERI_SAYFASI_NOTLARI.md` | Her değerin kaynağı ve varsayımlar (U-1..U-17, V-1..V-2) |
| `tests/` | 19 çekirdek testi ve SystemC senaryosu |

## Hat bağlama seçenekleri

- **Çerçeve seviyesi (`tx_frame`/`rx_frame`, protokol `uart_frame`)**: karakter başına bir TLM çağrısı. Çerçeve gönderenin bit süresini taşır; alıcı dalga biçimini kendi baud'uyla bit ortasından örnekler. Yanlış baud, yanlış veri uzunluğu, parite ve stop hataları, break gerçek hattaki gibi sonuç verir.
- **Sinyal seviyesi (`tx`/`rx`)**: pin her bitte değişir. GPIO pad mux'ı üzerinden bağlanırsa, PA0/PA1 pin ayarını unutan yazılım gerçek kartta olduğu gibi PC'ye hiçbir şey gönderemez.

## Sanal COM portu (`icdi_vcp`)

- `mode: test`: yalnız test sistemi. `send("ping")`, `wait_for("pong", sc_time(10, SC_MS))`, `received()`, hata enjeksiyonu için `send_frame(make_frame('x', 9600))`, `send_break(...)`.
- `mode: pty`: hostta `/dev/pts/N` açar (yol stderr'e yazılır; `pty_link` ile sabit bir yol verilebilir). Örnek: `screen /tmp/tm4c_uart0 115200`.
- `mode: tcp`: `tcp_host:tcp_port` dinler. Örnek: `nc 127.0.0.1 5000`.
- `realtime: true`: etkileşimli kullanımda simülasyonu gerçek zamana yavaşlatır.
- `baud: 0` (otomatik): kartın hızını benimser. Sabit bir değer verilirse yanlış hız bozuk veri üretir.

## Derleme ve test

```sh
sudo apt install libsystemc-dev          # SystemC 2.3.4
cmake -S library/soc/tm4c123/uart -B build && cmake --build build && (cd build && ctest)
```
Çekirdek testleri SystemC kütüphanesine bağlanmaz. Ortak katman `library/common` (CMake hedefi `dt_common`) otomatik eklenir.

## Gözlemlenebilirlik

Olaylar `dt::obs::Publisher` ile, kaynak adı bileşen örneğinin adıdır (ör. `uart0`). Önemliler: `tx_byte`, `rx_byte`, `rx_error`, `rx_overrun`, `line_config` (gerçek baud ve biçim), `baud_mismatch`, `config_while_enabled` (yazılım UART açıkken ayar değiştirdi), `access_clock_gated` (RCGCUART açılmadan erişim). Tam liste manifestte.

## Sınırlar

- TI veri sayfası PDF'i okunamadı. Değerler TI SVD'si ve aynı IP'yi kullanan MSP432E4 kılavuzuyla çapraz denetlendi; geri kalanı hafızadan ve `VERI_SAYFASI_NOTLARI.md`'de işaretli.
- IrDA darbe biçimi ve akıllı kart modellenmedi. µDMA burst istekleri 2026-12-18'de eklendi: `dma_rx_burst` (RX FIFO >= IFLS RX seviyesi) ve `dma_tx_burst` (TX FIFO <= IFLS TX seviyesi) -> `udma.req[]`; `dma_*_req` tekli istek olarak kalır (`udma.sreq[]`).
- Gerçek binary ile uçtan uca: EK-TM4C123GXL ikizinde test yazılımının UART0 konsolu ve UART1 testleri geçiyor (`boards/ek_tm4c123gxl.kesif.md`, 2026-12-18).
