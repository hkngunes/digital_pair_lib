# TM4C123 µDMA modeli

TM4C123GH6PM'in 32 kanallı µDMA denetleyicisi (ARM PL230 türevi). Kanal kontrol tablosu sistem
belleğinde durur ve denetleyici onu ortak `BusRouter` üzerinden okuyup geri yazar; bu yüzden
TivaWare'in `uDMAChannelTransferSet`, `uDMAChannelSizeGet`, `uDMAChannelModeGet` ve
`uDMAChannelScatterGatherSet` çağrıları gerçek karttaki gibi çalışır.

Modellenenler: stop/basic/auto/ping-pong/bellek ve çevre birimi scatter-gather kipleri, iki öncelik
seviyesi (sonra düşük kanal numarası), 2^ARBSIZE aktarımda bir hakemlik, burst ve tekli istekler,
USEBURST, REQMASK, SWREQ, kanal eşleme (DMACHMAP0..3, eski DMACHASGN), DMACHIS, veri yolu hatası
(DMAERRCLR, NVIC 47), yazılım kanalı tamamlanma kesmesi (NVIC 46), saat kapısı ve reset.

## Dosyalar
| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/udma/udma_regs.hpp` | Ofsetler, kontrol sözcüğü alanları, kaynak listesi |
| `include/.../udma_core.hpp`, `src/udma_core.cpp` | SystemC'siz davranış modeli ve TM4C123 kanal eşleme tablosu |
| `include/.../udma_sc.hpp`, `src/udma_sc.cpp` | SystemC/TLM bileşeni `Udma` |
| `include/dt/dma/dma_request.hpp` | İstek kuralı R1..R6 ve `IrqMerge` (ortak katman önerisinin yerel kopyası) |
| `manifest.yaml` | Şemaya göre doğrulandı |
| `example_board.yaml` | UART, SSI, ADC, zamanlayıcı ve GPIO bağlantıları |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar, varsayımlar D-1..D-12, çevre birimi bağlantı durumu |
| `tests/` | Çekirdek testleri, SystemC senaryosu, gerçek UART modeliyle kart testi |

## İstek kuralı (kısa)
Her kaynak için `req[i]` (burst) ve `sreq[i]` (tekli) girişleri: seviye ya da darbe olabilir.
Kanal bitince `done[i]` darbesi çevre biriminin NVIC hattına `IrqMerge` ile eklenir. Bağlama
adla yapılabilir: `udma.req_port("adc0_ss3").bind(sinyal)`. Ayrıntı:
`library/common/PROPOSALS_udma_hib.md` P-1.

Bugünkü UART ve SSI modelleri yalnız tekli istek veriyor: `sreq`'e bağlanır, USEBURST kapalı
olmalı (TivaWare varsayılanı). Burst istekleri eklenmeli (P-2).

## Derleme ve test
```sh
cmake -S library/soc/tm4c123/udma -B build && cmake --build build && (cd build && ctest)
```
Sonuç (2026-12-18): 14 çekirdek testi, SystemC senaryosu (seviye istekli FIFO, yazılım memcpy,
hata kesmesi, saat kapısı) ve gerçek UART0 modeliyle loopback testi (16 bayt TX + RX, iki uç
µDMA ile) geçiyor; 20 tekrarda kararlı.

## Dikkat
Kanal eşleme tablosu TivaWare'in TM4C123 + TM4C129 karışık listesinden süzüldü (D-1) ve aktarım
süreleri varsayımdır (D-9). Veri sayfası elde edilince bu iki madde kontrol edilmeli.
