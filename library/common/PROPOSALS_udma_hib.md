# µDMA ve hibernation iş parçacığından ortak katmana öneriler

Sahip: TM4C123 µDMA (`library/soc/tm4c123/udma`) ve hibernation (`library/soc/tm4c123/hibernation`)
modelleri. Bu dosya yalnız öneridir; ortak katmanda hiçbir şey değiştirilmedi.

## P-1: DMA istek kuralı (`dt/common/dma.hpp`)
Şu an yerel olarak `library/soc/tm4c123/udma/include/dt/dma/dma_request.hpp` (ad alanı `dt::dma`).
Ortak katmana `dt/common/dma.hpp` olarak alınması önerilir; yerel dosya o zaman takma adlara dönüşür.

- **R1** Çevre birimi, her istek kaynağı için iki `sc_signal<bool>` çıkışı verir: `dma_req` (burst isteği,
  ör. FIFO eşiği) ve isteğe bağlı `dma_sreq` (tekli istek, ör. FIFO boş değil / dolu değil).
- **R2** Seviye ya da darbe kullanılabilir. Denetleyici yükselen kenarı bekleyen istek olarak kilitler,
  yüksek seviyeyi de her hakemlikte istek sayar (NVIC kuralı I2'ye benzer). Seviye kaynağı, istenen
  aktarım yapılınca hattı hemen düşürür; denetleyici bir sonraki hakemliği aktarım süresinden sonra
  yaptığı için yeni seviyeyi görür.
- **R3** Denetleyici her kaynak için `dma_done` darbesi sürer (basic/auto sonu, her ping-pong yarısı,
  scatter-gather listesi sonu). TM4C123'te bu, çevre biriminin kendi kesme vektörünü tetikler: kart
  bunu `IrqMerge` ile çevre biriminin NVIC hattına OR'lar (ya da çevre birimi `dma_done` girişi alır).
- **R4** Veri yalnız veri yolundan geçer: denetleyici CPU ile aynı `BusRouter`'da TLM initiator'dır
  (`BusAttr.master_id = 1`).
- **R5** Yazılım istekleri denetleyicinin registerlarıdır, sinyal değildir.
- **R6** Manifestte istek portları `iface: signal, protocol: dma_req | dma_sreq | dma_done`.

Ayrıca `IrqMerge` (N girişli VEYA kapısı; watchdog'daki `IrqOr2`'nin genel hâli) `dt/common/irq.hpp`'ye
alınabilir.

## P-2: Var olan çevre birimlerinde gereken değişiklikler (sahiplerine)
| Model | Durum | Öneri |
|---|---|---|
| UART (U-13) | `dma_rx_req/dma_tx_req` = tekli istek seviyesi | Bunları `dma_rx_sreq/dma_tx_sreq` olarak belgele; IFLS eşiğine göre `dma_rx_req/dma_tx_req` burst seviyesi ekle (yoksa USEBURST=1 kuran yazılım takılır) |
| SSI (S-13) | aynı | aynı (eşik: TX FIFO yarı boş, RX FIFO yarı dolu) |
| ADC (V-24), GPTM (T-12) | darbe | Kurala uygun; istenirse `dma_done` girişi |
| GPIO (G-9) | seviye | Kurala uygun |
| USB0 | model yok | — |

Gerçek UART modeliyle µDMA testi: `library/soc/tm4c123/udma/tests/test_board_uart.cpp` (geçiyor).

## P-3: sysctl'e güç açılış reseti girişi
Hibernation'dan uyanış çipin geri kalanı için bir güç açılış resetidir (RESC.POR). sysctl'de bugün
yalnız `ext_reset` girişi ve `power_on_reset()` C++ kancası var. Öneri: sysctl'e `por` reset girişi
(true = güç yok / POR'da tutuluyor; düşen kenarda `do_reset(RESC_POR)`). Hibernation modelinin
`sys_por` çıkışı buna bağlanır. O zamana kadar kart `ext_reset`'e bağlayabilir (RESC'de EXT görünür).

## P-4: Mimari belgeye not
"Güç alanı" kavramı: pille beslenen bileşenler (`hibernation`) sistem resetinde durumunu korur;
`reset` portu bu bileşenlerde yalnız veri yolu arayüzünü etkiler. Manifestte `reset` portunun `doc`
alanında belirtilmesi önerilir.
