# TM4C123GH6PM SSI: kaynaklar ve varsayımlar

TI veri sayfası PDF'i (SPMS376E, bölüm 15 "Synchronous Serial Interface") bu ortamdan okunamadı (UART iş parçacığıyla aynı durum). Ofset, bit ve adresler TI'ın SVD dosyasından doğrulandı; geri kalanı hafızadan ve aşağıda işaretli. **PDF yüklenirse MEM ve S maddeleri tek tek kontrol edilmeli.**

## Kaynaklar

| Kod | Kaynak | Ne alındı |
|---|---|---|
| SVD | TI TM4C123GH6PM SVD; `tm4c123x` 0.9.2 Rust paketi (crates.io) bu dosyadan üretilmiş | Register ofsetleri (CR0 0x000, CR1 0x004, DR 0x008, SR 0x00C, CPSR 0x010, IM 0x014, RIS 0x018, MIS 0x01C, ICR 0x020, DMACTL 0x024, CC 0xFC8), bit alanları ve adları, FRF değerleri (0 Freescale, 1 TI SSF, 2 Microwire), DSS değerleri (3..15 = 4..16 bit), CC kodları (0 sistem saati, 5 PIOSC), tabanlar ve IRQ'lar |
| MEM | TM4C123GH6PM veri sayfası bölüm 15 ve TivaWare `hw_ssi.h`, hafızadan | Aşağıda MEM işaretli her şey |

## Register ve davranış tablosu

| Konu | Değer / davranış | Kaynak |
|---|---|---|
| Taban adresler, IRQ | SSI0 0x40008000 / 7, SSI1 0x40009000 / 34, SSI2 0x4000A000 / 57, SSI3 0x4000B000 / 58 | SVD |
| Bitler | CR0: SCR 15:8, SPH 7, SPO 6, FRF 5:4, DSS 3:0. CR1: EOT 4, MS 2, SSE 1, LBM 0. SR: BSY 4, RFF 3, RNE 2, TNF 1, TFE 0. Kesme: TX 3, RX 2, RT 1, ROR 0. ICR: RTIC 1, RORIC 0. DMACTL: TXDMAE 1, RXDMAE 0 | SVD |
| SOD | CR1 bit 3 = slave çıkışını kapat. SVD'de yok, TivaWare `SSI_CR1_SOD` ve `SSI_MODE_SLAVE_OD` ile hatırlanıyor | MEM (S-2) |
| Reset değerleri | SR 0x3 (TFE, TNF), RIS 0x8 (TXRIS), diğerleri 0 | MEM |
| FIFO | TX ve RX 8 x 16 bit | MEM |
| Bit hızı | SSIClk / (CPSDVSR x (1 + SCR)); CPSDVSR çift, 2..254. Master en fazla SysClk/2, slave en fazla SysClk/12 | MEM |
| Kesme koşulları | TXRIS: TX FIFO yarı boş veya daha az (≤ 4); EOT=1 ise FIFO boş ve son bit gönderildi. RXRIS: RX FIFO yarı dolu veya fazla (≥ 4). RTRIS: RX FIFO boş değil ve zaman aşımı. RORRIS: dolu FIFO'ya veri geldi | MEM |
| Freescale SPH=0 | Ardışık kelimeler arasında Fss bir saat yükselir | MEM |
| Freescale SPH=1 | TX FIFO'da veri varken Fss kelimeler arasında düşük kalır | MEM |
| TI SSF | Her kelimeden önce bir saatlik Fss yüksek darbesi | MEM |
| Microwire | 8 bit komut, bir dönüş saati, sonra slave'den DSS bit; Fss çerçeve boyunca düşük | MEM |
| Yapılandırma | Kontrol register'ları SSE=0 iken değiştirilmeli | MEM |
| Saat kapısı | RCGCSSI biti 0 iken erişim bus fault | MEM |
| Pinler | SSI0 PA2 Clk, PA3 Fss, PA4 Rx, PA5 Tx (PCTL 2); SSI1 PF2/PF3/PF0/PF1 (PCTL 2) veya PD0..PD3 (PCTL 2); SSI2 PB4..PB7 (PCTL 2); SSI3 PD0..PD3 (PCTL 1) | MEM |

## Varsayımlar (S)

| No | Varsayım | Neden / risk |
|---|---|---|
| S-1 | Ayrılmış ofsetler 0 okunur, yazma yok sayılır (`reserved_access: fault` ile bus fault) | GPIO/UART kararıyla aynı |
| S-2 | SOD bit 3'te, slave modda MISO'yu sürmeyi keser (hat 1 okunur) | SVD'de yok |
| S-3 | PeriphID0..3 = 0x22, 0x00, 0x18, 0x01; PCellID = 0x0D, 0xF0, 0x05, 0xB1 | PL022 değerleri. PeriphID0 = 0x22 **Kartta doğrulandı (2026-12-25)**; diğerleri okunmadı |
| S-4 | CPSR bit 0 hep 0 okunur; tek değer yazılırsa bir alt çift sayı kullanılır. 0 veya 1 = geçersiz, aktarım başlamaz (`invalid_prescale`) | Veri sayfası "bit 0 sabit 0" diyor diye hatırlanıyor |
| S-5 | Boş RX FIFO'dan DR okuması 0 döner | Tanımsız olabilir |
| S-6 | FIFO kesmeleri seviye tabanlı. Zaman aşımı 32 SSIClk süresi (bit hızıyla), her yeni veri ve her okumada yeniden başlar; yalnız ICR temizler | PL022'ye dayanır |
| S-7 | Dolu TX FIFO'ya yazma kaybolur (`tx_overflow`); dolu RX FIFO'ya gelen kelime kaybolur, ROR set | PL022 davranışı |
| S-8 | Fss son saat kenarından yarım saat sonra yükselir, sonraki çerçeve `frame_gap_clocks` (varsayılan 1) saat sonra başlar. Fss düşüşü ile ilk kenar arası yarım saat | Gerçek kenar gecikmeleri PDF'teki zamanlama tablosundan alınmalı |
| S-9 | SSICC'de 0 ve 5 dışındaki kodlar sistem saati gibi davranır (`reserved_value` uyarısı) | |
| S-10 | DSS 0..2 (ayrılmış) 4 bit gibi davranır | |
| S-11 | SSE=0 yapılınca kaydırıcıdaki kelime tamamlanır, sonra durur | PL022'ye dayanır |
| S-12 | Slave'de TX FIFO boşken master saat verirse 0 gönderilir (`slave_tx_underrun`) | PL022 "tanımsız" diyor |
| S-13 | uDMA istekleri basit: RX = RXDMAE ve FIFO boş değil, TX = TXDMAE ve FIFO dolu değil; burst yok | uDMA modeli gelince bakılmalı |
| S-14 | Master etkinken Clk/Fss/Tx pinleri sürülür (oe), Clk boşta SPO seviyesinde | |
| S-15 | Slave, master'la mod/format uyuşmazlığında yalnız uyarır (`mode_mismatch`), veriyi yine alır; DSS'ye bölünemeyen fazla bitler atılır (`bits_mismatch`) | Gerçekte veri bir bit kayar; çerçeve seviyesinde bu ayrıntı yok |

## AS5048A ile çalışma (spi_frame)

- Ortak `spi_frame` kuralında "ne zaman çağrılır" yazmıyordu. SSI, kelimenin son saat kenarında çağırır (SP3). AS5048A bu çağrının anını çerçeve başı sayıyor; açı bir kelime süresi (1 MHz'te 16 µs) geç örneklenir. Çerçeveler arası boşluk (TCSnH) doğru ölçülür.
- AS5048A ek SpiLinkExtension'ı tanımaz, her çağrıyı ayrı bir CS çerçevesi sayar. 16 bit kelimelerle (TivaWare'in kullanımı) bu tam doğru.
- Pin seviyesinde (S-8 zamanlamasıyla) AS5048A'nın tL, tH ve TCSnH kontrolleri 1 MHz'te uyarı vermiyor (test senaryosu 2).
