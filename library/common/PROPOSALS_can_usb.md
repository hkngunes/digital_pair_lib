# CAN ve USB iş parçacığından ortak katmana öneriler

Sahip: TM4C123 CAN/USB modelleri (library/soc/tm4c123/can, library/soc/tm4c123/usb). Bu dosya yalnız öneridir; ortak katmanda hiçbir şey değiştirilmedi. Yerel kopyalar kendi ad alanlarında (`dt::can`, `dt::usb`) durur; taşınırsa ad alanı `dt::iface` olur ve yerel başlıklar takma ada dönüşür.

## P-1: Çerçeve seviyesi CAN hattı (`can_frame`)

Yerel: `library/soc/tm4c123/can/include/dt/can/can_frame.hpp`, `can_frame_tlm.hpp`, `can_bus_core.hpp`, `can_bus.hpp`. Önerilen yer: `dt/iface/can_frame.hpp` (çerçeve + kurallar) ve `library/common` altında ya da `library/interconnect/can_bus/` altında hat bileşeni.

- **K1** Bir hat işlemi = tam bir CAN çerçevesi (standart/genişletilmiş, veri/uzak, DLC 0..15).
- **K2** Çerçeve vericinin bit süresini taşır; süre, bit doldurma dahil kesin uzunluktan hesaplanır (CRC-15 hesaplanır).
- **K3** SOF anında, o ana kadar teklif edilmiş çerçeveler arasında bit bit hakemlik (ID, SRR/RTR, IDE).
- **K4** ACK yuvasında her düğüm yanıt verir: ACK, yanıt yok (silent/hazır değil), hata bayrağı (etkin/pasif). Sonuç (`FrameOutcome`): geçerli, ACK hatası, bozuk çerçeve.
- **K5** Hata sınırlama (TEC/REC, pasif, bus-off) düğümün işidir; hat yalnız olanı bildirir.
- **K6** Hat ideal; bit içi etkiler modellenmez. Bit hızı farkı, alıcının hata bayrağı olarak sonuçlanır.
- **K7** Düğümün iki soketi: `can_tx` (Offer/Withdraw) ve `can_rx` (Query/FrameStart/FrameEnd), zorunlu `CanFrameExtension`, delay = 0.
- **K8** Hat soketleri bağlanma sırasıyla eşleştirir (k'inci `nodes` = k'inci `to_nodes`).

Yararı: STM32 bxCAN, MCP2515 (SPI), FPGA CAN IP, SocketCAN köprüsü ve test sistemi aynı hatta. Manifest şemasında `protocol: can_frame` ipucu olarak eklenebilir (şema zaten serbest metin kabul ediyor, değişiklik gerekmiyor).

## P-2: SocketCAN köprüsü

`dt::can::SocketCanBridge` kart bağımsız; `library/test/` veya ortak hat bileşeninin yanına taşınabilir. Linux vcan ile canlı denenmedi (geliştirme ortamında AF_CAN yoktu).

## P-3: İşlem seviyesi USB bağlantısı (`usb_txn`)

Yerel: `library/soc/tm4c123/usb/include/dt/usb/usb_txn.hpp`, `usb_txn_tlm.hpp`. Önerilen yer: `dt/iface/usb_txn.hpp`.

- **W1** Bir çağrı = host'un planladığı bir işlem: token (SETUP/OUT/IN) + veri paketi, aygıtın el sıkışması (ACK/NAK/STALL) veya yanıtsızlık (Timeout). IN yanıtı veriyi taşır.
- **W2** Veri değişim bitleri açıktır; tekrar eden OUT paketi ACK'lenip atılır.
- **W3** Hat olayları ayrı çağrılar: ResetStart/ResetEnd, Sof(çerçeve no), Suspend, Resume. Aygıt bağlanmayı (D+) ve uzaktan uyandırmayı bool sinyallerle bildirir.
- **W4** Yalnız tam hız; işlem süresini host ekler.
- **W5** NRZI, bit doldurma, CRC, SE0/J/K modellenmez.
- **W6** Bir host, bir aygıt (hub yok).
- **W7** Host başlatıcı soket, aygıt hedef soket; zorunlu `UsbTxnExtension`.

Yararı: STM32 USB FS/OTG, FPGA USB IP aynı host test ucuyla (`dt::usb::HostStub`, `dt::usb::UsbHost`) sayılabilir.

## P-4: USB host test ucu

`dt::usb::HostStub` (düz C++) ve `dt::usb::UsbHost` (SystemC) kart bağımsız; `library/test/usb_host/` önerilir. Manifesti şimdilik `library/soc/tm4c123/usb/usb_host/manifest.yaml`.

## P-5: sysctl modeline USB PLL saati çıkışı

TM4C123 sysctl manifestinde `usb_clk_en`/`usb_rst` var ama USB PLL (480 MHz VCO / 8 = 60 MHz) çıkışı yok. Öneri: `usbpll_hz` (iface: clock, dir: out), RCC2.USBPWRDN = 1 iken 0. USB modeli `usbclk_hz` girişiyle bunu bekliyor; bağlanmadığında saat çalışıyor sayılıyor (B-8). Bu öneri sysctl modelinin sahibine iletilmeli.

## P-6: Not (ortak katman dışı)

`library/soc/tm4c123/uart/example_board.yaml` YAML olarak ayrıştırılamıyor: akış eşlemesindeki `nvic.irq[5]` gibi köşeli parantezli değerler tırnak istiyor. CAN/USB örneklerinde bu değerler tırnaklandı.
