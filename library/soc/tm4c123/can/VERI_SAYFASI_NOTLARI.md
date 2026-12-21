# TM4C123GH6PM CAN: kaynaklar ve varsayımlar

Veri sayfası PDF'ine (SPMS376E, bölüm 17 "Controller Area Network") bu ortamdan erişilemedi. Değerler aşağıdaki kaynaklardan; **MEM ve C-n maddeleri PDF ile tek tek doğrulanmalı.**

## Kaynaklar

| Kod | Kaynak | Ne alındı |
|---|---|---|
| SVD | TI TM4C123GH6PM SVD, `tm4c123x` 0.9.2 Rust paketi (crates.io) | Ofsetler, bit adları/konumları, CAN0 0x40040000, CAN1 0x40041000, IRQ 39/40. SVD reset değerleri 0 görünüyor, kullanılmadı |
| TW | TivaWare `inc/hw_can.h`, `driverlib/can.c` (GitHub aynası, TI BSD tarzı lisans) | Bit maskeleri (SVD ile aynı), sürücünün register dizileri: CANInit, CANBitRateSet, CANMessageSet/Get, CANIntClear, CANStatusGet |
| BOSCH | Bosch C_CAN kullanıcı kılavuzu, hafızadan | IF aktarım kuralları, uzak çerçeve durumları, FIFO, DAR |
| CAN | ISO 11898 / CAN 2.0B | Çerçeve biçimi, bit doldurma, CRC-15 (0x4599), hakemlik, hata sınırlama kuralları |
| MEM | TM4C123 veri sayfası bölüm 17, hafızadan | Aşağıda MEM işaretliler |

## Register ve davranış tablosu

| Konu | Değer / davranış | Kaynak |
|---|---|---|
| Reset değerleri | CTL 0x1 (INIT), BIT 0x2301 (16 MHz'de 1 Mbit/s), IFnCRQ 0x1, IFnMSK1/2 0xFFFF, diğerleri 0 | MEM |
| Bit zamanı | ön bölücü = (BRPE<<6 \| BRP) + 1; bit = 1 + (TSEG1+1) + (TSEG2+1) tq; saat = sistem saati | MEM, TW (CANBitRateSet) |
| BIT/BRPE yazma | Yalnız CTL.INIT = CTL.CCE = 1 iken; aksi halde yok sayılır (`config_ignored` olayı) | MEM |
| TST | Yalnız CTL.TEST = 1 iken yazılır; TEST temizlenince TST sıfırlanır. RX biti CANnRX'i gösterir (modelde boşta 1) | MEM, C-9 |
| Mesaj no | MNUM 0 = nesne 32; 0x21..0x3F = 1..31 | MEM |
| IF yazma | Seçilen kısımlar nesneye kopyalanır; CMSK.TXRQST = 1 ise MCTL.TXRQST yok sayılıp TXRQST set edilir | BOSCH |
| IF okuma | CLRINTPND/NEWDAT nesnede silinir; IF'ye kopyalanan MCTL silinmeden önceki değeri gösterir | BOSCH |
| Gönderim önceliği | En düşük numaralı MSGVAL & TXRQST nesnesi (ID'den bağımsız) | BOSCH |
| Alım | İlk eşleşen nesne. EOB=0 ve NEWDAT=1 ise sonraki eşleşene geçer (FIFO); EOB=1 ve NEWDAT=1 ise üzerine yazar, MSGLST=1. ID, IDE, DLC, veri saklanır; RXIE ise INTPND | BOSCH |
| Maske | UMASK=0: ID ve IDE tam eşleşmeli. UMASK=1: MSK bitleri 1 olan ID bitleri karşılaştırılır; MXTD=1 ise IDE de. Standart çerçevede ID17..0 karşılaştırılmaz | BOSCH, TW |
| RXOK | Filtre sonucundan bağımsız, her geçerli alınan çerçevede | BOSCH |
| Kesme | CANINT: durum kesmesi (0x8000) öncelikli, sonra en düşük INTPND nesnesi. Hat = CTL.IE & CANINT≠0. SIE: TXOK/RXOK/LEC güncellemesi; EIE: BOFF veya EWARN değişimi. CANSTS okuması durum kesmesini siler | MEM, BOSCH |
| Hata sayaçları | Verici: başarı -1, hata +8 (error passive iken ACK hatası sayılmaz). Alıcı: başarı -1 (127 üstündeyse 120), hata +1. EWARN ≥96, EPASS ≥128, BOFF TEC>255 → INIT=1 | CAN, MEM |

## Varsayımlar

| No | Varsayım |
|---|---|
| C-1 | Reset (SRCAN) mesaj RAM'ini silmez (gerçek donanımda içerik tanımsız kalır; TivaWare CANInit siler). Güç açılışında modelde 0 |
| C-2 | IF aktarımı anında biter, CRQ.BUSY hiç 1 okunmaz (gerçekte 3-6 CAN saati). Sürücülerin bekleme döngüleri hemen çıkar |
| C-3 | Bit hızı uyumu: alıcının bit süresi vericininkinden `bitrate_tolerance` (varsayılan %1) fazla farklıysa alıcı stuff hatası görür ve hata bayrağı gönderir (error active ise çerçeve herkes için bozulur) |
| C-4 | Veri çerçeveleri yalnız DIR=0, uzak çerçeveler yalnız DIR=1 nesnelere gider; MDIR ayrıca kullanılmaz. DIR=1 nesnede: RMTEN=1 → TXRQST; RMTEN=0, UMASK=1 → ID/DLC saklanır, NEWDAT; RMTEN=0, UMASK=0 → yok sayılır |
| C-5 | INIT temizlendikten sonra düğüm 11 bit süresi sonra hatta katılır (hattın boş olduğu varsayılır) |
| C-6 | Bus-off kurtarma: INIT temizlendikten 128 x 11 bit süresi sonra (hat boş varsayımı); LEC = Bit0 |
| C-7 | DAR=1: hata da hakemlik kaybı da yeniden göndermez, TXRQST temizlenir |
| C-8 | Loopback: çerçeve içeride alınır, ACK gerekmez; **gerçek hatta konmaz** (gerçek çipte CANnTX'te görünür). Silent+loopback de aynı |
| C-9 | TST.RX okuması 1 (çekinik) döner; bit seviyesi yok |
| C-10 | SocketCAN köprüsü DLC 9..15'i 8 olarak iletir; CAN FD çerçeveleri (K9) Linux'a iletilmez (yalnız klasik SocketCAN) |
| C-11 | Ayrılmış ofsetler varsayılan olarak RAZ/WI (`reserved_access: fault` ile bus fault) |
| C-12 | ACK kararı SOF anında alınır; çerçeve sürerken alıcının durumu değişirse sonuç değişmez. Hata çerçevelerinin süresi yaklaşık (hata CRC sınırlayıcısında varsayılır) |

## Doğrulama durumu

- `tests/test_core.cpp` (16 test) ve `tests/test_sc.cpp` bu ortamda geçti (g++ 13, SystemC 2.3.4).
- `tests/test_tivaware.cpp`: TI driverlib `can.c` değiştirilmeden host'ta derlenip modele bağlanacak şekilde yazıldı (`tests/tivaware_shim/inc/hw_types.h`). Bu ortamda indirilen üçüncü taraf kodunu çalıştırma izni olmadığı için **derlenmedi ve çalıştırılmadı**. Çalıştırmak için: `cmake -DDT_TIVAWARE_DIR=/yol/TivaWare ...`.
- Çekirdek testlerindeki yardımcılar (`can_init`, `msg_set`, `msg_get`) TivaWare'in register dizilerinin birebir kopyasıdır.
