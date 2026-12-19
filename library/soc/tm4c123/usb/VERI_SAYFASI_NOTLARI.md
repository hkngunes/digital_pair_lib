# TM4C123GH6PM USB0: kaynaklar ve varsayımlar

Veri sayfası PDF'ine (SPMS376E, bölüm 18 "Universal Serial Bus Controller") ve Mentor MUSB kılavuzuna bu ortamdan erişilemedi. **MEM, MUSB ve B-n maddeleri PDF ile doğrulanmalı.**

## Kaynaklar

| Kod | Kaynak | Ne alındı |
|---|---|---|
| SVD | TI TM4C123GH6PM SVD, `tm4c123x` 0.9.2 (crates.io) | Ofsetler, bit adları, taban 0x40050000, IRQ 44 |
| TW | TivaWare `inc/hw_usb.h`, `driverlib/usb.c` (GitHub aynası) | Bit maskeleri; sürücünün erişim kalıpları: HWREGB/HWREGH, CSRL0'a okuma-değiştirme-yazma (`|= STALL \| RXRDYC`, `&= ~STALLED`), `USB_O_COUNT0 + ep` = RXCOUNTn, `USB_O_FIFO0 + (ep >> 2)` = FIFOn, `USBDevMode` = GPCS 0x3, `USBIntStatusControl` IS + EPCISC + IDVISC okur |
| MUSB | Mentor MUSBMHDRC davranışı, hafızadan | EP0 durum makinesi, okununca silinen kesmeler, SendStall'un kendiliğinden silinmesi, çift tampon |
| USB | USB 2.0 bölüm 8-9 | İşlem, veri değişim bitleri, kontrol aktarımı aşamaları, standart istekler |
| MEM | TM4C123 veri sayfası bölüm 18, hafızadan | Reset değerleri |

## Register ve davranış tablosu

| Konu | Değer / davranış | Kaynak |
|---|---|---|
| Reset değerleri | POWER 0x20, TXIE 0xFFFF, RXIE 0xFFFE, IE 0x06, CONTIM 0x5C, VPLEN 0x3C, FSEOF 0x77, LSEOF 0x72, GPCS 0x1, PP 0x10D0, diğerleri 0 | MEM |
| Erişim | Register'lar 8/16 bit, bayt ofsetinde; 32 bitlik erişim ardışık register'ları birlikte okur/yazar | SVD, TW |
| Kesme durumu | TXIS, RXIS, IS okununca silinir (bayt bayt) | MUSB |
| EP0 kesmesi | SETUP veya OUT veri paketi geldi; IN paketi gitti; STALL gönderildi; SETEND; durum aşaması bitti | MUSB |
| IN uç noktası kesmesi | Paket gönderildi (TXRDY temizlendi) veya STALL gönderildi | MUSB |
| OUT uç noktası kesmesi | Paket alındı (RXRDY) veya STALL gönderildi | MUSB |
| SendStall | EP0'da tek STALL el sıkışmasından sonra kendiliğinden silinir, STALLED = 1. EP1..7'de STALL biti yazılım silene kadar kalır | MUSB |
| Hat reset'i | FADDR = 0, uç nokta durumları, FIFO'lar ve değişim bitleri sıfır, IS.RESET | MUSB |

## Varsayımlar

| No | Varsayım |
|---|---|
| B-1 | Yalnız aygıt modu. GPCS host modu isterse `unsupported_feature` olayı; DEVCTL.HOST/SESSION yazmaları etkisiz |
| B-2 | EP0 aşaması SETUP'ın bmRequestType ve wLength alanlarından izlenir (gerçek MUSB paketi ayrıştırmaz, yazılımın DATAEND'ine bakar). Host'un erken durum aşaması SETEND üretir |
| B-3 | CSRL0.DATAEND, durum aşaması bitene kadar 1 okunur |
| B-4 | SETUP her zaman ACK'lenir, EP0 alma tamponunun üzerine yazar; önceki aktarım bitmemişse SETEND = 1 |
| B-5 | EP0 STALL'u yalnız veri/durum aşamasındaki IN/OUT'a uygulanır, SETUP her zaman kabul edilir |
| B-6 | Hat reset'i TXCSRH/RXCSRH'yi siler ve TXIE/RXIE'yi reset değerine döndürür |
| B-7 | DEVCTL: VBUS varken 0x99 (DEV, VBUS geçerli, SESSION), yokken 0x80 |
| B-8 | `usbclk_hz` bağlı değilse USB saati çalışıyor sayılır; 0 olunca cihaz ayrılır ve yanıt vermez. TivaWare'in USB PLL ayarı (sysctl RCC2.USBPWRDN) bu porta sysctl modelinden bağlanmalı |
| B-9 | Ayrılmış ofsetler (TM4C129'a özgü 0x200 DMA bloğu, LPM, PC, CC dahil) varsayılan RAZ/WI |
| B-10 | USBPP = 0x10D0 (16 uç nokta, OTG, PHY var) hafızadan |
| B-11 | Çift tampon (DPB): ilk paketten sonra ikinci tampon boşsa TXRDY hemen silinir ve IN kesmesi gelir; OUT'ta bir paket boşaltılınca sıradaki paket için yeniden RX kesmesi gelir |
| B-12 | UNDRN yalnız izokron IN uç noktasında NAK'lenen IN'de set olur |
| B-13 | FIFO RAM'inde (FIFOADD) çakışma denetlenmez; FIFOSZ yüklenebilecek baytı sınırlar, uzun OUT paketleri kesilir (`packet_too_long`) |
| B-14 | Yanlış değişim bitli OUT paketi ACK'lenir ve atılır; IN'de host'un ACK'i hep gelmiş sayılır |
| B-15 | Askıdayken gelen herhangi bir işlem cihazı uyandırır (IS.RESUME) |
| B-16 | İşlem b_transport içinde anında yanıtlanır; hat süresini host ekler (tam hız 12 Mbit/s yaklaşık) |

## Doğrulama durumu

- `tests/test_core.cpp` (9 test) ve `tests/test_sc.cpp` bu ortamda geçti. Testlerdeki aygıt yazılımı (`tests/fw_usb_device.hpp`) TivaWare usblib/driverlib'in register erişimlerini taklit eden bir test yazılımıdır; CDC-ACM ve HID olarak sayılır, veri aktarır, STALL, askı/uyanma ve uzaktan uyandırma denenir.
- Gerçek TivaWare usblib (`usb_dev_serial` gibi) binary'si ile deneme yapılmadı: Cortex-M4F çekirdeği, NVIC ve sysctl birleştirilince yapılmalı. Bu, modelin MUSB yorumundaki (B-2, B-3, B-11) farkları ortaya çıkarır.
