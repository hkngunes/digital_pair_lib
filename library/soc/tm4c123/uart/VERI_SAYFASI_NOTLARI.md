# TM4C123GH6PM UART: kaynaklar ve varsayımlar

Bu ortamdan TI veri sayfası PDF'ine (SPMS376E, bölüm 14 "UART", s. 893-950) erişilemedi: ti.com proxy tarafından engellendi, web okuyucu yalnızca belgenin ilk 120 bin karakterini (içindekiler) getirdi. Bu yüzden değerler aşağıdaki ikincil kaynaklardan ve hafızadan alındı. **PDF yüklenirse MEM ve U maddeleri tek tek doğrulanmalı.**

## Kaynaklar

| Kod | Kaynak | Ne alındı |
|---|---|---|
| SVD | TI TM4C123GH6PM SVD dosyası; `tm4c123x` 0.9.2 Rust paketi (crates.io) bu dosyadan üretilmiş | Register ofsetleri, bit konumları ve adları, UART0..7 taban adresleri, IRQ numaraları. SVD'deki reset değerleri kullanılmadı (hepsi 0 görünüyor, güvenilmez) |
| TRM | MSP432E4 Teknik Referans Kılavuzu SLAU723A, ti.com belge görüntüleyici sayfa başlıkları (aynı TI UART IP'si) | UARTCTL reset 0x300, UARTIFLS reset 0x12 |
| VAL | J. Valvano, "TM4C123 Hardware Reference Material", Tablo 4.1 (utexas.edu) | UART0 register bitleri (SVD ile tutarlı), UART0 pinleri PA0 = RX, PA1 = TX |
| MEM | TM4C123GH6PM veri sayfası bölüm 14, hafızadan | Aşağıdaki tabloda MEM işaretli her şey |

## Register ve davranış tablosu

| Konu | Değer / davranış | Kaynak |
|---|---|---|
| Taban adresler | UART0 0x4000C000, 1 0x4000D000, 2 0x4000E000, 3 0x4000F000, 4 0x40010000, 5 0x40011000, 6 0x40012000, 7 0x40013000 | SVD |
| NVIC IRQ | UART0 5, UART1 6, UART2 33, UART3 59, UART4 60, UART5 61, UART6 62, UART7 63 | SVD |
| Ofsetler | DR 0x000, RSR/ECR 0x004, FR 0x018, ILPR 0x020, IBRD 0x024, FBRD 0x028, LCRH 0x02C, CTL 0x030, IFLS 0x034, IM 0x038, RIS 0x03C, MIS 0x040, ICR 0x044, DMACTL 0x048, 9BITADDR 0x0A4, 9BITAMASK 0x0A8, PP 0xFC0, CC 0xFC8 | SVD |
| ID registerları | PeriphID4..7 (0xFD0..) = 0; PeriphID0..3 (0xFE0..) = 0x11, 0x00, 0x18, 0x01; PCellID0..3 (0xFF0..) = 0x0D, 0xF0, 0x05, 0xB1. PeriphID0..3 ve PCellID **Kartta doğrulandı (2026-12-25)** (ilk sürüm PeriphID0 = 0x60). F28388D CM'nin UART'ı aynı kodu kullanıyor; onda bu değere bakılmadı | kart |
| Bit alanları | DR: OE 11, BE 10, PE 9, FE 8, DATA 7:0. FR: TXFE 7, RXFF 6, TXFF 5, RXFE 4, BUSY 3, CTS 0. LCRH: SPS 7, WLEN 6:5, FEN 4, STP2 3, EPS 2, PEN 1, BRK 0. CTL: CTSEN 15, RTSEN 14, RTS 11, RXE 9, TXE 8, LBE 7, HSE 5, EOT 4, SMART 3, SIRLP 2, SIREN 1, UARTEN 0. Kesme: 9BIT 12, OE 10, BE 9, PE 8, FE 7, RT 6, TX 5, RX 4, CTS 1. DMACTL: DMAERR 2, TXDMAE 1, RXDMAE 0. 9BITADDR: 9BITEN 15, ADDR 7:0 | SVD |
| Reset değerleri | CTL 0x300 (TXE, RXE), IFLS 0x12. IFLS **Kartta doğrulandı (2026-12-25)** | TRM + MEM |
| | FR 0x90, 9BITAMASK 0xFF, PP 0x3 (9 bit ve akıllı kart desteği), diğerleri 0 | MEM |
| FIFO | TX 16x8, RX 16x12 (veri + 4 hata biti). FEN=0 iken 1 karakterlik tutucu | MEM |
| Baud | BRD = UARTSysClk / (ClkDiv x Baud), ClkDiv = 16 (HSE=1 ise 8), BRD = IBRD + FBRD/64. IBRD/FBRD ancak LCRH yazılınca etkin olur | MEM |
| UART saati | UARTCC.CS: 0x0 sistem saati, 0x5 PIOSC (16 MHz), diğerleri ayrılmış | MEM |
| Stick parite | PEN=SPS=1: EPS=1 ise parite biti 0, EPS=0 ise 1 | MEM |
| FIFO seviyeleri | IFLS 0..4 = 1/8, 1/4, 1/2, 3/4, 7/8 (2, 4, 8, 12, 14 giriş) | MEM |
| TX kesmesi | FIFO açıkken: TX FIFO tetik seviyesinden geçerek o seviyeye veya altına inince (geçiş tabanlı). Tetik seviyesinin üstüne yazılınca veya ICR ile temizlenir. FIFO kapalıyken: tutucu boşalınca; tek yazma temizler. EOT=1: son stop biti dahil her şey gönderilince | MEM |
| RX kesmesi | RX FIFO tetik seviyesine ulaşınca; seviyenin altına inene kadar okununca temizlenir. FIFO kapalıyken her karakterde | MEM |
| Zaman aşımı | RX FIFO boş değil ve 32 bit süresi yeni veri yok; FIFO tamamen okununca veya ICR ile temizlenir | MEM |
| Hatalar | FE/PE/BE karakterle FIFO'ya yazılır; RSR son okunan karakterin hatasını gösterir; ECR'ye herhangi bir yazma temizler. Break: hat tam bir çerçeveden uzun süre 0 | MEM |
| Overrun | FIFO doluyken gelen karakter kaybolur; OE hemen RSR ve RIS'te set olur | MEM |
| Devre dışı bırakma | Gönderim ortasında UARTEN=0: mevcut karakter tamamlanır, sonra durur. Yapılandırma değişmeden önce UARTEN temizlenmeli (bölüm 14.4) | MEM |
| FEN temizleme | TX FIFO'yu boşaltır (bölüm 14.4, başlatma adımı 3) | MEM |
| BUSY | TX FIFO boş değilken veya kaydırıcı çalışırken 1; son stop biti gidince 0 | MEM |
| Stop biti | Alıcı yalnız ilk stop bitini denetler | MEM |
| 9 bit mod | 9BITEN=1: parite yerindeki bit adres niteleyicisi; alıcı parite denetimi yapmaz. Adres, (alınan AND MASK) = (ADDR AND MASK) ise eşleşir; eşleşmeyen adresten sonraki veri atılır. Eşleşmede 9BITRIS | MEM |
| Akış kontrolü | U1RTS/U1CTS pinleri yalnız UART1'de. CTSEN=1 iken CTS kalkıksa gönderim bekler; FR.CTS = CTS etkin | MEM |
| Saat kapısı | RCGCUART biti 0 iken registera erişim bus fault. **Kartta doğrulandı (2026-12-25)** (UART2, CFSR 0x8200) | MEM, kart |

## Varsayımlar (U: UART, V: sanal COM portu)

| No | Varsayım | Neden / risk |
|---|---|---|
| U-1 | RX kesmesi FIFO seviyesi aşıldıktan sonra gelen her karakterde yeniden set edilir (yalnız geçişte değil). ICR ile temizlenip veri bırakılırsa bir sonraki karakter kesmeyi yeniden üretir | PL011 böyle; yazılımın kesme kaçırıp takılmasını önler. Gerçek çip yalnız geçişte set ediyorsa bu model daha "affedici" olur |
| U-2 | IBRD = 0 geçersiz bölücüdür: hiçbir şey gönderilmez/alınmaz, `invalid_baud` uyarısı | PL011 belgesinde böyle; TM4C için doğrulanmadı |
| U-3 | Break alındığında FIFO'ya veri 0 ile BE ve FE birlikte yazılır | **Kartta doğrulandı (2026-12-25)**: break sonrası DR = 0xD00 (OE, BE, FE) test yazılımının dizisinde model ile aynı |
| U-4 | Alıcı yalnız ilk stop bitini örnekler | MEM ile aynı, PDF'te doğrulanmalı |
| U-5 | Overrun'dan sonra FIFO'ya yazılan ilk karakterin OE biti 1'dir | PL011'e dayanır, doğrulanmadı |
| U-6 | Boş RX FIFO'dan DR okuması 0 döner, RSR değişmez | Belirsiz (veri sayfası "tanımsız" diyebilir) |
| U-7 | Zaman aşımı 32 bit süresi, alıcının kendi baud'uyla, son alınan karakterin sonundan sayılır; ICR ile temizlenip FIFO'da veri bırakılırsa yeni karakter gelene kadar yeniden tetiklenmez. HSE=1 iken farklı bir süre olup olmadığı bilinmiyor | rx_timeout_bits parametresiyle değiştirilebilir |
| U-8 | Dolu TX FIFO'ya yazma kaybolur (`tx_overflow` uyarısı) | PL011 davranışı |
| U-9 | FEN 1->0 yalnız TX FIFO'yu boşaltır, RX FIFO içeriği kalır | Veri sayfası başlatma adımı yalnız TX'ten söz ediyor |
| U-10 | RTSEN=1 iken RTS, RX FIFO tetik seviyesinin altındayken etkin (0), seviyeye ulaşınca kalkık. CTS pini bağlı değilse etkin sayılır | Doğrulanmadı |
| U-11 | Geri döngüde (LBE) TX iç olarak RX'e gider, dış TX hattı boşta (1) kalır, RX pini yok sayılır | PL011'e dayanır, doğrulanmadı |
| U-12 | 9 bit modda eşleşen adres baytı da FIFO'ya yazılır | Doğrulanmadı; yanlışsa adres baytı atılmalı |
| U-13 | µDMA istekleri basitleştirildi: RX tek istek = RXDMAE ve FIFO boş değil (DMAERR=1 ve hata kesmesi varken durur), TX = TXDMAE ve FIFO dolu değil. Burst istekleri yok | µDMA modeli gelince gözden geçirilmeli |
| U-14 | Ayrılmış ofsetler varsayılan olarak 0 okunur, yazma yok sayılır; `reserved_access: fault` ile bus fault | GPIO modeliyle (G-10) aynı karar |
| U-15 | Sinyal seviyesinde alıcı bit ortasından tek örnek alır (gerçek çip 16x aşırı örnekleme ile çoğunluk oyu yapar). Çerçeve seviyesinde gönderenin dalga biçimi aynı şekilde örneklenir | Yazılım testi için yeterli; gürültü modellenmiyor |
| U-16 | IrDA SIR (SIREN) çerçeve seviyesinde normal UART gibi davranır (darbe biçimi yok); ISO 7816 (SMART) modellenmedi, `unsupported_feature` uyarısı | Kapsam dışı |
| U-17 | Saat kapısı yalnız register erişimini etkiler; RCGCUART kapatılınca devam eden gönderim durmaz | Basitleştirme |
| V-1 | ICDI'nin RXD girişinde zayıf pull-up var: PA1 sürülmediğinde (pin ayarı yapılmamış) hat boşta 1 kalır, PC'ye çöp gitmez | Gerçek ICDI devresine bakılmadı |
| V-2 | ICDI, PC'de seçilen baud'u kendi UART'ına uygular; model bunun yerine `baud: 0` (otomatik) ile kartın hızını benimser | Gerçekte yanlış terminal ayarı bozuk veri verir; bunu denemek için `baud` sabit verilir |

## PDF gelince bakılacak yerler

1. Tablo 14-3 (register haritası): reset değerleri, özellikle FR, 9BITAMASK, PP, ID registerları.
2. Bölüm 14.3.2 (baud) ve 14.3.6-14.3.7 (FIFO ve kesmeler): U-1, U-7 (HSE ile süre), U-8.
3. UARTDR ve UARTRSR açıklamaları: U-3, U-5, U-6.
4. Bölüm 14.3.4 (9 bit mod): U-12. Bölüm 14.3.3 (akış kontrolü): U-10.
5. Bölüm 14.4 (başlatma): FEN temizlemenin RX'e etkisi (U-9).
