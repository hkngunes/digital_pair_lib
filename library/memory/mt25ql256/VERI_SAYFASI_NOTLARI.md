# MT25QL256 veri sayfası notları

Kaynak: Micron, *256Mb, 3V Multiple I/O Serial Flash Memory* (MT25QL256ABA), Rev. H (10/16) ve Rev. I (07/17). Tablo numaraları bu revizyonlara göredir. PDF depoya konmadı: bu çalışma ortamından dağıtıcı sitelerinin PDF'leri indirilemedi, değerler veri sayfasının metninden okundu. Metnin yazma/silme süreleri tablosuna (Table 49), açılış zamanlamasına (Table 40) ve işlem izin tablosuna (Table 37) ulaşılamadı; bu değerler `[DM]` diye işaretli ve PDF ile karşılaştırılmalı.

## Parça numarası

`MT25QL256ABA8ESF-0SIT`: MT (Micron), 25Q (SPI NOR), L (2.7–3.6 V), 256 (256 Mb), A (tek kalıp, tek S#), B (2. nesil), A (kalıp revizyonu A), 8 (RESET# ve HOLD# pini), E (64 KB sektör, 4 KB ve 32 KB alt sektör), SF (16 pinli SOP2, 300 mil), 0 (standart güvenlik), S (standart), IT (-40..85 °C). Ordering Information.

## Veri sayfasından alınan değerler

| Konu | Değer | Kaynak |
|---|---|---|
| Bellek düzeni | 512 adet 64 KB sektör, her biri 16 × 4 KB ve 2 × 32 KB alt sektör; adres 0000000h..1FFFFFFh; sayfa 256 bayt; OTP 64 bayt | Memory map, Table 3 |
| Kimlik | 20h (Micron), BAh (3 V), 19h (256 Mb), 10h (kalan bayt), uzatılmış kimlik, 00h (standart), 14 bayt UID | Table 21/22 |
| Uzatılmış kimlik | bit 6 = 2. nesil, bit 5 = BP şeması, bit 3 = HOLD#/RESET#, bit 2 = ek RESET# pini, bit 1:0 = 00. Seçenek 8 için 44h (bit 6 ve bit 2) | Table 22 |
| Komut seti | Tüm opcode'lar, protokoller (genişletilmiş/dual/quad), adres baytı, varsayılan dummy sayısı | Table 19 |
| Dummy varsayılanları | FAST READ 8/8/10, 3Bh 8/8, BBh 8/8, 6Bh 8/–/10, EBh 10/–/10, DTR okumalar 6..8, E7h 4, SFDP 8, OTP okuma 8/8/10 | Table 19 |
| En yüksek SCLK | 133 MHz STR, 90 MHz DTR; dummy sayısına göre okuma sınıfı başına tablo | Features, Table 10/11 |
| Durum registerı | bit 7 SRWD, bit 6 BP3, bit 5 TB, bit 4:2 BP2..0, bit 1 WEL, bit 0 WIP; 7:2 kalıcı | Table 5 |
| Bayrak durum registerı | bit 7 hazır, 6 silme askıda, 5 silme hatası, 4 yazma hatası, 2 yazma askıda, 1 koruma hatası, 0 adresleme (1 = 4 bayt). Açılışta 0 (bit 7 hariç) | Table 7 |
| NVCR | 15:12 dummy, 11:9 açılışta XIP, 8:6 sürücü gücü, 5 DTR, 4 reset/hold, 3 quad, 2 dual, 1 128 Mb segment (1 = alt), 0 adres baytı (1 = 3 bayt). Fabrika FFFFh | Table 8 |
| VCR | 7:4 dummy (0000 = 1111 = varsayılan), 3 XIP (0 = açık), 2 ayrılmış 0, 1:0 sarma (11 = sürekli). Varsayılan FBh | Table 9 |
| EVCR | 7 quad, 6 dual, 5 DTR (0 = açık), 4 reset/hold, 3 ayrılmış 1, 2:0 sürücü gücü. Varsayılan FFh. Değişiklik hemen geçerli, açılış ve sıfırlamada NVCR'ye döner | Table 10 |
| Genişletilmiş adres registerı | bit 0 = A24 (0 = alt 128 Mb), 7:1 ayrılmış. 4 bayt modunda yok sayılır. Açılış değeri NVCR bit 1'den | Table 12 |
| Koruma tablosu | BP3..0 = n > 0 ise 2^(n-1) sektör; TB = 0 üstten (511'den aşağı), TB = 1 alttan; n ≥ 10 tümü | Table 4 |
| READ | Son bayttan sonra 0'dan devam eder; 128 Mb sınırında durmaz, EAR değişmez | READ MEMORY |
| PAGE PROGRAM | 1..256 bayt; sayfa sonunu geçen veri aynı sayfanın başına sarar. Sayfa silinemez | PAGE PROGRAM |
| WEL | Açılışta 0; WRITE ENABLE gerekir (Table 19 not 8). İşlem bitince başarılı ya da değil temizlenir; korunan sektöre komutta (Rev. I) WEL 1 kalır, FSR bit 1 ve 4 (silmede 5) kurulur | WRITE ENABLE, PROGRAM |
| BULK ERASE | Yalnız durum registerının koruma bitleri 0 iken çalışır | ERASE |
| SRWD + W# | SRWD = 1 ve W# düşükken WRITE STATUS REGISTER çalışmaz | Hardware protection |
| CLEAR FLAG STATUS | Hata bitlerini (5, 4, 1) temizler; WRITE DISABLE koruma hatasından sonra WEL'i temizlemez | Table 24 |
| Eksik komut | S# komut kodu ya da veri baytı tamamlanmadan yükselirse komut çalışmaz, WEL değişmez | PROGRAM |
| RESET | 66h sonra 99h; WRSR ve WRNVCR sürerken 66h kabul edilmez; yazma/silme kesilir | RESET ENABLE/MEMORY |
| Yazma/silme sırasında | READ ID çözülmez, süren işlem etkilenmez | READ ID |

## Bu ortamda okunamayan değerler [DM]

Micron MT25Q ailesinin yayımlanmış değerleri kullanıldı; Table 49 ile karşılaştırılmalı.

| Değer | Tipik | En çok |
|---|---|---|
| tW (WRITE STATUS REGISTER) | 1.3 ms | 8 ms |
| tWNVCR | 0.2 s | 1 s |
| tPP (256 bayt) | 0.12 ms | 1.8 ms |
| 4 KB alt sektör silme | 50 ms | 400 ms |
| 32 KB alt sektör silme | 0.1 s | 1 s |
| 64 KB sektör silme | 0.15 s | 1 s |
| Toplu silme (256 Mb) | 153 s | 460 s |
| Askıya alma gecikmesi | 30 µs | — |
| tDP / tRDP | 3 µs / 30 µs | — |

## Model varsayımları

Veri sayfasının açıkça söylemediği ya da modelin bilerek basitleştirdiği yerler. Kodda `[F-n]` diye geçer.

| No | Varsayım |
|---|---|
| F-1 | Durum registerının kalıcı bitleri (BP, TB, SRWD) yeni parçada 0 kabul edildi (veri sayfası BP için varsayılan yazmıyor); `status_nv` parametresiyle değiştirilir. |
| F-2 | Fabrika UID'si (READ ID bayt 7..20) parçaya özgüdür; model `uid` parametresinden alır, verilmezse 0. |
| F-3 | READ ID 20. bayttan sonra 00h döner. |
| F-4 | 4 bayt adreste A[31:25] yok sayılır. |
| F-5 | VCR'deki dummy sayısı ve 16/32/64 bayt sarma, dummy'li hızlı okumalara ve OTP okumaya uygulanır; READ (03h/13h), SFDP (sabit 8) ve E7h (sabit 4) etkilenmez. |
| F-6 | DTR protokolünde (EVCR bit 5 = 0) komut kodu da iki kenarda gider. Register okumaları (05h, 70h, B5h, 85h, 65h, C8h) dual ve quad protokolde de kabul edilir; okunan tablo bunları yalnız 1-0-1 gösteriyordu, ama quad modda durum yoklaması gerçek sürücülerin kullandığı yoldur. |
| F-7 | 35h EVCR bit 7'yi 0 yapar, F5h bit 7 ve 6'yı 1 yapar (genişletilmiş SPI'ye dönüş). |
| F-8 | NVCR iki bayt, önce düşük bayt (yazma ve okuma); okumada iki bayt tekrarlanır. Micron'un öbür SPI NOR belgelerindeki kural; bu revizyonda tablodan okunamadı. |
| F-9 | SRWD ve W# yüzünden çalışmayan WRSR bayrak kurmaz, WEL değişmez. |
| F-10 | NVCR bit 11:9 açılışta XIP seçiyorsa ilk S# düşük dönemi o komutun adres evresiyle başlar; VCR bit 3 = 0. |
| F-11 | Sıfırlamayla kesilen yazma/silme diziyi değiştirmez (gerçek parçada içerik bozuk olabilir); `operation_aborted` olayı yayınlanır. |
| F-12 | Bir sayfaya 256 bayttan fazla veri gelirse son 256 bayt yazılır (Micron SPI NOR ailesi kuralı). `fail_next_operation()` ile başarısız yapılan işlem diziyi değiştirmez. Yazma süresi bayt sayısından bağımsız tPP. |
| F-13 | Uçucu kilit baytı: bit 0 yazma kilidi, bit 1 kilit aşağı (açılışa kadar değişmez, değiştirme denemesi FSR bit 1). Kalıcı kilit okuması kilitliyse 00h, değilse FFh. Toplu silme kilitli sektör varsa da reddedilir. Kalıcı kilit yazma süresi tPP, silme süresi 64 KB silme süresi. |
| F-14 | Uçucu kilit bitleri açılış ve sıfırlamada 0. |
| F-15 | OTP 64 bayt + 64. adreste denetim baytı, bit 0 = 0 kilitler. Adresler 65'e göre sarar. Kilitliyken yazma FSR bit 4 ve 1'i kurar. |
| F-16 | SFDP: JESD216 (rev 1.0) başlığı ve 9 DWORD'luk temel tablo, komut tablosundan yazıldı. Gerçek parçanın SFDP'si daha çok tablo içerir. Mod saatleri dummy sayısının içinde verildi (mode clocks = 0). |
| F-17 | tDP ve tRDP boyunca gelen komutlar yok sayılır. |
| F-18 | Askıdayken okumalar, WREN/WRDI, CLEAR FSR, RESUME, sıfırlama, uçucu kilit yazma ve (yalnız silme askıdayken) PAGE PROGRAM kabul edilir. Askıdaki silme bölgesine yazma koruma hatası verir. En çok bir silme ve bir yazma askıda olabilir; RESUME önce yazmayı sürdürür. |
| F-19 | Parola koruması, sektör koruma registerı, global freeze, CRC, genel amaçlı okuma registerı ve arayüz etkinleştirme modellenmedi: komut tanınır, `not_modeled` olayı yayınlanır, yok sayılır. |
| F-20 | HOLD# yalnız olay olarak bildirilir; pin seviyesinde (SCLK/DQ telleri) SPI modellenmedi, yalnız çerçeve seviyesi. |
| F-21 | Uçucu register yazmaları (81h, 61h, C5h) WEL ister, anında biter ve WEL'i temizler. |
| F-22 | Yazma/silme sürerken yalnız 05h, 70h, 75h ve sıfırlama çözülür; ötekiler `command_ignored` (busy) olur. Table 37 okunamadı. |
