# QEI: kaynaklar ve varsayımlar

## Kaynaklar (okunan)
- TivaWare `inc/tm4c123gh6pm.h`: QEI0 0x4002C000, QEI1 0x4002D000, register ofsetleri, bit alanları,
  vektörler (QEI0 IRQ 13, QEI1 IRQ 38).
- TivaWare `inc/hw_qei.h`, `driverlib/qei.c`: kullanım (LOAD = periyot - 1, VELDIV kodları).
- TivaWare `driverlib/pin_map.h`: PhA0 PD6/PF0, PhB0 PD7/PF1, IDX0 PD3/PF4, PhA1 PC5, PhB1 PC6, IDX1 PC4 (kod 6).
- Veri sayfası (SPMS376E bölüm 22) bu ortamdan okunamadı.

## Varsayımlar
| No | Varsayım |
|---|---|
| Q-1 | Bütün register reset değerleri 0. **Kartta doğrulandı (2026-12-25)**: CTL, MAXPOS, LOAD. |
| Q-2 | İleri = PhA, PhB'nin önünde (00, 10, 11, 01). STAT.DIRECTION 1 = geri. Başlangıç yönü ileri. |
| Q-3 | Saat/yön modunda PhB = 1 geri. CAPMODE 0: PhA yükselen kenarı, 1: iki kenar sayılır. |
| Q-4 | POS iki uçta da sarar (MAXPOS -> 0, 0 -> MAXPOS), RESMODE = 1 iken de. |
| Q-5 | Hız COUNT'u yönden bağımsız sayılan kenarları ön bölücüden sonra sayar; periyot LOAD + 1 saat. |
| Q-6 | İki faz aynı anda değişirse faz hatası (sayım yok). STAT.ERROR, ISC'ye ERROR yazılınca silinir. |
| Q-7 | RESMODE = 1: IDX yükselen kenarı (INVI'den sonra) POS'u her iki yönde 0 yapar. |
| Q-8 | Filtre: giriş 3 örnek boyunca sabit kalmalı, örnek aralığı FILTCNT + 2 saat. |
| Q-9 | INVA/INVB/INVI/SWAP değişimi kenar sayılmaz. |
| Q-10 | LOAD yazımı bir sonraki yeniden yüklemede geçerli; ENABLE ve VELEN birlikte açılınca zamanlayıcı baştan başlar. |
| Q-11 | STALLEN (hata ayıklayıcı durdurması) modellenmedi. |
| Q-12 | TIMER kesmesi periyot sonunda, SPEED güncellendiği anda kurulur. |
| Q-13 | TIME 0'dan LOAD'a **yukarı** sayar. **Kartta doğrulandı (2026-12-25)**: 80 MHz'te 50 µs'de 1 -> 4064 (ilk sürüm aşağı sayıyordu). Zamanlayıcı kapalıyken modelde 0 okunur; kartta bakılmadı. |

## Açık: ENABLE anında konum
Kartta QEI0, girişleri hiçbir bacağa bağlanmadan açıldığında POS 123'te kalmadı (kayıt: `boards/ek_tm4c123gxl/logs/kart_core_2026-12-25_v1.0.log`).
Test yazılımı 1.0 yeni değeri yazdırmıyordu; tek mi adım, sürekli sayım mı bilinmiyor. Modelde POS 123'te kalıyor ve
**tahmine göre değiştirilmedi**. Sürüm 1.1 POS, STAT ve RIS değerlerini `qei.pos_enable`, `qei.stat_enable`,
`qei.ris_enable` olarak yazdırıyor; yeni kart kaydı gelince bu madde kapanır.

## Kartta doğrulama önerisi
LaunchPad'de PD6/PD7'ye bir enkoder (ya da iki GPIO çıkışından üretilen kuadratür) bağlayıp
POS, STAT ve SPEED değerlerini emülatörle karşılaştırmak Q-2..Q-7'yi kapatır.
