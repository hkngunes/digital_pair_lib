# PWM: kaynaklar ve varsayımlar

## Kaynaklar (okunan)
- TivaWare `inc/tm4c123gh6pm.h`: taban adresler (PWM0 0x40028000, PWM1 0x40029000), tüm register
  ofsetleri ve bit alanları, kesme vektörleri (IRQ = vektör - 16).
- TivaWare `inc/hw_pwm.h`, `driverlib/pwm.c`, `driverlib/pwm.h`: kullanım anlamı
  (aşağı sayımda LOAD = periyot - 1, yukarı/aşağıda LOAD = periyot / 2, CMP = LOAD - genişlik,
  `PWMGenConfigure`'ın GENA/GENB varsayılanları).
- TivaWare `driverlib/pin_map.h` (PART_TM4C123GH6PM): pinler ve PCTL kodları.
- Kaynak kopyası: github.com/yuvadm/tiva-c. TI veri sayfası (SPMS376E) ve TRM HTML sayfaları bu
  ortamdan okunamadı (yalnız içindekiler).

## Kesmeler (doğrulandı, başlıktan)
PWM0: arıza 9, üreteç 0..3 = 10, 11, 12, 45. PWM1: üreteç 0..3 = 134..137, arıza 138.

## Pinler (doğrulandı, pin_map.h)
M0PWM0 PB6, M0PWM1 PB7, M0PWM2 PB4, M0PWM3 PB5, M0PWM4 PE4, M0PWM5 PE5, M0PWM6 PC4/PD0,
M0PWM7 PC5/PD1, M0FAULT0 PD2/PD6/PF2 (kod 4). M1PWM0 PD0, M1PWM1 PD1, M1PWM2 PA6/PE4,
M1PWM3 PA7/PE5, M1PWM4 PF0, M1PWM5 PF1, M1PWM6 PF2, M1PWM7 PF3, M1FAULT0 PF4 (kod 5).

## Varsayımlar (veri sayfası ya da kartla doğrulanmalı)
| No | Varsayım |
|---|---|
| P-1 | Aynı saat darbesinde olaylar sırayla uygulanır: sıfır, LOAD, CMPA, CMPB (sonraki kazanır). Aşağı sayımda CMPA = LOAD -> %0. |
| P-2 | Üreteç kapalıyken (ENABLE=0) tamponlu register yazımları hemen etkili olur; kapatma bekleyen değerleri uygular. |
| P-3 | Tamponlu register (LOAD, CMP, GEN, DB) okunduğunda son yazılan değer döner. |
| P-4 | LOAD'dan büyük CMP değeri hiç eşleşmez. |
| P-5 | Yukarı/aşağı modda LOAD'daki eşleşme "yukarı", 0'daki eşleşme "aşağı" olayıdır. |
| P-6 | PWMSYNC sayacı 0 yapar; o anda olay üretilmez. |
| P-7 | FLTSRC=0 (eski mod) yalnız Fault0'ı kullanır; FLTSEN bu modda da geçerlidir. Her üreteç Fault0'ı görür. |
| P-8 | INVERT etkinleştirme kapısından sonra uygulanır (kapalı + ters = yüksek). FAULTVAL ters çevrilmez ve önceliklidir. |
| P-9 | PWMSTATUS ve PWMINTEN/RIS INTFAULTn bitleri üreteç başınadır (hw_pwm.h'ta 4 bit; tm4c123gh6pm.h yalnız 0..1'i listeliyor). |
| P-10 | PWMPP = 0x314 (4 üreteç, 1 arıza pini, ESYNC, EFAULT). **Kartta doğrulandı (2026-12-25)** (PWM1). |
| P-11 | Üreteç kesme hattı için hem PWMnINTEN hem PWMINTEN.INTPWMn gerekir (TivaWare ikisini de kurar). |
| P-12 | PWMnRIS bitleri INTEN'den bağımsız kurulur. |
| P-13 | Etkinleştirmede sayaç mevcut değerinden (resetten sonra 0) başlar; ilk olay bir saat sonra. Çıkışlar düşük başlar. |
| P-14 | DEBUG biti (hata ayıklayıcı durdurmasında sayaç) modellenmedi. |
| P-15 | PWMnFLTSEN dört üreteçte de var (başlık yalnız 0 ve 1 için tanımlıyor). |
| P-16 | MINFLTPER: arıza başladıktan sonra en az MINFLTPER PWM saati etkin kalır. |
| P-17 | Ölü bant: gecikmeden kısa darbe yutulur; DBCTL açılıp kapanınca ölü bant aşaması sıfırlanır (A' = A, B' = !A). |
| P-18 | ADC tetik darbesi bir PWM saati sürer. |
| P-19 | PWM saat bölücüsü sysctl'dedir (RCC.USEPWMDIV/PWMDIV); TM4C123'te PWMCC yok (başlıkta tanımsız). |

## Model notu
Çekirdek tembel çalışır: zamanı saat saat ilerletmez, olaydan olaya atlar. Dışarıdan görünen bir
şey yoksa (kesme, tetik, gözlenen kenar) bütün periyotları atlar; COUNT ve RIS okumaları yine doğrudur.
