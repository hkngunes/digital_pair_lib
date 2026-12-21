# LTC6993 emülatörü

Analog Devices (Linear Technology) LTC6993 TimerBlox tek atışlık darbe üretecinin davranışsal modeli. Kartta LTC6993HS6-2, yaklaşık 100 ms'lik bekçi köpeği (watchdog) zamanlayıcısı olarak kullanılıyor: yazılım bir GPIO pinini düzenli çevirdikçe OUT etkin kalır, çevirme durunca tOUT sonra OUT boşa döner.

## Ne yapar

- **Darbe:** TRIG kenarı OUT'ta tOUT süren bir darbe başlatır. tOUT = NDIV x RSET / 50 kOhm x 1 us.
- **Sürümler:** `variant` 1..4. Kartınki -2: yükselen kenar, yeniden tetiklenir. Her yeni kenar süreyi baştan başlatır; OUT en son kenardan tOUT sonraya kadar etkin kalır.
- **SET ve DIV pinleri:** RSET ve R1/R2 bölücüsü parametredir. Bölücüden DIVCODE (0..15), NDIV ve kutup (POL) veri sayfasının Tablo 1'ine göre çıkar. POL = 1'de OUT boşta yüksek, darbede düşüktür.
- **Açılış:** tSTART = 500 x tMASTER boyunca OUT düşük kalır ve TRIG yok sayılır. Besleme `vplus` analog girişinden de verilebilir (1.95 V eşiği).
- **Zamanlama ayrıntıları:** TRIG -> OUT gecikmesi (tPD), en kısa TRIG darbesi (tWIDTH), iki tetik arası en kısa süre (tRETRIG).
- **Çalışırken değişim:** RSET değişimi (ör. açık SET direnci: osilatör durur, darbe donar), DIV değişimi (tDIVCODE gecikmesiyle), darbe süresi hatası.
- **Gözlemlenebilirlik:** açılış, darbe başı ve sonu (bekçi köpeğinde "end" zaman aşımıdır), yeniden tetikleme, yok sayılan tetikler ve hatalı kullanım (boşta TRIG teli, çok kısa ya da çok sık tetik, aralık dışı RSET/DIV/besleme) olay olarak yayınlanır.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar, test kancaları ve örnek |
| `example_board.yaml` | Kart dosyasında kullanım örneği |
| `include/dt/timers/ltc6993/ltc6993_core.hpp` | SystemC'siz model çekirdeği |
| `include/dt/timers/ltc6993/ltc6993_sc.hpp` | SystemC bileşeni (TRIG ve OUT tel, V+ analog) |
| `tests/test_core.cpp` | Çekirdek testleri (22) |
| `tests/test_sc.cpp` | Senaryo: yazılım GPIO ile besler, sonra takılır; POL = 1'li eşi; V+ ile açılış; çalışırken RSET değişimi |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri ve varsayımlar (L-1..L-17) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. Testler SystemC 2.3.4 ve g++ 13 ile geçti (22 çekirdek testi, SystemC senaryosu, `-Wall -Wextra` uyarısız). Model `library/sim` simülatörüne `ltc6993` tipiyle kayıtlıdır; kart dosyasından yükleme de denendi (buton -> TRIG, OUT -> LED).

## Süreyi ayarlama

Kartın gerçek dirençleri henüz bilinmiyor (L-1). Varsayılan DIVCODE 5 (R1 = 1M, R2 = 523k) ve RSET = 154k: tOUT = 32768 x 154k / 50k x 1 us = **100.9 ms**. Şemadaki değerlerle değiştirin:

```yaml
- id: wd
  type: ltc6993
  params: { rset_ohm: 150000, div_r1_ohm: 1000000, div_r2_ohm: 523000 }   # 98.3 ms
```

DIVCODE 5 ve 10 için önerilen aralık 32.8..524 ms. Süreyi doğrudan vermek için `tout_s: 0.1`.

## Kullanım (C++)

```cpp
namespace lt = dt::timers::ltc6993;
lt::Params p;                         // LTC6993-2, 1M/523k, 154k -> 100.9 ms
lt::Ltc6993 wd("wd", p);
wd.trig.bind(gpio_net);               // dt::common::Net
wd.out.bind(reset_net);
// test sistemi, aynı simülasyon saatinde:
bool timed_out = !wd.out_level();     // POL = 0: besleme sürerken yüksek
wd.set_rset(10e6);                    // açık SET direnci: darbe donar
unsigned n = wd.core().timeouts();
```

## Yazılım tarafında besleme

Yazılım TRIG pinine bağlı GPIO'yu tOUT'tan sık (ör. her 50 ms'de) yükselen kenar verecek şekilde çevirir. TivaWare ile (PF2):

```c
GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_2, GPIO_PIN_2);
SysCtlDelay(10);                      // birkaç us yeterli (tWIDTH 5 ns)
GPIOPinWrite(GPIO_PORTF_BASE, GPIO_PIN_2, 0);
```

Açılışın ilk tSTART'ında (varsayılanla 1.54 ms) verilen kenarlar sayılmaz. -2 düşen kenarı görmez; düşen kenarla çalışan kart için `variant: 4`.

## TPS3808 ile birlikte

Tipik bağlantıda OUT bir gerilim denetleyicisinin elle sıfırlama girişine (ör. TPS3808 MR, aktif düşük) gider: POL = 0'da OUT, yazılım beslerken yüksek, zaman aşımında düşük olur ve denetleyici reset üretir. Kart dosyasında `- { from: wd.out, to: sup.mr }` gibi bağlanır; yükleyici tel ile reset sinyali arasında dönüşümü kendisi yapar. Kartın gerçek bağlantısı (MR mı, başka bir kapı mı, POL kaçta) şemadan kontrol edilmeli.

## Açık noktalar

- SET/DIV direnç değerleri ve OUT'un nereye gittiği kart şemasından doğrulanmalı (L-1).
- Veri sayfası PDF'i depoda yok; değerler veri sayfası metninden alındı. PDF `docs/` altına eklenip değerler sayfa numaralarıyla yeniden kontrol edilmeli.
- Canlı izleme ekranı için bir prob (`monitor/`) yazılmadı.
- `library/sim/tests/test_sim.cpp`'ye ayrıca bir kart testi eklenmedi; yükleme bu birimin dışında bir denemeyle doğrulandı.
