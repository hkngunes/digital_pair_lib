# TPS3808 emülatörü

TI TPS3808G01 gerilim denetleyicisinin (reset üreteci) davranışsal modeli. Kartta bir besleme rayını izler; ray eşiğin altına inince, MR pini çekilince ya da kendi beslemesi düşünce işlemciyi resette tutar, her şey düzeldikten belli bir süre sonra bırakır. Kartın listesindeki parça TPS3808G01MDBVTEP (EP sürümü, -55..125 °C, SOT-23-6).

## Ne yapar

- **Eşik:** G01 ayarlanabilir sürümdür; SENSE pininin eşiği 0.405 V. Kartın R1/R2 bölücüsü parametredir, izlenen raydaki eşik `0.405 x (1 + R1/R2)` olur. Kalkış için SENSE'in %1.5 histerezisi aşması gerekir. Parça hatası (`vit_error_pct`) köşe denemesi için verilebilir.
- **Gecikme (tD):** CT pini açık 20 ms, VDD'ye bağlı 300 ms, kapasitörle `CT(nF)/175 + 0.5 ms`. Veri sayfasının en kısa/en uzun köşeleri seçilebilir; kartta ölçülen değer `delay_s` ile doğrudan verilebilir.
- **Reset koşulları:** SENSE < eşik (20 µs süzgeçle; daha kısa düşüşler reset üretmez), MR düşük (150 ns), VDD < 1.7 V (hemen). Gecikme sürerken yeni bir koşul gelirse gecikme baştan başlar.
- **Açılış:** simülasyon başında besleme gelir, RESET tD kadar tutulur (`cause=power_on`).
- **Çıkışlar:** `rst` C3 kuralında (true = resette), işlemci modellerinin reset girişine doğrudan bağlanır. `reset_n` gerçek pin gibi açık akaçlıdır; kartın pull-up direnci modelin içindedir, aynı tele başka açık akaçlı resetler (ör. başka bir denetleyici, bir düğme) bağlanabilir. LTC6993 itme-çekme çıkışlı olduğu için `mr` girişine bağlanır (aşağıda).
- **Girişler:** `mr` pin teli (iç 90 kΩ pull-up modelde), `mr_assert` C3 kutuplu kaynaklar için (ör. `reset_button`), `vmon` ray gerilimi (bölücüden geçer), `sense` SENSE pini doğrudan, `vdd` besleme. Hiçbiri bağlı değilse ray ve besleme 3.3 V kabul edilir.
- **Gözlemlenebilirlik:** her reset tutma/bırakma nedeniyle birlikte `reset` olayı; süzülen kısa darbeler, gecikmenin başlaması/yeniden başlaması, düşük VDD ayrı olaylar.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar, test kancaları ve örnek |
| `example_board.yaml` | Kart dosyasında kullanım örneği (3.3 V ray, 300 ms) |
| `include/dt/supervisors/tps3808/tps3808_core.hpp` | SystemC'siz model çekirdeği |
| `include/dt/supervisors/tps3808/tps3808_sc.hpp` | SystemC bileşeni |
| `tests/test_core.cpp` | Çekirdek testleri (14) |
| `tests/test_sc.cpp` | Senaryo: `rst` → TM4C123 `sysctl.ext_reset`, RESET telinde ikinci açık akaçlı kaynak, MR teli ve `reset_button`, ray ve VDD düşüşleri |
| `tests/test_with_ltc6993.cpp` | LTC6993 bekçi köpeği ile birlikte: OUT → MR aynı tel, beslenmeyince reset, beslenince tD sonra bırakma |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri (bölüm/tablo numaralarıyla) ve varsayımlar (V-1..V-9) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. Testler SystemC 2.3.4 ve g++ 13 ile geçti (14 çekirdek testi, 7 adımlık SystemC senaryosu, LTC6993 ile birlikte senaryo, `-Wall -Wextra` uyarısız). Model `library/sim` simülatörüne `tps3808` tipiyle kayıtlıdır.

## Kartta eşik ve gecikme seçimi

| İzlenen ray | R1 / R2 | Düşen eşik | Yükselen eşik |
|---|---|---|---|
| 3.3 V | 649 kΩ / 100 kΩ | 3.03 V | 3.08 V |
| 1.2 V | 187 kΩ / 100 kΩ | 1.16 V | 1.18 V |
| SENSE doğrudan | `r1_ohm: 0` | 0.405 V | 0.411 V |

| CT | tD (tipik) |
|---|---|
| açık (`ct: open`) | 20 ms |
| 40..200 kΩ ile VDD (`ct: vdd`) | 300 ms |
| 33 nF (`ct: capacitor, ct_nf: 33`) | 189 ms |
| 180 nF | 1.03 s |

## Kullanım (C++)

```cpp
namespace sup = dt::supervisors::tps3808;
sup::Params p;
p.core.r1_ohm = 649e3;                 // 3.3 V ray, 3.03 V'ta reset
p.core.r2_ohm = 100e3;
p.core.ct = sup::Ct::Vdd;              // 300 ms
sup::Tps3808 tps("sup", p);
tps.rst(ext_reset);                    // sc_signal<bool>, ör. tm4c123 sysctl.ext_reset
tps.vmon(rail_3v3);                    // isteğe bağlı: sc_signal<double>
tps.set_vmon(2.9);                     // test sistemi: ray düşüşü
tps.press_mr();                        // MR düğmesi
bool r = tps.reset_asserted();
```

## İşlemci modellerine bağlama

- **TM4C123:** `sup.rst` → `sysctl.ext_reset` (RST pini, RESC.EXT). Senaryo testinde doğrulandı.
- **FPGA kabı / EMIF köprüsü:** `reset` girişleri aynı C3 kuralında, doğrudan bağlanır.
- **LTC6993 bekçi köpeği ile:** `{ from: wd.out, to: sup.mr }`. Yazılım TRIG'i beslemeyi bırakınca OUT düşer, TPS3808 resetler ve OUT yeniden yükseldikten tD sonra bırakır (`tests/test_with_ltc6993.cpp`). Dikkat: LTC6993'ün OUT'u açılışta düşük (POL = 0), yani ilk TRIG kenarına kadar MR reseti tutar; işlemci resetteyken TRIG'i besleyemeyeceği için gerçek kartta bunun nasıl çözüldüğü (POL, ayrı bir besleme kaynağı, FPGA) şemadan kontrol edilmeli.
- **Birden çok bool reset kaynağı:** `from: [sup.rst, baska.rst], to: ..., via: irq_or`.
- **C2000 (F28379D / F28388D):** modellerde henüz XRSn reset girişi yok; eklenince aynı şekilde bağlanır (Açık noktalar).

## Açık noktalar

- F28379D ve C2000 ortak katmanında dışarıdan reset girişi (XRSn) portu yok. TPS3808'in `rst` çıkışı C3 kuralında olduğu için port eklendiğinde ek kod gerekmez.
- Kapasitörlü gecikmenin köşeleri veri sayfasının tek bir satırından (180 nF) oranlanıyor [V-4]; aşırı sürüşe bağlı süzgeç (veri sayfası şekil 5) modellenmedi, sabit 20 µs kullanılıyor [V-3].
- Veri sayfası PDF'i depoya konmadı; değerler TI'ın yayınladığı metinden alındı. PDF `docs/` altına eklenip değerler sayfa numaralarıyla yeniden kontrol edilmeli.
- `library/sim` bu ortamda derlenemedi (yaml-cpp yok); fabrika satırı TMP100'ünkiyle aynı kalıpta yazıldı, ilk derlemede doğrulanmalı.
- Canlı izleme ekranı için bir prob (`monitor/`) yazılmadı.
