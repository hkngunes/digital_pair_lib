# Saat osilatörü (ortak model)

Etkinleştirme pinli kristal ya da MEMS saat osilatörünün (XO) davranışsal modeli. Kartta bir işlemciye, FPGA'ya ya da başka bir parçaya sabit frekanslı saat veren hazır osilatörler bu modelle yazılır. Varsayılan değerler kartın listesindeki **Euroquartz XO32025UITA**'dır (3.2 x 2.5 mm, ±25 ppm, -40..85 °C, 3.3 V, pad 1 enable/disable).

Saat kütüphanenin C1 kuralına uyar: çıkış frekanstır (Hz), 0 = saat yok. Model saatin ne zaman var olduğunu (besleme, başlama süresi, OE pini) ve tam frekansını verir; kimse her çevrimde bir tel çevirmez.

## Hangi parça bu modelle yazılır

Bu bölüm kart dosyasını çıkaran model (iç LLM) için yazıldı. Kurallar sırayla uygulanır.

1. Parça **hazır bir saat osilatörüyse** (4 pinli XO, TCXO, MEMS osilatör; çıkışı dijital saat) `type: oscillator` yaz.
2. **Frekans:** parça numarasının sonundaki frekans ekinden (ör. `-25.000` = 25 MHz) ya da şemadaki nottan `freq_hz` yaz. Bulamazsan varsayılanı bırak ve kart dosyasına "frekans doğrulanmalı" notu düş.
3. **Kararlılık:** parça numarasındaki ppm kodunu `stability_ppm`'e yaz (XO32 serisi: `025` = 25, `050` = 50, `100` = 100).
4. **Enable pini:** pin bir GPIO'ya bağlıysa `oe` portunu bağla. Boş ya da VDD'ye bağlıysa bağlama.
5. **Enable pini saati durduruyorsa** (veri sayfası "standby" ya da "power down" diyorsa) `enable_mode: standby`. Yalnız çıkışı kapatıyorsa (tri-state) varsayılanı bırak.
6. **Başlama süresi:** veri sayfasındaki "start-up time" değerini `startup_s`'ye saniye olarak yaz.
7. Saat çıkışını (`clk`) saat alan parçanın saat girişine bağla (ör. `fpga.clk_in`).

| Parça | Yazılışı |
|---|---|
| XO32025UITA | `type: oscillator` (varsayılanlar bu parça), `freq_hz` karttan |
| XO32050UITA-25.000 | `type: oscillator`, `freq_hz: 25000000`, `stability_ppm: 50` |
| Standby pinli başka bir XO | `type: oscillator`, `enable_mode: standby`, frekans ve süre veri sayfasından |

Tabloda yalnız XO32 serisinin değerleri veri sayfasından doğrulandı; son satır nasıl eşleneceğini gösterir.

Bu model **uygun değil**: işlemcinin kendi osilatörüne bağlanan çıplak kristaller (onlar işlemci modelinin parametresidir, ör. TM4C123 `sysctl.mosc_hz`), PLL / saat üreteci yongaları (birden çok çıkış ve ayar yazmacı var), 32.768 kHz saat kristalleri.

## Ne yapar

- **Başlama:** besleme `vdd_min_v` (2.97 V) üstüne çıkınca `startup_s` (5 ms) sonra saat verir.
- **OE:** pad 1 düşükken çıkış kapanır (`clk` = 0). Tristate kipinde kristal çalışmaya devam eder, OE dönünce saat `enable_time_s` (100 ns) sonra gelir; standby kipinde kristal durur ve başlama süresi kadar beklenir. Gecikmeden kısa OE darbeleri çıkışa ulaşmaz.
- **Frekans:** `freq_hz x (1 + ppm)`; `corner: min|max` kararlılık köşelerini, `ppm_offset` ve `set_ppm()` ek hatayı verir. Bir saat girişi frekansla döngü sayar, böylece ppm hatası zaman ölçümlerine yansır.
- **Besleme kaybı:** saat hemen durur, besleme dönünce başlama süresi yeniden işler.
- **Çıkışlar:** `clk` (Hz), `running` (saat var mı).

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar, test kancaları ve örnek |
| `example_board.yaml` | Kart dosyasında kullanım örneği (FPGA saat girişi) |
| `include/dt/clocks/oscillator/oscillator_core.hpp` | SystemC'siz model çekirdeği |
| `include/dt/clocks/oscillator/oscillator_sc.hpp` | SystemC bileşeni |
| `tests/test_core.cpp` | Çekirdek testleri (8) |
| `tests/test_sc.cpp` | Senaryo: saat girişi döngü sayar, OE teli, besleme kaybı, ppm |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri ve varsayımlar (O-1..O-4) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. Testler SystemC 2.3.4 ve g++ 13 ile geçti (`-Wall -Wextra` uyarısız). Model `library/sim` simülatörüne `oscillator` tipiyle kayıtlıdır.

## Kullanım (C++)

```cpp
namespace osc = dt::clocks::oscillator;
osc::Params p;
p.core.freq_hz = 25e6;
osc::Oscillator x("x1", p);
x.clk(fpga_clk);              // dt::common::ClockRate (sc_signal<double>)
x.set_ppm(20);                // test sistemi: +20 ppm
double hz = x.clk_hz();
```

## Açık noktalar

- **Kartın osilatör frekansı bilinmiyor:** XO32025UITA parça numarasında frekans yok; model 25 MHz varsayar [O-1]. Şemadan ya da BOM'dan doğrulanmalı.
- Veri sayfası pad 1'in seviyelerini, boş bırakılınca davranışını ve açılma / kapanma süresini vermiyor [O-2, O-3].
- Veri sayfası PDF'i depoya konmadı; değerler Euroquartz'ın yayınladığı metinden alındı.
- `library/sim` bu ortamda derlenemedi (yaml-cpp yok); fabrika satırı ayrı bir derleme denetiminden geçti, ilk tam derlemede doğrulanmalı.
