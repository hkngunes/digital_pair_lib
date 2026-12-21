# Hot-swap / eFuse (ortak model)

Anahtarı içinde olan hot-swap denetleyicinin (eFuse) davranışsal modeli. Kartta bir besleme rayını açıp kapatan, aşırı akımda kesen ve durumunu PG / FLT pinleriyle bildiren parçalar bu modelle yazılır. Varsayılan değerler kartın listesindeki **TI TPS2420RSAT**'tir (3..20 V, 30 mΩ iç anahtar, ayarlanabilir akım sınırı ve hata zamanlayıcısı).

Yazılımın gördüğü kısım dijitaldir: EN'i sürer, PG ve FLT'yi okur, IMON'u ADC ile ölçer. Güç tarafı birkaç sayıdır (VOUT, akım sınırı, süreler); devre benzetimi yapılmaz.

## Hangi parça bu modelle yazılır

Bu bölüm kart dosyasını çıkaran model (iç LLM) için yazıldı. Kurallar sırayla uygulanır.

1. Parça bir rayı açıp kapatan, **anahtarı içinde** bir hot-swap denetleyici, eFuse ya da akım sınırlı yük anahtarıysa `type: hot_swap` yaz.
2. **EN pini:** düşükken çalışıyorsa `en_active_low: true` (TPS2420), yüksekken çalışıyorsa `en_active_low: false`. EN bir GPIO'ya bağlıysa `en` portunu bağla; sabit bağlıysa portu boş bırak (`enabled: true`).
3. **PG pini:** güç iyiyken düşükse `pg_active_low: true`, yüksekse `false`. **FLT pini** için aynı kural `flt_active_low`.
4. **Akımlar:** veri sayfasındaki formülle kartın dirençlerinden hesapla. TPS2420: `ifault_a = 200000 / R_IFLT`, `imax_a = 201000 / R_IMAX` (R ohm olarak).
5. **Hata süresi:** CT kapasitörünü `ct_nf`'ye yaz (TPS2420 formülü modelde). Başka parçada süre doğrudan verilmişse `fault_time_s` ve `retry_time_s` yaz.
6. **Hata sonrası:** parça kendini kilitliyorsa `fault_mode: latch`, kendi kendine yeniden deniyorsa `fault_mode: retry`. TPS2420'de LTCH pini GND'ye bağlıysa retry, boş ya da yüksekse latch.
7. Parçanın PG ya da FLT pini yoksa o portu bağlama; model yine çalışır.

| Parça | Yazılışı |
|---|---|
| TPS2420 (TPS2420RSAT dahil) | `type: hot_swap` (varsayılanlar bu parça); `ifault_a`, `imax_a`, `ct_nf`, `fault_mode` karttan |
| EN'i yüksekte çalışan eFuse / yük anahtarı | `type: hot_swap`, `en_active_low: false`, akımlar ve süreler o parçanın veri sayfasından |

Tabloda yalnız TPS2420'nin değerleri veri sayfasından doğrulandı; ikinci satır nasıl eşleneceğini gösterir.

Bu model **uygun değil**: dış MOSFET süren denetleyiciler (gerekirse aynı model yaklaşık olarak kullanılabilir, `ron_ohm` MOSFET'in direnci), gerilim regülatörleri (LDO, DC/DC), reset denetleyicileri (TPS3808'in kendi modeli var).

## Ne yapar

- **Açma:** EN etkin ve VIN UVLO eşiğinin (2.85 V, 150 mV histerezis) üstündeyse anahtar açılır, `start_time_s` boyunca kalkış yapar (VOUT rampada, PG yok), sonra `on` durumuna geçer ve PG verir.
- **VOUT:** açıkken `VIN - Ron x I`; yük `imax_a`'yı geçerse akım sınırlanır ve ray çöker (PG düşer). Kapalıyken 0.
- **Aşırı akım:** yük `ifault_a`'yı geçince hata zamanlayıcısı başlar. Yük zamanında düşerse zamanlayıcı sıfırlanır. Süre dolarsa anahtar kapanır, FLT verilir.
- **Kalkış hatası:** kalkış süresi hata süresinden uzunsa kalkış başarısız olur (veri sayfasının uyardığı durum).
- **Latch / retry:** latch kipinde EN ya da VIN kapatılıp açılana kadar kapalı kalır. Retry kipinde `retry_time` (CT x 1e6 s/F, %3.7 görev oranı) sonra FLT kalkar ve yeniden dener.
- **Isı:** test kancası `set_overtemp(true)` ısıl kapanmayı taklit eder (hata gibi davranır).
- **Çıkışlar:** `pg_n`, `flt_n` gerçek açık akaçlı pin telleri (kartın pull-up'ı modelde); `power_good`, `fault` kutupsuz bool; `vout` ve `imon` analog.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar, test kancaları ve örnek |
| `example_board.yaml` | Kart dosyasında kullanım örneği (12 V ray, GPIO ile EN, PG, FLT) |
| `include/dt/power/hot_swap/hot_swap_core.hpp` | SystemC'siz model çekirdeği |
| `include/dt/power/hot_swap/hot_swap_sc.hpp` | SystemC bileşeni |
| `tests/test_core.cpp` | Çekirdek testleri (10) |
| `tests/test_sc.cpp` | Senaryo: EN teli, PG/FLT telleri, aşırı akım ve retry, VIN çöküşü, VOUT ve IMON |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri ve varsayımlar (H-1..H-7) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. Testler SystemC 2.3.4 ve g++ 13 ile geçti (`-Wall -Wextra` uyarısız). Model `library/sim` simülatörüne `hot_swap` tipiyle kayıtlıdır.

## Kullanım (C++)

```cpp
namespace hs = dt::power::hot_swap;
hs::Params p;
p.core.fault_mode = hs::FaultMode::Retry;
hs::HotSwap u("u_hs", p);
u.en(en_net);                 // dt::common::Net, GPIO Low -> açık
u.pg_n(pg_net);
u.set_iload(3.0);             // test sistemi: aşırı yük
bool f = u.fault_now();
```

## Açık noktalar

- Kalkış süresi çıkış kapasitörüne ve güç sınırına bağlıdır; model sabit `start_time_s` kullanır [H-2].
- Hızlı kesme (1.6 x IMAX) ve güç sınırı (foldback) ayrı modellenmedi; aşırı yük akım sınırı + zamanlayıcı olarak görünür [H-3].
- PG eşiği için veri sayfasında iki değer var (300 mV ve 0.5 V); model 0.5 V kullanır.
- Veri sayfası PDF'i depoya konmadı; değerler TI'ın yayınladığı metinden alındı.
- `library/sim` bu ortamda derlenemedi (yaml-cpp yok); fabrika satırı ayrı bir derleme denetiminden geçti, ilk tam derlemede doğrulanmalı.
