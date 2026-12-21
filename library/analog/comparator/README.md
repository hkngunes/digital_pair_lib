# Karşılaştırıcı (ortak model)

Tek kanallı gerilim karşılaştırıcının davranışsal modeli. Kartta bir gerilimi bir eşikle karşılaştırıp sonucu bir dijital pine (GPIO, kesme, reset) veren parçalar bu modelle yazılır. Varsayılan değerler kartın listesindeki **TI TLV3011AMDBVREP**'tir (iç 1.242 V referanslı, açık akaçlı çıkışlı karşılaştırıcı).

Model çıkışta dijitaldir: yazılımın gördüğü OUT seviyesini ve ne zaman değiştiğini verir. Girişler gerilimdir; test sistemi ya da başka bir model sürer.

## Hangi parça bu modelle yazılır

Bu bölüm kart dosyasını çıkaran model (iç LLM) için yazıldı. Kurallar sırayla uygulanır.

1. Parça **tek bir karşılaştırıcıysa** `type: comparator` yaz.
2. Parçada **iki ya da dört karşılaştırıcı varsa** (ör. LM393, LM339) her kanal için ayrı bir `comparator` bileşeni yaz.
3. **Çıkış tipi:** veri sayfası "open-drain" ya da "open-collector" diyorsa `output: open_drain`, "push-pull" diyorsa `output: push_pull`.
4. **İç referans:** parçada REF pini varsa değerini `vref_v`'ye yaz. Yoksa `vref_v: 0`.
5. **REF nereye bağlı:** şemada REF pini IN-'ye bağlıysa `ref_to: in_n`, IN+'ya bağlıysa `ref_to: in_p`, hiçbir girişe bağlı değilse `ref_to: none`.
6. **Bölücü:** bir girişin önünde R1 (üstte) / R2 (altta) bölücü varsa o girişin oranını yaz: `in_p_scale: R2/(R1+R2)` ya da `in_n_scale: R2/(R1+R2)`.
7. **Gecikme:** veri sayfasındaki tPLH ve tPHL değerlerini `tpd_lh_s` ve `tpd_hl_s`'ye saniye olarak yaz. Bulamazsan varsayılanı bırak.
8. **Histerezis:** veri sayfası iç histerezis veriyorsa ya da kartta çıkıştan girişe geri besleme direnci varsa toplam histerezisi `hysteresis_v`'ye yaz. Yoksa 0.
9. Çıkış bir GPIO pinine gidiyorsa `out` portunu bağla. Kesme ya da reset gibi bool bir girişe gidiyorsa `out_level` portunu bağla.

| Parça | Yazılışı |
|---|---|
| TLV3011 (TLV3011AMDBVREP dahil) | `type: comparator` (varsayılanlar bu parça) |
| TLV3012 | `type: comparator`, `output: push_pull` |
| Referanssız, açık kollektörlü tek kanal (ör. LMV331) | `type: comparator`, `vref_v: 0`, `output: open_drain`, gecikmeler veri sayfasından |
| Çift/dörtlü karşılaştırıcı (ör. LM393, LM339) | Kanal başına bir `comparator`, `vref_v: 0`, `output: open_drain` |

Tabloda yalnız TLV3011'in değerleri veri sayfasından doğrulandı; diğer satırlar nasıl eşleneceğini gösterir, değerleri o parçanın veri sayfasından alınmalı.

Bu model **uygun değil**: analog çıkış veren yükselteçler (op-amp), pencere karşılaştırıcıları için tek bileşen (iki `comparator` kullan), gerilim denetleyicileri (TPS3808 gibi; onların kendi modeli var).

## Ne yapar

- **Karar:** IN+ > IN- iken OUT yüksek (açık akaçlıda bırakılmış, pull-up yukarı çeker), değilse düşük. IN+ ve IN- etkin değerleri: girişin gerilimi x bölücü oranı; REF bağlı girişte REF gerilimi; ofset IN-'ye eklenir.
- **Gecikme:** çıkış, girişin değiştiği andan `tpd_lh_s` / `tpd_hl_s` sonra değişir. Gecikmeden kısa süren bir giriş darbesi çıkışa ulaşmaz.
- **Histerezis:** verilirse eşik, çıkışın o anki durumuna göre ±yarısı kadar kayar.
- **Besleme:** `vdd` `vdd_min_v` altına inerse açık akaçlı çıkış bırakılır (pull-up kazanır), itme-çekme çıkış düşer; `vdd_low` olayı.
- **Açılış:** simülasyon başında girişler okunur ve çıkış gecikmesiz kurulur.
- **Çıkışlar:** `out` gerçek pin teli (açık akaçlıda kartın pull-up'ı modelde, başka açık akaçlı kaynaklar aynı teli paylaşabilir); `out_level` kutupsuz bool; `ref` REF pininin gerilimi.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar, test kancaları ve örnek |
| `example_board.yaml` | Kart dosyasında kullanım örneği (3.3 V ray izleme) |
| `include/dt/analog/comparator/comparator_core.hpp` | SystemC'siz model çekirdeği |
| `include/dt/analog/comparator/comparator_sc.hpp` | SystemC bileşeni |
| `tests/test_core.cpp` | Çekirdek testleri (9) |
| `tests/test_sc.cpp` | Senaryo: ray bölücüsü, REF → IN-, açık akaçlı OUT telinde ikinci kaynak, besleme kaybı |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri ve varsayımlar (C-1..C-5) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. Testler SystemC 2.3.4 ve g++ 13 ile geçti (`-Wall -Wextra` uyarısız). Model `library/sim` simülatörüne `comparator` tipiyle kayıtlıdır.

## Kullanım (C++)

```cpp
namespace cmp = dt::analog::comparator;
cmp::Params p;
p.core.ref_to = cmp::RefTo::InN;      // REF -> IN-
p.core.in_p_scale = 0.5;              // 100k / 100k
cmp::Comparator u("u_cmp", p);
u.in_p(rail_3v3);                     // sc_signal<double>
u.out(gpio_net);                      // dt::common::Net
u.set_in_p(2.4);                      // test sistemi: ray düşüşü
bool h = u.out_high();
```

## Açık noktalar

- Gecikmenin aşırı sürüşe bağlılığı modellenmedi; tek bir sabit değer kullanılıyor (10 mV aşırı sürüş satırı) [C-1].
- TLV3012'nin açılış reseti (POR) ve arıza güvenli girişleri modellenmedi; TLV3012 kullanılırsa eklenmeli.
- Veri sayfası PDF'i depoya konmadı; değerler TI'ın yayınladığı metinden alındı.
- `library/sim` bu ortamda derlenemedi (yaml-cpp yok); fabrika satırı ayrı bir derleme denetiminden geçti, ilk tam derlemede doğrulanmalı.
