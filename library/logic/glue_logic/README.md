# Glue logic ortak modeli (`glue_logic`)

Karttaki küçük mantık parçalarının (kapı, tampon, 3 durumlu tampon, seviye çevirici, 2:1 mux) tek
genel modeli. Her parça için ayrı model yazılmaz: bilinen parçalar `part` ön ayarıyla, ön ayarı
olmayan benzer parçalar `part: custom` ve birkaç alanla tarif edilir. Yazılımın gördüğü sinyal
pin seviyesinde doğru gelir: yön, OE ile HiZ, besleme kesilince çıkış, gecikme.

## Desteklenen parçalar

| Parça | `params` | İşlev |
|---|---|---|
| SN74AC08 (SN74AC08MDREP) | `{ part: sn74ac08 }` | 4 x 2 girişli AND |
| 74LCX244 (74LCX244BQX) | `{ part: 74lcx244 }` | 8 x tampon; `oe[0]` = 1OE kanal 0-3, `oe[1]` = 2OE kanal 4-7, düşükte etkin |
| SN74LVC2T45 (SN74LVC2T45MDCTTEP) | `{ part: sn74lvc2t45 }` | 2 bit çevirici; DIR yüksek A'dan B'ye; OE yok |
| FXL4T245 (FXL4T245BQX) | `{ part: fxl4t245 }` | 4 bit çevirici; OE düşükte etkin, T/R yüksek A'dan B'ye |

Ön ayarı olmayan benzer parça (ör. 74LVC04, 74LVC1G125, SN74LVC1T45, 74xx157):
`part: custom` ile `function` (`and`, `nand`, `or`, `nor`, `xor`, `xnor`, `buffer`, `inverter`,
`tristate_buffer`, `tristate_inverter`, `mux2`, `translator`), `channels`, `oe_groups`, gerekirse
`output: open_drain` ve `oe_active_low: false`. Kart dosyasını çıkaran model için eşleme kuralları
`kart-kesif-rehberi.md` Adım 10a'dadır.

Kapsam dışı: flip-flop ve latch'ler, sayıcılar, kaydırma register'ları, otomatik yönlü çeviriciler
(TXB/TXS ailesi), gerilim seviyesi uyumsuzluğu ve akım.

## Ne yapar

- **Mantık:** kapılar `y[i] = f(a[i], b[i])`, tampon ve ters çevirici, mux2 `y[i] = sel ? b[i] : a[i]`.
- **OE:** 3 durumlu tamponda ve çeviricide OE kapalıyken çıkış HiZ (telde Floating görünür). 1 ya da 2 OE pini, kanallar yarı yarıya bölünür.
- **Çevirici:** `a[i]` ve `b[i]` iki yönlü tellerdir. Model yalnız seçilen yönün çıkış tarafını sürer, öbür tarafı bırakır. DIR çevrilince eski çıkış tdis sonra bırakılır, yeni çıkış ten sonra sürülür. Yazılım yönü yanlış çevirirse çakışmayı tel (`net_conflict`) gösterir.
- **Besleme:** `vcca`/`vccb` analog girişleri ya da `vcca_v`/`vccb_v`. Çeviricide herhangi bir besleme eşiğin altındaysa iki taraf da HiZ. Tek beslemeli parçada SN74AC08 düşük, diğerleri HiZ (Ioff).
- **Zamanlama:** tpd, ten, tdis veri sayfasının 3.3 V en çok değerleri. Pin başına taşıma gecikmesi (kısa darbeler kaybolmaz).
- **Gözlemlenebilirlik:** `power`, `direction`, `output_enable`, `input_floating` olayları.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar, test kancaları ve örnek |
| `example_board.yaml` | Dört ön ayar ve bir custom parçayla kart dosyası örneği |
| `include/dt/logic/glue_logic/glue_core.hpp` | SystemC'siz çekirdek ve ön ayarlar |
| `include/dt/logic/glue_logic/glue_sc.hpp` | SystemC bileşeni (a, b, y, oe dizileri; dir, sel tel; vcca, vccb analog) |
| `tests/test_core.cpp` | Çekirdek testleri (16) |
| `tests/test_sc.cpp` | Senaryo: AND kapısı, 244'te iki OE grubu ve boşta giriş, 2T45'te yön değişimi ve çakışma, FXL4T245'te OE ve VCCB kesintisi |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri ve varsayımlar (G-1..G-6) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC yoksa yalnız çekirdek ve testleri derlenir. Kart simülatörüne `glue_logic` tipiyle kayıtlıdır.
