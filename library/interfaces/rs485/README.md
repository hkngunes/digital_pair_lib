# RS-485 alıcı-verici ortak modeli (`rs485_transceiver`)

Kartta kullanılan üç RS-485/RS-422 alıcı-vericisini tek bir modelde, varyant olarak taşır:

| Parça (kart numarası) | `part` | Özet |
|---|---|---|
| LTC2855HDE | `LTC2855` | İzolesiz, tam çift yönlü, 20 Mbps, TE pinli 120 Ω sonlandırma, düşük güç kapatma |
| ADM2682EBRIZ | `ADM2682E` | İzoleli (isoPower), yarım/tam çift yönlü, 16 Mbps, boş hatta güvenli 1 |
| ADM2491EBRWZ | `ADM2491E` | İzoleli, hat tarafı ayrı VDD2 ile beslenir, yarım/tam çift yönlü, 16 Mbps |

Farklar ve kaynaklar `VERI_SAYFASI_NOTLARI.md`'de.

## Kart dosyasını yazan model için (iç LLM) kısa kural

1. Şemada **LTC2855**, **ADM2682E** ya da **ADM2491E** ile başlayan bir parça varsa:
   `type: rs485_transceiver`, `params: { part: <parça adı> }`. Tam numara da olur
   (`LTC2855HDE`, `ADM2682EBRIZ`, `ADM2491EBRWZ`).
2. Listede olmayan başka bir RS-485/RS-422 alıcı-vericisi varsa sırayla sor, ilk "evet"te dur:
   - İzoleli ve hat tarafına ayrı besleme (VDD2) istiyor mu? `part: ADM2491E`
   - İzoleli mi (hat tarafı beslemesi kendi içinde)? `part: ADM2682E`
   - İzolesiz: `part: LTC2855`

   Satıra mutlaka `# yaklaşık: <gerçek parça> yerine <part>` yaz, güven seviyesini `CIKARIM` yap ve
   onay sorusu aç (`kart-kesif-rehberi.md` Adım 10a ile aynı kural, Tablo A'da da bu üç parça var).
3. Parçanın RS-485 olduğundan emin değilsen bileşen ekleme; `# TODO: <parça>` yaz.
4. Bağlantılar:
   - UART'ın `tx_frame` -> `di_frame`, `ro_frame` -> UART'ın `rx_frame`.
   - DE ve RE pinleri hangi GPIO'ya gidiyorsa o pad'den `de` ve `re_n`'e. İkisi birbirine bağlıysa
     ikisini aynı satırda yaz: `to: [x.de, x.re_n]`. Sabit bağlıysa pin bağlama, parametre ver
     (`de: true` = VCC'ye bağlı, `re_n: false` = GND'ye bağlı).
   - 2 telli hat (A ile Y, B ile Z kartta birleşik, ya da LTC2854 gibi tek çift): bütün düğümlerin
     `yz` ve `ab` portları tek tel.
   - 4 telli hat: ana düğümün `yz`'si uçların `ab`'sine, uçların `yz`'si ana düğümün `ab`'sine.
   - Kartta 120 Ω direnç varsa `external_termination: true`, LTC2855'in TE pini 1'e bağlıysa
     `te: true`, kutuplama dirençleri varsa `failsafe_bias: true`.

## Ne yapar

- **Yön kontrolü:** DE sürücüyü, RE alıcıyı açar; açılma/kapanma süreleri parçaya göre. LTC2855
  RE = 1, DE = 0 (TE = 0) iken kapatmaya girer ve çıkışı 8 µs sürer.
- **Karakterler:** UART'tan çerçeve seviyesinde (`uart_frame`) gelen her karakter sürücü açıksa
  hatta gider ve aynı hattaki bütün açık alıcılara ulaşır. DE karakter bitmeden kapanırsa kalan
  bitler boş hat (1) olarak gider; başlangıç biti sürülmediyse karakter hiç çıkmaz. İkisi de uyarı
  olayıdır (`de_early_release`, `de_late`).
- **Yankı:** Yarım çift yönde RE açıksa düğüm kendi gönderdiğini de alır (gerçek kartta olduğu gibi).
- **Çakışma:** İki sürücünün karakterleri zamanda çakışırsa alıcılar çerçeve hatası görür (`collision`).
- **Boş hat:** Açık hat üç parçada da 1. Sonlandırılmış ama kutuplanmamış hatta ADM2491E'nin çıkışı
  belirsiz (`rx_indeterminate`); LTC2855 ve ADM2682E 1 okur.
- **Sinyal seviyesi:** `di`/`ro` pinleri bağlanırsa bitler hat teli üzerinden gerçek zamanlamayla
  gider (yayılım gecikmeleri dahil).
- **Diğer:** azami hız aşımı (`overspeed`), bir hatta 2'den çok sonlandırma (`termination_count`),
  ADM2491E'de VDD2 yokken sürücü kapalı ve RxD = 1.
- **Yok:** gerçek gerilimler, yansıma, kısa devre akımı, ısıl kapatma.

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, olaylar ve en başta parça eşleme kuralı |
| `example_board.yaml` | İki düğümlü 2 telli hat (doğrulayıcıdan geçer) |
| `include/dt/interfaces/rs485/rs485_core.hpp` | SystemC'siz çekirdek ve varyant tablosu |
| `include/dt/interfaces/rs485/rs485_sc.hpp` | SystemC bileşeni |
| `tests/test_core.cpp` | Çekirdek testleri (23) |
| `tests/test_sc.cpp` | Senaryolar: üç parça tek hatta istek/yanıt/yankı, DE erken bırakma, çakışma, LTC2855 uyanması, VDD2 yok, tam çift yön, sinyal seviyesi, boş hat, sonlandırma sayısı |
| `tests/test_with_tm4c123_uart.cpp` | TM4C123 UART modeliyle: DE'yi TXFE'de bırakan yazılım son karakteri kaybeder, BUSY'yi bekleyen kaybetmez |
| `VERI_SAYFASI_NOTLARI.md` | Veri sayfası değerleri ve varsayımlar (V-1..V-11) |

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

SystemC bulunamazsa yalnızca çekirdek ve testleri derlenir. Testler SystemC 2.3.4 ve g++ 13 ile
geçti (`-Wall -Wextra` uyarısız). Model `library/sim` simülatörüne `rs485_transceiver` tipiyle
eklendi; simülatör bu ortamda yaml-cpp olmadığı için derlenmedi, kart dosyası
`validate_board.py`'den geçti.

## Kullanım (C++)

```cpp
namespace r = dt::interfaces::rs485;
r::Params p;
p.core.part = r::Part::ADM2682E;          // ya da r::parse_part("ADM2682EBRIZ", p.core.part)
r::Rs485Transceiver x("x", p);
dt::common::Net line("line");
x.ab(line); x.yz(line);                   // 2 telli hat
uart.tx_frame.bind(x.di_frame);
x.ro_frame.bind(uart.rx_frame);
x.de(de_pad_net);                         // GPIO pad teli
// test sistemi, aynı simülasyon saatinde:
x.set_de(true);
unsigned kesilen = x.core().truncated();
```
