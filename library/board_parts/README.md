# Kart parçaları (board_parts)

Kartlarda sık görülen, MCU'dan bağımsız basit parçalar. Hepsi `dt::common::Net` teline bağlanır ve olayları `dt::obs::Hub`'a yayınlar.

| Parça | Manifest | Ne yapar |
|---|---|---|
| `led` | `led/manifest.yaml` | Tek LED. Teli sürmez; tel seviyesine göre yanar/söner, yanık kalma süresini sayar (PWM ile karartma testleri için). |
| `rgb_led` | `rgb_led/manifest.yaml` | Üç kanallı LED; birleşik rengi (red, green, yellow, white ...) tek olayla yayınlar. |
| `push_button` | `push_button/manifest.yaml` | Anlık buton. Basılınca teli toprağa (veya VDD'ye) bağlar, bırakılınca açık devre. Test sistemi `press()`, `release()`, `click(süre)` çağırır. İsteğe bağlı, tekrarlanabilir kontak sıçraması. |

EK-TM4C123GXL'deki kullanım: `library/soc/tm4c123/gpio/example_board.yaml` (PF1/PF2/PF3 RGB LED, PF4 SW1, PF0 SW2).

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

`tests/test_board_parts.cpp`: buton (pull-up ile, pull-up'sız, click, aktif yüksek, sıçrama), aktif düşük LED ve yanık süre, RGB renkleri.

## Varsayımlar

- **B-1:** Floating veya çakışan tel LED'i söndürür.
- **B-2:** LaunchPad butonları basılınca toprağa çeker, kartta harici pull-up yok (GPIOPUR gerekir).
- **B-3:** Sıçrama modeli: hedef duruma geç, `bounce_edges` kez rastgele aralıklarla değiştir, hedefte kal.

Ayrıntı: `library/soc/tm4c123/gpio/VERI_SAYFASI_NOTLARI.md`.
