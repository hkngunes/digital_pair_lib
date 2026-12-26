# TM4C123GH6PM QEI modeli (QEI0, QEI1)

EK-TM4C123GXL dijital ikizi için kuadratür enkoder arayüzü. Değiştirilmemiş programların
(TivaWare `QEIConfigure`, `QEIVelocityConfigure`, doğrudan register erişimi) çalışması hedeflenir.

## Neler var
- PhA/PhB/IDX girişleri; giriş filtresi (FILTEN/FILTCNT), INVA/INVB/INVI, SWAP.
- Kuadratür kod çözme (CAPMODE 0: x2, 1: x4) ve saat/yön modu (SIGMODE).
- Konum tümleyici 0..MAXPOS (sarma), indeksle sıfırlama (RESMODE), yön, faz hatası.
- Hız yakalama: VELDIV ön bölücü, LOAD/TIME zamanlayıcısı, COUNT -> SPEED.
- Kesmeler: indeks, zamanlayıcı, yön değişimi, hata.

## Uyaran
`library/sensors/quadrature_encoder`: genel enkoder (rpm, açıya rampa, atlama). Pinleri Net
olarak (`a_pad`, `b_pad`, `idx_pad`) ya da doğrudan sinyal olarak sürer.

```cpp
dt::soc::tm4c123::qei::Qei qei0("qei0", {0});
dt::sensors::quadrature_encoder::QuadratureEncoder enc("enc", {1024});
enc.a_pad.bind(gpiod_pad6); qei0.pha.bind(gpiod_din6);   // kart yolu
enc.set_speed_rpm(600);
```

## Derleme ve test
```
cmake -S . -B build && cmake --build build && (cd build && ctest)
```
Testler: 11 çekirdek testi ve SystemC senaryosu (1024 satırlık enkoder -> QEI0: konum, indeks,
hız, yön kesmesi, saat kapısı).

## Doğrulanmamış noktalar
Adres ve bitler TivaWare başlıklarından; davranış varsayımları `VERI_SAYFASI_NOTLARI.md` (Q-1..Q-14; Q-13 ve Q-14 kartta doğrulandı).
