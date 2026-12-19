# Genel kuadratür enkoder (uyaran)

Mil açısından A, B ve indeks üreten artımlı enkoder. QEI ve GPIO girişlerini sürmek için test
sistemi ya da kart parçası olarak kullanılır.

- Sayım = 4 * `lines` / devir. Pozitif hızda A önde (00, 10, 11, 01). `reverse` yönü çevirir.
- İndeks devirde bir çeyrek periyot yüksek (A = 0, B = 0 durumu).
- Her adımda yalnız bir kanal değişir; normal hareket QEI'de faz hatası üretmez.
- API: `set_speed_rpm(rpm)`, `move_to_deg(açı, süre)`, `set_angle_deg(açı)` (atlama; faz hatası
  testleri için), `speed_rpm` analog girişi (motor modeli bağlanabilir).
- Çıkışlar: `a`, `b`, `idx` (sinyal) ve `a_pad`, `b_pad`, `idx_pad` (kart teli, itme-çekme).

Testler: 4 çekirdek + SystemC Net testi (`cmake -S . -B build && cmake --build build && ctest`).
