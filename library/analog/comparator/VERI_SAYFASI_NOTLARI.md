# TLV3011 veri sayfası notları

Kaynak: **[DS]** TI, *TLV3011-EP, TLV3012-EP Nanopower, 1.8 V, SOT-23 Comparator With Voltage Reference*, SGLS349A (Ekim 2006, revizyon Mayıs 2023). Kartın parçası TLV3011AMDBVREP. Metin TI'ın yayınladığı kopyadan okundu (WebFetch); PDF depoda yok.

## Veri sayfasından alınan değerler

| Konu | Değer | Kaynak |
|---|---|---|
| Pinler (DBV, SOT-23-6) | 1 OUT, 2 V-, 3 IN+, 4 IN-, 5 REF, 6 V+ | DS Tablo 5-1 |
| Çıkış | TLV3011: açık akaçlı (yalnız çeker, pull-up gerekli). TLV3012: itme-çekme | DS 7.4.1, 7.4.2 |
| Referans | 1.242 V nominal, 1.208..1.276 V; 40 ppm/°C tipik | DS 6.7 |
| REF yükü | en çok 0.5 mA | DS 6.7, 7.4.3 |
| Gecikme tPLH | 12 µs (10 mV aşırı sürüş), 6 µs (100 mV) | DS 6.7 |
| Gecikme tPHL | 13.5 µs (10 mV), 6.5 µs (100 mV) | DS 6.7 |
| Ofset | 0.5 mV tipik, 15 mV en çok | DS 6.7 |
| Besleme | 1.8..5.5 V | DS 6.5 |
| Ortak mod aralığı | (V-) - 0.2 V .. (V+) + 0.2 V | DS 6.7 |
| Histerezis | TLV3011'de iç histerezis yok; dış histerezis DS 8.1.1'de | DS 8.1.1 |
| Açılış reseti | Yalnız TLV3012 (TLV3011 için geçerli değil) | DS 7.4.5 |
| Uygulama pull-up | 10 kΩ | DS Şekil 8-1 |

## Model varsayımları

- **C-1** Gecikme sabittir (10 mV aşırı sürüş satırı). Daha büyük aşırı sürüşte gerçek parça daha hızlıdır (6 µs). Gecikmeden kısa süren bir giriş değişimi çıkışa ulaşmaz.
- **C-2** Simülasyon başında besleme vardır; çıkış girişlere göre gecikmesiz kurulur. Besleme sonradan gelirse çıkış normal gecikmeyle oturur.
- **C-3** Besleme `vdd_min_v` (1.8 V) altında çıkış belirsizdir; model açık akaçlı çıkışı bırakır (kartın pull-up'ı yukarı çeker), itme-çekme çıkışı düşük gösterir. Pull-up rayı da kapalıysa gerçek tel düşük olur; o durum modellenmedi.
- **C-4** `hysteresis_v` toplam histerezistir; eşik, çıkış yüksekken yarısı kadar aşağı, düşükken yarısı kadar yukarı kayar. Kartın geri besleme direnciyle oluşan histerezis buraya hesaplanıp yazılır.
- **C-5** Ofset IN-'ye eklenir (işaret köşe denemesi için seçilir). Ortak mod aralığı dışı davranış modellenmedi.
