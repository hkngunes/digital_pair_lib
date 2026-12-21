# RS-485 alıcı-verici: veri sayfası notları ve varsayımlar

Kaynaklar (2026-12-21'de okundu):

- **DS-1:** Linear Technology LTC2854/LTC2855 veri sayfası ("3.3V 20Mbps RS485/RS422 Transceivers
  with Integrated Switchable Termination").
- **DS-2:** Analog Devices ADM2682E/ADM2687E veri sayfası, Rev. D.
- **DS-3:** Analog Devices ADM2491E veri sayfası.

Karttaki numaralar: LTC2855HDE (DFN-12), ADM2682EBRIZ (16 bacak geniş SOIC), ADM2491EBRWZ
(16 bacak geniş SOIC). Ekler paket, sıcaklık ve makarayı söyler; dijital davranışı değiştirmez.

## Parçalar arası farklar (modelin varyant tablosu)

| | LTC2855 | ADM2682E | ADM2491E |
|---|---|---|---|
| Çift yön | Tam (Y/Z, A/B ayrı); yarım çift yönlü kardeşi LTC2854 [DS-1] | Yarım ya da tam, yarımda Y-A, Z-B kartta birleşir [DS-2] | Yarım ya da tam, aynı biçim [DS-3] |
| İzolasyon | Yok | Var, isoPower (hat tarafını kendisi besler) | Var, hat tarafı ayrı VDD2 (4.5..5.5 V) |
| Azami hız | 20 Mbps | 16 Mbps | 16 Mbps |
| Alıcı eşiği | ±200 mV, fail-safe | -200/-125/-30 mV (en az/tipik/en çok) | ±200 mV |
| Açık giriş | 1 | 1 | 1 |
| Sonlandırılmış, sürülmeyen hat (A-B = 0 V) | 1 ("shorted, open or terminated") | 1 (eşik en çok -30 mV) | **Belirsiz** (-0.2..+0.2 V aralığı "I") |
| RE = 1 iken RO | HiZ | HiZ | HiZ |
| Sürücü açılma / kapanma | 70 / 70 ns | 120 / 150 ns | 55 / 55 ns |
| Alıcı açılma / kapanma | 50 / 50 ns | 15 / 15 ns | 13 / 13 ns |
| Sürücü yayılımı (tipik) | 10 ns | 63 ns | 45 ns |
| Alıcı yayılımı | 50 ns tipik | 94 ns tipik | 60 ns (yalnız en çok verilmiş) |
| Düşük güç kapatma | DE = 0, RE = 1, TE = 0 iken, 100 ns sonra; çıkış 8 µs | Yok | Yok |
| Sonlandırma | TE = 1: A-B arası 120 Ω (108..156), 100 µs sonra | Kartta harici | Kartta harici |
| Besleme yokken | - | - | VDD2 yok: Y/Z HiZ, RE = 0 ise RxD = 1 (Tablo 10, 11) |
| Isıl kapatma | Var | 150 °C'de sürücü kapanır, 140 °C'de açılır | Aynı |

Kaynaklar: DS-1 doğruluk tablosu ve zamanlama tablosu; DS-2 Tablo 2, 10, 12, 13; DS-3 Tablo 2, 8,
10, 11. Açılma/kapanma süreleri için veri sayfaları yalnız en çok değeri veriyor.

## Varsayımlar

| No | Varsayım | Neden |
|---|---|---|
| V-1 | Sürücü kapalıyken gönderilen bitler hatta 1 okunur (boş hat). DE karakter ortasında kapanırsa kalan veri bitleri 1 olur | Üç parça da açık hatta 1 okur. ADM2491E'de sonlandırılmış ama kutuplanmamış hatta bu bitler gerçekte belirsizdir; çerçeve seviyesinde bunu ayrıca bozmuyoruz (sinyal seviyesinde `rx_indeterminate` ile görünür) |
| V-2 | Başlangıç biti sürülmediyse karakter hiç yoktur. DE karakter ortasında açılırsa da karakter atılır | Gerçekte ortadaki bir 0 biti yeni başlangıç biti gibi görülüp çöp karakter üretebilir; yazılım açısından sonuç aynı (karakter kayboldu), olay `de_late` ile bildirilir |
| V-3 | Aynı hatta iki sürücünün karakterleri zamanda çakışırsa, ikinci karakter alıcılarda çerçeve hatalı (stop = 0) ve verisi iki karakterin VE'si olarak teslim edilir; birinci karakter zaten teslim edilmiştir | Gerçek çakışmada A-B belirsizdir. Önemli olan yazılımın hata görmesi |
| V-4 | Sinyal seviyesinde tipik yayılım gecikmeleri, açılma/kapanma için en çok değerler kullanılır. Çerçeve seviyesinde yayılım yok sayılır (U1: alıcı gecikme eklemez) | Gecikmeler 0.2 µs altında, bit süresi 115200'de 8.7 µs |
| V-5 | Alıcı yayılımı çerçeve teslimine eklenmez | V-4 ile aynı |
| V-6 | `failsafe_bias` hatta zayıf 1 (pull-up) olarak modellenir | Kutuplama dirençleri boş hattı 1'de tutar; sürücü her zaman ondan güçlüdür |
| V-7 | Bir hattaki bütün düğümler aynı seviyede (çerçeve ya da sinyal) olmalı. Çerçeve seviyesinde sürücü açıkken hat teli 1 (boş) görünür | Bit bit sürmek yavaş; UART modeli de seviyeyi bağlantıyla seçiyor |
| V-8 | Veri sayfasının "belirsiz" dediği alıcı çıkışı sabit bir seviye gösterir (`indeterminate_level`, varsayılan 0) | Gerçekte gürültüye göre rastgele değişir; 0 seçimi yazılıma bozuk karakter / break olarak görünür, sorun gizlenmez |
| V-9 | Isıl kapatma, kısa devre akım sınırı, ortak mod aralığı, yansımalar modellenmez | Yazılım testinde etkisi yok ya da analog |
| V-10 | ADM2491E'de yalnız VDD2 (hat tarafı) kapatılabilir; mantık tarafı beslemesi (VDD1) hep var sayılır | Model mantık tarafından bakar; VDD1 yoksa MCU da çalışmıyordur |
| V-11 | LTC2855 kapatmaya girişte "100 ns" koşulun kesintisiz sürmesi gereken süre olarak alındı. Kapatmadan çıkışta hem sürücü hem alıcı 8 µs (tZHSD/tZLSD, tZHSR/tZLSR) | DS-1 zamanlama tablosu |

## Yazılım açısından önemli sonuçlar

- **DE'yi ne zaman bırakmalı:** UART'ın TX FIFO'su boşaldığında (TM4C123'te UARTFR.TXFE) son
  karakter hâlâ kaydırma yazmacındadır. DE o anda bırakılırsa son karakter kaybolur ya da kesilir.
  Doğrusu meşgul bitinin (UARTFR.BUSY) düşmesini beklemek. Model bunu `de_late` /
  `de_early_release` uyarılarıyla gösterir (testi: `tests/test_with_tm4c123_uart.cpp`).
- **Yankı:** Yarım çift yönde RE açık bırakılırsa yazılım kendi gönderdiğini geri okur. DE ve RE
  kartta birbirine bağlıysa (çok yaygın) gönderirken alıcı kapalıdır, yankı olmaz.
- **LTC2855 kapatma:** RE = 1 ve DE = 0 iken parça 100 ns sonra kapatmaya girer. DE açılır açılmaz
  karakter gönderilirse sürücü 8 µs geç gelir; 115200'de ilk karakter kaybolur. DE'den sonra en az
  bir bit süresi beklemek gerekir.
- **ADM2491E ve boş hat:** Hat sonlandırılmış ama kutuplama direnci yoksa alıcı çıkışı belirsizdir;
  yazılım boş hatta çöp karakter ya da break görebilir. LTC2855 ve ADM2682E'de bu sorun yok.
