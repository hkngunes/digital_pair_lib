# TMP100 veri sayfası notları

Kaynak: TI, *TMP100 and TMP101 Digital Temperature Sensor With I2C Interface*, SBOS231I (Ocak 2002, revizyon Kasım 2015). Bölüm ve tablo numaraları bu revizyona göredir. PDF depoya konmadı: bu çalışma ortamından ti.com'a doğrudan erişilemedi, değerler TI'ın yayınladığı veri sayfası metninden alındı. Bir sonraki adımda PDF `docs/` altına eklenip değerler sayfa sayfa yeniden kontrol edilmeli.

## Veri sayfasından alınan değerler

| Konu | Değer | Kaynak |
|---|---|---|
| Ölçüm aralığı | -55..125 °C | 6.5 |
| Doğruluk | -25..85 °C: ±0.5 tipik, ±2 en çok; -55..125 °C: ±1 tipik, ±2 en çok | 6.5 |
| Çözünürlük | 9/10/11/12 bit = 0.5/0.25/0.125/0.0625 °C, R1:R0 ile | Tablo 10 |
| Dönüşüm süresi | 9/10/11/12 bit: tipik 40/80/160/320 ms, en çok 75/150/300/600 ms | 6.5 |
| SCL | hızlı mod 400 kHz, yüksek hız modu 2 MHz | 6.6 |
| Pinler | SCL 1, GND 2, ADD1 3, V+ 4, ADD0 5, SDA 6 (SOT-23-6). ALERT pini yok | Pin tablosu |
| Adres | ADD1/ADD0: 0/0 0x48, 0/F 0x49, 0/1 0x4A, 1/0 0x4C, 1/F 0x4D, 1/1 0x4E, F/0 0x4B, F/1 0x4F | 7.3.2.2, Tablo 2 |
| İşaretçi | P1:P0 = 00 sıcaklık (salt okunur), 01 yapılandırma, 10 TLOW, 11 THIGH. P7..P2 her zaman 0 | 7.5.1.2, Tablo 4-5 |
| İşaretçi kalıcılığı | Yeni bir yazmaya kadar saklanır; tekrar okumada işaretçi yazmak gerekmez | 7.3.2.3 |
| Sıcaklık registerı | 12 bit ikiye tümleyen, 2 bayt: T11..T4, sonra T3..T0 0000. Açılışta ve sıfırlamada ilk dönüşüme kadar 0 °C | 7.3.1, 7.5.2, Tablo 1 |
| Veri biçimi örnekleri | 128 → 7FF, 25 → 190, 0.25 → 004, -0.25 → FFC, -55 → C90, -128 → 800 | Tablo 1 |
| Yapılandırma | D7..D0 = OS/ALERT R1 R0 F1 F0 POL TM SD; sıfırlamada hepsi 0, OS/ALERT 1 okunur | 7.5.3 |
| Hata kuyruğu | F1:F0 = 1/2/4/6 ardışık hata | Tablo 9 |
| TLOW/THIGH | 2 bayt, alt dört bit 0; açılışta TLOW 75 °C, THIGH 80 °C. Karşılaştırmada 12 bitin tamamı kullanılır | 7.5.4, Tablo 11-14 |
| Karşılaştırıcı modu (TM=0) | Sıcaklık THIGH'a eşit veya büyük olunca etkin; TLOW'un altına aynı sayıda hatayla inince sönük | 7.4.3.1, 7.5.4 |
| Kesme modu (TM=1) | THIGH'ı aşınca ya da TLOW'un altına inince etkin; okumayla, SMBus uyarı yanıtıyla veya kapatma moduna girişle temizlenir | 7.4.3.2, 7.5.4 |
| OS/ALERT biti | Karşılaştırıcı durumunu gösterir, TM'den etkilenmez. POL=0: sönükte 1, etkinde 0. POL tersler | 7.5.3.6 |
| Kapatma (SD) | Süren dönüşüm bitince durur, akım 1 µA altı | 7.4.1 |
| Tek atış | SD=1 iken OS/ALERT'e 1 yazmak tek dönüşüm başlatır, sonra yine kapatma | 7.4.2 |
| SMBus uyarı yanıtı | Adres 0001 100 + okuma. Yanıt: cihaz adresi + LSB; POL=0'da THIGH için 0, TLOW için 1. TMP100 yalnızca TM=1'de yanıt verir | 7.3.2.5 |
| Genel çağrı | Adres 0000 000. İkinci bayt 0x04: adres pinlerini yeniden oku; 0x06: pinleri oku ve registerları sıfırla | 7.3.2.6 |
| Yüksek hız modu | Master kodu 00001xxx sonrası 2 MHz'e kadar, STOP ile hızlı moda döner | 7.3.2.7 |
| Zaman aşımı | Veri sayfası SMBus zaman aşımı tanımlamıyor; modelde yok | — |

## Model varsayımları

Veri sayfasının açıkça söylemediği ya da modelin bilerek basitleştirdiği yerler. Kodda `[T-n]` diye geçer.

| No | Varsayım |
|---|---|
| T-1 | Besleme simülasyonun başında gelir; ilk dönüşüm t=0'da başlar. POR gecikmesi modellenmedi. |
| T-2 | Bir dönüşümün sonucu, dönüşüm bittiği andaki sıcaklıktır (dönüşüm boyunca ortalama alınmaz). |
| T-3 | Kesirli değer aşağı yuvarlanır (ikiye tümleyende kırpma); -128 ve +127.9375 °C'de doyar. Veri sayfası yuvarlama yönünü yazmıyor. |
| T-4 | Çözünürlük değişikliği süren dönüşümü etkilemez, bir sonrakinde geçerli olur. |
| T-5 | Bir dönüşüm sürerken (ör. SD=1 yazıldıktan hemen sonra) yazılan tek atış isteği yok sayılır ve olay olarak bildirilir. |
| T-6 | Hata sayacı ardışık hataları sayar; hata olmayan her dönüşüm sayacı sıfırlar. |
| T-7 | Kesme modunda uyarıyı neyin temizlediği veri sayfasında iki yerde farklı: 7.4.3.2 "sıcaklık registerını okumak", 7.5.4 "herhangi bir registerı okumak". Varsayılan 7.5.4 (`interrupt_clear: any_read`), parametreyle 7.4.3.2'ye geçilebilir. |
| T-8 | Kesme modunda olaylar sırayla gelir: önce THIGH, temizlendikten sonra TLOW, sonra yine THIGH. Uyarı etkinken yeni olay aranmaz. |
| T-9 | TM değişince kesme mantığı baştan başlar (etkin uyarı temizlenir, sıradaki olay THIGH). |
| T-10 | Genel çağrı 0x04 (pinleri yeniden oku) modelde bir şey değiştirmez; pinler parametredir ve çalışırken değişmez. |
| T-11 | İşaretçi baytında P7..P2 sıfır değilse cihaz yine ACK verir, yalnızca P1:P0 kullanılır, `pointer_invalid` uyarısı yayınlanır. |
| T-12 | Salt okunur sıcaklık registerına yazılan bayt ACK alır ve yok sayılır (`write_read_only` uyarısı). |
| T-13 | SMBus uyarı yanıtında birden çok cihaz yanıt verirse gerçek hatta tahkim kazanan temizlenir. Model tahkimi görmez: yanıt veren her TMP100 kendi uyarısını temizler. Hattaki veri yine kablolu-VE ile birleşir (i2c_bus). |
| T-14 | Yapılandırma registerı tek bayttır; aynı okumada ikinci bayt istenirse yine yapılandırma döner. İki baytlık registerlarda üçüncü bayt yeniden üst bayttır. |
| T-15 | İki baytlık okumada alt bayt, üst bayt okunduğu anda tutulur; iki bayt arasında biten dönüşüm sonucu bölmez. |
| T-16 | TLOW/THIGH'a tek bayt yazılıp STOP gelirse register değişmez (`partial_write` uyarısı). Üçüncü yazılan bayt yeniden üst bayt sayılır. |
| T-17 | Kapatma moduna giriş yalnızca kesme modundaki uyarıyı temizler; karşılaştırıcı durumu (OS/ALERT biti) korunur. |
| T-18 | Karşılaştırma, registera yazılan (çözünürlüğe kırpılmış) değerle THIGH/TLOW'un 12 biti arasında yapılır. |
| T-19 | Genel çağrı sıfırlaması açılış sıfırlamasıyla aynıdır: sıcaklık registerı 0 olur ve sürekli dönüşüm yeniden başlar. |
| T-20 | Genel çağrının ikinci baytı ne olursa olsun ACK alır. |
| T-21 | SCL sınırı aşılırsa cihaz yine yanıt verir, yalnızca `scl_too_fast` uyarısı yayınlanır. |
| T-22 | TMP100NA/250 ve TMP100NA/3K yalnızca makara miktarıyla ayrılır; işlevsel fark yok. |

## Kapsam dışı

- TMP101 (ALERT pinli, tek adres pinli kardeş parça). Gerekirse aynı çekirdeğe bir `alert` sinyal portu ve TMP101 adres tablosu eklenerek yapılabilir.
- Akım tüketimi, besleme gerilimine duyarlılık (0.2 °C/V), kendi kendine ısınma.
- Hs-mode master kodunun kendisi: i2c_link bunu `high_speed` bayrağıyla bildirir, model yalnızca hız sınırını kontrol eder.
