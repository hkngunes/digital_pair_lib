# MAX 10 ailesine yeni aygıt eklemek

Eklenen aygıtlar: 10M16, 10M50 (10m50/README.md örnek olarak izlenebilir).

Aile katmanı aygıttan bağımsızdır: `Max10Fpga`, bloklar, flash haritası, PLL ve kaynak denetimi yalnız
`DeviceInfo` verisiyle çalışır. Yeni aygıt için C++ yazılmaz.

1. `10m50/device.yaml` yaz (`device.schema.json`'a uyar; 10m16/device.yaml'ı şablon al). OV tablosundan:
   LE, M9K, çarpıcı, PLL, GPIO, `adc_blocks: 2`, `config_images: 2`; UFM UG'den sayfa boyu ve sektör sayfaları;
   CFG'den yapılandırma süreleri; OV paket planından paketler (GPIO, S/D). Doğrulanmayanları yorumda M-n ile işaretle
   ve MAX10_NOTLARI.md'ye ekle.
2. Derleme `*/device.yaml` dosyalarını kendisi bulur (`tools/gen_device.py` -> `build/gen/max10_devices.cpp`).
   `DeviceRegistry::instance().find("10M50")` ve `decode_part("10M50DAF484C7G")` hemen çalışır.
3. `10m50/manifest.yaml`: 10m16 manifestini kopyala, `name: intel_max10_10m50`, `part_numbers`, `adc_in` sayısı
   (`adc_blocks x 17` = 34), `io` sayısı. CMakeLists.txt'deki `max10_manifests` testine ekle.
4. Testler: `tests/test_max10_core.cpp` örneğiyle aygıt verisi, flash haritası (sayfa 64 Kb), sınır testi;
   kart dosyası `type: intel_max10_10m50` ile `tools/check_max10_config.py` (tip adından aygıtı alır).

## Paket bazında farklılıklar
- Pakette aygıttan farklı ADC sayısı: `packages.<kod>.adc_blocks` ve `adc_dual_function_inputs` (tüm ADC'lerin toplamı).
- Tek/çift beslemede farklıysa: `single_supply_adc: { adc_blocks, adc_dual_function_inputs }` (10M50 B610).
- Denetleyici sequencer kanallarını bunlara göre sınırlar: 0, 1..(toplam / ADC sayısı), 17 yalnız ADC1.

## İki ADC'li aygıtlar
- `adc_in[k]`: k = adc x 17 + kanal; ADC2'nin kanal 0'ı ANAIN2. `Max10Fpga::adc_code(adc, ch)` hazır.
- `ip_max10_adc_sequencer` `adc: 1` ile ikinci ADC'yi kullanır (her ADC'ye bir sequencer, denetleyici çakışmayı reddeder).
- Modular **Dual** ADC core (iki ADC'yi aynı anda örnekleyip 27:16'ya ADC2 yazan) henüz yok:
  `IpMax10AdcSampleStore::store()` için bir `dual` paketleme parametresi eklemek yeterli.
- Sıcaklık sensörü yalnız ADC1'de varsayılır (M-18, doğrulanmadı).

## Aile davranışına dokunan değişiklikler
Bu klasör `library/fpga/devices/max10/` aile katmanının sahibi MAX 10 iş parçacığıdır; davranış değişikliği
(yeni durum, yeni pin) eklemeli olmalı ve tüm aygıtların testleri koşmalı:
`cmake -S library/fpga -B build && cmake --build build -j && ctest --test-dir build`.
