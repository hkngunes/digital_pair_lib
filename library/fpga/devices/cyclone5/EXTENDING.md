# Cyclone V ailesine yeni aygıt eklemek

Eklenen aygıtlar: 5CEA7 (5CEBA7 / 5CEFA7).

Aile katmanı aygıttan bağımsızdır: `Cyclone5Fpga`, `check()`, bitstream ve JTAG yalnız `DeviceInfo` verisiyle
çalışır. Yeni aygıt için C++ yazılmaz.

1. `<aygıt>/device.yaml` yaz (`device.schema.json`'a uyar; `5cea7/device.yaml`'ı şablon al). OV tablosundan LE, ALM,
   M10K, DSP, 18x18, PLL, GPIO, HMC; paket planından paketler (GPIO); BSDL'den IDCODE; CFG'den sıkıştırılmamış .rbf
   boyu (bit). Doğrulanmayanları yorumda C-n ile işaretle ve `CYCLONE5_NOTLARI.md`'ye ekle.
2. Derleme `*/device.yaml` dosyalarını kendisi bulur (`tools/gen_device.py` -> `build/gen/cyclone5_devices.cpp`).
   `DeviceRegistry::instance().find("5CEA9")`, `decode_part("5CEFA9F23C8N")` ve
   `cv5_bitstream make --device 5CEA9 ...` hemen çalışır.
3. `<aygıt>/manifest.yaml`: 5cea7 manifestini kopyala, `name: intel_cyclone5_5cea9`, `part_numbers`, `io` sayısı.
   `CMakeLists.txt`'deki `cyclone5_manifests` testine ekle.
4. Testler: `tests/test_cv5_core.cpp` örneğiyle aygıt verisi ve sınır testi; kart dosyası
   `type: intel_cyclone5_5cea9` ile `tools/check_cyclone5_config.py` (tip adından aygıtı alır).

## Başka Cyclone V varyantları (GX, GT, SE, SX, ST)
`decode_part` şimdilik yalnız E varyantını çözer. GX/GT'de sıra kodu alıcı-verici sayısı içerir, SE/SX/ST'de HPS
(ARM) vardır. Bunlar için sıra kodu çözümü ve (SoC'lerde) HPS'ten yapılandırma yolu eklenmelidir.
