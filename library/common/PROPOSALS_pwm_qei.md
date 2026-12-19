# Ortak katman önerileri: PWM / QEI iş parçacığı (2026-12-18)

PWM, QEI ve kuadratür enkoder modelleri ortak katmanı olduğu gibi kullanıyor; değişiklik gerekmedi.
Aşağıdakiler yalnız eklemeli önerilerdir.

- **P-1 Olay tipleri:** önerilen olay listesine `pwm_output` (`output, duty, freq_hz, enabled`) ve
  `encoder_step` eklensin. Panel ve tesis modelleri PWM'i kenar kenar izlemeden görev oranından okuyabilir.
- **P-2 ADC tetik adı:** zamanlayıcı/PWM -> ADC tetik hatları için ortak bir ad kuralı:
  kaynakta `adc_trig[n]` (bir saat süren darbe), ADC'de `pwm_trig[n]` / `timer_trig[n]` (yükselen kenar).
  ADC modelinin SystemC sarmalayıcısı yazılırken bu adlar kesinleşmeli.
- **P-3 Analog birim "1":** boyutsuz oranlar (görev oranı) için manifestte `unit: "1"` kullanıldı;
  COMMON_INTERFACES.md A1 kuralına not olarak eklenebilir.
