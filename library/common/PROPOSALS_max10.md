# MAX 10 iş parçacığından ortak katman önerileri

Ortak katmanda ve `library/fpga/container`'da hiçbir dosya değiştirilmedi (yalnız `library/fpga/CMakeLists.txt`'ye
`devices/max10` satırı eklendi).

- **P-1 Blok pinleri için genel arayüz.** Konteyner blok sinyal portlarını yönlendirmiyor. MAX 10 katmanı
  `dt::fpga::max10::Max10Block::pin_port(signal) -> dt::common::NetPort*` kullanıyor. Aynı arayüz
  `dt::fpga::IpBlock`'a (varsayılanı nullptr olan sanal fonksiyon) eklenirse diğer iş parçacıklarının yazacağı
  ip_uart/ip_gpio blokları da her FPGA aygıtının pinlerine bağlanabilir.
- **P-2 Kesme hattına tek yazıcı kuralı (I4).** Konteynerin blok başına oluşturduğu `sc_signal<bool>` tek yazıcılı;
  hem bus erişiminden hem kendi SC_THREAD'inden kesme değiştiren blok SystemC E115 hatası alır. MAX 10 blokları
  `RegBlock32::set_irq()` ile yazmayı kendi SC_METHOD'larına erteliyor. Öneri: COMMON_INTERFACES.md'ye kural olarak
  eklemek ya da konteynerin bu sinyalleri `SC_MANY_WRITERS` ile kurması.
- **P-3 Olay tipleri.** `config_state`, `config_error`, `config_image_bad`, `reconfig_request`, `pll_lock`,
  `tx_byte`, `rx_byte`, `ufm_control` önerilen olay listesine eklenebilir.
- **P-4 Kart şeması.** FPGA bileşenleri için bileşen düzeyinde `blocks`, `pins`, `plls`, `images` anahtarları ve
  bağlantıda `fpga.io[PIN_M2]` yazımı (manifestte şimdilik `params` altında dizi olarak tanımlı).
