# TM4C123GH6PM GPIO portu

TI TM4C123GH6PM'nin GPIO portlarının register seviyesinde modeli. Her port (A..F) ayrı bir örnektir. Gerçek kart için derlenmiş binary, GPIO'ya hiç değişiklik gerekmeden erişir: aynı adresler, aynı register davranışı, aynı kesme hattı.

## Ne yapar

- **İki adres penceresi:** APB (0x40004000...) ve AHB (0x40058000...). Hangisinin yanıt vereceğini sysctl'deki GPIOHBCTL seçer.
- **Maskeli GPIODATA:** adres bit 9:2 hangi pinlerin okunup yazılacağını seçer; tek komutla bit kurma/silme çalışır.
- **Pin ayarları:** DIR, DEN, AFSEL, PCTL, PUR, PDR, ODR, DR2R/4R/8R, SLR, AMSEL.
- **Kilit ve onay (lock/commit):** PC0-3, PD7 ve PF0 sıfırlamada kilitli. GPIOLOCK'a 0x4C4F434B yazılıp GPIOCR biti açılmadan bu pinlere AFSEL/PUR/PDR/DEN yazmak yok sayılır ve `commit_blocked` uyarısı yayınlanır. (LaunchPad'de SW2'nin çalışmaması gibi gerçek hatalar böylece görünür.)
- **Kesmeler:** kenar (tek kenar veya iki kenar) ve seviye; RIS/MIS/ICR; port başına NVIC hattı (A0, B1, C2, D3, E4, F30). ADC ve µDMA tetik çıkışları.
- **Pin telleri:** pinler `dt::common::Net`'e bağlanır; port pull-up/pull-down'ı zayıf sürücü olarak verir, buton, LED veya başka bir port aynı teli sürebilir, çakışma uyarı olayı olur.
- **Alternatif fonksiyonlar:** `bind_alt(pin, pctl_kodu, sinyal)` ile çevre birimi çıkışı (ör. U0TX) pine bağlanır; `din[n]` çevre birimi girişlerine (ör. U0RX) dijital pin değerini verir.
- **Saat kapısı:** RCGCGPIO biti kapalıyken erişim bus fault'a dönüşür.
- **Gözlemlenebilirlik:** pin sürüşü, pin girişi, kesme, kilit, onay engeli, çakışma ve bus hatası olayları (`dt::obs::Hub`).

## Klasör

| Dosya | İçerik |
|---|---|
| `manifest.yaml` | Parametreler, portlar, register haritası, olaylar, örnek (şemaya göre doğrulandı) |
| `example_board.yaml` | EK-TM4C123GXL'nin GPIO, RGB LED ve buton bağlantıları |
| `include/dt/soc/tm4c123/gpio/gpio_core.hpp` | SystemC'siz model çekirdeği (`Port`, `PortConfig::tm4c123`) |
| `include/dt/soc/tm4c123/gpio/gpio_sc.hpp` | SystemC/TLM-2.0 bileşeni (`GpioPort`) |
| `tests/test_core.cpp` | 17 çekirdek testi |
| `tests/test_sc.cpp` | LaunchPad senaryosu: BusRouter, 4 port, RGB LED, SW1/SW2, R9 köprüsü, UART0 pinleri |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar (S-1..S-5) ve varsayımlar (G-1..G-12) |

Kart parçaları (LED, RGB LED, buton) `library/board_parts/` altında.

## Derleme ve test

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
```

`library/common` ve `library/board_parts` otomatik eklenir. SystemC 2.3.4 + g++ ile üç test de geçti (çekirdek, SystemC senaryosu, kart parçaları).

## Kullanım (C++)

```cpp
using namespace dt::soc::tm4c123::gpio;
Params p; p.port = PortConfig::tm4c123('F');
GpioPort gpiof("gpiof", p);
bus.map(p.port.apb_base, GpioPort::kWindow, gpiof.apb, "gpiof_apb");
bus.map(p.port.ahb_base, GpioPort::kWindow, gpiof.ahb, "gpiof_ahb");
gpiof.clk_en(gpio_clk_en_f);      // sysctl
gpiof.hbctl(gpiohbctl);           // sysctl
gpiof.irq(nvic_irq30);
gpiof.pad[1](net_pf1);            // RGB LED kırmızı
gpiof.pad[4](net_pf4);            // SW1
```

## Bilinen sınırlar

- Veri sayfası PDF'i bu ortamdan okunamadı; değerler ikincil kaynaklardan. Doğrulanmamış maddeler `VERI_SAYFASI_NOTLARI.md`'de G-1..G-12.
- JTAG/SWD ve NMI işlevleri, analog yol ve elektriksel özellikler (sürüş gücü, slew rate) modellenmedi.
- LT modelde pin değişimi, yazmanın olduğu SystemC zamanından bir delta sonra tele yansır (CPU quantum'u içinde ileri koşmuş olabilir).
