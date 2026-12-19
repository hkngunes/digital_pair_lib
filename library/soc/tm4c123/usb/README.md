# TM4C123GH6PM USB0 modeli (aygıt modu) ve USB host test ucu

Gerçek karta yüklenen binary'nin USB aygıt yazılımı (TivaWare usblib: CDC seri port, HID, ...) değiştirilmeden çalışsın diye USB0 denetleyicisinin aygıt modu işlevsel modeli. Host tarafı, PC gibi davranan bir test ucu: cihazı sayar, CDC/HID olarak tanır ve veri alışverişi yapar.

## Kapsam

| Modellendi | Modellenmedi |
|---|---|
| FADDR, POWER (SOFTCONN, PWRDNPHY, askı, uzaktan uyandırma) | Host ve OTG rolleri (SRP/HNP) |
| TXIS/RXIS/IS (okununca silinir), TXIE/RXIE/IE, IRQ 44 | uDMA istekleri (DMAEN saklanır, olay yayınlar) |
| EP0: SETUP, IN/OUT veri, durum aşaması, STALL, SETEND, FLUSH | İzokron zamanlama, LPM, ULPI, yüksek hız |
| EP1..7 IN ve OUT: paketler, tek/çift tampon, DATA0/1, STALL, CLRDT, FLUSH, AUTOSET/AUTOCL | Güç hatası girişi, VBUS karşılaştırıcıları, ID algılama |
| FIFOSZ/FIFOADD (EPIDX ile), FRAME (SOF), DEVCTL, GPCS | Elektriksel sinyaller (SE0/J/K), hub, düşük hız |

## Ne var

| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/usb/usb_regs.hpp` | Ofsetler, bitler, reset değerleri |
| `usb_core.hpp`, `src/usb_core.cpp` | SystemC'siz aygıt çekirdeği |
| `usb_sc.hpp`, `src/usb_sc.cpp` | SystemC/TLM bileşeni `Usb`: bus, irq, saat kapısı, reset, `usbclk_hz`, `vbus`, `usb`, `attach`, `remote_wakeup` |
| `include/dt/usb/usb_txn.hpp`, `usb_txn_tlm.hpp` | İşlem seviyesi USB bağlantısı (kurallar W1..W7); ortak katmana önerildi |
| `include/dt/usb/usb_host_stub.hpp`, `usb_host.hpp` | Host test ucu (düz C++ ve SystemC): sayma, kontrol/bulk/interrupt aktarımı, CDC ve HID yardımcıları |
| `manifest.yaml`, `usb_host/manifest.yaml` | Bileşen tarifleri (şemaya göre doğrulandı) |
| `example_board.yaml` | LaunchPad'de USB0 + host |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar ve varsayımlar (B-1..B-16) |
| `tests/` | 9 çekirdek testi, SystemC senaryosu, CDC/HID test yazılımı |

## Test sisteminden kullanım

```cpp
dt::usb::UsbHost pc("pc");                // pc.usb -> usb0.usb, usb0.attach -> pc.attach
// bir SC_THREAD içinde:
wait(pc.enumerated_event());
auto& h = pc.host();
h.is_cdc(); h.product(); h.vid();
h.cdc_set_line_coding(115200);
h.cdc_write("merhaba");
std::string r = h.cdc_read(64, 0.01);
```

## Derleme ve test

```sh
sudo apt install libsystemc-dev
cmake -S library/soc/tm4c123/usb -B build && cmake --build build && (cd build && ctest)
```

## Sınırlar

- Veri sayfası PDF'i ve MUSB kılavuzu okunamadı; değerler TI SVD'si ve TivaWare başlıklarıyla doğrulandı, kalanı `VERI_SAYFASI_NOTLARI.md`'de işaretli.
- Testlerdeki aygıt yazılımı usblib'in register erişimlerini taklit eder; gerçek usblib binary'si ile deneme, çekirdek + NVIC + sysctl birleşince yapılmalı.
- Simüle cihazı gerçek PC'ye bağlayan köprü (USB/IP, gadgetfs) yok; host yalnız test ucudur.
