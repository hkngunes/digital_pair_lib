# TM4C123GH6PM CAN modeli (CAN0, CAN1) ve genel CAN hattı

Gerçek karta yüklenen binary'nin CAN sürücüsü (TivaWare driverlib veya doğrudan register erişimi) değiştirilmeden çalışsın diye register seviyesinde Bosch C_CAN modeli. Denetleyiciler çerçeve seviyesindeki genel bir CAN hattına (`can_bus`) bağlanır; aynı hatta başka düğümler, test sistemi ve isteğe bağlı olarak Linux SocketCAN (vcan) olabilir.

## Ne var

| Dosya | İçerik |
|---|---|
| `include/dt/soc/tm4c123/can/can_regs.hpp` | Ofsetler, bitler, reset değerleri, CAN0/CAN1 taban adresi ve IRQ |
| `can_core.hpp`, `src/can_core.cpp` | SystemC'siz çekirdek: 32 mesaj nesnesi, IF1/IF2, bit zamanlaması, filtre, FIFO, uzak çerçeve, TEC/REC, bus-off, loopback/silent, kesmeler |
| `can_sc.hpp`, `src/can_sc.cpp` | SystemC/TLM bileşeni `Can`: bus, irq, saat, saat kapısı, reset, `can_tx`/`can_rx` |
| `include/dt/can/can_frame.hpp`, `can_frame_tlm.hpp` | Genel CAN çerçevesi ve TLM uzantısı (kurallar K1..K8); ortak katmana önerildi |
| `include/dt/can/can_bus_core.hpp`, `can_bus.hpp` | Hat: hakemlik, kesin süre (bit doldurma + CRC-15), ACK, hata enjeksiyonu, test düğümleri |
| `include/dt/can/socketcan_bridge.hpp` | Linux SocketCAN köprüsü (`candump vcan0`, `cansend vcan0 123#11`) |
| `manifest.yaml`, `can_bus/`, `socketcan_bridge/` | Bileşen tarifleri (şemaya göre doğrulandı) |
| `example_board.yaml` | LaunchPad'de CAN0 + hat bağlantısı |
| `VERI_SAYFASI_NOTLARI.md` | Kaynaklar ve varsayımlar (C-1..C-12) |
| `tests/` | 17 çekirdek testi, SystemC senaryosu, isteğe bağlı TivaWare `can.c` testi |

## Hat kuralları (özet, ayrıntı `can_frame.hpp`)

- Bir TLM çağrısı = hattaki tam bir çerçeve (standart/genişletilmiş, veri/uzak). Süre, gerçek bit doldurmalı uzunluktan hesaplanır; hat yükü ve gecikme gerçekçi çıkar.
- SOF anında bit bit hakemlik; kaybeden düğüm sonra yeniden dener.
- CAN FD (K9): çerçeve `fdf`, `brs`, `esi` ve veri evresi bit süresini taşır, en çok 64 bayt. Süre iki bit hızıyla hesaplanır. Bu C_CAN bir CAN 2.0 denetleyicisi olduğu için FD çerçevesine form hatasıyla karşılık verir (F28388D MCAN modeli FD gönderir).
- ACK yuvası: hiç ACK yoksa verici ACK hatası görür (tek başına kalan düğüm TEC=128'de error passive olur, gerçek kartta olduğu gibi). Bit hızı farklı bir alıcı hata bayrağı gönderir.
- Her düğümün iki soketi var: `can_tx` -> `canbus.nodes`, `canbus.to_nodes` -> `can_rx`; ikisi de aynı sırada bağlanır (K8).

## Test sisteminden kullanım

```cpp
int t = canbus.add_test_node("tester");                 // ACK veren sanal düğüm
dt::can::CanFrame f; f.id = 0x123; f.dlc = 2; f.data = {1, 2}; f.bit_time_s = 2e-6;  // 500 kbit/s
canbus.send(t, f);
canbus.on_frame = [](const CanFrame& f, const FrameOutcome& o) { /* izleyici */ };
canbus.core().inject_error(dt::can::FrameError::Crc, 1);   // sonraki çerçeveyi boz
can0.core().tec(); can0.core().bitrate();
```

## Derleme ve test

```sh
sudo apt install libsystemc-dev
cmake -S library/soc/tm4c123/can -B build && cmake --build build && (cd build && ctest)
# isteğe bağlı: TI driverlib can.c'yi modele karşı çalıştır
cmake -S library/soc/tm4c123/can -B build -DDT_TIVAWARE_DIR=/yol/TivaWare
```
vcan için: `sudo modprobe vcan && sudo ip link add vcan0 type vcan && sudo ip link set vcan0 up`.

## Sınırlar

- Veri sayfası PDF'i okunamadı; değerler TI SVD'si ve TivaWare başlıklarıyla doğrulandı, kalanı `VERI_SAYFASI_NOTLARI.md`'de işaretli.
- Basic mod, CANnTX pin denetimi, sinyal seviyesi pinler, bit içi senkronizasyon modellenmedi. Loopback çerçevesi hatta konmaz (C-8).
- TivaWare `can.c` host testi yazıldı ama bu ortamda çalıştırılmadı. SocketCAN köprüsü canlı vcan ile denenmedi (ortamda AF_CAN yok).
- Gerçek binary ile uçtan uca deneme, Cortex-M4F çekirdeği ve NVIC ile kart birleştirildiğinde yapılmalı.
