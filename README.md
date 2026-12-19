# Dijital ikiz: EK-TM4C123GXL'i çalıştırma

Kartın gerçek binary'si değiştirilmeden bilgisayarda çalışır. Kart, `boards/ek_tm4c123gxl.yaml`
dosyasında kütüphanedeki modellerden kurulur; binary kartın flash klasöründen okunur.

## 1. Kurulum (Ubuntu 24.04)

```sh
sudo apt install libsystemc-dev libyaml-cpp-dev cmake g++ python3-yaml python3-jsonschema
cmake -S library/sim -B build/sim -DCMAKE_BUILD_TYPE=Release
cmake --build build/sim -j
```

## 2. Binary'yi koyun

Flash klasörüne tek bir `.elf`, `.bin` ya da `.hex` koyun (şu an test yazılımı orada):

```sh
cp firmware/tm4c123gxl-tests/out/tm4c123gxl_tests.elf boards/ek_tm4c123gxl/flash/
```

Flash ve EEPROM içeriği `boards/ek_tm4c123gxl/flash/.dt_state/` altında korunur (kartın
belleği gibi). Sıfırdan başlamak için bu klasörü silin.

## 3. Çalıştırın

```sh
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --press-on-prompt --uart-log emu.log
```

UART0 (kartın USB sanal COM portu) ekrana yazılır; test yazılımı `END` yazınca simülasyon durur.
`--press-on-prompt`, yazılım "PROMPT press SW1" dediğinde düğmeye basar. Terminalden konuşmak için
`--set icdi.mode=tcp --set icdi.realtime=true --no-stop` ve başka bir pencerede `nc 127.0.0.1 5000`.

Kart logunu karşılaştırma:

```sh
python3 firmware/tm4c123gxl-tests/tools/compare_logs.py kart.log emu.log
```

## 4. Kart dosyasını değiştirmek

Önce doğrulayın, sonra çalıştırın:

```sh
python3 library/common/tools/validate_board.py boards/ek_tm4c123gxl.yaml
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --list-ports      # bağlanabilir portlar
```

Örnek: kablolu testler için kart dosyasının sonundaki iki satırın başındaki `#` işaretini kaldırın
(`gpioe.pad[1]` - `gpioc.pad[5]`, `gpioe.pad[2]` - `gpioc.pad[6]`).

## 5. Canlı izleme (kendi bilgisayarınızda)

Emülatör kendi sürecinde, izleme ayrı süreçte (başka çekirdeklerde) çalışır; pencereler tarayıcıda
açılır. Ayrıntı: `library/monitor/README.md`.

**Linux (Ubuntu 24.04, denendi)** — bölüm 1'deki derlemeden sonra:

```sh
python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --flash boards/ek_tm4c123gxl/flash_demo
```

Tarayıcı `http://localhost:8765` ile açılır ve üç görünüm **tek sayfada** gelir:

| Yer | Görünüm |
|---|---|
| Sol yarı | İşlemci: paket bacakları + CPU monitör aracı |
| Sağ üst çeyrek | Kart: kartın görseli, düğmeler, LED'ler, seri konsol |
| Sağ alt çeyrek | Birimler: üstte grup sekmeleri (Sistem, GPIO, UART ...), altında o grubun birim sekmeleri; yalnız seçilen birim gösterilir |

Her bölmenin başlığında **Büyüt** (bölmeyi sayfayı kaplayacak kadar büyütür, tekrar basınca eski
yerine döner) ve **Ayrı pencere ↗** (o görünümü kendi penceresinde açar) düğmeleri var. Üç görünümü
ayrı pencerelerde açmak için `http://localhost:8765/windows` ("Üçünü de aç") ya da doğrudan
`/cpu`, `/board`, `/units`. Üst çubuktaki hız, duraklatma ve güç düğmeleri tek sayfada üç görünüm için
ortaktır. Kapatmak için terminalde Ctrl+C.

**Windows (WSL2 ile; WSL2'nin kendisi bu ortamda denenmedi, içindeki Ubuntu adımları Linux ile aynı)**

1. PowerShell (yönetici): `wsl --install -d Ubuntu-24.04`, sonra Ubuntu penceresini açın.
2. Ubuntu içinde: `sudo apt install libsystemc-dev libyaml-cpp-dev cmake g++ python3-yaml python3-jsonschema`
3. `dijital-ikiz` klasörünü WSL içine kopyalayın (ör. `cp -r /mnt/c/Users/<siz>/dijital-ikiz ~/`;
   `/mnt/c` üzerinden derlemek yavaştır), bölüm 1'deki iki `cmake` satırını çalıştırın.
4. `python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --flash boards/ek_tm4c123gxl/flash_demo --no-browser`
5. Windows'taki tarayıcıda `http://localhost:8765` açın (tek sayfa; ayrı pencereler `/windows`).

Doğrudan Windows (WSL'siz) derleme bugün desteklenmiyor: ICDI'nin TCP/pty köprüsü POSIX soketleri
kullanıyor. macOS (`brew install systemc yaml-cpp cmake`) denenmedi.

**Demo yazılımı** (`firmware/tm4c123gxl-demo`, derlenmiş hali `boards/ek_tm4c123gxl/flash_demo/`):
SW1 mod değiştirir (renk döngüsü, PWM ile "nefes", düğmeler), SW2 yanıp sönme süresini değiştirir,
RESET baştan başlatır (konsolda "Reset nedeni: EXT"). Konsoldan: `h` yardım, `1/2/3` mod, `r` yazılım
reseti, `x` bilerek HardFault (CPU aracında görmek için). Test yazılımını izlemek için `--flash`
vermeyin (`flash/` klasörü kullanılır).

Hız: `--speed 0` en hızlı, `--speed 1` gerçek zaman (varsayılan, pencereden de değişir). Yalnız
emülatör, pencere olmadan: `build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --monitor auto`.
Sınama: `(cd build/sim && ctest)` (`monitor` testi izlemeyi uçtan uca dener).

## Dosyalar

| Yol | İçerik |
|---|---|
| `boards/ek_tm4c123gxl.yaml` | Kart dosyası (doğrulandı) |
| `boards/ek_tm4c123gxl.monitor.yaml` | Kartın canlı izleme dosyası (kart görünümü, işlemci, sekmeler) |
| `boards/ek_tm4c123gxl/flash_demo/` | Canlı izleme demosunun binary'si |
| `boards/ek_tm4c123gxl.kesif.md` | Keşif raporu: kanıtlar, açık sorular, emülatör sonuçları |
| `boards/ek_tm4c123gxl/logs/` | Test yazılımının emülatör logları (ana, tam, reset, kablolu) |
| `library/sim/` | `dt_board_sim` ve kart dosyası biçimi (README) |
| `library/monitor/` | Canlı izleme: emülatör tarafı, izleme süreci, pencereler (README) |
| `library/common/` | Ortak arayüzler, manifest ve kart şemaları, doğrulayıcılar |
| `firmware/tm4c123gxl-tests/` | Karta ve ikize yüklenen test yazılımı |
| `firmware/tm4c123gxl-demo/` | Canlı izleme demosu (LED, düğme, PWM, UART) |
| `kart-kesif-rehberi.md` | Başka bir kart için kart dosyası çıkarma rehberi (geri bildirim: `kart-kesif-rehberi-geribildirim.md`) |
