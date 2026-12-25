# Dijital ikiz kılavuzu: neyin ne olduğu, nasıl çalıştığı, nasıl değiştirileceği

Bu belge projeyi baştan sona, kullanan kişinin gözünden anlatır. Kodun içine girmeden
"bu dosya ne işe yarar, bunu değiştirirsem ne olur" sorularına cevap verir. Bilinmeyen bir
kelimeye takılırsanız en sondaki **Sözlük** bölümüne bakın.

İçindekiler

1. [Proje tek paragrafta](#1-proje-tek-paragrafta)
2. [Büyük resim](#2-büyük-resim)
3. [Parçalar tek tek](#3-parçalar-tek-tek)
4. [Bir çalıştırmada sırayla ne olur](#4-bir-çalıştırmada-sırayla-ne-olur)
5. [Klasör haritası](#5-klasör-haritası)
6. [Çalıştırma tarifleri](#6-çalıştırma-tarifleri)
7. [Değiştirme tarifleri ("kart dosyasını değiştirmek" ne demek)](#7-değiştirme-tarifleri)
8. [Kütüphanede ne var, ne kullanılıyor](#8-kütüphanede-ne-var-ne-kullanılıyor)
9. [18 Aralık mimari belgesinden farklar](#9-18-aralık-mimari-belgesinden-farklar)
10. [Sık karşılaşılan durumlar](#10-sık-karşılaşılan-durumlar)
11. [Sözlük](#11-sözlük)

---

## 1. Proje tek paragrafta

Gerçek bir geliştirme kartını (bugün TI **EK-TM4C123GXL LaunchPad**) bilgisayarda taklit ediyoruz.
Karta yüklediğiniz program dosyasının (`.elf`, `.bin`, `.hex`) **aynısını**, hiç değiştirmeden,
bu taklit kart çalıştırır. Program LED yakar, düğme okur, seri porttan yazı yazar; siz de bunları
tarayıcıda canlı görürsünüz ve isterseniz kodda adım adım ilerlersiniz. Amaç donanımı değil,
karta yüklenecek **yazılımı** test etmektir. "Dijital ikiz" bu taklit kartın adıdır.

---

## 2. Büyük resim

Her şey üç katmanda düşünülebilir: **parçalar** (kütüphane), **kartı tarif eden dosyalar**
(boards klasörü) ve **çalıştıran programlar** (simülatör ve izleme).

```
   ┌───────────────────────── KÜTÜPHANE  (library/) ─────────────────────────┐
   │  Her parça bir "birim": işlemci çekirdeği, GPIO portu, UART, zamanlayıcı,│
   │  LED, düğme ... Her birimin klasöründe:                                  │
   │    manifest.yaml   -> "ben neyim, ayarlarım ve uçlarım neler" belgesi    │
   │    src/ include/   -> birimin C++ modeli                                 │
   │    monitor/        -> (varsa) izleme ekranına ne göstereceği             │
   └──────────────────────────────────┬───────────────────────────────────────┘
                                      │  "type: push_button" diye adıyla çağrılır
   ┌─────────────────────────── KART  (boards/) ──────────────────────────────┐
   │  ek_tm4c123gxl.yaml          KART DOSYASI: hangi parçalar var, birbirine │
   │                              nasıl bağlı, program hangi klasörde         │
   │  ek_tm4c123gxl.monitor.yaml  İZLEME DOSYASI: tarayıcıda kart nasıl çizilir│
   │  ek_tm4c123gxl/flash/        FLASH KLASÖRÜ: karta "yüklenmiş" program    │
   │  ek_tm4c123gxl/flash_demo/   demo programın flash klasörü                │
   └──────────────────────────────────┬───────────────────────────────────────┘
                                      │  okunur
   ┌──────────────────────── ÇALIŞTIRAN PROGRAMLAR ───────────────────────────┐
   │  dt_board_sim   (C++)    kart dosyasını okur, kartı kurar, programı      │
   │                          yükler, simülasyonu koşturur                    │
   │  dt_monitor.py  (Python) dt_board_sim'i başlatır, ondan canlı değerleri  │
   │                          okur, tarayıcıya sunar                          │
   │  tarayıcı                http://localhost:8765 : kart, işlemci, birimler,│
   │                          seri konsol, debug                              │
   └──────────────────────────────────────────────────────────────────────────┘
```

Akılda tutulacak üç cümle:

* **Kütüphane** parçaları bilir ama hiçbir kartı bilmez.
* **Kart dosyası** bir kartı parçalardan kurar; içinde C++ yoktur, yalnız YAML (düz metin) vardır.
  Yeni bir kart için kod yazılmaz, bu dosya yazılır.
* **Program dosyası** (firmware) kart dosyasının gösterdiği flash klasöründen okunur; değiştirmek
  için o klasördeki dosyayı değiştirirsiniz.

---

## 3. Parçalar tek tek

### 3.1 Birim (bileşen) ve manifest

Gerçek bir kartta çip içinde ve kart üstünde birçok parça vardır: işlemci, GPIO portları, UART'lar,
zamanlayıcılar, LED, düğme... Kütüphanede bunların her biri bir **birim**dir (belgelerde "bileşen"
de denir, aynı şey). Her birimin kendi klasörü vardır, ör. `library/board_parts/push_button/`.

Her birimin klasöründe bir **`manifest.yaml`** bulunur. Manifest, birimin kimlik kartıdır:

```yaml
# library/board_parts/push_button/manifest.yaml (kısaltılmış)
name: push_button              # kart dosyasında "type:" olarak yazılan ad
kind: board_part               # ne tür bir parça
params:                        # ayarlanabilir değerler, varsayılanları ve sınırları
  active_low: { type: boolean, default: true }
  bounce_s:   { type: number, unit: s, default: 0, min: 0 }
ports:                         # dışarıya açılan uçlar (bağlantı noktaları)
  out: { iface: net, dir: out }
example: |                     # kart dosyasında nasıl yazılacağına örnek
  - id: sw1
    type: push_button
```

Kart dosyasında yazabileceğiniz her `type`, her parametre adı ve her port adı bir manifestten
gelir. Manifestte olmayan bir şeyi yazarsanız doğrulayıcı hangi satırda neyin yanlış olduğunu söyler.

### 3.2 İşlemci çekirdekleri

İşlemci de bir birimdir ama özeldir: programın makine komutlarını tek tek yürütür
(**ISS**, komut seviyesinde simülatör). Kütüphanede iki çekirdek var:

| Çekirdek | Klasör | Durum |
|---|---|---|
| Cortex-M4F (TM4C123'ün işlemcisi) | `library/cpu/cortex_m4f/` | Kart simülatörüne bağlı, LaunchPad'de çalışıyor |
| TI C28x (F28379D'nin işlemcisi) | `library/cpu/c28x/` | Kendi testleri ve kendi çalıştırıcısı var, kart simülatörüne henüz bağlı değil |

Çekirdek yalnız işlemcidir; bellek, saat, çevre birimleri ayrı birimlerdir ve kart dosyasında
çekirdeğe bağlanır.

C2000 çiplerinin ortak parçaları (C28x çekirdeğinin bağlandığı veri yolu, flash klasörü, boot,
zaman döngüsü, PIE, CPU zamanlayıcıları, SCI, watchdog, GPIO, program yükleyici)
`library/soc/c2000_common/` katmanındadır. Çip klasörü (`soc/f28379d/`) yalnız çipe özgü olanı
(bellek haritası, saat ağacı, boot pinleri) ekler. F28388D'nin CPU1'i (`soc/f28388d/cpu1/`) ve CPU2'si
(`soc/f28388d/cpu2/`) de aynı katmanı kullanır; ikisi `soc/f28388d/c28x_dual/` ile IPC üzerinden
birlikte çalışır. F28388D'nin CM çekirdeği (`soc/f28388d/cm/`) TM4C'nin Cortex-M4F modelini FPU'suz
kullanır, UART0'ı TM4C UART modelidir; CPU1 ile `soc/f28388d/cpu1_cm/` üzerinden IPC ile çalışır.
Üç çekirdeğin birlikte çalışması sonraki adımda (M5).

### 3.3 Kart dosyası (`boards/ek_tm4c123gxl.yaml`)

Kartın tarifi. Dört bölümü var:

| Bölüm | Ne söyler | Örnek |
|---|---|---|
| `board` | Kartın adı ve kısa açıklaması | `name: ek_tm4c123gxl` |
| `flash` | Programın hangi klasörde durduğu | `dir: ek_tm4c123gxl/flash` (kart dosyasına göre yol) |
| `components` | Kartta hangi birimler var, her birinin kimliği (`id`) ve ayarları | `- { id: sw1, type: push_button, params: { active_low: true } }` |
| `connections` | Birimlerin uçları birbirine nasıl bağlı | `- { from: sw1.out, to: "gpiof.pad[4]" }` |

`id` sizin verdiğiniz isimdir (`sw1`, `gpiof`, `mcu`); `type` kütüphanedeki manifestin `name`'idir.
Bir bağlantı her zaman `kimlik.port` biçimindedir: `sw1.out` "sw1 düğmesinin out ucu",
`gpiof.pad[4]` "F portunun 4 numaralı pini (PF4)" demektir.

Dosyada çok satır var ama türleri azdır:

```yaml
- { from: mcu.bus, to: bus }                                  # işlemci sistem veri yoluna bağlı
- { from: bus, to: uart0.bus, at: 0x4000C000, size: 0x1000 }  # UART0 register'ları bu adreste
- { from: sysctl.sysclk_hz, to: [mcu.clk_hz, uart0.sysclk_hz] }  # sistem saati bu birimlere gider
- { from: uart0.irq, to: "mcu.irq[5]" }                       # UART0 kesmesi = NVIC 5 numara
- { from: uart1.tx, to: "gpiob.alt[1]", pmc: 1 }              # pin çoklayıcı: U1TX, PB1'de seçilirse
- { from: "gpiof.pad[1]", to: led_rgb.r }                     # PF1 pini RGB LED'in kırmızısına teli
```

Satırların yanındaki `# KESIN | UG ...` gibi yorumlar bilginin nereden geldiğini gösterir (kanıt notu);
çalışmayı etkilemez.

### 3.4 İzleme dosyası (`boards/ek_tm4c123gxl.monitor.yaml`)

Kart dosyası kartı **kurar**, izleme dosyası kartın tarayıcıda nasıl **gösterileceğini** söyler:
kartın üstten çizimi (düğme, LED, başlık pinlerinin yeri), hangi bileşenin işlemci olduğu,
Birimler bölmesindeki sekme grupları, saniyede kaç kez güncelleme yapılacağı.

İki dosya birbirine yalnız bileşen kimlikleriyle (`sw1`, `mcu`, `gpiof`) bağlıdır. Kart dosyasına yeni
bir parça eklerseniz, izleme ekranında belirli bir yerde görünmesi için izleme dosyasına da adını
yazarsınız (bkz. 7.3). İzleme dosyası yoksa ya da eksikse kart yine aynı şekilde çalışır.

### 3.5 Flash klasörü ve program dosyası (firmware)

Gerçek kartta programı UniFlash ya da OpenOCD ile flash belleğe yazarsınız. İkizde bunun karşılığı
**flash klasörüne bir dosya koymak**tır:

```
boards/ek_tm4c123gxl/flash/          <- kart dosyasındaki flash.dir bu klasörü gösterir
├── tm4c123gxl_tests.elf             <- karta "yüklü" program (tek dosya koyun)
└── .dt_state/                       <- ikizin kendi oluşturduğu kalıcı bellek
    ├── flash.bin, eeprom.bin           (program çalışırken flash'a/EEPROM'a yazdıkları)
    └── source.txt                      (hangi dosyadan yüklendiği)
```

* Klasöre `.elf`, `.out`, `.axf`, `.hex`, `.s19`, TI-TXT ya da `.bin` konabilir; biçim içerikten tanınır.
  Birden çok dosya varsa `.elf` tercih edilir. `.elf` debug için en iyisidir (fonksiyon adları, kaynak satırları).
* `.dt_state/` gerçek kartın kapatıp açınca silinmeyen belleği gibidir. Program dosyası değişince
  ikiz bunu fark eder ve flash'ı yeniden yazar; EEPROM korunur. Tamamen sıfırdan başlamak için
  `.dt_state/` klasörünü silin.
* Projede iki flash klasörü var: `flash/` (test yazılımı, kart dosyasının varsayılanı) ve
  `flash_demo/` (canlı izleme demosu). Hangisinin kullanılacağını `--flash` seçeneği belirler.

Programların kaynakları `firmware/` altında: `firmware/tm4c123gxl-tests/` (her birimi deneyen test
yazılımı) ve `firmware/tm4c123gxl-demo/` (LED, düğme, PWM, seri konsol demosu). Derlenmiş halleri
kendi `out/` klasörlerindedir.

### 3.6 `dt_board_sim`: kartı çalıştıran program

`library/sim/` altında, C++ ile yazılmış komut satırı programı. Derleyince
`build/sim/dt_board_sim` olarak oluşur. Yaptığı iş:

1. Kart dosyasını ve kütüphanedeki tüm manifestleri okur, kuralları denetler.
2. Her `components` satırı için kütüphaneden o birimin C++ modelini oluşturur.
3. Her `connections` satırını gerçek bir bağlantıya çevirir (tel, kesme hattı, veri yolu, adres penceresi).
4. Flash klasöründeki programı belleğe yükler, işlemciyi reset durumundan başlatır.
5. Simülasyonu koşturur; seri port çıktısını ekrana yazar.

Tek başına (pencere olmadan) kullanılabilir; test yazılımı ve otomatik denemeler böyle çalışır.

Bütün birimler aynı **simülasyon saatini** paylaşır. Bunu **SystemC** kütüphanesi sağlar:
"şu an simülasyonda saat kaç, sıradaki olay ne" işini o yürütür.

### 3.7 İzleme süreci (`dt_monitor.py`) ve tarayıcı

`library/monitor/gui/dt_monitor.py`, Python ile yazılmış ve ek paket istemeyen başlatıcıdır:

* `dt_board_sim`'i başlatır (ayrı bir **süreç** olarak, Linux'ta ayrı bir işlemci çekirdeğinde).
* Simülatörle **paylaşımlı bellek** üzerinden konuşur: simülatör değerleri saniyede ~30 kez belleğe
  kopyalar, izleme süreci oradan okur. Böylece izleme simülasyonu yavaşlatmaz.
* Küçük bir web sunucusu açar (`http://localhost:8765`) ve tarayıcıya sayfaları sunar.
* Tarayıcıdan gelen komutları (düğmeye bas, seri porta yaz, durdur, adım at) simülatöre iletir.

```
 dt_board_sim  ──(paylaşımlı bellek: değerler)──▶  dt_monitor.py  ──(HTTP)──▶  tarayıcı
               ◀──(komut halkası: "sw1 press")────                ◀──────────
```

Tarayıcıdaki tek sayfa (`/`) şu bölmelerden oluşur:

| Bölme | Ne gösterir |
|---|---|
| İşlemci (sol) | Çipin 64 bacağı (her birinin seviyesi ve o anki görevi) ve CPU aracı: R0-R15, PC, yığınlar, kesmeler, hata register'ları, FPU |
| Kart (sağ üst) | Kartın çizimi: SW1, SW2, RESET düğmeleri basılabilir, RGB LED yanar, başlık pinleri canlı, altta **seri konsol** (UART0 = ICDI sanal COM portu). Konsolun altındaki **Karta gönder** kutusuna yazdığınız karta gider |
| Birimler (sağ alt) | Gruplar (Sistem, GPIO, UART ...) ve her birimin register'ları, sinyalleri, olayları |
| Debug (üst çubuktaki **Debug** ile açılır) | Durdur, devam, satır/komut adımı, kesme noktaları, kaynak kod, değişkenler, bellek |

Bir birim için izleme ekranında ne görüneceği birimin `monitor/` klasöründe tanımlıdır
(ör. `library/board_parts/push_button/monitor/monitor.yaml`). Böyle bir klasörü olmayan birimler
de register ve sinyalleriyle otomatik gösterilir.

### 3.8 Debug

Debug, programı istediğiniz yerde durdurup adım adım ilerletmektir (Code Composer Studio ya da
GDB'deki gibi). İkizde işlemci durduğunda **bütün kart** donar: zaman ilerlemez, zamanlayıcılar
saymaz, böylece durduğunuz andaki durumu bütün bölmelerde görürsünüz. Kaynak satırlarını göstermek
için flash klasöründe `.elf` olmalı ve `arm-none-eabi-objdump` (ya da `llvm-objdump`) kurulu olmalıdır.
Kod görünümü kaynak dosyayı yazıldığı gibi gösterir; makine komutları her satırın altında daha küçük
yazıyla durur, yazı boyutu ayarlanabilir. F28388D'de CPU1, CPU2 ve CM ayrı ayrı seçilip yürütülür
(README bölüm 5b). Düğmeler, kısayollar ve görünüm ayarları README'de, teknik
ayrıntı `library/monitor/README.md` "Debug" bölümünde.

---

## 4. Bir çalıştırmada sırayla ne olur

`python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --flash boards/ek_tm4c123gxl/flash_demo`
komutunu verdiğinizde:

```
1. dt_monitor.py   izleme dosyasını bulur (ek_tm4c123gxl.monitor.yaml, kart dosyasının yanında)
2. dt_monitor.py   build/sim/dt_board_sim'i başlatır, kart dosyasını ve --flash klasörünü verir
3. dt_board_sim    kart dosyasını okur ─▶ library/**/manifest.yaml dosyalarıyla denetler
4. dt_board_sim    57 birimi kurar, 421 bağlantıyı yapar
5. tm4c123_memory  flash_demo/ içindeki tm4c123gxl_demo.elf'i flash'a yükler (.dt_state/ ile karşılaştırarak)
6. cortex_m4f      reset vektöründen başlar; program saatleri, GPIO'ları, UART'ı ayarlar
7. demo programı   UART0'a yazı yazar ─▶ icdi birimi alır ─▶ seri konsolda görünür
8. dt_monitor.py   paylaşımlı bellekten değerleri okur, tarayıcıya iter (http://localhost:8765)
9. siz             SW1'e tıklarsınız ─▶ "sw1 click" komutu ─▶ sw1 birimi PF4 telini toprağa çeker
                   ─▶ GPIO F kesme üretir ─▶ program modu değiştirir ─▶ LED rengi değişir
```

9. adımdaki zincirin her halkası kart dosyasında bir satırdır:
`sw1.out -> gpiof.pad[4]`, `gpiof.irq -> mcu.irq[30]`, `gpiof.pad[1..3] -> led_rgb.r/b/g`.
Kart dosyasını okurken bu zinciri izlemek, dosyayı anlamanın en kolay yoludur.

---

## 5. Klasör haritası

```
dijital-ikiz/
├── README.md                  kısa giriş: kurulum ve ilk çalıştırma
├── KILAVUZ.md                 bu belge
├── kart-kesif-rehberi.md      YENİ bir kart için kart dosyası çıkarma rehberi (dil modeli için yazıldı)
│
├── boards/                    KARTLAR
│   ├── ek_tm4c123gxl.yaml           kart dosyası
│   ├── ek_tm4c123gxl.monitor.yaml   izleme dosyası
│   ├── ek_tm4c123gxl.kesif.md       kart dosyası çıkarılırken bulunan kanıtlar ve açık sorular (S-xx)
│   └── ek_tm4c123gxl/
│       ├── flash/                   test yazılımı (varsayılan program)
│       ├── flash_demo/              demo programı
│       └── logs/                    test yazılımının ikizdeki çıktıları (karşılaştırma için)
│
├── firmware/                  KARTA YÜKLENEN PROGRAMLARIN KAYNAKLARI
│   ├── tm4c123gxl-tests/            her birimi deneyen test yazılımı (+ log karşılaştırma araçları)
│   └── tm4c123gxl-demo/             canlı izleme demosu
│
├── library/                   KÜTÜPHANE (birimler ve araçlar)
│   ├── common/                      ortak arayüzler, şemalar, doğrulayıcılar (validate_board.py)
│   ├── cpu/cortex_m4f/              Cortex-M4F işlemci çekirdeği
│   ├── cpu/c28x/                    C28x işlemci çekirdeği (kart simülatöründe F28388D ile)
│   ├── soc/tm4c123/                 TM4C123 çipinin çevre birimleri: gpio, uart, timer, adc, pwm,
│   │                                ssi, i2c, can, usb, qei, udma, watchdog, hibernation, sysctl,
│   │                                memory, package (bacak tablosu)
│   ├── soc/c2000_common/            C2000 çiplerinin ortak katmanı (F28379D ve F28388D kullanır; kontrol birimleri M6, I2C/SPI M8, dış kesmeler XINT)
│   ├── soc/f28379d/                 F28379D çipi (ayrı çalıştırıcı, kart simülatörüne henüz bağlı değil)
│   ├── soc/f28388d/                 F28388D: cpu1, cpu2, cm, shared, c28x_dual (CPU1 + CPU2 ve IPC, M3), cpu1_cm (CPU1 + CM, UART0 ve IPC, M4; ayrı çalıştırıcılar), device (üçü birlikte; kart dosyasında ti_f28388d), emif (EMIF1 ile FPGA'ya bağlı; FPGA kesmesi GPIO60 -> XINT1), dcan ve mcan birim modelleri (karta bağlı değil)
│   ├── board_parts/                 kart üstü parçalar: led, rgb_led, push_button, reset_button
│   ├── sensors/                     sensörler: as5048a, quadrature_encoder
│   ├── interfaces/rs485/            ortak RS-485 alıcı-verici (LTC2855, ADM2682E, ADM2491E; type: rs485_transceiver)
│   ├── fpga/                        FPGA konteyneri, MAX 10, Cyclone V, EMIF köprüsü (boards/f28388d_kart.yaml'da: F28388D -> EMIF1 -> Cyclone V)
│   ├── sim/                         dt_board_sim (kart dosyasını okuyup çalıştıran program)
│   └── monitor/                     canlı izleme: emülatör tarafı + dt_monitor.py + web sayfaları
│
└── build/                     derleme çıktısı (git'te yok; cmake ile oluşur)
    └── sim/dt_board_sim
```

Bir birimin klasörü hep aynı düzendedir:

```
library/soc/tm4c123/uart/
├── manifest.yaml          kimlik kartı (ad, parametreler, portlar)
├── README.md              ne yapar, nasıl kullanılır
├── VERI_SAYFASI_NOTLARI.md  veri sayfasından okunanlar ve varsayımlar
├── example_board.yaml     birimi deneyen küçük örnek kart
├── include/ src/          C++ modeli
├── tests/                 birimin kendi testleri
└── monitor/               (varsa) izleme ekranı tanımı
```

---

## 6. Çalıştırma tarifleri

Hepsi `dijital-ikiz/` klasöründe, WSL2 Ubuntu terminalinde çalıştırılır. İlk kurulum README'de.

### 6.1 Demoyu tarayıcıda izlemek

```sh
python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --flash boards/ek_tm4c123gxl/flash_demo --no-browser
```

Sonra Windows'taki tarayıcıda `http://localhost:8765`. Demo: SW1 mod değiştirir, SW2 yanıp sönme
süresini değiştirir, RESET baştan başlatır. Kart bölmesindeki seri konsolun altındaki **Karta gönder**
kutusuna `h` yazıp Enter'a basarsanız komut listesini verir (`1/2/3` mod, `f` hızlı, `s` yavaş, `r`, `x`).
Akan `t=... mod=...` satırları programın kendi durum çıktısıdır. Kapatmak için terminalde Ctrl+C.

### 6.2 Test yazılımını çalıştırmak (pencere olmadan)

```sh
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --press-on-prompt --uart-log emu.log
```

`--flash` verilmediği için kart dosyasındaki `flash/` klasörü (test yazılımı) kullanılır. Program
her birimi dener, sonuçları yazar, `END` satırında simülasyon biter. `--press-on-prompt`, program
"SW1'e bas" dediğinde düğmeye sizin yerinize basar.

Gerçek karttan aldığınız logla karşılaştırmak için:

```sh
python3 firmware/tm4c123gxl-tests/tools/compare_logs.py kart.log emu.log
```

### 6.3 Test yazılımını tarayıcıda izlemek

6.1'deki komutun `--flash ...` kısmını silin; varsayılan `flash/` klasörü kullanılır.

### 6.4 Debug ile başlatmak

6.1'deki komutun sonuna `--debug` ekleyin. Program `main`'in başında durur. Normal başlattıysanız
üst çubuktaki **Debug** düğmesi de aynı bölmeyi açar.

### 6.5 Seri porta kendi terminalinizden bağlanmak

```sh
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --set icdi.mode=tcp --set icdi.realtime=true --no-stop
nc 127.0.0.1 5000          # başka bir terminalde
```

### 6.6 Her şeyin çalıştığını sınamak

```sh
(cd build/sim && ctest)
```

---

## 7. Değiştirme tarifleri

**"Kart dosyasını değiştirmek"**, `boards/ek_tm4c123gxl.yaml` dosyasını bir metin düzenleyicide
(VS Code, nano) açıp satır eklemek, silmek ya da bir değeri değiştirmek demektir. Kod derlemeye
gerek yoktur: dosyayı kaydedip simülasyonu yeniden başlatmak yeter (tarayıcıda **Güç: yeniden başlat**
ya da komutu yeniden çalıştırmak). Gerçek kartta lehim yapmanın, kablo takmanın ya da bir parçayı
değiştirmenin karşılığıdır.

Her değişiklikten sonra önce **doğrulayın**:

```sh
python3 library/common/tools/validate_board.py boards/ek_tm4c123gxl.yaml
```

Doğruysa `OK (57 components, 421 connections, ...)` gibi bir satır yazar. Yanlışsa hangi satırda ne olduğunu söyler, ör.:

```
connections[386].to: 'led' has no port 'giris' (ports: in)
```

Bir birimin hangi uçları olduğunu görmek için:

```sh
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --list-ports
```

Değiştirmeden önce dosyanın bir kopyasını almak ya da git ile geri dönebileceğinizi bilmek iyi olur
(`git diff boards/` ne değiştiğini, `git checkout boards/ek_tm4c123gxl.yaml` eski haline dönmeyi sağlar).

### 7.1 Kablo takmak: kablolu testleri açmak

Test yazılımı, kartta PE1-PC5 ve PE2-PC6 arasına kablo takılırsa ek testler yapar. Kart dosyasının
sonuna doğru bu iki kablo yorum (`#`) olarak durur:

```yaml
  # - { from: "gpioe.pad[1]", to: "gpioc.pad[5]" }
  # - { from: "gpioe.pad[2]", to: "gpioc.pad[6]" }
```

Satır başındaki `# ` işaretini silmek, kartta o kabloyu takmak demektir:

```yaml
  - { from: "gpioe.pad[1]", to: "gpioc.pad[5]" }
  - { from: "gpioe.pad[2]", to: "gpioc.pad[6]" }
```

Kablo artık takılı değilse `#`'i geri koyun.

### 7.2 Bir parçanın ayarını değiştirmek

Gerçek düğmeler basınca birkaç kez "sıçrar" (kontak titreşimi). SW1'in böyle davranmasını isterseniz
`components` bölümündeki satırı şöyle değiştirin:

```yaml
  # önce
  - { id: sw1, type: push_button, params: { active_low: true } }
  # sonra: her basışta 2 ms içinde 4 ek titreşim
  - { id: sw1, type: push_button, params: { active_low: true, bounce_s: 0.002, bounce_edges: 4 } }
```

Hangi ayarların olduğu birimin manifestinde (`library/board_parts/push_button/manifest.yaml`,
`params:` bölümü) yazar.

Dosyayı değiştirmeden, yalnız bir çalıştırmalık denemek için `--set` kullanılır:

```sh
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --set sw1.bounce_s=0.002 --set sw1.bounce_edges=4
```

### 7.3 Yeni bir parça eklemek: PB5'e harici bir LED

Kartta olmayan bir LED'i PB5 pinine bağlamak iki satırdır. `components` bölümüne parçayı ekleyin:

```yaml
  - { id: led_ext, type: led, params: { active_high: true, color: green } }
```

`connections` bölümüne de telini:

```yaml
  - { from: "gpiob.pad[5]", to: led_ext.in }
```

`led` tipi ve `in` ucu `library/board_parts/led/manifest.yaml`'dan geldi. Programınız PB5'i çıkış
yapıp 1 yazınca LED yanar. LED'in tarayıcıda Birimler bölmesinin "Kart" sekmesinde görünmesi için
izleme dosyasında (`boards/ek_tm4c123gxl.monitor.yaml`) o grubun listesine adını ekleyin:

```yaml
    - { title: Kart, comps: [led_rgb, sw1, sw2, sw_rst, led_ext] }
```

### 7.4 Başka bir program çalıştırmak

Kart dosyasına dokunmanız gerekmez. Kendi programınızı (TM4C123GH6PM için derlenmiş `.elf` ya da `.bin`)
yeni bir klasöre koyun ve `--flash` ile o klasörü verin:

```sh
mkdir -p boards/ek_tm4c123gxl/flash_benim
cp ~/projem/Debug/projem.out boards/ek_tm4c123gxl/flash_benim/
python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --flash boards/ek_tm4c123gxl/flash_benim --no-browser
```

Klasörde tek program dosyası olmasına dikkat edin. TivaWare'in `ROM_xxx()` fonksiyonlarını kullanan
bir program bugün HardFault'a düşer; çözümü `library/sim/README.md` "ROM_ çağrıları" bölümünde.

### 7.5 Demo ya da test programını yeniden derlemek

```sh
sudo apt install gcc-arm-none-eabi
make -C firmware/tm4c123gxl-demo
cp firmware/tm4c123gxl-demo/out/tm4c123gxl_demo.elf boards/ek_tm4c123gxl/flash_demo/
```

### 7.6 Yeni bir kart

Yeni bir kart, `boards/` altına yeni bir kart dosyası (ve isterseniz izleme dosyası) yazmaktır.
Adım adım yöntem `kart-kesif-rehberi.md`'de. Kartın çipindeki birimlerin kütüphanede olması ve
`dt_board_sim`'e bağlı olması gerekir (bkz. bölüm 8); bugün bu TM4C123 ailesi için hazır.

---

## 8. Kütüphanede ne var, ne kullanılıyor

Kütüphanedeki her şey `dt_board_sim`'e bağlı değil. Bağlı olanlar kart dosyasında `type:` olarak
yazılabilir; diğerleri kendi klasöründe kendi testleri ve (bazılarında) kendi çalıştırıcısıyla duruyor.

| Grup | Birimler | Kart dosyasında kullanılabilir mi |
|---|---|---|
| İşlemci | `cortex_m4f` | Evet |
| TM4C123 çipi | `tm4c123_memory`, `tm4c123_sysctl`, `tm4c123_gpio_port`, `tm4c123_uart`, `tm4c123_gptm`, `tm4c123_watchdog`, `tm4c123_adc`, `tm4c123_ssi`, `tm4c123_i2c`, `tm4c123_pwm`, `tm4c123_qei`, `tm4c123_udma`, `tm4c123_hibernation`, `tm4c123_can`, `tm4c123_usb` | Evet |
| Kart parçaları | `led`, `rgb_led`, `push_button`, `reset_button`, `icdi_vcp`, `usb_host` | Evet |
| Arayüz | `rs485_transceiver` (LTC2855, ADM2682E, ADM2491E tek modelde; parça eşleme kuralı `library/interfaces/rs485/manifest.yaml` başında) | Evet |
| Yardımcılar | `bus_router`, `can_bus`, `i2c_bus`, `i2c_mem_slave`, `spi_cs_demux`, `quadrature_encoder` | Evet |
| C2000 | `cpu/c28x`, `soc/c2000_common` (ortak katman), `soc/f28379d`, `soc/f28388d/cpu1`, `soc/f28388d/c28x_dual`, `soc/f28388d/cm`, `soc/f28388d/cpu1_cm` | Hayır: kendi çalıştırıcıları var (`f28379d_run`, `f28388d_cpu1_run`, `f28388d_dual_run`, `f28388d_cm_run`) |
| F28388D | `ti_f28388d` (`soc/f28388d/device`: CPU1 + CPU2 + CM) | Evet |
| FPGA | `intel_cyclone5_5cea7`, `mt25ql256` (yapılandırma flash'ı); EMIF1 veri yolu bağlantıda `via: emif_bridge` ile, kesme `fpga.irq[n]` -> `mcu.gpio[n]` | Evet |
| FPGA (diğer) | `fpga/devices/max10` | Hayır: kendi testleri var |
| Sensör | `sensors/as5048a` | Hayır: kendi testleri var |

Hangi birimlerin bağlı olduğunun listesi `library/sim/CMakeLists.txt` dosyasındaki `DT_UNITS`
satırında ve `library/sim/src/factories.cpp` dosyasındadır. Bir birimi bağlamak bir C++ işidir
(fabrika satırı eklemek), kart dosyasıyla yapılmaz.

---

## 9. 18 Aralık mimari belgesinden farklar

"Dijital ikiz emülatörü mimari belgesi" kod yazılmadan önce yazıldı. Ana fikirler aynen uygulandı
(değişmeyen binary, SystemC, manifest + katı şema + doğrulayıcı, kart dosyasının dört bölümü,
flash klasörü). Ayrıntıda farklar var; ikisi çelişirse kod ve bu kılavuz geçerlidir:

| Mimari belgesinde | Bugün |
|---|---|
| Birimler `components/` klasöründe | `library/` klasöründe (`kart-kesif-rehberi.md` hâlâ `components/**` diyor; anlamı `library/**`) |
| Dört arayüz tipi: `bus`, `irq`, `signal`, `analog` | Yedi: bunlara ek olarak `clock` (frekans), `reset` ve `net` (pin teli; birden çok ucun paylaştığı tel) |
| Gözlem: log, dalga formu, panel | Olay kaydı (`--events`) ve tarayıcıda canlı izleme + debug. Dalga formu yok |
| İzleme dosyası yok | `boards/<kart>.monitor.yaml` eklendi |
| FPGA blokları kart dosyasında `blocks:` ile | Aynı: `blocks:` (`intel_cyclone5_5cea7`), CPU bağlantısı `via: emif_bridge`. SPI köprüsü yok |
| İlk hedef F28379D | İlk çalışan kart EK-TM4C123GXL; F28379D modeli ayrı duruyor |

---

## 10. Sık karşılaşılan durumlar

| Durum | Sebep ve çözüm |
|---|---|
| Programı değiştirdim ama eskisi çalışıyor | Flash klasöründe iki program dosyası olabilir (ELF tercih edilir). Klasörde tek dosya bırakın. `--flash` ile doğru klasörü verdiğinizi kontrol edin |
| Program bir önceki çalıştırmadan kalan değerleri görüyor | `.dt_state/` gerçek kartın kalıcı belleğidir. Sıfırdan başlamak için silin |
| Kart dosyasını değiştirdim, hiç açılmıyor | `validate_board.py` çalıştırın; hatayı satırıyla söyler. En sık hata: `"gpiof.pad[4]"` gibi köşeli parantezli uçları tırnaksız yazmak |
| Debug'da kaynak kod görünmüyor | Flash klasöründe `.elf` olmalı ve `sudo apt install binutils-arm-none-eabi` kurulu olmalı |
| `ROM_xxx` çağıran program HardFault'a düşüyor | ROM içeriği ikizde yok; `library/sim/README.md` "ROM_ çağrıları" |
| Tarayıcı açılmıyor (WSL2) | `--no-browser` ile başlatıp Windows tarayıcısında `http://localhost:8765` açın |

---

## 11. Sözlük

| Terim | Anlamı |
|---|---|
| **Dijital ikiz** | Gerçek kartın bilgisayardaki taklidi; aynı programı çalıştırır |
| **Emülatör, simülatör** | Bu projede aynı şey: kartı taklit eden program (`dt_board_sim`) |
| **Birim, bileşen** | Kütüphanedeki tek bir parça modeli (UART, LED, işlemci ...). `components` bölümündeki her satır bir birimdir |
| **Manifest** | Birimin kimlik kartı (`manifest.yaml`): adı, parametreleri, portları, örneği |
| **Kart dosyası** | `boards/<kart>.yaml`: kartı birimlerden kuran tarif |
| **İzleme dosyası** | `boards/<kart>.monitor.yaml`: kartın tarayıcıda nasıl gösterileceği |
| **`id`** | Kart dosyasında bir birime verilen isim (`sw1`, `gpiof`) |
| **`type`** | Birimin kütüphanedeki adı (`push_button`); manifestteki `name` |
| **Parametre (`params`)** | Bir birimin ayarı (düğme aktif düşük mü, saat kaç Hz) |
| **Port, uç** | Birimin bağlantı noktası (`sw1.out`, `uart0.irq`). Dizi portları `pad[4]` gibi yazılır |
| **Bağlantı (`connections`)** | İki ucu birleştiren satır: `from` -> `to` |
| **Şema** | Kart dosyasının izin verilen biçimi (`library/common/board.schema.json`); bilinmeyen alan hata verir |
| **Doğrulayıcı** | `validate_board.py`: kart dosyasını şemaya ve manifestlere göre denetler |
| **Firmware, binary, program dosyası** | Karta yüklenen derlenmiş program (`.elf`, `.out`, `.bin`, `.hex`) |
| **ELF / `.out`** | Programın sembol ve satır bilgisi de taşıyan biçimi; CCS'in `.out`'u da ELF'tir |
| **Flash klasörü** | İkize "yüklü" programın durduğu klasör |
| **`.dt_state`** | İkizin flash ve EEPROM içeriğini sakladığı klasör (kalıcı bellek) |
| **SystemC** | Birimlerin aynı simülasyon saatinde çalışmasını sağlayan C++ kütüphanesi |
| **TLM** | SystemC'nin veri yolu işlemleri için kullandığı yöntem ("şu adrese şu veriyi yaz") |
| **Simülasyon zamanı** | İkizin içindeki saat; gerçek zamandan hızlı ya da yavaş akabilir (`--speed`) |
| **ISS** | Komut seviyesinde simülatör; işlemci modelinin programı komut komut yürütmesi |
| **Cortex-M4F** | TM4C123'ün işlemci çekirdeği (ARM, kayan nokta birimli) |
| **C28x** | TI C2000 (ör. F28379D) işlemci çekirdeği |
| **SoC** | Tek çip üzerindeki sistem: işlemci + bellek + çevre birimleri (TM4C123GH6PM) |
| **Çevre birimi** | Çipteki işlemci dışı birimler: GPIO, UART, zamanlayıcı, ADC ... |
| **Register** | Çevre biriminin ayar ve durum hücresi; program belirli bir adrese yazarak birimi yönetir |
| **Bus, veri yolu (`bus_router`)** | İşlemcinin okuma/yazmalarını adresine göre doğru birime yönlendiren parça |
| **Adres penceresi (`at:`, `size:`)** | Bir birimin register'larının bellek haritasındaki yeri |
| **IRQ, kesme** | Birimin işlemciye "benimle ilgilen" sinyali |
| **NVIC** | Cortex-M'nin kesme denetleyicisi; `mcu.irq[5]` 5 numaralı kesme girişidir |
| **Net, tel** | Pin teli; bağlı tüm uçlar aynı teli paylaşır (gerçek karttaki bakır yol gibi) |
| **Pad** | GPIO pininin dış ucu (`gpiof.pad[4]` = PF4) |
| **Pin çoklayıcı (`alt`, `pmc`)** | Bir pinin GPIO yerine UART, PWM gibi bir birime verilmesi; `pmc` GPIOPCTL kodu |
| **GPIO** | Genel amaçlı giriş/çıkış pinleri (PA0..PF4) |
| **UART** | Seri haberleşme birimi |
| **ICDI** | LaunchPad üzerindeki hata ayıklayıcı çip (In-Circuit Debug Interface); karta USB'den program yükler |
| **VCP** | Sanal COM portu (Virtual COM Port): ICDI'nin UART0'ı bilgisayara USB üzerinden seri port olarak göstermesi. İkizde `icdi` birimi (`icdi_vcp`) bunu taklit eder; tarayıcıdaki seri konsol budur |
| **Seri konsol** | UART0'dan gelen yazının göründüğü, yazdığınızın karta gittiği kutu |
| **PWM** | Darbe genişlik modülasyonu; LED parlaklığını ayarlamak için kullanılır |
| **SysTick** | Cortex-M'nin içindeki basit zamanlayıcı |
| **HardFault** | Programın geçersiz bir şey yaptığında işlemcinin düştüğü hata durumu |
| **WFI** | İşlemcinin kesme gelene kadar uyuduğu komut |
| **Probe** | Bir birimin değerlerini izleme ekranı için okuyan küçük kod parçası |
| **Paylaşımlı bellek** | İki programın (simülatör ve izleme) birlikte kullandığı bellek alanı |
| **Süreç** | Ayrı çalışan bir program; simülatör ve izleme iki ayrı süreçtir |
| **Kesme noktası (breakpoint)** | Programın gelince durduğu yer |
| **Adım (step)** | Debug'da bir satır ya da bir komut ilerlemek |
| **ROM_ çağrıları** | TivaWare'in çipin ROM'undaki hazır fonksiyonları; ikizde ROM içeriği yok |
| **TivaWare** | TI'ın TM4C kütüphanesi; projedeki programlar onu kullanmıyor |
| **CMake, ctest** | Derleme aracı ve onun test çalıştırıcısı |
| **WSL2** | Windows içinde çalışan Linux (Ubuntu) |
| **Güven etiketleri (KESIN, CIKARIM, VARSAYILAN)** | Kart dosyası yorumlarında bir değerin ne kadar kesin bilindiği |
| **S-xx, G-x, B-x** | Keşif raporu ve birim notlarındaki açık soru ve varsayım numaraları |
