# library/monitor: canlı izleme

Çalışan dijital ikizi, emülatörü yavaşlatmadan **ayrı bir süreçte** (başka çekirdeklerde) izler:

Varsayılan adres `/` üç görünümü **tek sayfada** gösterir: solda yarım ekran İşlemci, sağ üstte
çeyrek Kart, sağ altta çeyrek Birimler. Her bölme aynı sayfanın `?embed` ile açılmış halidir
(`gui/web/all.html`), yani görünümlerin kodu tektir; bölme başlığındaki "Ayrı pencere ↗" aynı
görünümü kendi penceresinde açar, `/windows` üçünü birden ayrı pencerelerde açar.

| Görünüm | Adres | İçerik |
|---|---|---|
| Kart | `/board` | Kartın üstten görünümü. SW1, SW2 ve RESET basılı tutuldukça basılıdır (RESET gerçekten resetler), RGB LED gerçekten yanar/söner (PWM ile kısılmış parlaklık dahil), başlık pinleri canlı seviye, seri konsol (yazılabilir) |
| İşlemci | `/cpu` | Paket bacakları (64 bacak; seviye, yön, o anki fonksiyon) + işlemci modeline özel **CPU monitör aracı** (Cortex-M4F: R0-R15, xPSR, yığınlar, NVIC aktif/bekleyen, hata registerları, SysTick, FPU; PC ve registerlar ELF sembolüyle) |
| Birimler | `/units` | Grup sekmeleri ve altında birim sekmeleri; yalnız seçilen birim gösterilir: register'lar (alan alan çözülmüş), port sinyalleri, birimin kendi değerleri, UART konsolu, olaylar |
| Debug | `/debug` | Durdur, devam, satır/komut adımı, fonksiyondan çık, kesme noktaları, kaynak + makine kodu, değişkenler, bellek (aşağıda "Debug"). Tek sayfada üst çubuktaki **Debug** ile sol üstte açılır |

Kurulum ve çalıştırma: `dijital-ikiz/README.md` bölüm 5.

## Mimari

```
 dt_board_sim (çekirdek 0)                         dt_monitor.py (çekirdek 1..n)        tarayıcı
 ┌───────────────────────────────┐   paylaşımlı    ┌──────────────────────────┐  HTTP   ┌──────────┐
 │ kart modelleri (değişmez)     │   bellek        │ okur (seqlock), farkları │  SSE    │ Kart     │
 │ dt::mon::Monitor              │ ─────────────▶  │ pencerelere iter         │ ──────▶ │ İşlemci  │
 │  probe'lar: değerleri kopyalar│ ◀─────────────  │ komutları halkaya yazar  │ ◀────── │ Birimler │
 │  komutları uygular, hızı ayarlar   komut halkası └──────────────────────────┘  POST   └──────────┘
 └───────────────────────────────┘
```

* **Emülatör tarafı** (`src/monitor.cpp`): simülasyon zamanında her ~1 ms'de bir (duvar saatine göre
  uyarlanır) komutlara bakar; duvar saatinde saniyede `sample_hz` kez tüm değerleri paylaşımlı belleğe
  kopyalar. Kopya yan etkisizdir (register'lar TLM debug yoluyla, `RegTarget::peek` / `Port::peek`
  ile okunur; FIFO boşalmaz, bayrak temizlenmez). `speed: 1` simülasyonu gerçek zamana kilitler.
* **İzleme süreci** (`gui/dt_monitor.py`): yalnız Python standart kütüphanesi. Simülatörü başlatır
  (Linux'ta çekirdek 0'a sabitler, kendini diğer çekirdeklere), belleği okur, pencereleri sunar.
  "Güç: yeniden başlat" simülatörü kapatıp açar.
* **Tarayıcı**: düz HTML/SVG/JS (`gui/web/`), kurulum yok. Tek sayfada veri akışı (SSE) bir tanedir:
  sayfa akışı açar, bölmeler `DT.subscribe` ile ona bağlanır (sonradan açılan bölme o anki durumu
  hemen alır). Ayrı pencerelerin her biri kendi akışını açar. WSL2'de çalışan simülatöre Windows
  tarayıcısından `http://localhost:8765` ile bağlanılır.

Neden paylaşımlı bellek: emülatörün izleme için yaptığı tek iş bir bellek kopyası (~0.4 ms / örnek,
2232 değer); soket ya da kuyruk yok, okuyan süreç ne kadar yavaş olursa olsun emülatör beklemez.
Neden tarayıcı: Linux, WSL2 ve macOS'ta ek paket gerektirmez, sekmeler ve SVG çizimi hazır.

## Modülerlik: üç katman, birbirini bilmez

1. **Birim sözleşmesi** (`<birim>/monitor/`), birimin manifestinin yanında:
   * `monitor.yaml`: birimin dışa açtığı değerler ve eylemler (sözleşme)
   * `probe.cpp`: değerlerin C++ modelden nasıl okunacağı (`DT_MON_PROBE`); model koduna dokunmaz
   * `view.js` (isteğe bağlı): pencere eklentisi; işlemcilerde **CPU monitör aracı** budur
   İzleme çekirdeği, probe'un sözleşmedeki değerlerin tamamını ve yalnız onları sağladığını
   başlangıçta denetler.
2. **Genel probe'lar** (`src/probes.cpp`), birim kodu gerekmez:
   * `registers`: manifestin `registers.list` listesindeki her register, kart dosyasındaki pencere
     adresinden bus router'ın debug yoluyla
   * `signals`: manifestteki her bağlı `signal/irq/clock/reset/analog` portu
3. **Kart izleme dosyası** (`boards/<kart>.monitor.yaml`), kart dosyasının yanında: kartın nasıl
   çizileceği, hangi bileşenin işlemci olduğu, sekme grupları, örnekleme hızı. Kart dosyası kartı
   kurar, izleme dosyası izlemeyi; ikisi yalnız bileşen kimlikleriyle bağlıdır.

Bugün sözleşmesi olan birimler: `cortex_m4f` ve `ti_f28388d` (CPU aracı, debug), `tm4c123_gpio_port`, `icdi_vcp` (konsol),
`led`, `rgb_led`, `push_button`, `reset_button`. Diğer tüm TM4C123 birimleri register ve sinyal
probe'larıyla otomatik izlenir.

### Birim sözleşmesi biçimi (`<birim>/monitor/monitor.yaml`)

```yaml
type: cortex_m4f            # manifest name ile aynı
tool: cpu                   # isteğe bağlı: bu birim işlemci penceresinin aracıdır
plugin: view.js             # isteğe bağlı: pencere eklentisi (bu klasöre göre)
values:
  - { name: pc,  type: u32, group: core, fmt: hex, doc: "..." }
  - { name: s,   type: u32, group: fpu, fmt: f32, count: 32 }          # s[0]..s[31]
  - { name: state, type: u32, group: status, enum: [running, sleeping, lockup, halted] }
  - { name: xpsr, type: u32, group: core, fmt: hex, fields: [{ name: N, lsb: 31, width: 1 }] }
actions:                    # belge: komut "<id> <eylem> [argümanlar]"
  - { name: press, doc: "..." }
```

`type`: `u32 | u64 | f64 | bool`; `fmt`: `hex | dec | bool | bin8 | f32`; `f64` için `unit`.

### Yeni bir işlemci için CPU monitör aracı (ör. C28x / F28379D)

1. `library/cpu/c28x/monitor/monitor.yaml`: C28x register'ları (ACC, XAR0-7, P, XT, ST0/ST1, IER/IFR ...).
2. `library/cpu/c28x/monitor/probe.cpp`: `DT_MON_PROBE(c28x, ...)` ile `dt::cpu::c28x::Core` gözlem
   API'sinden okur.
3. `library/cpu/c28x/monitor/view.js`: `window.DT_PLUGINS.c28x = { mount(el, comp), update() }`.
4. SoC bacak tablosu: `library/soc/f28379d/package/<paket>.yaml` (biçim: `soc/tm4c123/package/`).
5. Kartın izleme dosyasında `cpu_view: { cpu: <id>, package: ..., gpio: {...} }`.
6. `library/sim/CMakeLists.txt` `DT_UNITS` listesindeki birimlerin `monitor/*.cpp` dosyaları
   kendiliğinden derlenir.

## Kart izleme dosyası biçimi (`boards/<kart>.monitor.yaml`)

| Bölüm | İçerik |
|---|---|
| `monitor` | `sample_hz` (pencere güncelleme, varsayılan 30), `speed` (1 = gerçek zaman, 0 = en hızlı), `tick_ms`, `levels` (olay penceresine düşen olay seviyeleri), `shm` (paylaşımlı bellek adı) |
| `sample` | `only: [id...]` ya da `exclude: [id...]`: örneklenen bileşenler |
| `board_view` | `size`, `pcb_color`, `items` (`usb, switch, led, chip, reset, button, rgb_led, crystal`; `comp:` ile canlı), `headers` (pin adları `Pxn` ise canlı) |
| `cpu_view` | `cpu` (bileşen kimliği; araç tipinden seçilir), `package` (kütüphaneye göre bacak tablosu), `gpio` (port harfi -> bileşen) |
| `units_view` | `groups` (sekme grupları), `consoles` (sekmeye konsol: `uart0: icdi`) |

## Debug

Kullanım: `dijital-ikiz/README.md` bölüm 5 "Debug". Pencere: `/debug` (`gui/web/debug.html`); tek sayfada
sol üstte açılan bölme aynı sayfanın `?embed` halidir.

```
 debug.html ──POST /api/cmd──▶ komut halkası ──▶ cortex_m4f probe eylemi ──▶ Core::debug_*  (durdur, adım, kesme noktası)
                                                                               │ çekirdek bir komut sınırında durur
 dbg_* değerleri, "debug" halkası ◀── Monitor::hold (tüm simülasyon donar) ◀── CortexM4F::debug_hold_hook
```

* **Çekirdek** (`library/cpu/cortex_m4f`, `core.hpp` "debugger"): durdurma isteği, `n` komut adım, adres
  aralığı adımı (`step_range LO HI [over]`: PC aralıkta kaldıkça koşar; `over` iken aralıktan çıkan BL/BLX
  çağrısı dönene kadar koşar; kesmeler varsayılan olarak adımın içinde biter), 16 kesme noktası. Debug
  kullanılmıyorken `run()` eski döngüsünü aynen koşar (tek bir bool sınaması, `run()` başında).
* **Sarmalayıcı** (`cortex_m4f_sc.cpp`): çekirdek durunca yerel zamanı eşitler, `cpu_debug_halt` olayını
  yayınlar ve `debug_hold_hook`'u çağırır. İzleme açıkken bu kanca `Monitor::hold`'dur: SystemC çekirdeği
  o komutta bekletilir (zaman ilerlemez), izleme komutları ve örnekleme sürer; başlık durumu bit 3 =
  "debug: durdu". Kanca yoksa yalnız işlemci bekler, kartın geri kalanı çalışır (gerçek çipteki gibi).
* **Satır adımları pencerede** yapılır: kaynak satırının komut aralığı için `step_range` gönderilir; başka bir
  satırın başında durana kadar tekrarlanır (GDB'nin `next`/`step`'i gibi). Çık = içinde bulunulan fonksiyonun
  aralığıyla `step_range ... over`. Satır bilgisi `dt_monitor.py`'nin `/api/code`'undan gelir:
  `objdump -d -l` çıktısı, kaynak dosyaları (ELF başka klasörde derlendiyse yolun sonu `dijital-ikiz/`
  altında aranır) ve RAM'deki OBJECT sembolleri (değişkenler).
* **Kod görünümü** (`debug.html` `renderSrc` / `renderAddr`): "kaynak sırası"nda her kaynak dosyası baştan
  sona çizilir ve `insns` dizisi `(dosya, satır)` anahtarıyla satırlara dağıtılır; bir satırın komutları
  adres sırasıyla altında durur, adres atlayınca kesik çizgi, satırın kodu birden çok fonksiyondaysa
  `‹fonksiyon›` etiketi konur. Başlık dosyalarından yalnız komutlu satırlar çizilir; satır bilgisi ya da
  kaynağı olmayan komutlar sonda adres sırasıyla. "adres sırası" eski düzendir. Satıra tıklanınca kesme
  noktası satırın ilk `line_start` komutuna konur; satırdaki bütün kesme noktaları bir tıkla kalkar.
  Yazı boyutu CSS değişkenleriyle: `--fs` (kod, px) ve `--as` (komutların oranı); sütun genişlikleri
  `--fs`'den hesaplanır, böylece küçük komut satırları hizalı kalır. Ayarlar `localStorage`'da
  (`dt_dbg_fs`, `dt_dbg_as`, `dt_dbg_view`, `dt_dbg_asm`). Sözdizimi renklendirmesi basit bir C
  belirteç ayırıcısıdır (anahtar sözcük, tür, dize, sayı, yorum, önişlemci).
* `dt_board_sim --debug-halt` (izleme ile): işlemci reset vektöründe durarak başlar. `dt_monitor.py --debug`
  ve pencerenin "Debug başlat"ı (`POST /api/power {"action":"debug"}`) bunu kullanır.

### Debug sözleşmesi (başka bir işlemci için)

İşlemcinin `monitor/monitor.yaml`'ı `debug:` anahtarını taşır ve şunları sağlar; pencere yalnız bunları kullanır:

| Eylem | Anlamı |
|---|---|
| `halt` | Bir sonraki komuttan önce dur (uyurken de) |
| `continue` | Devam (PC'deki kesme noktası bir kez atlanır) |
| `step [n] [isr]` | `n` komut yürüt; `isr` verilmezse kesme işleyicileri adımın içinde biter |
| `step_range LO HI [over] [isr]` | PC `[LO,HI)` içindeyken koş; `over`: çağrıların üstünden geç |
| `bp_set ADDR`, `bp_clear ADDR\|all` | Kesme noktası |
| `mem ADDR N` | `N` bayt oku (≤ 1024); yanıt `debug` halkasında `mem 0xADDR <onaltılık>` (okunamayan bayt `--`) |

Ortak C++ karşılığı `include/dt/mon/debug_cores.hpp` (`DebugCores`): `Core::debug_*` arayüzü olan her
çekirdek için (cortex_m4f, c28x) bu değerleri, halkayı ve eylemleri kaydeder.

**Birden çok çekirdek** (`ti_f28388d`): sözleşmede `debug: cores:` listesi bulunur. Her çekirdeğin değerleri
`<ad>_` önekini alır (`cpu1_pc`, `cpu1_dbg_halted` ...), halkası `<ad>_debug`'dır ve ad her eylemin ilk
argümanıdır: `mcu step cpu1 1`, `mcu bp_set cpu2 0x80010`. Ek eylemler: `continue all`, `hold all|core`
(duruşta bütün simülasyon mu, yalnız o çekirdek mi beklesin), `dis ADDR N` (bellekten disassembly). Ek
değerler: `<ad>_dbg_idle` (kesme bekliyor), `<ad>_dbg_held` (resette), `dbg_hold_all`.

| `cores` alanı | Anlamı |
|---|---|
| `name`, `title` | Önek / eylem argümanı ve pencerede görünen ad |
| `isa` | `c28x`: liste `c28x_list` ile; `arm`: objdump ile |
| `flash` | Kart flash klasöründe bu çekirdeğin alt klasörü |
| `word` | Adres birimi 16 bit; `mem` yanıtı kelime başına dört onaltılık hane |
| `fpu64`, `dis` | FPU64 komutlarını çöz; `dis` eylemi var |

C28x kod listesi (`/api/code?core=cpu1`): bu işlemciyi bilen açık bir objdump yok. `c28x_list`
(`library/soc/c2000_common/tools`, simülatörle birlikte derlenir) programı modelin kendi yükleyicisi ve
disassembler'ıyla açar; ELF'te yalnız kod bölümlerini, çalıştıkları adreste listeler. Kaynak satırları
`gui/dwarf_lines.py` ile `.debug_line`'dan (DWARF 2-4) okunur ve komut başlarına oturup oturmadığı
denetlenir; oturmazsa satır gösterilmez. PC listede olmayan bir yerdeyse (RAM'e kopyalanmış kod, boot
ROM, program dosyası yok) pencere `dis` ile bellekten okur.

Değerler (`group: debug`): `dbg_halted`, `dbg_reason` (none, request, breakpoint, step), `dbg_halt_count`
(her duruşta artar; pencere adımın bittiğini bundan anlar), `dbg_bp_count`, `dbg_bp[16]`. Probe durunca
`ProbeContext::holder()` ile aldığı işlevi çağırır (`hold(koşul)`), `start_halted()` `--debug-halt`'ı bildirir.

## Komutlar (izleme sürecinden emülatöre)

`<id> <eylem> [arg]`: `sw1 press`, `sw1 release`, `sw1 click 0.2`, `sw_rst press`, `icdi send 68690d`
(onaltılık bayt), `mcu halt`, `mcu step`, `mcu bp_set 0x32c` (debug). `sim pause | resume | speed X | stop`. Pencere dışında da denenebilir:
`curl -X POST -d '{"cmd":"sw1 click"}' localhost:8765/api/cmd`.

## Paylaşımlı bellek düzeni

`include/dt/mon/shm.hpp` (`Header`, 136 bayt, little-endian). Linux'ta `/dev/shm/dt_monitor_<kart>.shm`,
diğerlerinde geçici klasör. Başlık, düzen (JSON: bileşenler, kanallar, halkalar, kart bağlantıları,
izleme dosyası, paket), değerler (seqlock: `seq` tek iken yazılıyor), geçerlilik baytları, komut
yuvaları (64 × 256 bayt; izleme süreci `cmd_head`, emülatör `cmd_tail` yazar), metin halkaları
(her biri 8 bayt yazma konumu + 64 KB).

## Hız ölçümü (2026-12-19, 4 çekirdekli bulut Linux, emülatör çekirdek 0'a sabit, 3 koşu ortancası)

| Yük | Yalın | İzleme açık | İzleme + 3 pencere |
|---|---|---|---|
| Test yazılımı (3.36 s sim, işlemci hep meşgul) | 5.85 s | 5.87 s (örnekleme %1.0) | 6.14 s (+%5) |
| Demo, 60 s sim, en hızlı (işlemci çoğunlukla WFI) | 2.14 s | 2.30 s | - |

Ölçüm sırasında bulunan ve düzeltilen: bileşen başına olay seviyesi verildiğinde `Publisher::enabled`
her çağrıda bir `std::map<std::string>` araması yapıyordu (bir koşunun ~%15'i). `dt/obs/hub.hpp` artık
seviyeyi önbelleğe alıyor; izleme olmadan da daha hızlı.

## Dosyalar

| Yol | İçerik |
|---|---|
| `include/dt/mon/shm.hpp`, `src/shm.cpp` | Paylaşımlı bellek (POSIX mmap; Windows CreateFileMapping, denenmedi) |
| `include/dt/mon/probe.hpp`, `src/probes.cpp` | Probe API, sözleşme denetimi, genel register/sinyal probe'ları |
| `include/dt/mon/debug_cores.hpp` | İşlemci probe'larının ortak debug değerleri ve eylemleri |
| `include/dt/mon/monitor.hpp`, `src/monitor.cpp` | Emülatör tarafı SystemC modülü |
| `gui/dt_monitor.py` | İzleme süreci (başlatıcı + HTTP sunucu) |
| `gui/dwarf_lines.py` | ELF satır tablosu okuyucu (C28x kaynak satırları) |
| `gui/web/` | Görünümler: `all.html` (tek sayfa), `index.html` (`/windows`), `board.html`, `cpu.html`, `units.html`, `debug.html`, `common.js`, `style.css` |
| `tests/test_monitor.py` | Tümleşik test (ctest `monitor`): değerler, düğme, RESET, PWM, UART, duraklatma, debug (durdur, adım, kesme noktası, bellek, fonksiyondan çık), HardFault |
| `tests/test_monitor_f28388d.py`, `tests/c28x_debug_fw.py` | F28388D debug testi (ctest `monitor_f28388d`): üç çekirdekte kesme noktası ve adım, kod listesi, satır tablosu; test programını kuran betik |
