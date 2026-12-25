# Kart konfigürasyonu keşif rehberi

Bu rehber, bir dil modelinin (ör. DeepSeek) bir gömülü kartın dijital ikiz konfigürasyonunu, yani `boards/<kart_adi>.yaml` dosyasını, adım adım çıkarması içindir.

Rehber "Dijital ikiz emülatörü mimari belgesi" ile birlikte kullanılır. Mimari belgesiyle bu rehber çelişirse mimari belgesi geçerlidir.

---

## 0. Önce bunu oku

### Senin görevin

Sana bir kartın kaynakları verilecek: çoğu zaman kartın tüm yazılımı (firmware kaynak kodu ve proje dosyaları), bazen şematik, veri sayfası (datasheet), teknik referans kılavuzu (TRM) ve FPGA kaynakları.

Bu kaynaklardan kartın dijital ikizini tarif eden YAML dosyasını çıkaracaksın. Bulamadığın her bilgiyi Hakan'a soracaksın. Hakan yeni kaynak gönderecek, sen de ilgili adımları yeniden çalıştırıp dosyayı güncelleyeceksin.

### Projenin amacı (kararlarını buna göre ver)

- Amaç **yazılımı test etmektir**, donanımı değil.
- Gerçek karta yüklenen binary (`.out` veya hex) ikizde **hiç değiştirilmeden** çalışmalıdır.
- Bu yüzden önemli olan, yazılımın **gördüğü** her şeydir: adresler, register'lar, kesmeler, saat frekansı, boot yolu, çevre birimleri ve onlara bağlı dış dünya.
- Sinyal bütünlüğü, güç, kapı seviyesi zamanlama gibi konular kapsam dışıdır. Bunları arama.

### Altın kurallar

1. **Asla değer uydurma.** Bir değeri kaynakta göremiyorsan YAML'a yazma; soru listesine ekle.
2. **Her değerin kaynağı olmalı.** Dosya ve satır (`src/device.h:42`) veya belge ve sayfa (`şematik s.3`, `SPRUHM8 bölüm 3.4`).
3. **Yalnızca kütüphanedeki bileşenleri kullan.** `type` değerleri ve parametre adları `components/**/manifest.yaml` dosyalarından gelir. Manifestte olmayan bir tip veya parametre adı yazma.
4. **Şema katıdır.** Kart şemasında bilinmeyen alan hata verir (`additionalProperties: false`). Bu yüzden güven ve kaynak bilgisini YAML alanı olarak değil, **YAML yorumu** (`# ...`) olarak yaz.
5. **YAML'da yeri olmayan bilgiyi atma.** Keşif raporuna yaz ve "manifestte yeri yok" diye işaretle (bkz. bölüm 4).
6. **Adım adım ilerle.** Her adımın bulgusunu hemen kanıt tablosuna yaz, sonra bir sonraki adıma geç.
7. **Bulamadığında dur ve devam et.** Bir adımda bilgi eksikse soruyu yaz ve sonraki adıma geç. Bütün soruları sonda tek listede Hakan'a ver.
8. **Çelişkide seçme, sor.** İki kaynak farklı söylüyorsa (ör. kod 200 MHz, şematik 100 MHz kristal ve PLL ayarı farklı) ikisini de yaz ve soru aç.
9. **Mimari kararı verme.** Mimari belgesinin "Açık sorular" bölümündeki konuları (seri protokol seviyesi, hex biçimleri, Get Mode dışındaki boot modları, test dili vb.) sen karara bağlama. Karşılaştığında soru listesine "mimari açık soru" olarak ekle.

---

## 1. Güven seviyeleri

Her bulguya bu dört seviyeden birini ver.

| Seviye | Anlamı | YAML'a yazılır mı |
|---|---|---|
| `KESIN` | Kaynakta doğrudan yazıyor (ör. `#define DEVICE_SYSCLK_FREQ 200000000`) | Evet |
| `CIKARIM` | Birden çok ipucundan çıkardın (ör. pin mux EMIF pinlerini açıyor ve kod 0x100000'e yazıyor) | Evet, yorumda gerekçesiyle ve soru listesinde "onay" olarak |
| `VARSAYILAN` | Kaynakta yok, manifestteki varsayılan değer kullanıldı | Evet, ama yalnızca yazılımın davranışını değiştirmeyen alanlarda; hepsi raporda listelenir |
| `BILINMIYOR` | Bulunamadı | Hayır; soru açılır |

Yazılımın davranışını değiştiren alanlarda `VARSAYILAN` kullanma, soru aç. Bunlar: saat frekansları, adresler, boot pinleri, baud hızları, SPI modu ve çerçeve biçimi, kesme hatları, ADC kanal eşleşmeleri.

### YAML'da yorum biçimi

Her değerin yanına veya üstüne bu biçimde yorum yaz:

```yaml
    params:
      sysclk_hz: 200000000   # KESIN | device/device.h:58 DEVICE_SYSCLK_FREQ
```

Bilinmeyen bir alan için:

```yaml
  # AÇIK: S-04 | fpga.clock_hz bulunamadı, bu alan yazılmadı
```

Kartı çalıştırmak için kaynaksız bir değer konduysa (şema yokken parça bağlantısı, adres, direnç;
`VARSAYILAN` ya da `CIKARIM`), yorumun sonuna `GUNCELLE(K-xx, soru n)` işaretini ekle: K-xx keşif
raporundaki gerekçe satırı, n açık sorunun numarası (soru yoksa yalnız `GUNCELLE(K-xx)`).

```yaml
    params: { add0: low, add1: low }   # VARSAYILAN | adres 0x48, I2C-A'da (K-12)  GUNCELLE(K-12, soru 7)
```

Şema ya da cevap gelince `grep -n GUNCELLE boards/<kart_adi>.yaml` ile hepsini bul. Her biri için
değeri düzelt, etiketi `KESIN | <kaynak>` yap, `GUNCELLE`'yi sil, keşif raporundaki K-xx satırını ve
soru listesini güncelle, doğrulayıcıyı yeniden çalıştır.

---

## 2. Çalışma sırası (özet)

```
Adım 0  Kaynak envanteri çıkar
Adım 1  Kart kimliği
Adım 2  Ana işlemci (CPU/MCU)
Adım 3  Saat ve çekirdek özellikleri
          └─ çok çekirdek varsa → 3a
Adım 4  Bellek haritası ve bağlayıcı (linker)
          └─ harici bellek varsa → 4a
Adım 5  Binary, flash ve boot
Adım 6  FPGA var mı?
          ├─ hayır → Adım 7
          └─ evet  → 6a parça → 6b CPU–FPGA bağlantı tipi
                       ├─ EMIF → 6c-EMIF
                       ├─ SPI  → 6c-SPI
                       └─ başka → 6c-DİĞER (soru)
                     → 6d FPGA register haritası ve IP blokları
                     → 6e FPGA → CPU kesmeleri
                     → 6f FPGA saati
Adım 7  DMA var mı?
          └─ evet → 7a kanallar, tetikler, uçlar
Adım 8  Kesmeler
Adım 9  Kullanılan çevre birimleri (her biri için alt adım)
Adım 10 Karttaki diğer çipler ve sensörler
          └─ arayüz, glue, karşılaştırıcı, osilatör vb. → 10a ortak modeller
Adım 11 Bağlantılar (connections)
Adım 12 Test sistemine açılan arayüzler
Adım 13 YAML'ı yaz, doğrula, düzelt
Adım 14 Raporu ve soru listesini teslim et
```

Bir adım "hayır" ile biterse bunu da kanıt tablosuna yaz (ör. "FPGA yok, KESIN, şematik s.1 parça listesi"). "Yok" da bir bulgudur ve kaynağı olmalıdır. Kanıt bulamazsan "yok" deme, `BILINMIYOR` de.

---

## 3. Adımlar

Her adım aynı yapıdadır:

- **Ne belirlenecek**
- **Neden gerekli** (ikiz için)
- **Yazılımda nereye bakılır**
- **Belgelerde nereye bakılır**
- **YAML'a ne yazılır**
- **Dallanma**
- **Bulunamazsa**

Arama kalıpları TI C2000 (F28379D) örneklidir, çünkü ilk hedef bu işlemcidir. Başka işlemcide aynı mantıkla o işlemcinin karşılığını ara.

---

### Adım 0 — Kaynak envanteri

**Ne belirlenecek:** Elinde hangi kaynakların olduğu ve hangi dosyaların gerçekten derlemeye girdiği.

**Neden gerekli:** Büyük bir yazılım deposunda kullanılmayan örnek dosyalar, eski projeler ve başka kartlara ait dosyalar olabilir. Yanlış dosyadan okunan değer yanlış ikiz üretir.

**Yazılımda nereye bakılır:**

- Proje ve derleme dosyaları: `.project`, `.cproject`, `.ccsproject`, `makefile`, `*.mk`, `CMakeLists.txt`, `*.spec`, derleme betikleri.
- Bağlayıcı komut dosyaları: `*.cmd` (TI), `*.ld`.
- Derleme yapılandırmaları (build configuration): ör. `CPU1_RAM`, `CPU1_FLASH`. Karta yüklenen binary'yi üreten yapılandırmayı bul. Genellikle adında `FLASH` geçer.
- Derleme seçenekleri: `--define=...`, `-D...`, `--silicon_version`, `--float_support`, `--tmu_support`, `--vcu_support`, `--cla_support`.
- Hangi `.c`/`.asm` dosyalarının derlemeye dahil olduğu (proje dosyasında hariç tutulanlar dahil).

**Belgelerde nereye bakılır:** Hakan'ın verdiği belge listesi.

**Kanıt tablosuna yaz:**

- Kaynak listesi: her dosya veya klasör, türü (kod, şematik, veri sayfası, TRM, HDL), sürümü veya tarihi.
- Seçilen derleme yapılandırması ve neden seçildiği.
- Kullanılan tanımlar (`--define`) listesi.

**Dallanma:**

- Birden çok derleme yapılandırması varsa ve hangisinin karta yüklendiği belli değilse → soru aç (ENGELLEYİCİ).
- Birden çok proje varsa (ör. CPU1 ve CPU2 için ayrı projeler) → hepsini listele; Adım 3a'da kullanacaksın.

**Bulunamazsa:** Proje dosyası hiç yoksa yalnızca kaynak koddan çalış ve "derleme yapılandırması bilinmiyor" sorusunu aç.

---

### Adım 1 — Kart kimliği

**Ne belirlenecek:** Kartın adı ve kısa açıklaması.

**Neden gerekli:** Dosya `boards/<kart_adi>.yaml` olarak kaydedilir.

**Yazılımda nereye bakılır:** Proje adı, `README`, kart tanım başlıkları (ör. `board.h`, `#define _LAUNCHXL_F28379D`), sürüm dizeleri.

**Belgelerde nereye bakılır:** Şematiğin başlık bloğu, kart kılavuzunun kapağı.

**YAML'a ne yazılır:**

```yaml
board:
  name: <kart_adi>          # küçük harf, boşluk yok, alt çizgi
  description: <bir cümle>
```

**Bulunamazsa:** Hakan'a sor. Sorana kadar geçici ad olarak `kart_taslak` kullan ve yorumda belirt.

---

### Adım 2 — Ana işlemci (CPU/MCU)

**Ne belirlenecek:** İşlemcinin tam parça numarası (ör. `TMS320F28379D`) ve paketi.

**Neden gerekli:** İkizde CPU, komut seviyesinde simülatör (ISS) ile modellenir. Doğru CPU bileşeni seçilmezse binary hiç çalışmaz.

**Yazılımda nereye bakılır:**

- Aygıt başlıkları: `F2837xD_device.h`, `F2837xD_*.h`, `device.h`, `driverlib` klasörü.
- Derleme seçenekleri: `--silicon_version=28`, aygıt tanımları.
- Bağlayıcı dosyasının adı (ör. `2837xD_FLASH_lnk_cpu1.cmd`).
- CCS proje dosyasındaki aygıt seçimi (`.ccsproject` içinde `deviceVariant`).

**Belgelerde nereye bakılır:** Şematikte işlemci sembolü ve parça listesi (BOM).

**YAML'a ne yazılır:**

```yaml
components:
  - id: mcu
    type: <manifestteki CPU tipi, ör. ti_f28379d>   # KESIN | <kaynak>
```

**Dallanma:**

- Kütüphanede bu işlemcinin manifesti var → devam et.
- Manifest yok → **kütüphane eksiği** sorusu aç (ENGELLEYİCİ). Bu durumda CPU'ya bağlı tüm adımları yine de yap ve bulguları rapora yaz, ama YAML'da CPU bileşenini yazma.
- Aynı aile ama farklı varyant (ör. manifestte F28379D var, kartta F28377D var) → manifestin "desteklenen parça numaraları" listesine bak. Listede yoksa soru aç; kendin "nasılsa benzer" deme.

---

### Adım 3 — Saat ve çekirdek özellikleri

**Ne belirlenecek:**

- Sistem saati (SYSCLK) ve kaynağı (kristal, dahili osilatör), PLL ayarları.
- Çevre birimi saat bölücüleri (ör. LSPCLK).
- Kullanılan çekirdek birimleri: FPU, TMU, VCU, CLA.
- Kaç çekirdek kullanılıyor (F28379D'de iki C28x çekirdeği var).

**Neden gerekli:** Zamanlayıcılar, PWM, UART baud hızı ve tüm zaman ölçümleri saate bağlıdır. Yanlış saat, yazılımın zamanlamasını bozar. Derleyici FPU/TMU/VCU komutları ürettiyse, ISS'in bunları desteklemesi gerekir.

**Yazılımda nereye bakılır:**

- `DEVICE_SYSCLK_FREQ`, `DEVICE_OSCSRC_FREQ`, `DEVICE_SETCLOCK_CFG`, `DEVICE_LSPCLK_FREQ` gibi tanımlar (`device.h`).
- `SysCtl_setClock(...)`, `InitSysPll(...)`, `SysCtl_setLowSpeedClock(...)` çağrıları.
- Derleme seçenekleri: `--float_support=fpu32`, `--tmu_support=tmu0`, `--vcu_support`, `--cla_support`.
- CLA kodu: `.cla` uzantılı dosyalar, `CLA_mapTaskVector`, `Cla1Regs`.

**Belgelerde nereye bakılır:** Şematikte kristal/osilatör frekansı; veri sayfasında izin verilen maksimum frekans.

**YAML'a ne yazılır:** CPU manifestinde karşılığı olan parametreler (ör. `sysclk_hz`). Parametre adını manifestten al.

**Dallanma:**

- Kodda saat ayarı ile şematikteki kristal çelişiyorsa → soru aç.
- CLA, TMU veya VCU kullanılıyorsa ve CPU manifestinde bunlar için parametre yoksa → raporda "manifestte yeri yok" olarak yaz ve soru aç (ÖNEMLİ). Mimari belgesinde bu birimler sonraki kilometre taşındadır.
- **İkinci çekirdek kullanılıyorsa → Adım 3a.**

#### Adım 3a — Çok çekirdek (yalnızca ikinci çekirdek kullanılıyorsa)

**Ne belirlenecek:** CPU2 için ayrı proje ve binary var mı, çekirdekler arası haberleşme (IPC) nasıl, hangi çevre birimi hangi çekirdeğe verilmiş.

**Yazılımda nereye bakılır:** `CPU1`/`CPU2` tanımları, `*_cpu2.cmd` bağlayıcı dosyaları, `IPC_` fonksiyonları, `GPIO_setMasterCore(...)`, `SysCtl_selectCPUForPeripheral(...)`, `MemCfg_setGSRAMMasterSel(...)`.

**Kanıt tablosuna yaz:** CPU2 binary'sinin adı, IPC kullanılan yerler, çekirdeğe atanan çevre birimleri, paylaşılan RAM blokları.

**Bulunamazsa / yeri yoksa:** İkinci çekirdeğin YAML'da nasıl ifade edileceği mimari belgesinde örneklenmemiştir. Manifestte yoksa raporda yaz ve soru aç.

---

### Adım 4 — Bellek haritası ve bağlayıcı

**Ne belirlenecek:** Programın hangi bölümleri (section) hangi belleğe yerleştiriliyor; hangi RAM ve flash bölgeleri kullanılıyor; flash'tan RAM'e kopyalanan kod var mı.

**Neden gerekli:** Yükleyici binary'yi bölüm adreslerine göre flash ve RAM modeline yerleştirir. C28x belleği 16 bit sözcük adreslidir; adresler bayt değil sözcük olarak okunur.

**Yazılımda nereye bakılır:**

- Bağlayıcı dosyası (`*.cmd`): `MEMORY { ... }` bloğu (bölge adları, başlangıç, uzunluk) ve `SECTIONS { ... }` bloğu (`.text`, `.cinit`, `.const`, `.ebss`/`.bss`, `.stack`, `codestart`, `ramfuncs`/`.TI.ramfunc`).
- `#pragma CODE_SECTION`, `#pragma DATA_SECTION` kullanımları.
- `memcpy(&RamfuncsRunStart, &RamfuncsLoadStart, ...)` gibi flash'tan RAM'e kopyalama.
- Bellek yapılandırması: `MemCfg_...` çağrıları.

**Belgelerde nereye bakılır:** Veri sayfası ve TRM'de bellek haritası tablosu.

**YAML'a ne yazılır:** CPU manifestinde bellek ile ilgili parametre varsa onu yaz. Bellek bölgeleri genellikle CPU bileşeninin içindedir; bağlayıcı dosyasındaki bölgeleri raporda tablo olarak ver.

**Dallanma:**

- Bağlayıcı dosyası CPU'nun iç belleği dışında bir adres kullanıyorsa (ör. EMIF penceresi) → **harici bellek veya FPGA olabilir → Adım 4a** ve Adım 6.

#### Adım 4a — Harici bellek (yalnızca varsa)

**Ne belirlenecek:** Harici SRAM/SDRAM/flash çipi var mı, hangi arayüzle bağlı (EMIF, SPI), adres penceresi ve boyutu.

**Yazılımda nereye bakılır:** `EMIF_` yapılandırma çağrıları, EMIF pin mux (`GPIO_setPinConfig(GPIO_xx_EM1...)`), harici bellek sürücüleri (SPI flash için JEDEC kimlik komutu `0x9F`, okuma komutu `0x03`/`0x0B`).

**Belgelerde nereye bakılır:** Şematikte bellek çipi ve parça numarası, çipin veri sayfası.

**YAML'a ne yazılır:** Kütüphanede bu bellek için manifest varsa bir `memory` bileşeni ve ona bağlantı. Yoksa kütüphane eksiği sorusu.

**Dikkat:** EMIF'e bağlı bir çipin bellek mi FPGA mı olduğunu adres tek başına söylemez. Şematiğe veya çipi kullanan koda bak.

---

### Adım 5 — Binary, flash ve boot

**Ne belirlenecek:**

- Karta hangi dosya yükleniyor: `.out` (TI COFF/ELF) mı, hex mi? Hex ise hangi biçim (Intel hex, TI-TXT vb.)?
- `.out` dosyasında sembol tablosu var mı (hata ayıklama bilgisi)?
- Boot modu pinleri ve karttaki seviyeleri.
- Giriş noktası (entry point) ve flash başlangıç adresi.

**Neden gerekli:** Mimari belgesine göre kullanıcı binary'yi `flash` klasörüne koyar; yükleyici biçimi tanır, flash'a yazar; Boot ROM boot pinlerini okur ve flash giriş noktasına atlar. Sembol tablosu varsa gözlem katmanı fonksiyon ve değişken adlarını gösterir.

**Yazılımda nereye bakılır:**

- Derleme sonrası adımlar: `hex2000` çağrısı ve seçenekleri (`--intel`, `--ti_txt`, `--boot`, `--sci8` vb.).
- Bağlayıcı seçenekleri: `--entry_point`, `-e`, `codestart` bölümünün yerleştiği bölge (`BEGIN`).
- `codestart`, `_c_int00`, `code_start` sembolleri.
- Hata ayıklama seçenekleri: `-g`, `--symdebug`.
- Boot ile ilgili kod: OTP ayarları, `BOOTCTRL`, `Device_bootCPU2(...)`.

**Belgelerde nereye bakılır:**

- Şematikte boot pinleri (F28379D için varsayılan GPIO72 ve GPIO84), çekme dirençleri, anahtarlar (switch) veya jumper'lar.
- TRM'de boot modu tablosu ve flash giriş adresi.

**YAML'a ne yazılır:**

```yaml
  - id: mcu
    type: ti_f28379d
    params:
      boot_pins: { gpio72: 1, gpio84: 1 }   # KESIN | şematik s.4, R12/R13 yukarı çekme
flash:
  dir: flash/
  target: mcu.flash
```

**Dallanma:**

- Boot pinleri Get Mode dışında bir modu seçiyorsa (SCI boot, paralel I/O, bekleme) → soru aç (ENGELLEYİCİ). Mimari belgesine göre ilk sürümde yalnızca Get Mode → flash yolu modellenir.
- Boot pinleri anahtar veya jumper ile değişebiliyorsa → hangi konumun kullanıldığını sor.
- Binary hex ve biçimi belirsizse → soru aç ("mimari açık soru: hex biçimleri").
- CPU2 de flash'tan açılıyorsa → Adım 3a bulgularıyla birlikte raporda yaz.

---

### Adım 6 — FPGA var mı?

**Ne belirlenecek:** Kartta FPGA (veya CPLD) var mı.

**Yazılımda nereye bakılır:** `fpga`, `FPGA`, `cpld`, `xilinx`, `altera`, `lattice`, `bitstream` kelimeleri; FPGA register tanımları (`FPGA_BASE`, `FPGA_REG_...`); FPGA programlama kodu (konfigürasyon pinleri, `DONE`, `PROG_B`, `nCONFIG`).

**Belgelerde nereye bakılır:** Şematik ve parça listesi; FPGA proje dosyaları (`.xpr`, `.qpf`, `.ldf`), HDL kaynakları (`.v`, `.sv`, `.vhd`).

**Dallanma:**

- FPGA yok (kanıtıyla) → Adım 7.
- FPGA var → 6a'dan 6f'ye kadar sırayla.
- Belirsiz (kod bir FPGA adresine yazıyor ama şematik yok) → soru aç ve 6a'dan devam et; bulduklarını `CIKARIM` olarak işaretle.

#### Adım 6a — FPGA parçası

**Ne belirlenecek:** FPGA'nın üreticisi ve parça numarası, FPGA bitstream'inin CPU tarafından mı yüklendiği yoksa kendi flash'ından mı açıldığı.

**Neden gerekli:** İkizde FPGA davranışsal bir konteyner olarak modellenir; içi bire bir modellenmez. Parça numarası çoğu zaman kayıt için yeterlidir. Ama CPU yazılımı bitstream yüklüyorsa, bu yükleme yolu da yazılımın davranışının parçasıdır.

**YAML'a ne yazılır:**

```yaml
  - id: fpga
    type: fpga_container        # KESIN | şematik U5 <parça no>
```

**Dallanma:** CPU bitstream yüklüyorsa (konfigürasyon pinlerini süren kod varsa) → raporda yaz ve soru aç: "İkizde bitstream yükleme yolu modellenecek mi?" (mimari belgesinde tanımlı değil).

#### Adım 6b — CPU–FPGA bağlantı tipi

**Ne belirlenecek:** CPU FPGA ile hangi yolla konuşuyor.

**Neden gerekli:** Mimari belgesinde iki köprü var: **EMIF** (bellek eşlemli) ve **SPI** (çerçeve tabanlı). Köprü, CPU'nun gördüğü bus işlemini FPGA'nın adres haritasına çevirir.

**Yazılımda nereye bakılır:**

- EMIF ipuçları: `EMIF_` çağrıları, `EM1` pin mux'ları, FPGA registerlarına işaretçi ile erişim (`*(volatile uint16_t *)(FPGA_BASE + ...)`, `HWREGH(...)`).
- SPI ipuçları: FPGA'ya özel fonksiyonların içinde `SPI_writeDataBlockingNonFIFO`, `SPI_transmit...`, `SpiaRegs.SPITXBUF` gibi SPI erişimleri; chip-select GPIO'su.
- Başka yollar: paralel GPIO, UART, McBSP, uPP.

**Belgelerde nereye bakılır:** Şematikte CPU ile FPGA arasındaki hatlar.

**Dallanma:**

- EMIF → 6c-EMIF
- SPI → 6c-SPI
- İkisi birden → ikisini de yap; her biri ayrı bağlantıdır.
- Başka bir yol → 6c-DİĞER

#### Adım 6c-EMIF

**Ne belirlenecek:** Hangi EMIF (EMIF1/EMIF2), hangi chip-select (CS) bölgesi, taban adres, veri genişliği (8/16/32 bit), bekleme durumları (wait states) ve zamanlama parametreleri.

**Yazılımda nereye bakılır:**

- `EMIF_setAsyncTimingParams(...)`, `EMIF_setAsyncDataBusWidth(...)`, `EMIF_setAsyncMode(...)`, `EMIF_selectController(...)` veya register erişimi (`Emif1Regs.ASYNC_CS2_CR`).
- CS bölgesinin taban adresi tanımı (aygıt başlığında veya FPGA sürücüsünde). Taban adresi TRM'deki EMIF bellek haritasıyla karşılaştır.
- `GPIO_setPinConfig(GPIO_xx_EM1...)` pin mux satırları.

**YAML'a ne yazılır:**

```yaml
connections:
  - { from: mcu.emif1, to: fpga.bridge, via: emif_bridge, params: { base: <adres>, width: <bit> } }
    # base: KESIN | drivers/fpga.h:12 FPGA_BASE
    # width: KESIN | drivers/emif_init.c:40 EMIF_ASYNC_DATA_WIDTH_16
```

Parametre adlarını (`base`, `width`, bekleme durumları vb.) köprünün manifestinden al
(`library/fpga/bridges/emif16/manifest.yaml`). Bilmen gerekenler:

- `base` C28x **kelime** adresidir ve bir chip select'in başı olmalıdır (EMIF1: CS2 `0x100000`, CS3 `0x300000`, CS4 `0x380000`; EMIF2: CS2 `0x2000`). FPGA pencerenin ortasında başlıyorsa `fpga_base` kullan.
- `width` bugün yalnız 16. Kart 32 bit kullanıyorsa **kütüphane eksiği** sorusu aç.
- Setup/strobe/hold sürelerini YAML'a yazma: `ti_f28388d` modeli bunları yazılımın yazdığı `ASYNC_CSx_CR` register'ından alır. YAML'a yalnız FPGA tarafını yaz (`fpga_wait_cycles`, `addr_shift`).
- Çalışan örnek: `boards/f28388d_kart.yaml` (varsayımlar K-18..K-21).

#### Adım 6c-SPI

**Ne belirlenecek:**

- Hangi SPI çevre birimi (SPIA/SPIB/SPIC), CPU master mı?
- SPI modu (saat kutbu ve fazı), bit hızı, karakter uzunluğu.
- Chip-select hattı (donanım STE mi, GPIO mu?).
- **Çerçeve biçimi:** bir FPGA işlemi kaç bit komut, kaç bit adres, kaç bit veriden oluşuyor; okuma ile yazma nasıl ayrılıyor; bit sırası.

**Neden gerekli:** Mimari belgesine göre SPI çerçeve biçimi konfigürasyonda tanımlanır (ör. 8 bit komut + 16 bit adres + 16 bit veri). Köprü çerçeveyi çözüp FPGA'da işlem yapar.

**Yazılımda nereye bakılır:**

- `SPI_setConfig(base, lspclk, SPI_PROT_POLxPHAx, SPI_MODE_..., bitRate, dataWidth)` veya `SPICCR`/`SPICTL` register ayarları.
- FPGA'ya okuma/yazma yapan fonksiyonlar (ör. `fpga_write(addr, data)`). Bu fonksiyonun SPI'ya ne sırayla ne gönderdiğini satır satır izle. Komut sabitlerini (ör. `#define FPGA_CMD_READ 0x03`) not et.
- FPGA HDL'si varsa SPI alıcı modülü (çerçeveyi nasıl çözdüğü).

**YAML'a ne yazılır:** SPI köprüsü bağlantısı; komut, adres ve veri alanlarının bit genişlikleri ve SPI modu. Köprünün tip adını ve parametre adlarını SPI köprüsü manifestinden al.

**Bulunamazsa:** Çerçeve biçimi yazılımda net değilse soru aç (ENGELLEYİCİ). En iyi kaynak FPGA HDL'sindeki SPI alıcısı veya FPGA register haritası belgesidir.

#### Adım 6c-DİĞER

Mimari belgesinde EMIF ve SPI dışında bir köprü tanımlı değil. Bağlantıyı olabildiğince ayrıntılı rapora yaz (hatlar, protokol, kod konumu) ve **kütüphane eksiği** sorusu aç (ENGELLEYİCİ). YAML'da bu bağlantıyı yazma.

#### Adım 6d — FPGA register haritası ve IP blokları

**Ne belirlenecek:** CPU'nun FPGA'da gördüğü register'lar (adres, ad, işlev) ve bunların hangi işlevsel bloğa ait olduğu.

**Neden gerekli:** FPGA konteynerinin içine IP blokları takılır. Her bloğun taban adresi ve parametreleri konfigürasyonda verilir. Kütüphanedeki bloklar: `ip_uart`, `ip_gpio`, `ip_fft`, `ip_filter`, `ip_custom` (mimari belgesindeki adlar). Bugün modeli olanlar: `ip_regbank` (register bankası), `ip_scratch_ram`, `ip_avalon_pio`, `ip_avalon_uart`; güncel liste FPGA bileşeninin manifestindedir (`blocks`).

**Yazılımda nereye bakılır:** FPGA register tanımları (`#define FPGA_UART_DATA 0x0000`), FPGA sürücü fonksiyonları, bu register'lara yazılan değerlerin anlamı (yorumlar, bit alanları).

**Belgelerde nereye bakılır:** FPGA register haritası belgesi; HDL'de adres çözümleme (address decode) bölümü ve alt modüller.

**Eşleştirme kuralı:**

1. Register'ları adres aralıklarına göre grupla.
2. Her grubun işlevini bul (seri haberleşme, GPIO, FFT, filtre, başka).
3. İşlev kütüphanedeki bir bloğa uyuyorsa o bloğu kullan ve parametrelerini bul (baud, pin sayısı, nokta sayısı, katsayılar).
4. Hiçbir bloğa uymuyorsa `ip_custom` olarak işaretle ve soru aç: davranışsal modeli kullanıcının yazması gerekir. Register listesini ve beklenen davranışı rapora yaz.
5. Bloğun register düzeni kütüphanedeki bloğun register düzeniyle aynı mı, kontrol et. Kütüphane bloğunun register düzeni manifestte veya belgesinde yoksa soru aç. Aynı işlevi yapan iki blok farklı register düzeniyle yazılımı çalıştırmaz.

**YAML'a ne yazılır:**

```yaml
  - id: fpga
    type: fpga_container
    blocks:
      - { id: uart0, type: ip_uart, base: 0x0000, params: { baud: 115200 } }
        # base: KESIN | fpga/regs.h:10 ; baud: KESIN | fpga/uart.v:22 DIVISOR
```

#### Adım 6e — FPGA'dan CPU'ya kesmeler

**Ne belirlenecek:** FPGA'dan CPU'ya giden kesme hatları: hangi FPGA çıkışı, hangi CPU pini, hangi harici kesme (XINT), kenar mı seviye mi.

**Yazılımda nereye bakılır:** `GPIO_setInterruptPin(...)`, `XBAR_setInputPin(...)`, `GPIO_setInterruptType(...)`, `Interrupt_register(INT_XINTx, ...)`, kesme servis fonksiyonunun içinde FPGA register'ı okunması.

**YAML'a ne yazılır:**

```yaml
  - { from: "fpga.irq[0]", to: "mcu.gpio[23]" }   # KESIN | main.c:88 GPIO_setInterruptPin(23, GPIO_INT_XINT1)
```

Hattı DSP'nin **bacağına** bağla (`mcu.gpio[n]`), XINT'e değil: `ti_f28388d` modelinde bacağı XINT1-5'e giriş X-BAR,
kenarı `XINTnCR` seçer; ikisini de yazılım kurar. FPGA bloğunda `irq: 0` olmalı (`blocks` listesinde, bloğun kesme
çıkışı `fpga.irq[0]`'a gider). Hangi XINT, hangi kenar ve hangi çekirdek bilgisini keşif raporuna yaz. Çalışan örnek:
`boards/f28388d_kart.yaml` (K-22..K-24). `ti_f28379d`'de XINT modeli henüz yok.

#### Adım 6f — FPGA saati

**Ne belirlenecek:** FPGA'nın çalışma saati (blok davranışını etkiliyorsa, ör. UART baud bölücüsü).

**Belgelerde nereye bakılır:** Şematikte FPGA osilatörü, HDL'de saat parametreleri ve PLL.

**Bulunamazsa:** Saat yalnızca blok parametrelerini hesaplamak için gerekiyorsa ve parametreler doğrudan bulunduysa ÖNEMLİ değil, AYRINTI sorusu aç.

---

### Adım 7 — DMA var mı?

**Ne belirlenecek:** Yazılım DMA kullanıyor mu.

**Yazılımda nereye bakılır:** `DMA_` çağrıları (`DMA_configAddresses`, `DMA_configBurst`, `DMA_configTransfer`, `DMA_setTriggerSource`, `DMA_startChannel`), `DmaRegs`, `CLA` ile paylaşılan bellek.

**Dallanma:**

- Kullanılmıyor (arama sonuçsuz ve DMA başlatması yok) → kanıt tablosuna "DMA kullanılmıyor, CIKARIM, kodda DMA_ çağrısı yok" yaz. Adım 8.
- Kullanılıyor → 7a.

#### Adım 7a — DMA kanalları

**Ne belirlenecek:** Her kanal için: kaynak ve hedef (ör. ADC sonuç register'ı → RAM tamponu, RAM → EMIF/FPGA), tetik kaynağı (ör. ADCA1, ePWM SOC), aktarım boyutu, kesme üretip üretmediği.

**Neden gerekli:** DMA, CPU'dan bağımsız bus işlemleri üretir. İkizde DMA'nın EMIF üzerinden FPGA'ya veya ADC'den belleğe yaptığı aktarımlar doğru olmazsa yazılım veriyi göremez.

**YAML'a ne yazılır:** DMA çoğunlukla CPU bileşeninin içindedir. CPU manifestinde DMA parametresi yoksa yalnızca rapora yaz ("manifestte yeri yok"). DMA EMIF üzerinden FPGA'ya erişiyorsa bunu 6c-EMIF bulgularının yanına not et.

---

### Adım 8 — Kesmeler

**Ne belirlenecek:** Etkin kesme kaynakları, kesme denetleyicisi (F28379D'de PIE) grubu ve kanalı, servis fonksiyonu adı, harici kesmelerin hangi pinden geldiği.

**Neden gerekli:** İkizde kesmeler `irq` arayüzüyle bağlanır (çevre birimi → kesme denetleyicisi → CPU). Harici kaynaklar (FPGA, sensör, düğme) kart dosyasındaki bağlantılarla gelir.

**Yazılımda nereye bakılır:** `Interrupt_register(INT_..., &isr)`, `Interrupt_enable(...)`, `PieVectTable.xxx = &isr`, `PieCtrlRegs.PIEIERx`, `IER |= M_INTx`, `__interrupt void` fonksiyonları, `XBAR_setInputPin(...)`.

**YAML'a ne yazılır:** Yalnızca **kart düzeyindeki** kesme hatları (çip dışından gelenler) `connections` bölümüne. Çipin kendi içindeki kesmeler (ör. ePWM → PIE) CPU bileşeninin içindedir; onları rapordaki kesme tablosuna yaz.

**Kanıt tablosuna yaz (kesme tablosu):** kaynak, PIE grup/kanal, ISR adı, dosya:satır, dış pin (varsa).

---

### Adım 9 — Kullanılan çevre birimleri

**Ne belirlenecek:** Yazılımın gerçekten başlattığı her çevre birimi ve ayarları.

**Neden gerekli:** İkizde çevre birimleri register seviyesinde modellenir. Yazılımın kullandığı her birimin, kullandığı ayarlarla çalışması gerekir. Kullanılmayan birimler için ayrıntı aramaya gerek yok.

**Nasıl taranır:** Her çevre biriminin taban adres sembolünü ara: `SCIA_BASE`, `SPIA_BASE`, `I2CA_BASE`, `CANA_BASE`, `EPWM1_BASE`, `ADCA_BASE`, `EQEP1_BASE`, `ECAP1_BASE`, `DACA_BASE`, `CPUTIMER0_BASE`, `EMIF1_BASE`. Bitfield tarzı kodda `SciaRegs`, `SpiaRegs`, `EPwm1Regs`, `AdcaRegs` vb. ara. Pin atamaları için `GPIO_setPinConfig(...)` ve `GPIO_setDirectionMode(...)` satırlarını topla.

Her birim için bir alt adım aç ve aşağıdaki tabloyu doldur:

| Birim | Ne bulunacak | Yazılımda örnek arama |
|---|---|---|
| SCI (UART) | baud, veri biti, parite, stop biti, FIFO, pinler | `SCI_setConfig`, `SCI_enableFIFO`, `SciaRegs.SCIHBAUD` |
| SPI | master/slave, mod, bit hızı, karakter uzunluğu, CS, karşı taraftaki çip | `SPI_setConfig`, `SPICCR` |
| I2C | hız, yönelinen çip adresleri (slave address) | `I2C_initMaster`, `I2C_setSlaveAddress` |
| CAN | bit hızı, mesaj kutuları ve kimlikleri (ID) | `CAN_setBitRate`, `CAN_setupMessageObject` |
| ePWM | frekans/periyot, sayma modu, ölü zaman, çıkış pinleri, ADC tetikleri | `EPWM_setTimeBasePeriod`, `EPWM_setADCTriggerSource` |
| ADC | çözünürlük, mod, SOC'ler, kanal ↔ sinyal eşleşmesi, tetikler | `ADC_setupSOC`, `ADC_setMode` |
| eQEP / eCAP | bağlı enkoder veya ölçülen sinyal | `EQEP_`, `ECAP_` |
| GPIO | giriş/çıkış pinleri ve kartta neye bağlı oldukları (LED, düğme, röle, enable) | `GPIO_setDirectionMode`, `GPIO_writePin` |
| CPU zamanlayıcıları | periyot, kesme | `CPUTimer_setPeriod` |

**YAML'a ne yazılır:** Çevre birimleri çoğunlukla CPU bileşeninin içindedir; ayrı bileşen olarak yazılmaz. YAML'a yalnızca CPU manifestinin istediği parametreler ve bu birimlerin **dış dünyaya bağlantıları** (Adım 11) girer. Birim ayarları rapordaki çevre birimi tablosuna gider.

**Dallanma:**

- Bir birim CPU manifestinde yoksa (henüz modellenmemişse) → raporda yaz ve soru aç (ÖNEMLİ): "Yazılım X kullanıyor, kütüphanede X modeli yok."
- Bir birimin karşı tarafında bir çip veya sensör varsa → Adım 10.
- Seri protokollerin (UART/SPI/CAN) sinyal mi çerçeve seviyesinde mi bağlanacağı mimari açık sorudur. Kendin seçme; manifestte hangisi varsa onu kullan, ikisi de varsa sor.

---

### Adım 10 — Karttaki diğer çipler ve sensörler

**Ne belirlenecek:** CPU ve FPGA dışındaki, yazılımın konuştuğu veya ölçtüğü her şey: sensörler (sıcaklık, akım, gerilim, konum), harici ADC/DAC, EEPROM/flash, sürücüler, transceiver'lar, düğmeler, LED'ler.

**Neden gerekli:** Test sistemi sensörlere fiziksel değer verir ve yazılımın tepkisini gözler. Sensör modeli yanlışsa yazılım yanlış sayılar görür.

**Yazılımda nereye bakılır:**

- ADC sonucunu fiziksel değere çeviren kod: ölçek katsayıları, ofsetler, tablo (lookup table), formüller (ör. NTC için beta sabiti, R25, bölücü direnci, referans gerilimi). Bu sabitler sensör parametrelerinin en iyi kanıtıdır.
- SPI/I2C ile konuşulan çiplerin sürücüleri: komut sabitleri, çip kimliği okuma (WHO_AM_I, JEDEC ID).
- Değişken ve fonksiyon adları (`readMotorTemp`, `phaseCurrent`).

**Belgelerde nereye bakılır:** Şematikte sensörler, bölücü dirençler, opamp kazançları, referans gerilimi; sensörün veri sayfası.

**YAML'a ne yazılır:**

```yaml
  - id: t_motor
    type: ntc_thermistor
    params: { r25_ohm: 10000 }   # KESIN | şematik s.6 RT1 ; beta: KESIN | app/temp.c:15
```

**Dallanma:**

- Kütüphanede bu sensör veya çip için manifest var → kullan.
- Parça bir kapı, tampon, seviye çevirici, RS-485 transceiver, karşılaştırıcı, hot-swap denetleyicisi ya da osilatörse → önce **Adım 10a**'ya bak. Bu parçaların çoğu için ayrı manifest yoktur; ortak bir model kullanılır.
- Yok → kütüphane eksiği sorusu (ÖNEMLİ). Raporda çipin parça numarasını, arayüzünü ve yazılımın onu nasıl kullandığını yaz.
- Analog zincirde (ör. sensör → opamp → ADC) ara devre varsa ve manifestte ara devre parametresi yoksa → soru aç.

---

### Adım 10a — Ortak modeller (arayüz ve glue parçaları)

**Ne belirlenecek:** Karttaki küçük arayüz ve glue parçalarının hangi **ortak modelle** yazılacağı.

**Neden gerekli:** Bu parçaların her biri için ayrı manifest yoktur. Kütüphanede birkaç **ortak model** vardır. Bir ortak model, aynı işi yapan birçok parçayı kapsar. Parça, `type` alanına ortak modelin adı, `params` alanına da tablodaki değerler yazılarak tanımlanır. Bir modelin desteklediği parçalar manifestindeki `part_numbers` alanında da yazar.

**Kurallar (sırayla uygula):**

1. Parça numarasını şematikten ya da parça listesinden **tam** al (ör. `SN74LVC2T45MDCTTEP`).
2. Aşağıdaki **Tablo A**'da parça numarasının başını ara. Sondaki paket ve sıcaklık ekleri önemsizdir: `SN74AC08MDREP` = `SN74AC08`, `74LCX244BQX` = `74LCX244`.
3. Tabloda varsa: `type` ve `params` sütununu **aynen** yaz. Başka parametre uydurma.
4. Tabloda yoksa **Tablo B**'deki "benzer parça" kuralına bak. Parçanın veri sayfasından işlevini, kanal sayısını, OE ve DIR pinlerini oku. Kurala uyuyorsa `part: custom` ile yaz ve güven seviyesini `CIKARIM` yap. Hakan'a onay sorusu aç.
5. Hiçbir kurala uymuyorsa ya da emin değilsen: **yazma.** Kütüphane eksiği sorusu aç (ÖNEMLİ). Parça numarasını, işlevini ve yazılımın onu nasıl kullandığını yaz.
6. Tablo C'deki parçalar **model istemez.** Bileşen ekleme; değeri ilgili parametreye yaz.
7. "Planlanan" diye işaretli modeller henüz kütüphanede yok. Önce `library/**/manifest.yaml` içinde `name:` alanını ara. Bulursan kullan, bulamazsan kütüphane eksiği sorusu aç ve parçayı bu tabloya göre raporda yaz.
8. Port adlarını her zaman manifestten al. Dizi portlarda köşeli parantez ve tırnak kullan: `"u1.a[0]"`.

**Tablo A — Bilinen parçalar**

| Parça numarası (başı) | İşlev | `type` | `params` | Durum |
|---|---|---|---|---|
| SN74AC08 | 4 x 2 girişli AND | `glue_logic` | `{ part: sn74ac08 }` | var |
| 74LCX244 | 8 x tampon, 2 OE (1OE: kanal 0-3, 2OE: kanal 4-7) | `glue_logic` | `{ part: 74lcx244 }` | var |
| SN74LVC2T45 | 2 bit seviye çevirici, DIR pini, OE yok | `glue_logic` | `{ part: sn74lvc2t45, vccb_v: <B beslemesi> }` | var |
| FXL4T245 | 4 bit seviye çevirici, OE ve T/R pini | `glue_logic` | `{ part: fxl4t245, vccb_v: <B beslemesi> }` | var |
| LTC2855 | RS-485 alıcı-verici, tam çift yönlü, TE pinli sonlandırma | `rs485_transceiver` | `{ part: LTC2855 }`; TE 1'e bağlıysa `te: true` | var |
| ADM2682E | RS-485 alıcı-verici (yalıtımlı, isoPower) | `rs485_transceiver` | `{ part: ADM2682E }` | var |
| ADM2491E | RS-485 alıcı-verici (yalıtımlı, ayrı VDD2) | `rs485_transceiver` | `{ part: ADM2491E }` | var |
| TLV3011 | karşılaştırıcı, iç 1.242 V referans, açık akaçlı çıkış | `comparator` | varsayılanlar bu parça; eşik bölücüsünü `in_p_scale` / `in_n_scale` ve `ref_to` ile yaz | var |
| TPS2420 | hot-swap denetleyicisi (EN, PG, FLT) | `hot_swap` | varsayılanlar bu parça; `vin_v`, `ifault_a`, `imax_a`, `ct_nf`, `fault_mode` şematikten | var |
| XO32 (ör. XO32025UITA) | kristal osilatör, saat kaynağı | `oscillator` | `{ freq_hz: <frekans> }` (parça numarasında yok, şematikten ya da sor) | var |

Pin eşlemesi (`glue_logic`):

| Parça pini | Port |
|---|---|
| SN74AC08: nA, nB, nY (n = 1..4) | `a[n-1]`, `b[n-1]`, `y[n-1]` |
| 74LCX244: 1A1..1A4, 2A1..2A4 | `a[0..3]`, `a[4..7]` |
| 74LCX244: 1Y1..1Y4, 2Y1..2Y4 | `y[0..3]`, `y[4..7]` |
| 74LCX244: 1OE, 2OE | `oe[0]`, `oe[1]` |
| SN74LVC2T45: A1, A2 / B1, B2 / DIR | `a[0]`, `a[1]` / `b[0]`, `b[1]` / `dir` |
| FXL4T245: A0..A3 / B0..B3 / OE / T/R | `a[0..3]` / `b[0..3]` / `oe[0]` / `dir` |
| VCC ya da VCCA / VCCB | `vcca` / `vccb` (bağlamazsan `vcca_v` / `vccb_v` parametresi) |

Pin eşlemesi (`rs485_transceiver`):

| Parça pini | Port |
|---|---|
| DI / TxD | UART kullanıyorsa `di_frame` (UART `tx_frame`'den); pinden sürülüyorsa `di` |
| RO / RxD | `ro_frame` (UART `rx_frame`'e) ya da `ro` |
| DE / RE (RE aktif düşük) | `de` / `re_n`. İkisi aynı GPIO'daysa `to: [u.de, u.re_n]`. Sabit bağlıysa port bağlama: `de: true` (VCC), `re_n: false` (GND) |
| TE (yalnız LTC2855) | `te` ya da `te: true` |
| A, B / Y, Z | `ab` / `yz`. 2 telli hat: bütün düğümlerin `ab` ve `yz`'si tek tel. 4 telli: ana düğümün `yz`'si uçların `ab`'sine, uçların `yz`'si ana düğümün `ab`'sine |
| Kartta 120 Ω direnç / kutuplama dirençleri | `external_termination: true` / `failsafe_bias: true` |

Tabloda olmayan bir RS-485 alıcı-vericisi için (ör. MAX485, SN65HVD72, ADM2587E): yalıtımlı ve hat tarafına ayrı besleme istiyorsa `part: ADM2491E`, yalıtımlı ve beslemesi kendi içindeyse `part: ADM2682E`, yalıtımsızsa `part: LTC2855`. Güven seviyesi `CIKARIM`, satıra `# yaklaşık: <gerçek parça>` ekle ve Hakan'a onay sorusu aç. Ayrıntılar: `library/interfaces/rs485/README.md`.

**Tablo B — Benzer parça kuralları (`glue_logic`, `part: custom`)**

| Veri sayfasında gördüğün | `params` |
|---|---|
| n tane 2 girişli AND / NAND / OR / NOR / XOR / XNOR (ör. 74xx08, 00, 32, 02, 86) | `{ part: custom, function: and, channels: n }` (işleve göre `nand`, `or`, `nor`, `xor`, `xnor`) |
| n tane tampon ya da ters çevirici, OE yok (ör. 74xx04, 74xx17, 1G04) | `{ part: custom, function: inverter, channels: n }` ya da `function: buffer` |
| Açık akaçlı çıkış (ör. 74xx07, 1G07) | yukarıdakine ek: `output: open_drain` |
| OE'li tampon, tek OE bütün kanallara (ör. 1G125, 74xx541) | `{ part: custom, function: tristate_buffer, channels: n, oe_groups: 1 }` |
| Her kanalın kendi OE'si var (ör. 74xx125) | Her kanal için **ayrı** bir bileşen: `{ part: custom, function: tristate_buffer, channels: 1, oe_groups: 1 }` |
| OE'li tampon, iki OE ve her biri kanalların yarısı (ör. 74xx244, 74xx240) | `{ part: custom, function: tristate_buffer, channels: 8, oe_groups: 2 }` (240 ise `tristate_inverter`) |
| OE pini yüksekken etkin | ek: `oe_active_low: false` |
| İki beslemeli çevirici, DIR ile yön (ör. SN74LVC1T45, 74AVC4T245, 74LVC8T245) | `{ part: custom, function: translator, channels: n, oe_groups: 0 ya da 1 }` (OE pini varsa 1) |
| 2:1 mux, tek seçim pini (ör. 74xx157, 1G157) | `{ part: custom, function: mux2, channels: n }`, seçim `sel` portu |

Bu kurallara uymayanlar (flip-flop ve latch'ler (74xx74, 373, 574), sayıcılar, kaydırma register'ları, otomatik yönlü çeviriciler (TXB0108, TXS0108)) için `glue_logic` **kullanma**; kütüphane eksiği sorusu aç.

**Tablo C — Model istemeyen parçalar**

| Parça | Ne yapılır |
|---|---|
| Gerilim referansı (ör. AD780BR, REF50xx) | Bileşen ekleme. Referans gerilimini bağlı ADC'nin referans parametresine yaz (manifestteki adıyla) |
| Pasifler, filtreler, ESD diyotları, ferritler | Bileşen ekleme |

**YAML'a ne yazılır:**

```yaml
  - id: u12
    type: glue_logic
    params: { part: sn74lvc2t45, vccb_v: 1.8 }   # KESIN | şematik s.4 U12 SN74LVC2T45MDCTTEP ; vccb: KESIN | şematik s.4 1V8 rayı
```

```yaml
  - { from: "gpiob.pad[4]", to: "u12.a[0]" }   # KESIN | şematik s.4 PB4 -> U12 A1
  - { from: "gpiob.pad[5]", to: u12.dir }      # KESIN | şematik s.4 PB5 -> U12 DIR
```

**Bulunamazsa:** Parça numarası okunamıyorsa ya da işlevi belirsizse soru aç. Tahminle `glue_logic` yazma. Ayrıntılar: `library/logic/glue_logic/README.md`.

---

### Adım 11 — Bağlantılar (connections)

**Ne belirlenecek:** Bileşenler arasındaki tüm kart düzeyi bağlantılar.

**Kurallar (mimari belgesinden):**

- Bileşenler yalnızca dört arayüz tipiyle konuşur: `bus`, `irq`, `signal`, `analog`.
- Her port bir ad ve bu dört tipten biriyle tanımlanır. Port adlarını **manifestten** al (ör. `mcu.adc_a.in0`, `fpga.irq0`, `t_motor.vout`).
- Yön: `bus` için initiator/target; diğerleri için out/in. `from` çıkış, `to` giriş tarafıdır.
- Bus köprüleri `via` ile belirtilir (ör. `via: emif_bridge`).

**Nasıl yapılır:** Adım 5–10'daki her dış bağlantı için bir satır yaz. Her satırın üstüne kaynağını yorum olarak ekle. Bir pinin bağlı olduğu şey yalnızca şematikte görünür; şematik yoksa kodun pin mux'ından ve değişken adlarından `CIKARIM` yap ve onay sorusu aç.

---

### Adım 12 — Test sistemine açılan arayüzler

**Ne belirlenecek:** Gerçek kartta dışarıya açılan ve testte sürülmesi veya gözlenmesi gereken arayüzler: seri portlar, CAN, GPIO girişleri ve çıkışları, analog girişler (sensörler), PWM çıkışları.

**Neden gerekli:** Test sistemi aynı simülasyon saatinde çalışan bir bileşendir ve kartın bu arayüzlerine `connections` ile bağlanır.

**Ne yapılır:** Bu arayüzleri raporda liste olarak ver (port adı, tip, yön, gerçek kartta neye bağlı). Kütüphanede bir test bileşeni manifesti varsa ve Hakan istediyse bağlantılarını YAML'a ekle. Yoksa yalnızca listele. Test senaryosu yazma; senaryo dili mimari açık sorudur.

---

### Adım 13 — YAML'ı yaz, doğrula, düzelt

Mimari belgesindeki model döngüsünü uygula:

1. Kart dosyasını dört bölümle yaz: `board`, `components`, `connections`, `flash`.
2. Yalnızca `KESIN`, `CIKARIM` ve (izin verilen alanlarda) `VARSAYILAN` değerleri yaz. `BILINMIYOR` alanları yazma; yerine `# AÇIK: S-xx` yorumu koy.
3. Doğrulayıcıyı çalıştır. Önce şema, sonra anlam kontrolü (tip manifestte var mı, parametre aralıkta mı, port adları doğru mu, arayüz tipleri ve yönler uyuşuyor mu, adres aralıkları çakışıyor mu).
4. Her hata mesajını oku. Mesaj dosyadaki yolu, neyin yanlış olduğunu ve neyin beklendiğini söyler. Düzelt ve tekrar doğrula.
5. Hata, eksik bir bilgiden geliyorsa (ör. zorunlu alan `BILINMIYOR`) **uydurarak düzeltme**. Hatayı rapora yaz ve ilgili soruyu ENGELLEYİCİ yap.

**Kaydetme kuralı:**

- Doğrulama hatasız ve ENGELLEYİCİ soru yok → `boards/<kart_adi>.yaml` olarak kaydet. Bu, çalışmaya hazır dijital ikizdir.
- Aksi halde → dosya taslaktır. Taslak olduğunu dosyanın ilk satırında yorumla belirt (`# TASLAK: açık sorular var, bkz. rapor`) ve Hakan'a raporla birlikte ver.

Doğrulayıcıyı çalıştıramıyorsan bunu açıkça söyle ve "doğrulanmadı" diye işaretle.

---

### Adım 14 — Teslim

Bölüm 4'teki çıktı sözleşmesine göre teslim et.

---

## 4. Çıktı sözleşmesi

Her teslimde **üç parça** ver, bu sırayla:

### 4.1 Kart dosyası (taslak veya son)

`boards/<kart_adi>.yaml` içeriği, yorumlarla birlikte.

### 4.2 Keşif raporu

Önerilen dosya adı: `boards/<kart_adi>.kesif.md`. Şu bölümleri içerir:

1. **Özet:** kart adı, durum (TASLAK / HAZIR), doğrulama sonucu, açık soru sayısı (ENGELLEYİCİ / ÖNEMLİ / AYRINTI).
2. **Kaynak envanteri** (Adım 0).
3. **Kanıt tablosu:** her bulgu bir satır.

   | No | Adım | Bulgu | Değer | Güven | Kaynak | YAML yolu |
   |---|---|---|---|---|---|---|
   | K-01 | 2 | CPU parça numarası | TMS320F28379D | KESIN | `device/device.h:3` | `components[0].type` |
   | K-02 | 7 | DMA kullanımı | yok | CIKARIM | kodda `DMA_` çağrısı yok | — |
   | K-03 | 7a | DMA kanal 1 ADC→RAM | ... | KESIN | `adc_dma.c:30` | manifestte yeri yok |

4. **Tablolar:** bellek bölgeleri (Adım 4), kesme tablosu (Adım 8), çevre birimi tablosu (Adım 9), FPGA register haritası (Adım 6d), test arayüzleri (Adım 12).
5. **Varsayılanla doldurulanlar:** `VARSAYILAN` kullanılan her alan ve manifestteki değeri.
6. **Manifestte yeri olmayanlar:** bulunmuş ama YAML'a yazılamamış bilgiler.
7. **Açık sorular** (4.3).

### 4.3 Açık sorular listesi

Bütün soruları tek listede, önceliğe göre sıralı ver (önce ENGELLEYİCİ). Her soru bu biçimdedir:

```markdown
### S-03 · ENGELLEYİCİ · FPGA ile CPU arasındaki bağlantı tipi
- **Adım:** 6b
- **Ne arıyorum:** CPU'nun FPGA'ya EMIF ile mi, SPI ile mi bağlı olduğu.
- **Neden gerekli:** Doğru köprü seçilmezse yazılımın FPGA erişimleri çalışmaz.
- **Şu ana kadar bulduğum:** `fpga.c:20` 0x100000 adresine yazıyor (EMIF olabilir); EMIF pin mux satırı bulamadım.
- **Tahminim:** EMIF1, CS2 (güven: düşük). Bu tahmini YAML'a yazmadım.
- **Hangi kaynak çözer:** Şematikte CPU–FPGA arası sayfa, veya FPGA top-level HDL dosyası.
- **Etkilenen YAML yolları:** `connections[0]`
```

Öncelikler:

| Öncelik | Anlamı |
|---|---|
| ENGELLEYİCİ | Bu olmadan kart dosyası doğrulanamaz veya binary doğru çalışamaz (CPU, saat, boot, bellek, CPU–FPGA köprüsü) |
| ÖNEMLİ | Kart açılır ama yazılımın bir kısmı yanlış davranır (bir çevre birimi, bir sensör, bir kesme) |
| AYRINTI | Doğruluğu artırır, davranışı az etkiler |

Ek soru türleri (soru başlığına ekle):

- **Kütüphane eksiği:** kartta var ama kütüphanede manifest yok. Bu soru Hakan'a değil, kütüphaneyi geliştirene gider.
- **Mimari açık soru:** mimari belgesinin "Açık sorular" bölümündeki bir konu. Karar mimari düzeyinde verilir.
- **Onay:** `CIKARIM` ile yazdığın bir değerin doğrulanması.

---

## 5. Yeni kaynak gelince

Hakan bir soruya cevap verdiğinde veya yeni kaynak gönderdiğinde:

1. Yeni kaynağı envantere ekle (Adım 0).
2. Yalnızca ilgili adımları yeniden çalıştır. Hangi adımların ilgili olduğunu soru kayıtlarındaki "Adım" alanından bul. Yeni kaynak bir dallanmayı değiştiriyorsa (ör. "FPGA yok" sanılan kartta FPGA çıktı) o daldaki tüm adımları çalıştır.
3. Kanıt tablosunu güncelle. Eski bulgu yanlış çıktıysa silme; üstünü çiz veya "geçersiz, yerine K-xx" diye işaretle.
4. Kapanan soruyu "KAPANDI: <cevap> (<kaynak>)" diye işaretle. Soru numaralarını değiştirme; yeni sorulara yeni numara ver.
5. Hakan'ın kendi cevabı bir kaynaktır. Kaynak sütununa "Hakan, <tarih>" yaz.
6. Adım 13'ü tekrar çalıştır.

---

## 6. Sık yapılan hatalar

- TI örnek klasörlerinden (`examples/`, `device_support/`) projenin kullanmadığı dosyaları okumak. Önce Adım 0'da derlemeye giren dosyaları belirle.
- RAM yapılandırmasının bağlayıcı dosyasını kullanmak. Karta yüklenen genellikle FLASH yapılandırmasıdır.
- C28x adreslerini bayt adresi sanmak. C28x sözcük (16 bit) adreslidir.
- LaunchPad tanımlarını (`_LAUNCHXL_F28379D`) özel kartın gerçeği sanmak. Kart LaunchPad değilse pin ve saat bilgisini şematikten doğrula.
- Manifestteki varsayılanı kaynakta bulunmuş gibi göstermek.
- Kodda yorum satırına alınmış (`//`) veya `#if 0` içindeki ayarları geçerli saymak. `#ifdef` bloklarında hangi tanımların etkin olduğunu Adım 0'daki `--define` listesinden kontrol et.
- Aynı bilgiyi iki yerde farklı bulup birini sessizce seçmek. Çelişki her zaman soru olur.

---

## 7. Bu rehberin mimari belgesine göre açık bıraktıkları

Bu maddeler mimari belgesinde henüz tanımlı değil. Rehber bunları karara bağlamaz; model karşılaştığında soru açar.

1. **Kaynak ve güven bilgisinin yeri:** Şema bilinmeyen alana izin vermediği için bu rehber yorum (`# ...`) kullanır. Mimari belgesinde kartın yanında bir keşif raporu dosyası tanımlı değil; `boards/<kart_adi>.kesif.md` bir öneridir.
2. **DMA, CLA, ikinci çekirdek, pin mux, OTP ayarları:** YAML'da nasıl ifade edileceği CPU manifestine bağlıdır; örnek kart dosyasında yoktur.
3. **EMIF dışındaki CPU–FPGA yolları:** köprü modeli yok. EMIF köprüsü (`via: emif_bridge`, 16 bit) kart simülatöründe çalışıyor; SPI köprüsü henüz yazılmadı.
4. **FPGA bitstream'inin CPU tarafından yüklenmesi:** modellenip modellenmeyeceği tanımlı değil.
5. **Kütüphane bloklarının register düzeni:** `ip_uart` gibi blokların register düzeni, kartın FPGA'sındaki düzenle eşleşmeyebilir. Bu eşleşmenin nasıl yapılacağı (sabit düzen mi, yapılandırılabilir düzen mi) tanımlı değil.
6. **Mimari belgesindeki açık sorular:** seri protokol seviyesi, hex biçimleri, Get Mode dışındaki boot modları, test senaryosu dili.
