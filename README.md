# Dijital ikiz: EK-TM4C123GXL LaunchPad'i bilgisayarda çalıştırma

Bu proje TI EK-TM4C123GXL kartını bilgisayarda taklit eder. Karta yüklediğiniz program dosyasının
(`.elf`, `.bin`, `.hex`) aynısı, hiç değiştirilmeden burada çalışır: LED'ler yanar, düğmelere
basabilirsiniz, seri porttan yazı gelir, kodda adım adım ilerleyebilirsiniz.

**Neyin ne olduğu, nasıl bağlandığı, nasıl değiştirileceği ve terimler sözlüğü: [KILAVUZ.md](KILAVUZ.md).**
Bu sayfa yalnız kurulum ve çalıştırma içindir.

Kısaca üç parça var:

| Parça | Nerede | Ne işe yarar |
|---|---|---|
| Kart dosyası | `boards/ek_tm4c123gxl.yaml` | Kartta hangi parçaların olduğunu ve birbirine nasıl bağlandığını yazan metin dosyası |
| Flash klasörü | `boards/ek_tm4c123gxl/flash/` | Karta "yüklenmiş" program. Programı değiştirmek için bu klasördeki dosyayı değiştirirsiniz |
| Kütüphane | `library/` | Parçaların (işlemci, GPIO, UART, LED, düğme ...) modelleri ve çalıştıran programlar |

Bütün komutlar `dijital-ikiz/` klasöründe çalıştırılır.

## 1. Kurulum (bir kez)

Windows'ta WSL2 içindeki Ubuntu 24.04'te, ya da doğrudan Ubuntu'da:

```sh
sudo apt install libsystemc-dev libyaml-cpp-dev cmake g++ python3-yaml python3-jsonschema
cmake -S library/sim -B build/sim -DCMAKE_BUILD_TYPE=Release
cmake --build build/sim -j
```

Debug'da kaynak kodu görmek için ayrıca `sudo apt install binutils-arm-none-eabi`.

WSL2 notu: projeyi Windows diskinde değil WSL'in kendi klasöründe tutun (ör. `~/dijital-ikiz`);
`/mnt/c/...` üzerinden derlemek çok yavaştır. WSL2'nin ilk kurulumu: PowerShell'i yönetici olarak
açıp `wsl --install -d Ubuntu-24.04`.

## 2. Demoyu tarayıcıda çalıştırma

```sh
python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --flash boards/ek_tm4c123gxl/flash_demo --no-browser
```

Sonra Windows'taki tarayıcıda **http://localhost:8765** adresini açın (Ubuntu masaüstündeyseniz
`--no-browser` yazmayın, tarayıcı kendisi açılır). Kapatmak için terminalde Ctrl+C.

Sayfada dört bölme var:

| Bölme | Ne gösterir |
|---|---|
| İşlemci (sol) | Çipin bacakları ve işlemcinin içi: register'lar, program sayacı, kesmeler |
| Kart (sağ üst) | Kartın çizimi: SW1, SW2, RESET düğmelerine tıklayabilirsiniz, RGB LED yanar. Altta **seri konsol**: programın yazdıkları görünür, sizin yazdıklarınız karta gider |
| Birimler (sağ alt) | Çipin her biriminin (GPIO, UART, zamanlayıcı ...) register'ları ve sinyalleri |
| Debug (üst çubuktaki **Debug** düğmesiyle açılır) | Programı durdurma, adım adım ilerleme, kesme noktaları |

Her bölmenin başlığındaki **Büyüt** bölmeyi sayfa boyu yapar, **Ayrı pencere ↗** ayrı pencerede açar.
Üst çubuktaki hız, duraklatma ve **Güç: yeniden başlat** düğmeleri bütün kart içindir.

Demo programı ne yapar: SW1 modu değiştirir (1 renk döngüsü, 2 yavaşça parlayıp sönen "nefes",
3 düğmeye basınca yanan LED), SW2 yanıp sönme süresini değiştirir, RESET programı baştan başlatır.
Program saniyede bir `t=... mod=... sure=... renk=...` durum satırı yazar.

Programa komut göndermek için seri konsolun altındaki **Karta gönder** kutusuna yazıp Enter'a basın;
yazdığınız harfler kartın UART0'ına gider. Komutlar: `h` yardım, `1/2/3` mod, `f` daha hızlı yanıp sönme,
`s` daha yavaş, `r` programı yeniden başlatma, `x` bilerek hata (HardFault) oluşturma.

## 3. Test yazılımını çalıştırma

Test yazılımı çipin her birimini dener ve sonuçları seri porta yazar. Kart dosyasının varsayılan
flash klasöründe zaten o vardır, bu yüzden `--flash` vermeye gerek yok.

Tarayıcıda izlemek için:

```sh
python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --no-browser
```

Pencere olmadan, yalnız terminalde (sonuç `END` satırıyla biter):

```sh
build/sim/dt_board_sim boards/ek_tm4c123gxl.yaml --press-on-prompt --uart-log emu.log
```

`--press-on-prompt`: program "SW1'e bas" diye beklediğinde düğmeye sizin yerinize basar.
`--uart-log emu.log`: seri port çıktısını dosyaya da yazar. Gerçek karttan aldığınız logla karşılaştırmak için:

```sh
python3 firmware/tm4c123gxl-tests/tools/compare_logs.py kart.log emu.log
```

Kurulumun doğru çalıştığını sınamak için: `(cd build/sim && ctest)`.

## 4. Kendi programınızı çalıştırma

Programınızı (TM4C123GH6PM için derlenmiş `.elf`, `.out` ya da `.bin`) yeni bir klasöre koyun ve
`--flash` ile o klasörü verin. Klasörde tek program dosyası olsun.

```sh
mkdir -p boards/ek_tm4c123gxl/flash_benim
cp ~/projem/Debug/projem.out boards/ek_tm4c123gxl/flash_benim/
python3 library/monitor/gui/dt_monitor.py boards/ek_tm4c123gxl.yaml --flash boards/ek_tm4c123gxl/flash_benim --no-browser
```

İkiz, programın flash'a ve EEPROM'a yazdıklarını flash klasöründeki `.dt_state/` alt klasöründe
saklar; gerçek kart gibi kapatıp açınca kaybolmaz. Tamamen sıfırdan başlatmak için `.dt_state/`
klasörünü silin.

## 5. Debug: programda adım adım ilerleme

Debug ile başlatmak için 2. bölümdeki komutun sonuna `--debug` ekleyin: program `main` fonksiyonunun
başında durur. Normal başlattıysanız üst çubuktaki **Debug** düğmesi de debug bölmesini açar; oradaki
**⏻ Debug başlat** programı baştan başlatıp `main`'de durdurur.

| Düğme | Kısayol | Ne yapar |
|---|---|---|
| ⏸ Durdur | F6 | Programı o anda durdurur. Bütün kart donar: zaman ilerlemez, zamanlayıcılar saymaz |
| ▶ Devam | F5 | Kaldığı yerden devam ettirir |
| Satır ↷ | F10 | Bir kaynak satırı ilerler; çağrılan fonksiyonun içine girmez |
| Satır ↓ | F11 | Bir kaynak satırı ilerler; çağrılan fonksiyonun içine girer |
| Çık ↑ | Shift+F11 | İçinde bulunulan fonksiyon bitene kadar ilerler |
| Komut › | F7 | Tek makine komutu ilerler |

* **Kesme noktası** (programın gelince durduğu yer): kodda satırın solundaki boşluğa tıklayın ya da
  kutuya `main`, `demo.c:120` veya `0x32c` yazıp **Ekle**. En çok 16 tane.
* **kesmeleri atla** kutusu açıkken (varsayılan), adım atarken gelen kesmeler adımın içinde çalışıp
  biter; adım kesme fonksiyonunda durmaz. Kesme fonksiyonunun içini izlemek için ona kesme noktası koyun.
* Program durduğunda bütün bölmeler o anki durumu gösterir. Debug bölmesinde ayrıca değişkenler
  (değişenler sarı) ve bellek görünümü var.
* Kaynak kodun görünmesi için flash klasöründe `.elf` (ya da `.out`) olmalı ve `binutils-arm-none-eabi`
  kurulu olmalı. Yoksa kesme noktaları ve adımlar yine çalışır, yalnız kod listesi görünmez.
* Demo `-O2` ile derlendiği için satır adımları ileri geri sekebilir (derleyici satırların sırasını
  değiştirir). `-Og` ile derlenmiş programda adımlar kaynakla birebir gider.
* **Debug bitir** kesme noktalarını kaldırıp programı devam ettirir.

Kod görünümü:

* **kaynak sırası** (varsayılan): kaynak dosya baştan sona, yazıldığı gibi görünür (yorumlar, boş
  satırlar, girintiler, renklendirme). Komut üreten satırların numarası daha parlaktır; makine komutları
  o satırın altında, daha küçük yazıyla ve koyu bir bantta durur. Komutlar arasındaki kesik çizgi,
  derleyicinin o satırın kodunu başka bir yere taşıdığını gösterir; `‹ad›` etiketi bir satırın kodu
  birden çok fonksiyondaysa (satır içine alınmış fonksiyonlar) hangisinde olduğunu söyler. Başlık
  dosyalarından (`.h`) yalnız komut üreten satırlar gösterilir. Kaynağı olmayan kod (kütüphane,
  vektör tablosu) en altta adres sırasıyla durur.
* **adres sırası**: komutlar bellekteki sırasıyla, her komut grubunun üstünde kaynak satırı (eski görünüm).
* **komutlar** kutusu makine komutlarını gizler ya da gösterir.
* **A− / A+** kod yazısını 9 ile 24 px arasında küçültür ya da büyütür (varsayılan 14 px). **komut** seçimi
  makine komutlarının yazısını koda göre ayarlar (varsayılan %70; %50 kodun yarısıdır). Komutlar kod
  yazısıyla birlikte büyür. Bu ayarları tarayıcı hatırlar.
* Kaynakların yazım düzeni `firmware/.clang-format` dosyasındadır (her satırda tek komut, 4 boşluk
  girinti, her `if`/`for`/`while` gövdesi süslü parantezli). Kendi kodunuzu aynı düzene getirmek için:
  `clang-format -i firmware/tm4c123gxl-demo/src/demo.c`. Satır başına tek komut, satır adımını da
  anlamlı kılar: her adım tek bir işi yürütür.

## 5b. F28388D kartı (Hakan'ın kartı, taslak)

`boards/f28388d_kart.yaml`: TMS320F28388D (CPU1 + CPU2 + CM), Cyclone V E ve yapılandırma flash'ı,
sıcaklık sensörü, bekçi köpeği, besleme denetleyicisi, hot-swap, üç RS-485/422 alıcı-verici ve
diğer parça listesi. Şema olmadığı için bağlantılar controlCARD varsayımı; hepsi ve açık sorular
`boards/f28388d_kart.kesif.md` içinde. Flash klasörü çekirdek başına: `boards/f28388d_kart/flash/cpu1`,
`cpu2`, `cm` (bugün M5 test programları). TMP100 CPU1'in I2C-A'sına bağlı (M8; adres 0x48, varsayım
K-12); F28388D'nin I2C ve SPI modelleri `library/soc/c2000_common` içinde.

```sh
build/sim/dt_board_sim boards/f28388d_kart.yaml --time 0.1 --stop-on "CPU1: M5 bitti"
# DSP-FPGA veri yolu (EMIF1): CPU1 ve CPU2 programları Cyclone V'in register'larını ve RAM'ini dener
build/sim/dt_board_sim boards/f28388d_kart.yaml --flash boards/f28388d_kart/flash_emif --time 1 --stop-on "EMIF: bitti"
# FPGA'dan DSP'ye kesme: fpga.irq[0] -> GPIO60 -> XINT1, ISR hem CPU1'de hem CPU2'de
build/sim/dt_board_sim boards/f28388d_kart.yaml --flash boards/f28388d_kart/flash_kesme --time 1 --stop-on "KESME: bitti"
python3 library/monitor/gui/dt_monitor.py boards/f28388d_kart.yaml --no-browser   # izleme
```

İşlemci penceresi üç çekirdeğin registerlarını yan yana gösterir.

**Debug** (bölüm 5'teki düğmelerle aynı): komutun sonuna `--debug` ekleyin. Farkları:

* Araç çubuğundaki **CPU1 / CPU2 / CM** seçimi, pencerenin hangi çekirdeği gösterip yürüttüğünü belirler.
  Her çekirdeğin kendi 16 kesme noktası vardır. CPU2 ve CM, CPU1 onları başlatana kadar resettedir:
  kesme noktasını önceden koyup **Devam** deyin.
* **hepsi dursun** işaretliyken (varsayılan) bir çekirdek durunca bütün kart donar, **Devam** hepsini
  sürdürür. İşareti kaldırırsanız yalnız o çekirdek durur, ötekiler ve kart çalışır (gerçek çipteki gibi).
* C28x adresleri kelime adresidir (16 bit); bellek görünümü de kelime kelimedir.
* C kaynağını görmek için `cl2000 -g` ile (EABI) derlenmiş `.out` dosyasını `flash/cpu1/` ya da `cpu2/`
  içine, kaynak dosyalarını da onun yanına koyun; ek araç gerekmez. Satır bilgisi yoksa (bugünkü M5
  programları, `.hex`, `.bin`, COFF `.out`) makine komutları gösterilir, adım ve kesme noktası yine
  çalışır. CM için ARM `.elf`/`.out` ve bölüm 5'teki objdump gerekir. Gerçek bir cl2000 çıktısıyla
  henüz denenmedi: satırlar koda oturmazsa pencere bunu yazar ve yalnız komutları gösterir.
* Çağrı yığını, izleme noktası (watchpoint) ve register/bellek değiştirme yok.

## 6. Kartı değiştirmek

Kartı değiştirmek, `boards/ek_tm4c123gxl.yaml` metin dosyasını açıp satır eklemek, silmek ya da bir
değeri değiştirmek demektir; kod derlemek gerekmez. Örnek: kartta PE1-PC5 ve PE2-PC6 arasına kablo
takmanın karşılığı, dosyanın sonuna doğru şu iki satırın başındaki `# ` işaretini silmektir:

```yaml
  # - { from: "gpioe.pad[1]", to: "gpioc.pad[5]" }
  # - { from: "gpioe.pad[2]", to: "gpioc.pad[6]" }
```

Her değişiklikten sonra dosyayı denetleyin; hata varsa hangi satırda olduğunu söyler:

```sh
python3 library/common/tools/validate_board.py boards/ek_tm4c123gxl.yaml
```

Ayar değiştirme, yeni LED ekleme gibi başka örnekler: [KILAVUZ.md bölüm 7](KILAVUZ.md#7-değiştirme-tarifleri).

## Belgeler

| Belge | İçerik |
|---|---|
| [KILAVUZ.md](KILAVUZ.md) | Mimari, parçalar, klasör haritası, değiştirme tarifleri, sözlük |
| `library/sim/README.md` | `dt_board_sim` seçenekleri ve kart dosyası biçiminin teknik ayrıntısı |
| `library/monitor/README.md` | Canlı izlemenin ve debug'ın iç yapısı |
| `firmware/tm4c123gxl-tests/README.md` | Test yazılımı: derleme, gerçek karta yükleme, log karşılaştırma |
| `boards/ek_tm4c123gxl.kesif.md` | Kart dosyası çıkarılırken bulunan kanıtlar ve açık sorular |
| `kart-kesif-rehberi.md` | Başka bir kart için kart dosyası çıkarma rehberi |
| `library/<birim>/README.md` | Her birimin ne yaptığı ve varsayımları |

Desteklenen ortam: Ubuntu 24.04 ve WSL2 içindeki Ubuntu. Doğrudan Windows (WSL'siz) bugün
çalışmıyor; macOS denenmedi.

## Gerçek karta yükleme ve seri portu dinleme (Linux / WSL2)

EK-TM4C123GXL içindir. Kartın güç anahtarı DEBUG konumunda, USB kablosu DEBUG portunda olmalı.
WSL2 USB aygıtlarını kendiliğinden görmez; kart Windows'tan `usbipd` ile aktarılır. Doğrudan Ubuntu
kullanıyorsanız `usbipd` ile ilgili adımları atlayın.

### Hazırlık (bir kez)

Ubuntu'da:

```sh
sudo apt install lm4flash usbutils picocom
echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="1cbe", ATTR{idProduct}=="00fd", MODE="0660", GROUP="plugdev"' | sudo tee /etc/udev/rules.d/61-ti-icdi.rules
sudo udevadm control --reload-rules
sudo usermod -aG dialout,plugdev $USER
```

Grup üyeliğinin etkinleşmesi için oturumu kapatıp açın (WSL2'de PowerShell'den `wsl --shutdown`).

WSL2 için ayrıca Windows'ta, yönetici PowerShell'de:

```powershell
winget install usbipd            # sonra PowerShell'i kapatıp yeniden açın
usbipd list                      # 1cbe:00fd satırındaki BUSID'yi bulun, ör. 2-2
usbipd bind --busid 2-2
```

Aşağıdaki `2-2` yerine kendi BUSID'nizi yazın; kartı başka bir USB portuna takarsanız değişir.

### Kartı bağlama (WSL2'de kartı her taktığınızda)

Kart, WSL'e bağlanırken seri porta yazıyorsa üzerindeki USB-seri köprüsü (ICDI) takılır ve seri
porttan hiç yazı gelmez. RESET basılıyken kart sustuğu için sıra önemlidir:

1. PowerShell'de şu komutu çalıştırın, pencere açık kalsın:
   ```powershell
   usbipd attach --wsl --busid 2-2 --auto-attach
   ```
2. Kart takılıysa USB kablosunu çıkarın, 5 saniye bekleyin.
3. WSL'de şunu çalıştırın; kart gelince seri portu kendisi açar:
   ```sh
   until [ -w /dev/ttyACM0 ]; do sleep 0.1; done; picocom -b 115200 /dev/ttyACM0
   ```
4. Karttaki **RESET düğmesini basılı tutarak** kabloyu takın.
5. `Terminal ready` yazısından 1-2 saniye sonra RESET'i bırakın. Kartın yazıları akmaya başlar.

Doğrudan Ubuntu'da `picocom -b 115200 /dev/ttyACM0` yeterlidir. `picocom`'dan çıkmak için Ctrl+A,
ardından Ctrl+X.

### Yükleme

`picocom` açık kalsın; ikinci bir terminalde:

```sh
lm4flash -v firmware/tm4c123gxl-demo/out/tm4c123gxl_demo.bin      # demo
lm4flash -v firmware/tm4c123gxl-tests/out/tm4c123gxl_tests.bin    # test yazılımı
```

`-v` yazılanı doğrular. Yükleme bitince program başlar, çıktısı `picocom`'da görünür. `lm4flash`
yalnız `.bin` kabul eder; kendi programınızı önce çevirin (`binutils-arm-none-eabi` paketi gerekir):

```sh
arm-none-eabi-objcopy -O binary projem.out projem.bin
```

### Sorun giderme

| Belirti | Çözüm |
|---|---|
| `lsusb` çıktısında `1cbe:00fd` yok | Kart WSL'e bağlı değil: `usbipd attach` komutunun çalıştığını denetleyin |
| `Terminal ready` yazıyor ama akış yok | Önce RESET'e basın (test yazılımı bir kez yazıp susar). Yine yoksa köprü takılmıştır: "Kartı bağlama" adımlarını baştan yapın. Köprüyü yalnız USB kablosunu çıkarmak düzeltir |
| Windows'ta COM portu ya da UniFlash kartı görmüyor | Kart WSL'e bağlıdır: `--auto-attach` penceresini kapatın, `usbipd detach --busid 2-2` yazın, kabloyu çıkarıp takın |
