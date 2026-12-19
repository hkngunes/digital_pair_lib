# Kart keşif rehberi: ilk denemeden geri bildirim

Deneme: EK-TM4C123GXL (`boards/ek_tm4c123gxl.yaml`, rapor `boards/ek_tm4c123gxl.kesif.md`),
2026-12-18. Rehberin kendisi değiştirilmedi; aşağıdakiler önerilen düzeltmelerdir, önem sırasıyla.
Her madde: ne oldu, neden zayıf bir model için sorun, önerilen metin.

## Rehberi doğrudan bozan noktalar

**G-1 · Kart dosyasının bağlantı sözdizimi tanımlı değildi.** Rehber `from/to/via` gösteriyor ama
adres penceresi, pin çoklayıcı, birden çok kaynak ve dizi portları için biçim yoktu; birim
örneklerinin her biri başka biçim uydurmuştu (`bus.uart0`, `at:`, `pmc:`, `pctl:`, `via: IrqOr2`).
Artık tanımlı: `library/common/board.schema.json` ve `library/sim/README.md` "Kart dosyası".
Öneri: Adım 11'e bu iki dosyayı kaynak olarak koyun ve beş satırlık örneği ekleyin (pencere
`at/size`, fan-out listesi, dizi portu, `via: irq_or`, `pmc`).

**G-2 · YAML akış eşlemesinde köşeli parantez.** `{ from: sysctl.uart_clk_en[0], to: ... }`
geçerli YAML değil; dosya hiç ayrışmaz. Yedi birimin örnek dosyası bu yüzden bozuktu (düzeltildi),
ben de ilk taslakta aynı hatayı yaptım. Öneri: Bölüm 0 altın kurallarına "dizi portlu uçları
tırnakla: `\"mcu.irq[5]\"`" ekleyin; Adım 13'e "önce `python3 -c 'import yaml; yaml.safe_load(...)'`".

**G-3 · Çevre birimlerinin yeri.** Rehber (Adım 9) çevre birimlerinin "CPU bileşeninin içinde"
olduğunu ve YAML'a yalnız dış bağlantıların girdiğini söylüyor. Bu kütüphanede TM4C123 parçalı:
CPU, bellek, sistem kontrol ve her çevre birimi ayrı bileşen; pencere, saat, saat kapısı, reset ve
kesme hatlarıyla tek tek bağlanıyor (kart dosyasının %80'i bu). Öneri: Adım 2'ye dal ekleyin:
"Kütüphanede işlemci tek bir `kind: cpu` bileşeni mi (ör. ti_f28379d) yoksa çekirdek + ayrı SoC
birimleri mi (ör. cortex_m4f + soc/tm4c123/*)? İkincisinde Adım 9 her birim için bir bileşen ve
bağlantı tarifi üretir (bkz. G-5)."

**G-4 · Yollar.** Rehber `components/**/manifest.yaml` diyor; gerçek yer `library/**/manifest.yaml`.
Doğrulayıcının adı ve yeri yazmıyor: `python3 library/common/tools/validate_board.py boards/<kart>.yaml`.
`flash.target: mcu.flash` örneği, belleğin ayrı bileşen olduğu kartta `mem` olmalı.

## Zayıf bir model için büyük kolaylık

**G-5 · Çip kısmı ile kart kısmını ayırın.** 414 bağlantının yaklaşık 380'i her TM4C123GH6PM
kartında aynı (adres pencereleri, saat ağacı, saat kapıları, 75 kesme hattı, DMA istekleri,
tetikler). Kartın kendine özgü kısmı 30 satır: kristal, LED, düğmeler, köprü dirençleri, ICDI,
USB. Bir modelden çip içini her kartta yeniden çıkarmasını istemek hem gereksiz hem hata kaynağı.
Öneri (mimari karar): şemaya `include:` anahtarı ve `boards/_chips/tm4c123gh6pm.yaml` gibi çip
şablonları; rehberde Adım 9 "şablonu include et, yalnız kullanılmayan birimleri çıkar / pin
bağlantılarını ekle" olur. Şablon yoksa en azından birim başına "bağlantı tarifi" (her UART için
şu 8 satır) rehbere ya da manifestin `example` alanına yazılmalı.

**G-6 · Saat ağacı.** Rehber (Adım 3) "CPU manifestinde `sysclk_hz` gibi parametre yaz" diyor. Bu
kütüphanede saat bir sinyal: kristal `sysctl.mosc_hz` parametresi, sistem saati yazılımın PLL
ayarından modelde hesaplanıyor ve `sysctl.sysclk_hz` çıkışından herkese dağıtılıyor. Öneri: "saat
parametresi mi, saat portu mu? Manifestte `iface: clock, dir: in` port varsa saati bağla, frekansı
yazma; kristal frekansını saat üretecinin (sistem kontrol) parametresine yaz."

**G-7 · Kesme numarası tuzağı.** TivaWare `INT_UART0 = 21` vektör numarası; NVIC girişi 21 - 16 = 5.
Öneri: Adım 8'e "kesme denetleyicisi girişini manifestin `irq` portu belgesinden al; üretici
başlığındaki sabit vektör numarası olabilir, farkı kontrol et".

## Güven ve kaynak kuralları

**G-8 · Manifest ve kütüphane notları bir kaynak türü olmalı.** Taban adres ve IRQ numaraları
çoğunlukla firmware'de değil, birim manifestlerinde (ve onların arkasında TI başlıklarında). Rehber
yalnız "kod" ve "belge" kaynaklarını sayıyor. Öneri: kaynak kısaltması `MAN <tip>` ekleyin ve
"manifestte kaynağı DS/TW olan çip gerçekleri KESIN sayılır" deyin.

**G-9 · Test yazılımı en iyi kaynak.** Karta yüklenen test yazılımının register başlığı
(`tm4c123_regs.h`) adres, IRQ ve kullanılan birimleri tek yerde veriyor. Öneri: Adım 0'a "varsa
kartın test/üretim yazılımı ve register başlığı ilk bakılacak yer".

**G-10 · Bağlanmayan portlar.** Rehber bağlanmayan bir portta ne olacağını söylemiyor. Öneri:
"isteğe bağlı port bağlanmazsa manifestin `doc` alanındaki 'bağlı değilse' davranışı geçerlidir;
yazılım o yolu kullanıyorsa soru aç".

## Küçük notlar

- **G-11** Adım 12: test sistemine açılan portlar için `icdi_vcp.mode` (test/pty/tcp) seçimi ve
  `dt_board_sim --set icdi.mode=tcp` örneği eklenmeli.
- **G-12** Adım 13: "doğrulayıcı geçti" ile "kart çalışıyor" farklı. Öneri: son adım
  `dt_board_sim boards/<kart>.yaml --list-ports` (portlar C++'ta var mı) ve mümkünse kartın test
  yazılımıyla bir koşu.
- **G-13** Arama kalıpları yalnız C2000 için. TM4C için karşılıkları: `SysCtlClockSet`,
  `SysCtlPeripheralEnable`, `GPIOPinConfigure(GPIO_PA0_U0RX)`, `IntEnable(INT_...)`, `ROM_`/`MAP_`
  önekleri, `HWREG(..._BASE + ...)`.
- **G-14** Rehber "mimari açık soru: seri protokol seviyesi" diyor; birimler artık iki seviyeyi de
  sunuyor ve manifest örneği varsayılanı (çerçeve) öneriyor. Mimari belgede karar verilirse rehber
  sadeleşir.
