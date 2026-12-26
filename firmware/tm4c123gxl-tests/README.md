# EK-TM4C123GXL test yazılımı (kart + dijital ikiz)

Aynı binary hem gerçek LaunchPad'e hem dijital ikize yüklenir. Her birimi dener, sonucu UART0
üzerinden (kartın USB sanal COM portu) makinenin ve insanın okuyabileceği satırlarla yazar.
İki logu `tools/compare_logs.py` ile karşılaştırınca emülatörün karttan nerede ayrıldığı görülür.

## Klasör

| Yol | İçerik |
|---|---|
| `out/tm4c123gxl_tests.{elf,bin,hex,map}` | Ana sürüm (core): çekirdek, FPU, bellek, sistem kontrol, GPIO, UART, zamanlayıcılar, watchdog, ADC, SSI, I2C, PWM, QEI |
| `out/tm4c123gxl_tests_full.{elf,bin,hex,map}` | Ana sürüm + isteğe bağlı birimler: uDMA, hibernation (RTC), CAN, USB |
| `src/`, `include/` | Kaynak. TivaWare kullanılmadı, register'lara doğrudan erişiliyor (`include/tm4c123_regs.h`) |
| `link.ld`, `Makefile` | Bağlayıcı betiği ve derleme |
| `tools/compare_logs.py` | Kart logu ile emülatör logunu karşılaştırır |
| `tools/capture_serial.py` | Seri porttan (veya emülatörün TCP portundan) logu dosyaya yazar |
| `tools/golden_oracle/` | Altın değerleri QEMU'da (Cortex-M4F) üretir: `include/golden_expected.h` |
| `tools/qemu_selftest/` | Test altyapısının QEMU'da kendi kendini denemesi |

## Derleme

Gerekenler: `arm-none-eabi-gcc` (Arm GNU Toolchain ya da Ubuntu'da `sudo apt install gcc-arm-none-eabi`) ve `make`.

```sh
make                  # out/ içinde core ve full sürümleri
make RESET_TESTS=1    # açılışta yazılım reseti + watchdog reseti testini de çalıştırır
make golden           # altın değerleri yeniden üretir (qemu-system-arm gerekir)
make clean
```

Windows'ta Arm GNU Toolchain ile `make` (MSYS2 veya Git Bash) aynı şekilde çalışır.
Bu klasördeki çıktılar arm-none-eabi-gcc 13.2.1 ile derlendi (core: 28 KB kod, full: 30 KB).

**TivaWare neden yok:** TivaWare'in TI lisansı TI cihazlarında kullanıma izin veriyor ama indirmek
ti.com hesabı istiyor ve ti.com bu ortamdan erişilemiyordu. Test yazılımı onsuz da tam: tüm
erişim `include/tm4c123_regs.h` üzerinden. Bunun bir yararı da var: ROM'daki TivaWare
fonksiyonları (`ROM_xxx`) çağrılmadığı için emülatörün ROM tuzak modunda da sorunsuz çalışır.

## Karta yükleme

Kartın üstündeki DEBUG USB portunu bağlayın, güç anahtarı DEBUG konumunda olsun.

- **UniFlash:** cihaz olarak TM4C123GH6PM, bağlantı olarak "Stellaris In-Circuit Debug Interface"
  seçin, `out/tm4c123gxl_tests.elf` dosyasını yükleyin, Load Image.
- **LM Flash Programmer (Windows):** Configuration'da "TM4C123G LaunchPad", Program sekmesinde
  `out/tm4c123gxl_tests.bin`, adres 0x0. Kalıcılık sayacının korunması için Erase Method olarak
  "Erase Necessary Pages" seçin ("Entire Flash" sayacı sıfırlar). "Reset MCU after program" açık olsun.
- **OpenOCD:** `openocd -f board/ek-tm4c123gxl.cfg -c "program out/tm4c123gxl_tests.elf verify reset exit"`
- **lm4flash (Linux):** `lm4flash out/tm4c123gxl_tests.bin`

## Emülatöre yükleme

Mimari belgesindeki yol: binary kart dosyasındaki `flash.dir` klasörüne konur, dijital kart açılır.

1. `out/tm4c123gxl_tests.elf` dosyasını kartın flash klasörüne kopyalayın
   (ör. `boards/ek_tm4c123gxl/flash/`). Klasörde tek dosya olsun; birden çoksa ELF seçilir,
   aynı türden birden çoksa `flash_file` ile hangisi olduğu belirtilir.
2. UART0'ı `icdi_vcp` bileşenine bağlayın (bkz. `library/soc/tm4c123/uart/example_board.yaml`).
   Terminalden izlemek için `mode: pty` (`screen /dev/pts/N 115200`) ya da `mode: tcp`
   (`nc 127.0.0.1 5000`); otomatik test için `mode: test` ve `wait_for("END ", ...)`.
3. Bellek modelinin yükleyicisi bu ELF'i, `.bin`'i ve `.hex`'i tanıyor
   (`tm4c123_imginfo` ile denendi: "fit: OK for TM4C123GH6PM", giriş `Reset_Handler`).

Emülatörün test sistemi düğmeleri basabilir: yazılım `PROMPT press SW1 ...` satırını yazınca
4 saniye içinde SW1'i (PF4), sonra `PROMPT press SW2 ...` satırında SW2'yi (PF0) basın.
Basılmazsa bu iki test SKIP olur; diğer sonuçlar etkilenmez.

## Sonuçları okuma

Seri terminal: **115200 baud, 8 veri biti, parite yok, 1 stop biti**. Windows'ta port adı
"Stellaris Virtual Serial Port (COMx)", Linux'ta genellikle `/dev/ttyACM0`. Terminali açtıktan
sonra kartın RESET düğmesine basın; çıktının tamamı yaklaşık 12 saniye sürer (son 8 saniye
düğme bekleme süresidir).

```sh
python3 -m pip install pyserial
python3 tools/capture_serial.py /dev/ttyACM0 kart.log        # RESET'e basın
python3 tools/capture_serial.py tcp:127.0.0.1:5000 emu.log   # emülatör tcp modunda
python3 tools/compare_logs.py kart.log emu.log               # farklar, fark varsa çıkış kodu 1
python3 tools/compare_logs.py kart.log                       # tek log: özet ve FAIL listesi
python3 tools/compare_logs.py kart.log emu.log --vals        # ölçülen değerleri de yan yana göster
```

### Satır biçimi

| Satır | Anlamı | Kart ile emülatör aynı olmalı mı |
|---|---|---|
| `BEGIN tm4c123gxl-tests version=1.1 variant=core` | Program başladı | |
| `SUITE <birim>` | Yeni test grubu | |
| `TEST <birim>.<test> PASS\|FAIL\|SKIP [ayrıntı]` | Testin kendi kararı | Evet |
| `GOLD <birim>.<anahtar> 0x<değer>` | Belirlenimci sonuç (hesap, bayrak, register davranışı) | Evet, bit bit |
| `REG <birim>.<ad> 0x<adres> 0x<değer>` | Register dökümü (reset değerleri, kimlikler) | Evet |
| `VAL <birim>.<anahtar> <metin>` | Ölçüm (sıcaklık, süre, sayaç); çalıştırmadan çalıştırmaya değişir | Hayır, bilgi için |
| `INFO ...`, `PROMPT ...` | İnsan için not / test sistemine düğme isteği | |
| `SUMMARY pass=.. fail=.. skip=.. gold=.. unexpected_irq=..` | Özet | |
| `GOLDCRC 0x........` | Tüm GOLD ve REG satırlarının CRC-32'si: tek bakışta aynı mı | Evet |
| `END PASS\|FAIL` | Bitti. Sonra LED yanıp söner: yeşil = hepsi geçti, kırmızı = hata var | |

Bir test beklenmedik bir hata (bus fault, tanımsız komut, kapalı saat) üretirse program durmaz:
`TEST x FAIL fault cfsr=.. hfsr=.. bfar=.. pc=..` yazar ve sonraki teste geçer. Emülatörde henüz
modellenmemiş bir birim bu yüzden tüm koşuyu kilitlemez. Kurtarılamayan hata olursa
`FATAL hardfault ...` ve `END fatal` yazılır, kırmızı LED hızlı yanıp söner.

## Testler

Her satırda: ne denendiği ve PASS ölçütü. "GOLD" yazanlar yalnız karşılaştırma içindir, kendi
başına FAIL vermez; davranışı veri sayfasından doğrulanamayan noktalar böyle bırakıldı.

| Birim | Test | Ne yapar |
|---|---|---|
| boot | reset_values | Açılışta, hiçbir şey ayarlanmadan alınan RCC, RCC2, DSLPCLKCFG, GPIOHBCTL, MOSCCTL ve A..F portlarının 12'şer register'ı (REG). PASS: GPIOF kilitli, PF0 ve PC0-3 commit kapalı. RESC (reset nedeni) VAL |
| boot | ids | DID0/1, DC0-4, SYSPROP, BOOTCFG, USER_REG0, FSIZE/SSIZE, tüm PPxxx, CPUID, ID_PFR0, ID_ISAR0, MPU_TYPE, ICTR, STK_CALIB, MVFR0/1, FPCCR, FPDSCR, CCR, AIRCR (REG). PASS: DID0 sınıf 5, DID1 parça 0xA1, Cortex-M4 |
| core | alu_golden, apsr_flags | 64 turda CLZ, RBIT, REV, USAT/SSAT, BFI/UBFX, UDIV/SDIV, UMULL/SMULL/UMLAL, QADD, UADD8+SEL, SMUAD, USAD8, PKHBT... sonuç özeti; bayraklar. QEMU değeriyle aynı olmalı |
| core | div_by_zero, div0_trap | Sıfıra bölme 0 verir; CCR.DIV_0_TRP açıkken UsageFault (CFSR bit 25) |
| core | unaligned, udf_fault | Hizasız LDR/LDRH/STR; `UDF` → CFSR UNDEFINSTR |
| core | svc, pendsv, vtor_relocate | SVC numarası ve dönüş değeri; PendSV; vektör tablosu SRAM'e taşınınca kesme oradan gelir |
| core | nvic_preempt | Düşük öncelikli kesme içinde yüksek öncelikli kesme araya girer, eşit öncelikli bekler (sıra `LHlM`); BASEPRI maskesi |
| core | systick_irq, ldrex_strex, control_psp | SysTick kesmesi; özel erişim monitörü; PSP'ye geçiş |
| core | prio_bits, nvic_lines | 3 öncelik biti (0xFF yazınca 0xE0); 139 kesme hattı (ISER4 = 0x7FF) |
| core | gated_periph_fault | Saati kapalı UART2'ye erişim bus fault verir (CFSR, BFAR GOLD) |
| core | beyond_flash, actlr, dwt_cyccnt | 256 KB sonrası okuma (yalnız GOLD); ACTLR; DWT çevrim sayacı |
| fpu | golden | 28 sonuç: VSQRT, bölme, VFMA/VMLA, denormal, taşma, NaN, sonsuz, FPSCR bayrakları, VCVT (tam sayı ve Q16), 4 yuvarlama modu, FZ ve DN modları, NaN yükü, polinom serisi. Hepsi QEMU değeriyle bit bit aynı olmalı |
| fpu | lazy_stacking | 20 kHz kesme s0-s15 ve FPSCR'yi bozar; ana koddaki hesap aynı kalmalı |
| sysctl | pll_80mhz | 16 MHz kristal → PLL → 80 MHz kilitlenir; RCC/RCC2/PLLFREQ0/1/PLLSTAT (REG) |
| sysctl | clock_vs_piosc | Watchdog 1 PIOSC'tan (16 MHz) sayar; sistem saati ona göre ölçülür, ±%3 |
| sysctl | periph_ready_reset | RCGC → PR gecikmesi, SRTIMER ile çevre birimi reseti (TAILR reset değerine döner) |
| mem | sram_march, bitband_sram, bitband_periph | 8 KB SRAM desen testi, bayt/yarım sözcük şeritleri; SRAM ve çevre birimi bit-band takma adları |
| mem | flash_erase_program | 0x3FC00 bloğunu siler, sözcük yazar, 32 sözcük tampon yazma (FMC2); süreler VAL; silmeden ikinci yazma GOLD |
| mem | flash_direct_store | Flash'a düz STR (yalnız GOLD). Kart yok sayıyor, bus fault vermiyor |
| mem | flash_persist | 0x3F800 bloğuna her açılışta bir sözcük ekler; sayaç VAL. Reset ve yeniden yüklemede artmalı |
| mem | eeprom_init, eeprom_rw, eeprom_persist | EESIZE = 0x00200200; blok 2'ye 16 sözcük yaz/oku; blok 1'de açılış sayacı (yeniden programlamada silinmez) |
| mem | rom_table | 0x01000010 okunabiliyor mu (değer VAL: kartta TivaWare ROM, emülatörde tuzak tablosu) |
| gpio | led_masked_data | Adres maskeli GPIODATA yazma/okuma (PF1-3) |
| gpio | led_sequence | Kırmızı, yeşil, mavi 250'şer ms (gözle) |
| gpio | commit_protect_pf0 | PF0 kilitliyken PUR değişmez; GPIOLOCK anahtarı ve GPIOCR |
| gpio | buttons_idle, pur_pdr_exclusive | Pull-up ile SW1/SW2 bırakılmışken 1; PDR yazınca PUR biti silinir, açık düğme + pull-down 0 okur. **Bu sırada düğmeye basmayın** |
| gpio | edge_interrupt | PF3 çıkışı kendi girişinden yükselen kenar ve iki kenar kesmesi üretir (kablo gerekmez) |
| gpio | jumper_detect | İsteğe bağlı PE1-PC5 ve PE2-PC6 kablolarını algılar (yoksa SKIP) |
| uart | uart0_config | 115200 için IBRD=43, FBRD=26; UART0 ID register'ları |
| uart | uart1_loopback, uart1_overrun, uart1_break, uart1_rx_irq | UART1 iç geri döngü (LBE): 16 bayt FIFO, taşma (OE), break (BE), RX seviye ve zaman aşımı kesmeleri |
| timer | reset_values | Timer0 ve WTimer0 reset değerleri (REG) |
| timer | timer0_periodic_irq, timer1_16bit_prescaler | 1 kHz periyodik kesme, 50 ms'de 50 kesme; 16 bit + ön bölücü |
| timer | timer1_vs_systick, wtimer0_64bit, timer0_oneshot | 32 bit ve 64 bit sayaç SysTick ile aynı hızda (±%1/2); tek atımlık mod bir kez biter |
| timer | wtimer0_write_order | 64 bit üst kelimeyi bilerek ters sırada (TAILR'den sonra) yazar. PASS: üst kelime 0 kalır (kart, 2026-12-25). TBILR ara okumaları ve RIS GOLD |
| timer | watchdog0_irq | Watchdog 0, 10 ms kesme (resetsiz), LOCK |
| adc | init, temp_sensor, seq0_two_steps, ain0_pe3 | İç sıcaklık sensörü 64x ortalama, 5..85 °C (değer VAL); 2 adımlı dizi FIFO'su; AIN0 (PE3) ham değer VAL |
| ssi | ssi0_spi_8bit_loopback, ssi0_spi_mode3_12bit, ssi1_ti_16bit_loopback | İç geri döngü (LBM) ile SPI mod 0 ve mod 3, TI çerçeve |
| i2c | i2c0_loopback, i2c0_address_nack | I2C0 iç geri döngü: master 4 bayt yazar, slave'den 1 bayt okur; cevapsız adres → ADRACK hatası |
| pwm | pwm1_gen2_pf1 | M1PWM5 (PF1, kırmızı LED kısık), 1 kHz, sayaç sıfır kesmesi 50 ms'de 50 |
| qei | qei0_registers, qei1_jumper_quadrature | POS/MAXPOS yaz/oku, hız zamanlayıcısı yukarı sayar, birim çalışırken yazılan POS yerinde kalır. ENABLE'dan sonraki POS, STAT, RIS GOLD; kablo varsa PE1/PE2'den 100 kenar → POS = ±100 |
| interactive | sw1_press, sw2_press | `PROMPT` satırından sonra 4 s içinde düğme |
| reset (RESET_TESTS=1) | sw_then_watchdog | Açılışta SYSRESETREQ → RESC.SW, sonra watchdog reseti → RESC.WDT0. Program her resette baştan başlar, log üç BEGIN bölümü içerir |
| udma (full) | sw_channel_mem2mem | Yazılım kanalı 30 ile 64 sözcük kopya |
| hib (full) | rtc_32k, battery_backed_data | 32.768 kHz RTC hızı ±%2; HIB veri belleğinde açılış sayacı |
| can (full) | can0_loopback_silent | CAN0 iç geri döngü + sessiz mod, 500 kbit/s, ID 0x123, 8 bayt |
| usb (full) | usb0_registers | USBPP/USBPC ve FADDR yaz/oku |

## İsteğe bağlı kablolar

Hiçbiri gerekmez; yoksa ilgili test SKIP olur ya da yalnız değer yazılır.

| Kablo | Ne açar |
|---|---|
| PE1 → PC5 ve PE2 → PC6 (iki jumper kablosu) | `gpio.jumper_detect` PASS ve QEI1 dörtlü kodlayıcı testi |
| PE3 → 3.3 V ya da GND | `adc.ain0_pe3` değeri ~4095 ya da ~0 olur (yalnız VAL) |

Emülatörde aynı testleri açmak için kart dosyasında bu pinleri birbirine bağlayın.

## Kalıcılık testleri nasıl okunur

- `mem.flash_persist` sayacı her RESET'te ve programı tüm flash'ı silmeden yeniden yükleyince 1 artar.
  Toplu silmeden sonra 1'den başlar. Emülatörde de `.dt_state/` korunduğu sürece artmalı.
- `mem.eeprom_persist` EEPROM'da; flash yeniden programlansa da artmaya devam eder.
- `hib.battery_backed_data` (full) kart güç aldığı sürece korunur.

## Doğrulanmamış noktalar

- Ana sürüm gerçek kartta koştu: 1.0 (2026-12-25) 65 PASS / 2 FAIL / 2 SKIP, 1.1 (2026-12-26)
  68 PASS / 0 FAIL / 2 SKIP (`boards/ek_tm4c123gxl/logs/kart_core_*.log`). İki sürümde de düzeltilen ikiz
  bütün TEST, GOLD ve REG satırlarında kartla aynı. Tam ve `RESET_TESTS=1` sürümleri kartta koşmadı. Dijital ikizde (`dt_board_sim`) sürüm 1.1: ana 68 PASS / 0 FAIL / 2 SKIP,
  tam 73/0/2, `RESET_TESTS=1` 69/0/2, PE1-PC5 ve PE2-PC6 kablolu 70/0/0. Loglar:
  `boards/ek_tm4c123gxl/logs/`. Çekirdek ve FPU testleri QEMU'da (Cortex-M4F) 15/15 geçmişti.
- Altın değerler (`include/golden_expected.h`) QEMU'dan alındı. Kartta farklı çıkarsa doğru olan
  karttır; `make golden` yerine değerleri karttan alıp dosyayı güncelleyin.
- Diğer thread'lerin `VERI_SAYFASI_NOTLARI.md` dosyalarında "hafızadan" işaretli reset ve kimlik
  değerleri `boot.*` REG satırlarında, belirsiz davranışlar (flash'a düz yazma, silmeden ikinci
  yazma, tek atımlık mod sonrası CTL/TAR, break karakteri, 256 KB sonrası okuma, EEPROM ofset
  sarması, GPIO yeniden kilitleme) GOLD satırlarında. Kartın logu bu değerlerin gerçeğidir.
- `gpio.edge_interrupt`, çıkış pininin kendi girişinden kesme üretebildiğini varsayar (TM4C'de
  bilinen davranış). Kartta FAIL olursa yazılımdaki değil, bu varsayımın sorunudur.

## Düzeltmeler (2026-12-18, ikizde bulundu)

- `pwm.pwm1_gen2_pf1`: PWM sayacı 16 bit. İlk sürüm 80 MHz'te 1 kHz için LOAD = 79999 yazıyordu;
  değer 14463'e düşüyor, çıkış 5.5 kHz oluyordu (gerçek kartta da 276 kesme / 50 ms ile FAIL olurdu).
  Test artık PWM saatini sistem saati / 2 yapıyor (RCC.USEPWMDIV) ve sonra geri alıyor.
- `udma.sw_channel_mem2mem`: GCC -O2 kontrol yapısının üç yazmasını DMASWREQ yazmasından sonraya
  taşıyordu; µDMA boş yapı okuyordu. Yapı artık `volatile` ve tetikten önce `dsb` var.
- `out/` bu düzeltmelerle yeniden derlendi (arm-none-eabi-gcc 13.2.1).

## Sürüm 1.1 (2026-12-25, gerçek kartın ilk kaydından sonra)

- `timer.wtimer0_64bit`: test 64 bit değeri ters sırada yazıyordu (önce TAILR, sonra TBILR); kartta üst
  kelime 0 okundu. Artık TivaWare sırasıyla önce TBILR yazılıyor. Ters sıra ayrı test oldu:
  `timer.wtimer0_write_order`.
- `qei.qei0_registers`: kartta konum ENABLE'dan sonra 123'te kalmadı, ama test yeni değeri yazdırmıyordu.
  Artık değer yazdırılıyor ve GOLD: ikizden farklı çıkarsa karşılaştırmada görünür. PASS ölçütü, birim
  çalışırken yeniden yazılan konumun yerinde kalması.
- Sürüm 1.0'ın ELF'i düzeltilen ikizde koşturulunca bütün GOLD ve REG satırları kartla aynı
  (GOLDCRC 0xA31D680D).
- 2026-12-26 kart kaydı QEI sorusunu kapattı: ENABLE konumu 0'a siliyor, girişte sayım yok. İkiz buna göre
  düzeltildi; yazılımın kodu değişmedi (GOLDCRC kartta ve ikizde 0x4C67B25C).

## Yeni test eklemek

Bir `static void c_xxx(void)` yazın, sonunda `t_pass/t_fail/t_check/t_skip`'ten birini bir kez
çağırın, karşılaştırılacak değerleri `t_gold`, register dökümünü `t_reg`, ölçümleri `t_val` ile
yazın ve ilgili `suite_xxx()` içinde `run_case("ad", c_xxx)` ekleyin. `run_case` hata
yakalamayı kendi yapar.
