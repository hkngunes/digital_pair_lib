# TM4C123GH6PM I2C: kaynaklar ve varsayımlar

TI veri sayfası PDF'i (SPMS376E, bölüm 16 "Inter-Integrated Circuit") bu ortamdan okunamadı. Ofset, bit, taban ve IRQ'lar TI SVD'sinden doğrulandı; davranış hafızadan ve TivaWare sürücü akışından. **PDF yüklenirse MEM ve I maddeleri tek tek kontrol edilmeli.**

## Kaynaklar

| Kod | Kaynak | Ne alındı |
|---|---|---|
| SVD | TI TM4C123GH6PM SVD (`tm4c123x` 0.9.2) | Master 0x000..0x038, slave 0x800..0x820, PP 0xFC0, PC 0xFC4; tüm bit adları ve konumları (MCS okuma/yazma çift anlamı dahil); tabanlar ve IRQ'lar |
| MEM | Veri sayfası bölüm 16 ve TivaWare `i2c.h`/`hw_i2c.h`, hafızadan | Aşağıda MEM işaretli her şey |

## Register ve davranış tablosu

| Konu | Değer / davranış | Kaynak |
|---|---|---|
| Taban, IRQ | I2C0 0x40020000 / 8, I2C1 0x40021000 / 37, I2C2 0x40022000 / 68, I2C3 0x40023000 / 69 | SVD |
| MCS | Okuma: CLKTO 7, BUSBSY 6, IDLE 5, ARBLST 4, DATACK 3, ADRACK 2, ERROR 1, BUSY 0. Yazma: HS 4, ACK 3, STOP 2, START 1, RUN 0 | SVD |
| SCSR | Okuma: OAR2SEL 3, FBR 2, TREQ 1, RREQ 0. Yazma: DA 0 | SVD |
| Reset değerleri | MCS 0x20 (IDLE), MTPR 0x1, MBMON 0x3, PP 0x1, diğerleri 0. **Kartta doğrulandı (2026-12-25)**: MCR, MTPR, PP | MEM, kart |
| SCL | SCL_PERIOD = 2 x (1 + TPR) x (SCL_LP + SCL_HP) x CLK_PRD; SCL_LP = 6, SCL_HP = 4. 16 MHz, TPR 7 = 100 kHz; 80 MHz, TPR 39 = 100 kHz | MEM |
| Komut tablosu | Boşta: START+RUN(+STOP)(+ACK). Gönderme durumunda: RUN, STOP+RUN, STOP, tekrarlanan START. Alma durumunda: RUN(+ACK), STOP+RUN, STOP, tekrarlanan START. TivaWare: SINGLE 0x7, BURST_*_START 0x3 / 0xB, *_CONT 0x1 / 0x9, *_FINISH 0x5, *_ERROR_STOP 0x4, HS_MASTER_CODE_SEND 0x13 | MEM |
| Hata | Adres NACK'ında ERROR, ADRACK ve DATACK (I-13), veri NACK'ında ERROR ve DATACK; komutta STOP varsa STOP gönderilir, yoksa yazılım ERROR_STOP (0x4) gönderir | MEM |
| Kesme | Her komut bitince MRIS.RIS (hatalı da olsa) | MEM |
| Slave | Alınan bayt: RREQ, ilk baytta FBR; SDR okunana kadar SCL tutulur. Master okuyunca: TREQ; SDR yazılana kadar SCL tutulur | MEM |
| Adres | Yalnız 7 bit | MEM |
| Saat kapısı | RCGCI2C biti 0 iken erişim bus fault | MEM |
| Pinler | I2C0 PB2 SCL / PB3 SDA, I2C1 PA6 / PA7, I2C2 PE4 / PE5, I2C3 PD0 / PD1; hepsi PCTL 3. SDA açık kaynak (GPIOODR) olmalı | MEM |

## Varsayımlar (I)

| No | Varsayım | Neden / risk |
|---|---|---|
| I-1 | Ayrılmış ofsetler 0 okunur, yazma yok sayılır (`reserved_access: fault` ile bus fault) | Diğer modellerle aynı |
| I-2 | İşlem süreleri: START + adres 9,5 SCL, tekrarlanan START + adres 10, veri baytı 9, STOP 1 SCL | Kurulum/tutma süreleri yaklaşık |
| I-3 | MCS'ye BUSY iken yazılan komut yok sayılır (`command_while_busy`) | |
| I-4 | Yüksek hız: HS+START+RUN (0x13) master kodunu F/S hızında gönderir; NACK normaldir; hat tutulur ve STOP'a kadar sonraki komutlar SCL_LP = 2, SCL_HP = 1 formülüyle (aynı TPR) çalışır. I2CPC.HS ve MTPR.HS gerekli | Ayrıntılar PDF'le doğrulanmalı |
| I-5 | I2CPC reset değeri 0 | |
| I-6 | Saat düşük zaman aşımı = CNTL x 16 SCL süresi; CNTL = 0 kapalı. Zaman aşımında CLKTO + ERROR, MRIS.CLKRIS; hat bırakılmış sayılır | Birim doğrulanmadı |
| I-7 | Slave STARTRIS yalnız kendi adresi geldiğinde set olur | Gerçekte her START olabilir |
| I-8 | ACKOEN=1 iken slave, SDR okunduğu andaki ACKOVAL'a göre ACK (0) ya da NACK (1) verir | Zamanlama yaklaşık |
| I-9 | MBMON: master hattı tutarken SCL = 0, aksi halde 1; SDA hep 1 | İşlem seviyesinde gerçek seviye yok |
| I-10 | STOP gelince bekleyen TREQ temizlenir; SDR'a erken yazılan bayt bir sonraki TREQ'te kullanılmaz (TREQ beklenir) | |
| I-11 | `scl_ok`/`sda_ok` false ise master'ın START'ı hatta çıkmaz, adres NACK görülür (`pins_not_routed`); slave de cevap vermez | Gerçek kartta hat boşta kalır, sonuç aynı: ADRACK |
| I-12 | LPBK=1 iken master yalnız kendi slave'iyle konuşur, dış hat kullanılmaz; dışarıdan gelen START'a slave cevap vermez | |
| I-13 | Adres NACK'ında DATACK da set olur (MCS = 0x2E) | **Kartta doğrulandı (2026-12-25)**, yazma yönünde (START+RUN+STOP, iç geri döngü). Okuma yönü aynı sayıldı |

## Modellenmeyenler

Pin seviyesinde SCL/SDA (dt::common::Net ile açık kaynak dalga biçimi), 10 bit adres, genel çağrı, glitch filtresi (MCR2.GFPW yalnız saklanır), TM4C129'a özgü FIFO, burst ve hızlı komut.
