# C2000 ortak katmanı doğrulama notları

## Kaynaklar
- **C2000Ware** (`github.com/TexasInstruments/c2000ware-core-sdk`): `hw_pie.h`, `hw_cputimer.h`,
  `hw_sci.h`, `hw_sysctl.h` (watchdog), `hw_gpio.h`, `hw_ints.h`. F2837xD ve F2838x için bu
  birimlerin adresleri, register düzeni ve kesme numaraları aynı (f2838x `hw_memmap.h`, `hw_ints.h`).
- TRM'ler (SPRUHM8, SPRUII0) okunamadı; aşağıdakiler bunlarla kontrol edilmeli.

## Varsayımlar
Numaralar F28379D notlarıyla aynı kalır (manifestlerdeki `source` etiketleri değişmesin diye).

| No | Konu | Model | Kontrol |
|---|---|---|---|
| A-B1 | Boot ROM'dan çıkış | OBJMODE=1, AMODE=0; diğer registerlar reset değerinde (SP=0x400, VMAP=1, INTM=1) | TRM boot ROM bölümü |
| A-B3 | PIE kapalıyken kesme | Boot ROM varsayılan ISR'si (`DeviceInfo::default_isr`); `unhandled_interrupt` olayı | |
| A-H1 | hex2000 otomatik algılama | Adres aralığı 0x100000..0x180000 ise bayt adresli; 0x080000'daki ilk kelime LB ise sıra doğru (F2837xD ve F2838x CPU1 flash'ı aynı yerde) | Gerçek hex2000 çıktısıyla |
| A-S1 | SCI BRR=0 | Baud = LSPCLK/16 | TRM |
| A-T1 | CPU timer reset | TCR=0: sayıyor, kesme kapalı, PRD=TIM=0xFFFFFFFF | TRM |
| A-W1 | WDOVERRIDE | 1 yazınca temizlenir | TRM |

Çipe özgü varsayımlar (saat, boot pinleri, MEMCFG, flash hazır bitleri) çip klasöründeki
`DOGRULAMA_NOTLARI.md` dosyasındadır.

## Taşıma doğrulaması (M0, 2026-12-20)
Kod F28379D modelinden davranışı değiştirmeden taşındı. Taşımadan önceki ve sonraki derlemeler
karşılaştırıldı: `test_f28379d` (71 kontrol) ve `test_f28379d_sc` çıktıları satır satır aynı;
`f28379d_run` ile aynı firmware'in olay kaydı (2 s, SCI girişiyle), komut izi (`--trace`),
`--boot debugger` çalıştırması ve `.dt_state` kalıcı flash dosyaları bayt bayt aynı.
