# EMIF16 köprüsü (`emif_bridge`, 16 bit)

CPU'nun EMIF asenkron chip-select penceresine yaptığı okuma/yazmaları FPGA konteynerinin adres
haritasına çeviren köprü. Hedef: TI C2000 F2837xD/F2837xS, EMIF1 CS2-CS4 veya EMIF2 CS2,
16 bit asenkron mod. Mimari belge bölüm 5 ("CPU–FPGA köprüleri").

## Dosyalar
| Dosya | İçerik |
|---|---|
| `include/dt/fpga/bridges/emif16/emif_async.hpp` | EMIF asenkron gerçekleri: ASYNC_CSx_CR/WCCR çözümü, çevrim süreleri, CS pencereleri (CPU tarafı EMIF modeli de kullanabilir) |
| `include/.../emif16_core.hpp`, `src/emif16_core.cpp` | SystemC'siz çekirdek: adres/veri eşleme, 32 bit bölme, byte enable, zamanlama, hata politikası, `config_from_params` |
| `include/.../emif16_bridge_sc.hpp`, `src/emif16_bridge_sc.cpp` | SystemC/TLM sarmalayıcı `Emif16Bridge` |
| `include/.../emif_cycle_tlm.hpp` | `EmifCycleExtension`: kendi EMIF denetleyicisi olan CPU modelinin (F28388D) erişimle taşıdığı canlı register değerleri, EMxCLK ve FPGA'nın istediği bekleme |
| `include/.../emif_master_stim.hpp` | `EmifMasterStim`: F28379D modeli yokken EMIF ana uyaranı |
| `manifest.yaml` | Parametreler, portlar, olaylar (şemaya göre doğrulandı) |
| `EMIF_NOTLARI.md` | Kaynaklar ve E-1..E-12 varsayımları |
| `tests/` | 16 çekirdek testi + uçtan uca SystemC senaryosu |

## Derleme ve test
```sh
sudo apt install libsystemc-dev          # SystemC 2.3.4
cmake -S library/fpga -B build && cmake --build build -j && ctest --test-dir build
```
Yalnız çekirdek SystemC olmadan da derlenir (`dt_fpga_emif16_core`).

## Nasıl çalışır
1. CPU erişimi CS penceresinin ofsetidir (bayt; `cpu_addressing: word16` ile kelime).
2. Dış kelime adresi = ofset / 2, `ext_addr_bits` kadar bitle sınırlanır (fazlası yansır).
3. FPGA adresi = `fpga_base + (kelime << addr_shift)`; varsayılan `addr_shift: 1` bayt adreslidir.
4. 16 bit erişim bir çevrim, 32 bit erişim iki çevrimdir (`split_order`, `word_swap`). Bayt
   yazması byte enable taşır; blok desteklemiyorsa köprü oku-değiştir-yaz yapar.
5. Süre = Σ (setup+1 + strobe+1 + hold+1) + yön değişiminde (TA+1) + EMxWAIT çevrimleri,
   EMxCLK ile zamana çevrilip TLM gecikmesine eklenir. FPGA bloğunun gecikmesi EW = 1 ise
   bekleme çevrimine çevrilir, MAX_EXT_WAIT aşılırsa zaman aşımı (`at_pulse`, okuma `float_value`);
   EW = 0 ise `emif_timing_violation` uyarısı.
6. Asenkron EMIF'te hata sinyali yoktur: FPGA'da cevap yoksa okuma 0xFFFF, CPU hata görmez
   (`on_fpga_error: propagate` ile hata ayıklamada CPU'ya GENERIC_ERROR).

## Kart dosyasında
```yaml
connections:
  - { from: mcu.emif1, to: fpga.bridge, via: emif_bridge, params: { base: 0x100000, width: 16 } }
  - { from: "fpga.irq[0]", to: "mcu.gpio[60]" }   # kesme: DSP bacağına, XINT'i yazılım seçer
```
Bu biçimi kart simülatörü (`library/sim`) uygular: bağlantı başına bir `Emif16Bridge` kurar ve
`mcu.emif1`'i bir `BusRouter` ile CS penceresine eşler. Aynı EMIF'e farklı CS'lerle birden çok köprü
takılabilir. Çalışan örnek: `boards/f28388d_kart.yaml` (F28388D -> Cyclone V, K-18..K-21).

`base` CS penceresinin C28x kelime adresidir (0x100000 = EMIF1 CS2). Yükleyici board
parametrelerini `dt::fpga::emif16::config_from_params()` ile çevirir; yanlış değerler açık
hata mesajı verir (ör. "base 0x123456 is not a chip-select window start of EMIF1 ...").

## CPU tarafı bağlantısı (F28379D modeli için sözleşme)
- CPU modeli C28x kelime adreslerini TLM'de **bayt adresine** çevirir (kelime x 2) ve kendi
  `BusRouter`'ında köprüyü `map(bridge.cpu_window_base(), bridge.cpu_window_size(), bridge.cpu, ...)`
  ile CS penceresine eşler. Başka bir adres birimi seçilirse `cpu_addressing: word16`.
- 16 bit erişim 2 bayt, 32 bit erişim çift kelime adresinde 4 bayttır.
- CPU tarafındaki EMIF denetleyici modeli (EMIF1 register'ları 0x47000) firmware'in yazdığı
  ASYNC_CSx_CR ve ASYNC_WCCR değerlerini `cs_cr` / `wccr` sinyallerine sürer; EMxCLK'i
  `emif_clk`'e verir; `at_pulse`'u INT_RAW.AT'ye kilitler ve kesmeyi kendisi üretir.
- Denetleyicisi olan modelde (F28388D) `cs_cr`/`wccr`/`emif_clk`/`at_pulse` sinyalleri yerine
  `EmifCycleExtension` kullanılır: köprü canlı değerlerle çalışır, bekleme çevrimlerini uzantıya
  yazar, TLM gecikmesine bir şey eklemez; süreyi ve INT_RAW.AT'yi denetleyici hesaplar.
- Bağlanana kadar `EmifMasterStim` bu rolü oynar (`tests/test_emif16_sc.cpp`).

## Olaylar
`emif_access` (Trace), `emif_timeout`, `emif_timing_violation`, `emif_fpga_error`,
`emif_config_mismatch` (Warn). `emif_fpga_error`, `emif_timing_violation` ve `emif_config_mismatch`
seri başına bir kez verilir: başarılı erişimden (son ikisi için ASYNC_CSx_CR değişince) sonra yeniden.

## Açık konular
- F2837xD TRM EMIF bölümü okunamadı: bit konumları, reset değerleri, CS pencereleri,
  zaman aşımı formülü ve 16 bit adres pinleri varsayım (EMIF_NOTLARI.md).
- 32 bit veri yolu (EMIF1 ASIZE = 2) ve SDRAM (CS0) bu köprüde yok.
- Ortak katman için öneriler: `library/common/PROPOSALS_emif.md` (P-3 uygulandı).
