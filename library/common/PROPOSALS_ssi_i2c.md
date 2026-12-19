# SSI/I2C iş parçacığından ortak katmana öneriler

Sahip: TM4C123 SSI ve I2C modelleri (library/soc/tm4c123/ssi, i2c). Bu dosya yalnız öneridir; ortak katmanda hiçbir dosya değiştirilmedi. Yerel kopyalar ad alanı `dt::iface`, `dt::spi`, `dt::i2c` altında; kabul edilirse aynen `library/common/include`'a taşınabilir.

## P-1: `spi_frame` kuralına eklenecekler (`dt/iface/spi_link.hpp`)

`spi_frame.hpp` değişmeden kalır; yeni başlık yalnız ekler.
- **SP1** Veri düzeni `spi_frame` ile aynı (MSB önce, sola dayalı, slave yerinde MISO yazar).
- **SP2** `SpiLinkExtension{mode, format, cs_begin, cs_end, lsb_first, master_id}`. Uzantıyı bilmeyen slave her çağrıyı tam bir CS çerçevesi sayar; `cs_begin && cs_end` iken bu tam doğrudur.
- **SP3** Master, çerçevenin son saat kenarında `delay = 0` ile çağırır; dönen gecikmeyi yok sayar. (Mevcut kural zamanı belirtmiyordu; AS5048A bununla uyumlu çalışıyor, açıyı bir kelime süresi geç örnekliyor.)
- **SP4** Sürülmeyen MISO 1 okunur.
- **SP5** Microwire: 8 komut + 1 dönüş + n yanıt biti. TI SSF: kelime başına bir çağrı.
- **SP6** GPIO çip seçimi kalktığında 0 bitlik, `cs_end = true` çağrı çerçeveyi kapatır; yalnız bunu bildiren slave'lere gönderilir.
- Yığında tutulan uzantılar için `SpiExtensionGuard` (simülasyon sonunda bekleyen thread çözülürken payload yıkıcısının yığın nesnesini silmesini önler). Aynı sorun uzantı kullanan her bileşende var.

## P-2: `spi_cs_demux` bileşeni

GPIO ile seçilen birden çok SPI slave'i için çoklayıcı (manifest `ssi/spi_cs_demux/manifest.yaml`). Kart bağımsız; `library/common` ya da `library/interconnect` altına taşınabilir.

## P-3: İşlem seviyesi I2C hattı (`dt/iface/i2c_link.hpp`, protokol `i2c_link`)

Kural I2C1..I2C7 (başlıkta ayrıntılı): bir çağrı = bir evre (Start, Write, Read, Stop); `I2cExtension` zorunlu; slave saat uzatmak için `wait()` çağırabilir (B6'nın bu hat için istisnası), `stretch_limit_s` aşılırsa `timed_out`; Read'de master ACK'ını önceden bildirir. `dt::i2c::I2cBus` çok master/çok slave hattı, `dt::i2c::I2cMemSlave` genel register dosyası slave'i. Manifest şemasında `protocol` serbest metin olduğu için şema değişikliği gerekmiyor.

## P-4: Şema ve mimari belge

- `manifest.schema.json` port tanımına `oe` ilişkisi için alan yok; şimdilik doc metninde yazıldı (`clk_oe` vb.). İstenirse `pair_of` gibi bir alan eklenebilir.
- Mimari belgedeki "seri protokol seviyesi" açık sorusu için UART'taki öneriyle aynı yaklaşım: varsayılan çerçeve/işlem seviyesi, pin mux denetimi gereken testlerde pin seviyesi.

## P-5: GPIO modeline öneri (GPIO sahibine)

I2C'nin pin ayarını denetleyebilmesi için GPIO portunun pin başına "bu pin alt fonksiyon k'ya yönlendirildi" (AFSEL && PCTL == k) ve "açık kaynak" (ODR) bilgisini sinyal olarak vermesi. Şimdilik I2C modeli `scl_ok`/`sda_ok` girişleriyle bunu bekliyor; bağlı değilse doğru sayıyor.
