# UART iş parçacığından ortak katmana öneriler

Sahip: TM4C123 UART modeli (library/soc/tm4c123/uart). Bu dosya yalnız öneridir; ortak katmanda hiçbir şey değiştirilmedi.

## P-1: Çerçeve seviyesi seri hat tipi (`uart_frame`)

Şu an yerel olarak `library/soc/tm4c123/uart/include/dt/serial/serial_frame.hpp` (SystemC'siz) ve `serial_frame_tlm.hpp` (TLM uzantısı) içinde, `dt::serial` ad alanında. Ortak katmana `dt/iface/serial_frame.hpp` olarak taşınması önerilir (ad alanı `dt::iface`; yerel kopya o zaman bir takma ada dönüşür, ODR çakışması olmaz çünkü ad alanları farklı).

Kural (manifest `protocol: uart_frame`, şemada zaten ipucu olarak geçiyor):
- **U1** Bir `b_transport` = hattaki bir karakter (veya bir break). Gönderen, son stop biti bittiği SystemC anında çağırır; `delay` sıfır.
- **U2** Yük `SerialFrameExtension` taşır (zorunlu): `data`, `data_bits` (5..9), `has_parity`, `parity_bit` (hatta gerçekten giden seviye), `stop_bits`, `stop_ok`, `is_break`, `break_s`, `bit_time_s` (gönderenin bit süresi). `data_ptr` 2 bayt little-endian veri (log için), komut `TLM_WRITE`.
- **U3** Noktadan noktaya: bir tarafın TX soketi diğerinin RX soketine. Çok dinleyicili hat için çoğaltıcı bileşen.
- **U4** Gönderen hatta ne koyduğunu anlatır; ne görüleceğine alıcı karar verir (kendi baud ve biçimiyle bit ortasından örnekler, `SerialFrame::level_at` ve `sample_frame`). Böylece baud uyuşmazlığı, yanlış veri uzunluğu, parite/stop hatası ve break gerçek hattaki gibi sonuçlanır.

Yararı: SCI (C2000), USART (STM32), FPGA `ip_uart` ve LIN aynı tipi kullanabilir; test sistemi tek bir seri uç bileşeniyle hepsine bağlanır (bkz. `dt::serial::SerialEndpoint`).

## P-2: Genel seri uç bileşeni

`dt::serial::SerialEndpoint` (test API'si + pty/TCP köprüsü + Net üzerinden sinyal seviyesi) kart bağımsızdır. Ortak katman ya da `library/test/` altına taşınabilir; manifesti şimdilik `icdi_vcp` adıyla UART klasöründe.

## P-3: Mimari belgedeki açık soruya yanıt önerisi

"Seri protokol seviyesi" açık sorusu için: varsayılan çerçeve seviyesi (hızlı, bit doğruluğunda zamanlama), pin mux denetimi gereken testlerde sinyal seviyesi. UART modeli ikisini birden sunuyor; bir kartta biri seçilir.
