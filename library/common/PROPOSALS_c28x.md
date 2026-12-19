# C28x / F28379D için ortak katman önerileri

Ortak katman (`library/common`) değiştirilmedi. Aşağıdakiler F28379D iş parçacığının önerileridir;
şimdilik her biri kendi klasöründe yerel olarak çözüldü.

## P1. Kelime adresli CPU'lar için TLM adres kuralı
C28x 16 bit kelime adreslidir. Öneri (EMIF16 köprüsüyle aynı): **TLM bayt adresi = kelime adresi x 2**,
veri little-endian, 16 bitlik erişim 2 bayt, 32 bitlik erişim 4 bayt (alt kelime alt adreste).
`COMMON_INTERFACES.md` bus kurallarına bir madde olarak eklensin.
Bugün: `dt::cpu::c28x::C28x` ve `F28379D::emif1/emif2` bu kurala uyuyor.

## P2. Erişim türü için BusAttr alanı
C28x'te vektör okuması (PIE yönlendirmesi) ve EALLOW korumalı yazma ayırt edilmeli. Öneri:
`BusAttr`'a `uint8_t access_kind` (0 veri, 1 komut, 2 vektör) ve `bool protected_ok` (EALLOW benzeri
koruma açık) alanları. Bugün: yerel `dt::cpu::c28x::C28xAccess` uzantısı (`c28x_sc.hpp`).

## P3. Seri çerçeve protokolünü ortak katmana taşımak
`dt::serial::SerialFrame` / `SerialFrameExtension` (TM4C UART iş parçacığı, `PROPOSALS_uart.md`)
F28379D SCI için de kullanılıyor. `library/common/include/dt/iface/serial_frame.hpp` olarak
taşınmasını destekliyoruz. Bugün: `soc/f28379d/CMakeLists.txt` TM4C UART başlık klasörünü ekliyor.

## P4. EMIF kancası
F28379D, EMIF1 (CS0, CS2-CS4) ve EMIF2 (CS0, CS2) pencerelerindeki her CPU erişimini `emif1/emif2`
TLM soketlerine (SystemC'siz modelde `Device::emif1/emif2` fonksiyonlarına) verir. EMIF16 köprüsü
bunlara doğrudan bağlanabilir; köprünün `base` parametresi CS penceresinin kelime adresidir.
