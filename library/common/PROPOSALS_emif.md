# EMIF16 köprüsü iş parçacığından öneriler (library/fpga)

`library/common` içinde hiçbir şey değiştirilmedi. Aşağıdakiler sahibi ve F28379D (C28x)
iş parçacığı için öneridir.

## P-1 C28x kelime adresleme kuralı (bus kuralı B9 önerisi)
C28x 16 bit kelime adresler. Öneri: C28x CPU modeli TLM'de **bayt adresi = kelime adresi x 2**
kullanır; 16 bit erişim 2 bayt, 32 bit erişim 4 bayt (çift kelime adresinde), little-endian.
Böylece B2/B3 ve `BusRouter` değişmeden çalışır. EMIF16 köprüsü varsayılan olarak bunu bekler
(`cpu_addressing: byte`); farklı karar verilirse `word16` seçeneği var.

## P-2 32 bit `signal` portu
Köprünün `cs_cr` / `wccr` girişleri `sc_signal<uint32_t>` (S1'e uygun). CPU tarafı EMIF
denetleyicisinin bunları sürmesi önerilir; manifestte `iface: signal, width: 32`. F28388D modeli bunun yerine `EmifCycleExtension` kullanıyor
(`emif_cycle_tlm.hpp`): değerler her erişimle gider, sinyal gerekmez.

## P-3 Kart dosyasında `via` ve blok listesi (UYGULANDI, 2026-12-23)
`board.schema.json`, `validate_board.py` ve `library/sim` artık `via: emif_bridge` + `params` ve bileşen
altında `blocks`/`pins`/`images`/`plls` kabul ediyor. Aşağısı ilk öneri.

Mimari belge örneğindeki `via: emif_bridge` ve bileşen altındaki `blocks:` listesi henüz kart
şemasında yok. Öneri: kart şemasına `connections[].via` (bridge tipi) + `params`, ve
`kind: fpga` bileşenlerine `blocks[]: {id, type, base, irq, params}` eklenmesi.
