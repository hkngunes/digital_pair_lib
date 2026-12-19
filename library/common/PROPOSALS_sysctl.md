# Ortak katman önerileri (tm4c123_sysctl iş parçacığından)

Bu öneriler eklemelidir; mevcut davranış değişmez. Sysctl şu an yerel çözümle çalışıyor.

## P-1 RegTarget kancalarına erişim zamanı

**Sorun:** LT'de bir initiator yerel zamanla (`sc_time_stamp() + delay`) ilerler. Zamana bağlı
register'lar (PLLSTAT kilidi, PRx hazır biti, sayaçlar) okumanın yerel zamanını bilmelidir, yoksa
bir quantum içindeki yoklama döngüsü hiç bitmez. `RegHooks::read/write` zaman almıyor.

**Öneri:** `RegTarget`'a `sc_core::sc_time access_time() const` ekleyin; `b_transport` kancaları
çağırmadan önce `sc_time_stamp() + delay` değerini saklasın.

**Şimdiki çözüm:** `Sysctl` kendi hedef soketini sunuyor, zamanı kaydediyor ve işlemi iç bir
initiator soketiyle `RegTarget`'a iletiyor (`src/sysctl_sc.cpp`).

## P-2 transport_dbg yazmasının kancaya gitmesi

**Sorun:** `RegTarget` hata ayıklama yazmasını yalnız kendi `value` alanına yapıyor; değer
modeli kancalarda tutan bileşenlerde (sysctl gibi) yazma kayboluyor.

**Öneri:** `RegHooks`'a isteğe bağlı `std::function<void(uint32_t)> poke` ekleyin; varsa debug
yazması onu çağırsın.

**Şimdiki çözüm:** `Sysctl::transport_dbg` kendisi işliyor (okuma `peek`, yazma modele).

## P-3 Saat ve reset portlarının adlandırılması

Sysctl çıkışları: `sysclk_hz`, `pwm_clk_hz`, `piosc_hz`, `mosc_hz`, `lfiosc_hz`, `hib_clk_hz`
(clock, C1), `sys_reset` (reset, C3), `<sınıf>_clk_en[i]` (signal, C2), `<sınıf>_rst[i]` (reset).
Girişler: `sysresetreq` (C4), `ext_reset`, `wdt0_reset`, `wdt1_reset`, `sleeping`, `sleepdeep`.
CPU modelinin uyku çıkışları için `sleeping` / `sleepdeep` adlarının COMMON_INTERFACES.md'ye
eklenmesi önerilir.
