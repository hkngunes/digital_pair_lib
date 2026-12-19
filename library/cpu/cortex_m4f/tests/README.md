# Testler
- `test_core.cpp`: golden programlar (`golden/*.elf` + QEMU çıktısı `*.qemu.txt`) ve doğrudan API testleri.
- `test_sc.cpp`: SystemC/TLM bileşeni (BusRouter + TLM RAM, IRQ zamanı, saat değişimi).
- `difftest/`: rastgele komut bloğu üreteci; QEMU `mps2-an386` ile `m4f_run` sonuçlarını karşılaştırır.
- `programs/`: senaryo programlarının kaynakları (`make` ile derlenir, `make qemu-exc_test` QEMU'da çalıştırır).
Golden dosyaları yeniden üretmek için: `programs/` içinde `make`, sonra her ELF'i QEMU'da çalıştırıp çıktıyı `golden/<ad>.qemu.txt` olarak kaydedin.
