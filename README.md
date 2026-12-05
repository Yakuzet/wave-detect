# Wave Detect

ESP32-H2 kartı ile 2.4 GHz bandını (2405–2480 MHz, 16 kanal) sürekli ölçen ve kopmaların sebebini bulmaya yarayan kayıt cihazı.

## Dosyalar

- `firmware/WaveScanH2/WaveScanH2.ino`: kartın kodu (v2.2)
- `firmware/WaveScanH2/partitions.csv`: özel bölüm tablosu (kayıt için ~2,6 MB)
- `WaveDetect.apk`: Android uygulaması

## Kartın yaptıkları

- Her 2 saniyenin özetini hafızasına yazar. Hafıza yaklaşık 28,7 saat geriye tutar, dolunca en eskisinin üstüne yazar.
- Garip bir an olduğunda (ani güçlü sinyal, mikrodalga, bütün bandın bastırılması) ya da kopma bildirildiğinde, o anın 0,1 saniyelik ayrıntısını ayrıca kaydeder.
- Tuşa bir kez basmak "kopma oldu" işareti koyar.
- Telefonla Bluetooth (adı `WaveScan`), bilgisayarla USB üzerinden konuşur.

## Kartı yükleme

Arduino IDE veya arduino-cli ile:

- Kart tipi: `esp32:esp32:esp32h2`, `USB CDC On Boot` = Enabled
- `partitions.csv` dosyası, `.ino` ile aynı klasörde olmalı.

## Uygulamayı kurma

1. `WaveDetect.apk` dosyasını telefona kopyala ve aç.
2. Bilinmeyen kaynaklardan yüklemeye izin ver.
3. Bluetooth ve bildirim izinlerini ver.
4. Pil optimizasyonundan çıkarılmasına izin ver. Bu, otomatik raporların gecikmemesi için gerekli.
