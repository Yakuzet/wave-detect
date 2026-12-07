# Wave Detect

ESP32-H2 kartı ile 2.4 GHz bandını (2405–2480 MHz, 16 kanal) sürekli ölçen ve kopmaların sebebini bulmaya yarayan kayıt cihazı.

## Dosyalar

- `firmware/WaveScanH2/WaveScanH2.ino`: kartın kodu (v3.0)
- `firmware/WaveScanH2/partitions.csv`: özel bölüm tablosu (kayıt için ~3,3 MB)
- `WaveDetect.apk`: Android uygulaması (v3.0)

## Kartın yaptıkları

- Her 2 saniyenin özetini hafızasına yazar.
- Hafıza boşken yaklaşık **36 saatte** dolar. Dolunca ince kaydın **en eski yarısını siler** ve kaydetmeye devam eder. Bu yüzden ilk doluştan sonra yaklaşık her **18 saatte** bir yarım silme olur. Kartta her zaman en az son ~18 saat, en fazla ~36 saat bulunur.
- Garip bir an olduğunda (ani güçlü sinyal, mikrodalga, bütün bandın bastırılması) ya da kopma bildirildiğinde, o anın 0,1 saniyelik ayrıntısını ayrıca kaydeder. Bunlar yarım silmeden etkilenmez. Son 30 tanesi tutulur; kopma bildirimleri otomatik olaylardan önce korunur.
- Tuşa bir kez basmak "kopma oldu" işareti koyar.
- **Bluetooth yok.** Kart telefona da bilgisayara da sadece USB kabloyla bağlanır.

## Kartı yükleme

Arduino IDE veya arduino-cli ile:

- Kart tipi: `esp32:esp32:esp32h2`, `USB CDC On Boot` = Enabled
- `partitions.csv` dosyası, `.ino` ile aynı klasörde olmalı.
- v2'den geçerken bölüm tablosu değiştiği için karttaki kayıtlar silinir. Önce kayıtları telefona ya da bilgisayara al.

## Uygulamayı kurma ve kullanma

1. `WaveDetect.apk` dosyasını telefona kopyala ve aç. Bilinmeyen kaynaklardan yüklemeye izin ver.
2. Bildirim iznini ver.
3. Kartı USB kabloyla telefona tak. Telefonun girişine uygun bir kablo ya da OTG adaptörü gerekir.
4. Telefon "Wave Detect açılsın mı?" diye sorar. "Her zaman" de.
5. Kayıtlar kendiliğinden aktarılır. Bitince kartı yine şarja tak.
6. **Hatırlatma:** Kayıtlar sekmesinde "Kartı tak" hatırlatmasının süresini seç. Otomatik ayar ~16 saattir. Son aktarmadan bu süre geçerse uygulama bildirim gösterir. Hiç sorun yaşamadıysan kartı takman gerekmez.

## Kopma dönemleri

Kopmayı tam anında bildirmek mümkün değil. Bu yüzden birbirine yakın bildirimler (varsayılan: en fazla 15 dk arayla) tek bir **kopma dönemi** sayılır. Bir dönemde birden çok cihaz ya da aynı cihaz birkaç kez koptuysa dönem **aktif** sayılır; kopma o süre boyunca gerçekten yaşanıyordur. Dönem, ilk bildirimden 5 dk önce başlar ve son bildirimden 2 dk sonra biter. Bu sürenin bütünü, öncesindeki 1 saatle karşılaştırılır: hangi frekans normalden sık sıçradı, hava ne kadar doldu, taban gürültü yükseldi mi.

Kart powerbankte açılınca saati bilmez. Telefona takmak için çekilince de yeniden açılır. Böyle bir açılışın saati, komşu açılışlardan tahmin edilir ve "saat tahmini" diye işaretlenir. Kartın tuşuyla yapılan bildirimler kayıtla her zaman tam hizalıdır.

## Yapay zekâ raporu

Kayıtlar sekmesindeki "Rapor oluştur" düğmesi tek bir Markdown dosyası hazırlar. Telefonda paylaşma menüsü açılır, bilgisayarda dosya iner ve panoya kopyalanır. Dosyayı bir yapay zekâ sohbetine (ör. Claude) gönderip "kopmalarda ne oldu?" diye sorman yeter. Dosya kendini anlatır; içinde şunlar var:

- ölçümün açıklaması, frekans ve Wi-Fi kanal tablosu,
- kopma dönemleri: dönem boyunca hangi frekansın normalden sık sıçradığı, dönemin zaman çizelgesi, normal saatlerle karşılaştırma,
- kartın tuşuyla bildirilen kopmaların 0,1 saniyelik kaydı,
- kartın kendiliğinden yakaladığı garip anlar,
- saatlik özet.
