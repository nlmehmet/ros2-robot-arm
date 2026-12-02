# İki eksenli joystick ve isteğe bağlı eklem modları

Windows masaüstündeki **ROS 2 Robot Arm - 3 Terminals** kısayolunu açın.
Kısayolu oluşturmak veya önceki sürümünü güncellemek için WSL içinde çalışma dizininden
`python3 scripts/create_windows_launcher.py --three-terminals` çalıştırın.
Bu görünüm Windows Terminal kullanır. İsterseniz WSL terminalinden
`bash scripts/armctl.sh console --windows-com COM3 --modes` ile de açabilirsiniz.
Mevcut **ROS 2 Robot Arm** kısayolu tek terminal akışını korur.
İki kısayol da X ekseni `joint_1` taban dönüşüne, Y ekseni `joint_2`
omuz hareketine bağlı olarak açılır. Üç terminalli kısayol Mod 1 ile başlar
ve üçüncü terminalden eklem çifti değiştirilebilir. Eksenleri ayrı ayrı
veya birlikte kullanabilirsiniz. İki kısayoldan yalnızca birini aynı anda açın.

- **1 · STM32 COM3** canlı X/Y, deadman durumu, bağlantı durumu ve son seri
  günlüklerini gösterir. Geçerli fiziksel veri yokken eksenler boş gösterilir.
- **2 · ROS 2 ve Gazebo** kontrolcüleri, güvenlik durumunu, altı gerçek
  eklem açısını derece cinsinden ve son simülasyon günlüklerini gösterir.
- **3 · RViz2 ve Operatör** seçili eklemleri, açıları, girişleri, bağlantıyı
  ve tuşları gösterir. Gazebo arka planda çalışır. RViz2'nin render hedefi
  15 FPS'dir. Varsayılan oturumda ayrı kontrol paneli açılmaz.

İlk iki terminal aynı oturumun telemetrisini okur. Üçüncü terminal tek seri
aktarımını, simülasyonu ve RViz2'yi yönetir. Telemetri saniyede en çok dört
kez yenilenir.

## Temel iki eksenli kullanım

Joysticki ortalayın ve deadman’i bırakın. Joystick ortadayken deadman’e
basın, sonra yalnızca X veya Y eksenini hareket ettirin. Çubuğu çapraza
iterseniz iki hedef aynı yörüngede gönderilir. Deadman bırakıldığında yeni
hareket komutu gönderilmez. Önceden gönderilmiş son sınırlı yörünge
tamamlanabilir.

## İsteğe bağlı eklem seçimleri

Üç terminalli kısayolda doğrudan aşağıdaki çiftleri seçebilirsiniz.

| Tuş | X ekseni | Y ekseni |
| --- | --- | --- |
| 1 | `joint_1` | `joint_2` |
| 2 | `joint_3` | `joint_4` |
| 3 | `joint_5` | `joint_6` |

Çift seçmek için üçüncü terminalde **1**, **2** veya **3** tuşuna basın.
Windows’ta **F6**, **F7** ve **F8** aynı çiftleri sırasıyla seçer. Bu tuşlar
RViz2 odaktayken de çalışır ve eklem modu seçilebilen operatör oturumu
kapanınca serbest kalır. Oturum açıkken başka uygulamalar odaktayken de
bu üç tuş operatör modunu seçer. Dizüstü klavyesinde standart F tuşu
işlevini kullanın. Windows yardımcı işlemi, RViz2 dahil hangi pencere
odakta olursa olsun bu tuşların kayıtlı bildirimlerini işler. Windows bir
tuşu başka bir uygulama için ayırmışsa üç Windows kısayolu devre dışı
kalır. Terminaldeki **1**, **2**, **3** çalışır.
Çakışan tuşun ayrıntısı oturumun `hotkeys.log` dosyasına yazılır.
RViz2 odağında bir F tuşuyla mod değişmezse üçüncü terminalde karşılık
gelen sayı tuşunu kullanın.
Önceki panel çalışması korunmuştur ve yalnızca
`console --windows-com COM3 --modes --panel` açıkça istendiğinde açılır.
Paneldeki çift düğmeleri de aynı seçimleri yapar. Tek eklem seçmek için
tablodaki
`joint_1`–`joint_6` düğmelerinden birine tıklayın. Tek seçimde hareketi
X ekseni verir. Paneldeki **Ölçülen** sütunu simülasyon geri bildirimini,
**Kontrolcü hedefi** sütunu o anda izlenen referansı gösterir.
Silindirik uç bağlantısının kendi ekseni etrafındaki dönüşünü görmek zor
olduğunda `joint_6` satırındaki açıyı izleyin.

Seçim değiştiğinde önceki sınırlı hareketin süresinin dolması beklenir.
Deadman düğmesini bırakıp joysticki ortaya getirin. Joystick ortadayken
deadman düğmesine yeniden basın ve ekseni hareket ettirin. Bir önceki
basış, joystick eğikken bırakma veya joystick eğikken ilk basış yeni
seçimi etkinleştirmez.

### Elle adım ve sıfıra dönüş

**−5°** ve **+5°**, seçili tek eklemde sınır içinde bir adım ister.
**Sıfıra dön**, altı eklem için sıfır açılı bir yörünge ister. İki işlem
için de önce joysticki ortalayın, deadman’i bırakıp ortadayken yeniden
basın. Düğmeye tıkladıktan sonra deadman’i basılı ve iki ekseni ortada
tutun. Hareket sırasında joystick komutları bekletilir. Deadman’i
bırakmak, ekseni oynatmak, veri kaybı veya **Durdur** işlemi hareketi
iptal eder. Hareket sonunda yeni joystick komutu için tekrar bırakma
ve basma gerekir. Sıfıra dönüş kullanıcı isteğiyle başlar.

Bağlantı kesilirse joystick komutları durur. Seri bağlantının geri gelmesi
hareketi geri getirmez. Deadman düğmesini bırakıp joysticki ortalayın ve
üçüncü terminalde **R** ile açık yeniden kurma isteği gönderin. Taze bırakma
doğrulandıktan sonra joystick ortadayken yeniden basın. **D** tanılama
komutlarını ve günlükleri, **Q** veya **Ctrl+C** temiz kapanışı sağlar.
STM32 yeniden başlamış ve sıra numarasını sıfırlamışsa oturumu yeniden
başlatın.

Ağ bağlantısı olmadan yerel COM3, Gazebo ve RViz2 kullanılabilir. Cihaz
olmadan headless kullanım için `bash scripts/armctl.sh start --headless --modes`
komutunu kullanabilirsiniz. `--modes` kaldırıldığında X/Y taban ve omuza
sabitlenir. Bu durumda ROS `/joy` kaynağı
kullanılır ve çift seçili durumda mod `ros2 param set /sim_joystick mode 2`
gibi standart parametre komutuyla değiştirilir. Panel ve mod tuşları
üç terminalli konsolda bulunur. Önceki fiziksel kabul komutu
`bash scripts/armctl.sh accept --windows-com COM3` tek eklemli prosedürü korur.

## Doğrulama

### Varsayılan iki eksenli fiziksel kabul

2 Aralık 2026’da üç terminalli Windows kısayolunun önceki sürümüyle sabit eklem çifti
başlatıldı. Fiziksel STM32 joystick verisi Windows COM3 aktarımından
alındı. ROS joystick mesajları, kontrolcüye yayımlanan yörüngeler ve
Gazebo eklem konumu geri bildirimi karşılaştırıldı.

| Hareket | Ölçülen joystick X / Y | Yeni yörünge hedefi | Ölçülen açı değişimi |
| --- | --- | --- | --- |
| Sağ | +0,999 / 0 | `joint_1` | `joint_1` +3,00° |
| Sol | −0,997 / 0 | `joint_1` | `joint_1` −3,05° |
| Yukarı | 0 / −0,998 | `joint_2` | `joint_2` −3,04° |
| Aşağı | 0 / +1,000 | `joint_2` | `joint_2` +3,05° |
| Çapraz | +1,000 / −0,997 | Aynı yörüngede `joint_1` ve `joint_2` | `joint_1` +3,02°, `joint_2` −3,56° |

Açılar, her adımın başlangıcı ile kabul ölçümü arasındaki farktır.
Aşağı adımında tabana yeni hedef gönderilmedi ve taban geri bildirimi
0,41° değişti. Deadman bırakılıp joystick ortalandıktan sonra 0,8 saniye
arayla alınan iki örnekte komut sayısı ve iki eklemin açısı sabit kaldı.
Oturum temiz kapandı.

Yerel ölçüm kayıtları `log/joint-operator/base-shoulder-physical.log` ve
`log/joint-operator/base-shoulder-release.log` dosyalarındadır. Ayrı bir
çevrimdışı denemede başsız Gazebo yalnızca döngü arayüzüyle başlatıldı,
kontrolcüler etkinleşti ve oturum temiz kapandı. Beş ROS paketi derlendi,
19 yapısal test ve `robot_arm_bringup` paketinin 5 `colcon` testi geçti.
Fiziksel kabul ilk iki eklemi kapsar. Altı eklemin panel üzerinden tam
fiziksel kabulü ve uzun süreli COM3 kararlılığı açık kalır. Bağlantı kaybı
ve açık yeniden kurma otomatik PTY regresyonunda sınandı.

### Eklem çifti regresyonu ve panel testi

Paired STM32 regresyonu her çiftin iki eksenini tek `JointTrajectory` içinde
gönderir ve altı eklemin her biri için her iki yöndeki Gazebo geri bildirimini
ölçer. Mod geçişindeki deadman kilidini, pozitif yazılım sınırından geri
dönüşü, PTY bağlantısının kaybını ve açık yeniden kurma sırasını da sınar.

Paneldeki **Fiziksel testi başlat** komutunu eklemler sınırlardan uzaktayken
kullanın. Panel altı tek eklemi sırayla sınar. Her adımda canlı joystick
verisi, yayımlanan yörünge ve
ölçülen hareket eşleştirilir. Sonuçlar oturum dizinindeki
`panel-acceptance.jsonl` dosyasındadır.

## Sunum akışı

1. STM32’yi Windows COM bağlantısıyla takın. Çubuk ortada ve deadman
   bırakılmışken üç terminalli kısayolu açın.
2. Birinci terminalde X/Y, bağlantı ve deadman’i, ikinci terminalde altı
   eklem açısını gösterin. RViz2’de **Move Camera** ile modeli döndürün.
3. RViz2 odaktayken F6, F7 ve F8 ile çiftleri seçin. Her geçişte ortada yeni
   deadman basışı yaparak her iki eksenin etkisini gösterin.
4. Son harekette deadman’i bırakın ve komutların durduğunu gösterin. Sunumu
   bitirirken üçüncü terminalde **Q** ile kapatın.
5. Kaynakları göstermek için **ROS 2 Robot Arm - Kaynak Dosyalar** kısayolunu
   kullanın. Aynı kısayolu `python3 scripts/create_windows_launcher.py
   --source-files` komutuyla oluşturabilirsiniz.

Kurulu ortam çevrimdışı kullanılabilir. COM3 kesintisi olursa güvenlik
kilidini koruyun ve yukarıdaki açık yeniden kurma adımlarını izleyin.
