# Altı eklemli joystick kullanımı

Windows masaüstündeki **ROS 2 Robot Arm - 3 Terminals** kısayolunu açın.
Kısayolu yeniden oluşturmak için WSL içinde çalışma dizininden
`python3 scripts/create_windows_launcher.py --three-terminals` çalıştırın.
Bu görünüm Windows Terminal kullanır. İsterseniz WSL terminalinden
`bash scripts/armctl.sh console --windows-com COM3` ile de açabilirsiniz.
Mevcut **ROS 2 Robot Arm** kısayolu tek eklemli başlangıç ve tek terminal
akışını korur. İki kısayoldan yalnızca birini aynı anda açın.

- **1 · STM32 COM3** canlı X/Y, deadman durumu, bağlantı durumu ve son seri
  günlüklerini gösterir. Geçerli fiziksel veri yokken eksenler boş gösterilir.
- **2 · ROS 2 ve Gazebo** kontrolcüleri, güvenlik durumunu, altı gerçek
  eklem açısını derece cinsinden ve son simülasyon günlüklerini gösterir.
- **3 · RViz2 ve Operatör** seçili eklemleri, açıları, girişleri, bağlantıyı
  ve tuşları gösterir. Gazebo arka planda çalışır. RViz2'nin render hedefi
  15 FPS'dir.

İlk iki terminal aynı oturumun telemetrisini okur. Üçüncü terminal tek seri
aktarımını, simülasyonu ve RViz2'yi yönetir. Telemetri saniyede en çok dört
kez yenilenir.

| Tuş | X ekseni | Y ekseni |
| --- | --- | --- |
| 1 | `joint_1` | `joint_2` |
| 2 | `joint_3` | `joint_4` |
| 3 | `joint_5` | `joint_6` |

Üçüncü terminalde **1**, **2** veya **3** tuşuna basın. İsterseniz **G** ile
üç mod düğmesini içeren Tk penceresini açın. Mod değiştiğinde önceki sınırlı
hareketin süresinin dolması beklenir. Deadman düğmesini bırakıp joysticki
ortaya getirin. Joystick ortadayken deadman düğmesine yeniden basın ve
hareket için X ve Y eksenlerini kullanın. Bir önceki basış, joystick
eğikken bırakma veya joystick eğikken ilk basış yeni modu etkinleştirmez.

Bağlantı kesilirse joystick komutları durur. Seri bağlantının geri gelmesi
hareketi geri getirmez. Deadman düğmesini bırakıp joysticki ortalayın ve
üçüncü terminalde **R** ile açık yeniden kurma isteği gönderin. Taze bırakma
doğrulandıktan sonra joystick ortadayken yeniden basın. **D** tanılama
komutlarını ve günlükleri, **Q** veya **Ctrl+C** temiz kapanışı sağlar.
STM32 yeniden başlamış ve sıra numarasını sıfırlamışsa oturumu yeniden
başlatın.

Ağ bağlantısı olmadan yerel COM3, Gazebo ve RViz2 kullanılabilir. Cihaz
olmadan headless kullanım için `bash scripts/armctl.sh start --headless --modes`
komutunu kullanabilirsiniz. Bu durumda ROS `/joy` kaynağı
kullanılır ve mod `ros2 param set /sim_joystick mode 2` gibi standart
parametre komutuyla değiştirilir. Mod tuşları ve düğmeler yalnızca
üç terminalli konsolda bulunur. Önceki fiziksel kabul komutu
`bash scripts/armctl.sh accept --windows-com COM3` tek eklemli prosedürü korur.

## Doğrulama

Paired STM32 regresyonu her çiftin iki eksenini tek `JointTrajectory` içinde
gönderir ve altı eklemin her biri için her iki yöndeki Gazebo geri bildirimini
ölçer. Mod geçişindeki deadman kilidini, pozitif yazılım sınırından geri
dönüşü, PTY bağlantısının kaybını ve açık yeniden kurma sırasını da sınar.
