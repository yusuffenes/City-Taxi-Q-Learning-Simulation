<div align="center">
  <img src="https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white" alt="ROS 2 Jazzy"/>
  <img src="https://img.shields.io/badge/Python-3.10+-3776AB?logo=python&logoColor=white" alt="Python 3"/>
  <img src="https://img.shields.io/badge/RL-Q--Learning-FF6F00" alt="Q-Learning"/>
  <img src="https://img.shields.io/badge/License-MIT-green.svg" alt="License"/>
</div>

# 🚕 ROS 2 Otonom Taksi Q-Learning Simülasyonu

<!-- Local example video: place `ornek_video.mp4` at the repository root next to this README -->
<div align="center">
<video controls width="840" src="./ornek_video.mp4">
  Your browser does not support the video tag.
</video>
</div>

<!-- Direct play link for GitHub: clicking this opens the video file viewer/player -->
[Play demo video (opens video file)](./ornek_video.mp4)

</div>


Bu proje, **Pekiştirmeli Öğrenme (Reinforcement Learning - RL)** yöntemlerinden **Q-Learning** algoritmasını kullanarak karmaşık bir şehir ortamında otonom taksi navigasyonu problemini çözen bir ROS 2 paketidir. Taksi, yolcuları doğru konumlardan alıp hedeflerine bırakmayı, trafik kurallarına uymayı (kırmızı ışık) ve dinamik yol kapanmalarından kaçınmayı tamamen kendi kendine deneyimleyerek (deneme-yanılma yoluyla) öğrenir.

Öğrenme süreci **RViz2** üzerinden gerçek zamanlı olarak, 3D şehir modeli, ağaçlar, binalar, trafik işaretleri ve canlı bir HUD (Heads-Up Display) ile görselleştirilmektedir. 

> **Not:** Robotik veya Yapay Zeka dersleri için dönem projesi / ödevi formatına uygun olarak tasarlanmıştır.

---

## 📖 Özellikler ve Dinamikler

- 🏙️ **Görsel Şehir Ortamı:** RViz'de farklı yükseklik ve renklerdeki binalar, ağaçlar ve şerit çizgileriyle 3 boyutlu prosedürel şehir kurgusu.
- 🚦 **Trafik ve Kurallar:** Belirli periyotlarda yanan kırmızı/yeşil ışıklar ve dinamik (zamanla değişen) yol kapanmaları (Dynamic Closure).
- 🧠 **Q-Learning Algoritması:** 
  - Durum uzayını patlatmamak için **hedef odaklı sadeleştirilmiş state uzayı**.
  - **Action-Masking:** Yalnızca o anki durumda yasal (mümkün) olan aksiyonların seçilmesine izin verilir.
  - **Reward Shaping (Ödül Şekillendirme):** Ajanın (taksi) hedefine olan Manhattan mesafesi baz alınarak hedefe yaklaştıkça küçük ödüller, uzaklaştıkça cezalar verilir, bu da öğrenmeyi inanılmaz hızlandırır.
- 💾 **Kalıcı Öğrenme:** Eğitilmiş Q-Table JSON formatında (`~/.city_taxi_q_table.json`) saklanır. Eğitimi durdurup başlatsanız dahi taksi kaldığı yerden akıllanmaya devam eder.
- 📊 **Gerçek Zamanlı HUD:** Toplam sürüş, başarı/hata oranı, epsilon (keşif) değeri ve anlık ödül puanları doğrudan RViz içindeki holografik bilgi ekranından takip edilebilir.

---

## 🧠 Pekiştirmeli Öğrenme (RL) Modeli

Bu problem standart bir Markov Karar Süreci (MDP) olarak modellenmiştir.

### 📍 Durum Uzayı (State Space)
Ajanın çevreyi algıladığı parametreler:
`[ mevcut_x, mevcut_y, görev_aşaması (TO_PICKUP / TO_DROPOFF), hedef_x, hedef_y ]`

### 🎮 Aksiyon Uzayı (Action Space)
Taksi her adımda 6 farklı aksiyondan birini seçebilir:
1. `KUZEY (N)`
2. `GÜNEY (S)`
3. `DOĞU (E)`
4. `BATI (W)`
5. `YOLCU AL (PICKUP)`
6. `YOLCU İNDİR (DROPOFF)`

### 🏆 Ödül Fonksiyonu (Reward Function)
Öğrenmenin kalbi olan ödül ve ceza (maliyet) mekanizması şu şekildedir:
* **Adım Maliyeti:** `-0.5` (Taksiyi en kısa yolu bulmaya teşvik eder)
* **Hedefe Yaklaşma Bonusu:** `+1.2 * (Eski_Mesafe - Yeni_Mesafe)` (Manhattan)
* **Başarılı Yolcu Alma:** `+35`
* **Başarılı Yolcu İndirme (Görev Tamamlama):** `+90`
* **Kırmızı Işık İhlali:** `-8`
* **Hatalı Yerde Alma/İndirme Denemesi:** `-15`

---

## 🚀 Kurulum ve Çalıştırma (Build & Run)

Bu paket standart bir ROS 2 `colcon` çalışma alanında derlenmeye uygundur. Sisteminizde **ROS 2 (Jazzy veya Humble)** kurulu olduğunu varsayıyoruz.

### 1. Çalışma Alanını Hazırlama ve Derleme
```bash
# ROS 2 ortamını kaynak edinin (Jazzy kullanıyorsanız)
source /opt/ros/jazzy/setup.bash

# Proje dizinine gidin (Kendi çalışma alanınıza göre güncelleyin)
cd ~/Documents/robotik-ders/

# Sadece city_taxi_sim paketini derleyin
colcon build --packages-select city_taxi_sim

# Derlenen paketi kaynak edinin
source install/setup.bash
```

### 2. Simülasyonu Başlatma
Tek bir Launch dosyası ile çevre birimleri, taksi öğrenme düğümü ve RViz başlatılır:
```bash
ros2 launch city_taxi_sim city_taxi_sim.launch.py
```

### 3. Q-Table'ı Sıfırlama (Zorunlu Değil)
Eğer taksinin öğrendiklerini unutup en baştan (tamamen rastgele keşif yaparak) eğitimine başlamasını isterseniz, arka planda tutulan JSON dosyasını silebilirsiniz:
```bash
rm -f ~/.city_taxi_q_table.json
```

---

## 📁 Proje Yapısı

```text
city_taxi_sim/
├── city_taxi_sim/
│   ├── __init__.py
│   ├── city_world_node.py  # Çevre, binalar, ağaçlar, yollar ve trafik işaretlerini (RViz Marker) yayınlar.
│   └── taxi_node.py        # Q-Learning mantığının çalıştığı, state/action/reward hesaplamalarının yapıldığı ana otonom ajan.
├── launch/
│   └── city_taxi_sim.launch.py # Düğümleri ve RViz'i başlatan launch dosyası.
├── rviz/
│   └── city_taxi_sim.rviz  # Önceden yapılandırılmış kamera ve görselleştirme ayarları.
├── package.xml             # ROS 2 paket bağımlılıkları.
├── setup.py                # Python kurulum scripti.
└── README.md               # Bu dosya.
```

---

## 👨‍💻 Geliştirme Notları & Ders Çıktıları
- **Action Masking'in Gücü:** İlk denemelerde taksinin sürekli binaların içine girmeye veya harita dışına çıkmaya çalışarak çok vakit kaybettiği gözlemlendi. Geçersiz hamleleri maskelemek öğrenme süresini **%80** kısalttı.
- **Reward Shaping:** Sadece hedefe ulaştığında ödül (Sparse Reward) vermek yerine, hedefe doğru attığı her adımda küçük bir ödül (Dense Reward) vermek Q-Table'ın çok daha stabil güncellenmesini sağladı.
- **Epsilon Decay:** Başlangıçta rastgele keşif yapan taksi (Epsilon=0.35), bölüm başardıkça veya başarısız oldukça epsilon değerini düşürür (`0.995` decay) ve öğrendiği best-policy'yi kullanmaya başlar.

---
**Robotik ve Yapay Zeka Dersi Projesi** 
