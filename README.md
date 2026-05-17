# 🤖 KUKA KR 5 R650 - Profesyonel 6-Eksen Robot Simülatörü

Bu proje, endüstriyel robotik sistemlerin teorik ve pratik analizini modern web teknolojileriyle buluşturan, yüksek hassasiyetli bir **6-Eksen Kinematik ve Fizik Simülasyonu** platformudur. 

**Python (PyBullet)** arka planının güçlü fizik ve kinematik hesaplama yeteneklerini, **Three.js (WebGL)** tabanlı zengin, profesyonel ve etkileşimli bir 3D arayüzle birleştirir. Ayrıca `pywebview` ve `PyInstaller` entegrasyonları sayesinde tek tıkla açılan, taşınabilir (portable) bir masaüstü uygulaması olarak çalışır.

---

## 🌟 Öne Çıkan Özellikler

### 1. 📐 İleri Kinematik (Forward Kinematics - FK)
* **6 Eksen Kontrolü:** Robotun J1'den J6'ya kadar tüm eklemlerini gerçek zamanlı olarak kontrol edebilirsiniz.
* **Hibrit Arayüz:** Hem endüstriyel tarzdaki dairesel potansiyometre (Knob) hem de hassas kaydırıcılar (Slider) ile eklem açılarını radyan ve derece cinsinden ayarlayabilme imkanı.

### 2. 🎯 Ters Kinematik (Inverse Kinematics - IK)
* **Milimetrik Doğruluk:** Endüstri standartlarına uygun olarak **Milimetre (mm)** ve **Derece (°)** birimleriyle X, Y, Z ve Roll, Pitch, Yaw hedef koordinatları girilebilir.
* **Hedefe Git:** Girilen hedeflere, kinematik süreksizlik veya ters bükülme (elbow flip) yaşanmadan akıcı yörünge adımlarıyla ulaşılır.

### 3. 🖱️ 3D Etkileşimli Gizmo (TransformControls)
* Robotun uç işlevcisini (TCP) 3D sahne üzerinde doğrudan farenizle sürükleyerek hareket ettirebilirsiniz.
* Arka planda saniyede 60 kare (FPS) hızında çalışan PyBullet IK çözücü, robotu anında sürüklediğiniz noktaya hizalar.

### 4. 📦 Dinamik Sahne Yönetimi ve Al-Bırak (Pick & Place)
* **Nesne Havuzu:** Sahneye dinamik olarak kutu, silindir, masalar ve özel 3D modeller eklenebilir.
* **Fiziksel Kavrama:** PyBullet kısıtlamaları (`createConstraint`) kullanılarak nesneler gerçekçi bir şekilde tutulur, taşınır ve bırakılır.
* **Otomatik Görev Planlama:** Seçilen nesneler ve hedef platformlar arasında otomatik, çarpışmasız yörüngeler (via-point geçişli) planlanıp icra edilir.

### 5. 🌌 Çalışma Uzayı Bulutu (Reachability Point Cloud)
* Robotun fiziksel olarak erişebileceği tüm noktalar saf kinematik taramayla hesaplanır.
* Sahne üzerinde **içten dışarıya doğru büyüyen muazzam bir 3D nokta bulutu animasyonu** şeklinde görselleştirilir. Jet renk skalası (içte mavi, dışta kırmızı) ile erişim sınırları net bir şekilde izlenebilir.

### 6. 💛💙 Fenerbahçe Kanarya Modu
* **Görsel Şölen:** Zemin derin laciverte (`0x001433`) dönüşür ve 3D uzayda `5.5 mm` kalınlığında, altın sarısı, ışık saçan (emissive) katı bir neon kanarya silüeti oluşturulur.
* **Kusursuz Yörünge Takibi:** Robot kolu, çizim düzlemine tam karşıdan ve 90 derece dik bir bakış açısını (`[0,0,0,1]` quaternion) asla kaybetmeden, Chaikin Algoritması ile pürüzsüzleştirilmiş rotayı kafa -> gaga -> gövde -> kanat -> kuyruk sırasıyla muazzam bir akıcılıkla çizer.

### 7. ⚡ Sci-Fi Thor'un Çekici (Mjolnir) Şovu
* Sahneye eklenen özel Mjolnir 3D modeliyle robot kolu benzersiz bir koreografi gerçekleştirir.
* Robot çekici sapından tutar, geriye doğru gerilir (wind-up), hızla savurarak havaya fırlatır, süzülen çekici havada tekrar yakalar ve güvenli bir şekilde hedef masaya bırakır!

### 8. 🟢 Canlı Yörünge İzi (Trajectory Trail)
* Robot hareket ederken uç işlevcisinin (TCP) arkasında 5 paralel hattan oluşan dolgun, hacimli yeşil bir yörünge izi bırakır.
* Hareket tamamlandığında sahneyi temiz tutmak adına bu iz otomatik olarak silinir.

### 9. 💥 Çarpışma Algılama (Collision Detection)
* Robot kolunun kendi gövdesine veya sahnedeki masalara çarpması durumunda fizik motoru bunu anında algılar ve arayüzde anlık kırmızı bir flaş uyarısı tetiklenir.

---

## 🏗️ Sistem Mimarisi

```
┌─────────────────────────────────────────────────────────┐
│               Masaüstü Başlatıcı (pywebview)             │
│                    (gui_launcher.py)                    │
└────────────────────────────┬────────────────────────────┘
                             │ (Arka Plan Daemon)
┌────────────────────────────▼────────────────────────────┐
│                    Python Arka Planı                    │
│                     (backend.py)                        │
│                                                         │
│  • PyBullet Fizik & Kinematik Motoru                    │
│  • Asenkron WebSocket Sunucusu (Port: 8765)             │
│  • HTTP Web Sunucusu (Port: 8000)                       │
└────────────────────────────┬────────────────────────────┘
                             │ JSON / WebSocket Mesajları
┌────────────────────────────▼────────────────────────────┐
│                   Three.js Web Arayüzü                  │
│                      (index.html)                       │
│                                                         │
│  • WebGL 3D Sahne, Işıklandırma ve Gölgeler             │
│  • TransformControls Gizmo & OrbitControls              │
│  • HTML5 / CSS3 Profesyonel Endüstriyel Dashboard       │
└─────────────────────────────────────────────────────────┘
```

---

## 🚀 Kurulum ve Çalıştırma

### Seçenek 1: Geliştirici Modunda Çalıştırma (Python Script)

Projenin kök dizininde bir komut satırı açın ve sanal ortamınızda gerekli kütüphanelerin kurulu olduğundan emin olun:

```bash
# Bağımlılıkları yükleyin
pip install -r requirements.txt

# Masaüstü penceresiyle uygulamayı başlatın
python gui_launcher.py
```

*Not: İsterseniz sadece `python web_poc/backend.py` komutunu çalıştırarak sunucuyu başlatıp, tarayıcınızdan `http://127.0.0.1:8000/web_poc/index.html` adresine de gidebilirsiniz.*

### Seçenek 2: Tek Tıkla Masaüstü Uygulaması (Tekil .EXE)

Eğer projeyi tek bir `.exe` dosyası haline getirmek isterseniz `PyInstaller` kullanabilirsiniz:

```bash
# Projeyi tekil bir Windows çalıştırılabilir dosyasına derleyin
python -m PyInstaller --onefile --noconsole --name "KUKA_Robot_Simulator" --add-data "web_poc;web_poc" --add-data "robot kolu;robot kolu" --add-data "thor hammer;thor hammer" gui_launcher.py
```

Derleme tamamlandığında `dist/KUKA_Robot_Simulator.exe` dosyasını istediğiniz yere taşıyıp çift tıklayarak anında çalıştırabilirsiniz.

---

## 📂 Dizin Yapısı

```text
C:\projeler\Robot_V2\
│
├── gui_launcher.py          # pywebview ile yerel masaüstü penceresini ve sunucuları başlatan ana script
├── requirements.txt         # Proje bağımlılıkları (pybullet, websockets, pywebview)
├── README.md                # Proje dokümantasyonu
│
├── web_poc/                 # Web arayüzü ve sunucu kodları
│   ├── backend.py           # PyBullet fizik döngüsü, WebSocket ve HTTP sunucusunu barındıran backend
│   ├── index.html           # Three.js 3D sahne ve kontrol panellerini barındıran ana web uygulaması
│   ├── index.css            # Özelleştirilmiş endüstriyel/sci-fi tasarım stilleri
│   └── workspace_cloud.json # Önceden hesaplanmış çalışma uzayı bulutu önbelleği
│
├── robot kolu/              # KUKA KR 5 robotuna ait URDF ve 3D Mesh (DAE/STL) dosyaları
│   └── robots/
│       └── kr5sixx_r650wp_description.URDF
│
└── thor hammer/             # Thor'un Çekici Mjolnir 3D objesi (thor_hammer_clean.obj)
```

---

## 🛠️ Kullanılan Teknolojiler

* **Arka Plan:** Python 3.11+, PyBullet, Asyncio, Websockets, Http.server
* **Ön Plan:** Three.js (r128), WebGL, HTML5, CSS3, FontAwesome
* **Masaüstü Paketleme:** PyWebView, PyInstaller

---

## 📜 Lisans & Geliştirme

Bu proje, gelişmiş robotik simülasyonların web tabanlı arayüzlerle kontrol edilmesine yönelik bir Ar-Ge çalışması olarak tasarlanmıştır. Proje üzerinde dilediğiniz gibi modifikasyonlar yapabilir, kendi robot URDF modellerinizi veya özel koreografilerinizi ekleyebilirsiniz.
