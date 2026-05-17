import webview
import threading
import asyncio
import sys
import os
import time

# PyInstaller / sys._MEIPASS desteği ve import yolları ayarı
if getattr(sys, 'frozen', False) and hasattr(sys, '_MEIPASS'):
    sys.path.append(sys._MEIPASS)
    # PyBullet'in urdf/mesh'leri ve http server için çalışma dizinini sys._MEIPASS yapıyoruz
    os.chdir(sys._MEIPASS)
else:
    sys.path.append(os.path.abspath(os.path.dirname(__file__)))

# Backend sunucu döngüsünü içe aktarıyoruz
from web_poc.backend import main as backend_main

def run_backend():
    """Arka plan sunucu (WebSocket + HTTP) asenkron döngüsünü başlatır"""
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    loop.run_until_complete(backend_main())

if __name__ == "__main__":
    # 1. Sunucuyu arka planda (daemon thread) başlatıyoruz
    print("[SİSTEM] WebSocket ve HTTP Sunucuları arka planda başlatılıyor...")
    backend_thread = threading.Thread(target=run_backend, daemon=True)
    backend_thread.start()
    
    # Sunucuların tamamen ayağa kalkması için 1.5 saniye bekle
    time.sleep(1.5)
    
    # 2. PyWebView ile yerel masaüstü penceresi oluşturuyoruz
    print("[SİSTEM] Chromium tabanlı yerel masaüstü penceresi başlatılıyor...")
    webview.create_window(
        title="KUKA Robot Simulator - Professional Dashboard",
        url="http://127.0.0.1:8000/web_poc/index.html",
        width=1440,
        height=900,
        resizable=True,
        min_size=(1024, 768)
    )
    
    # Web kutusunu başlat (Pencere kapatıldığında tüm süreçler kendiliğinden sonlanır)
    webview.start()
    print("[SİSTEM] Uygulama kapatıldı.")
