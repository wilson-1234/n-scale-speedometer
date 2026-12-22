"""
選用設定範本（不包含任何真實密碼）

若想為 ESP32 自建的 Wi-Fi AP 熱點加上密碼：
1. 將本檔複製並改名為 secrets.py（已在 .gitignore 中排除，不會推送到 GitHub）
2. 填入自訂熱點名稱與至少 8 碼的密碼，上傳 secrets.py 至 ESP32 根目錄
3. 若未建立 secrets.py，main.py 會自動以開放測試熱點啟動
"""

WIFI_AP_SSID = "N-Scale-Speedometer"
WIFI_AP_PASS = ""  # 如需啟用 WPA2，請在本機 secrets.py 填入至少 8 碼密碼
