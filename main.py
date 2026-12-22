"""
N 規模型火車雷射測速器 + Wi-Fi 手機即時網頁儀表板 (EZ Start Kit+ / ESP32 MicroPython)
版本: v1.3 (公開 Repo 乾淨版 — 10 秒冷卻倒數 + 手動立即重置待命 + 在來線/新幹線雙速限)

硬體接線 (對照 ESP-WROOM-32 30-pin 與 EZ Start Kit+):
- 外接感測器 A (起點光敏二極體模組 LM393 DO) -> GPIO 32
- 外接感測器 B (終點光敏二極體模組 LM393 DO) -> GPIO 27
- 外接感測器 VCC / GND -> 3V3 / GND (務必接 3.3V)
- 外接雷射頭 A、B 電源 -> VIN (5V) / GND (通電常亮)
- 板載 OLED (SSD1306 128x64) -> SDA: GPIO 21, SCL: GPIO 22
- 板載按鈕 A -> GPIO 5  (短按切比例 1:144/1:150/1:160；雙擊切路線 在來線/新幹線；長按切 km/h/mph)
- 板載按鈕 B -> GPIO 36 (冷卻/計時中短按=立即重置回待命；待命中短按=歸零清除；雙擊模擬通過；長按校準)
- 板載 LED -> 紅: GPIO 16, 黃: GPIO 12, 綠: GPIO 13
- 板載蜂鳴器 -> GPIO 14

Wi-Fi 設定說明:
- 本檔不含任何硬編碼密碼。若需替 AP 熱點設定密碼，請參考 secrets.example.py
  於本機建立 secrets.py（已列入 .gitignore）並上傳至 ESP32；
  若未放置 secrets.py，將自動以開放測試熱點啟動，方便直接連線展示。
- 手機連上熱點後，瀏覽器開啟: http://192.168.4.1
"""

from machine import Pin, PWM, SoftI2C
import time
import urandom
import network
import socket
import select
import gc
import ujson as json

# =========================================================
# 1. Wi-Fi (從本機 secrets.py 載入，無則使用開放熱點) 與預設參數
# =========================================================
WIFI_AP_SSID = "N-Scale-Speedometer"
WIFI_AP_PASS = ""            # 請勿直接填寫密碼後推送至公開 GitHub，請改用本機 secrets.py
WIFI_AP_IP = "192.168.4.1"
HTTP_PORT = 80

try:
    import secrets as _user_secrets
    WIFI_AP_SSID = getattr(_user_secrets, "WIFI_AP_SSID", WIFI_AP_SSID) or WIFI_AP_SSID
    WIFI_AP_PASS = getattr(_user_secrets, "WIFI_AP_PASS", "") or ""
except ImportError:
    pass

DEFAULT_DISTANCE_CM = 15.0   # A、B 兩道雷射光束之間的精確距離 (公分，可在手機網頁直接修改)
SENSOR_BLOCKED_LEVEL = 1     # LM393 遮斷時 DO=1；若模組相反請改為 0

# 路線速限預設：(OLED 短標籤, 網頁中文名稱, 預設超速門檻 km/h, 儀表滿刻度 km/h, 模擬低速, 模擬高速)
LINE_PRESETS = (
    ("CONV", "在來線", 130.0, 180.0, 60, 165),
    ("SHIN", "新幹線", 300.0, 360.0, 180, 340),
)

CLEAR_HOLD_MS = 10000        # 測速完成後 A/B 須同時通光 10 秒才自動解鎖（或手動立即重置）
TIMING_TIMEOUT_MS = 8000     # 單邊觸發逾時 8 秒自動復位
MIN_TRANSIT_US = 10000       # 最短合理通過時間 10ms (過濾雜訊)
MAX_HISTORY = 25             # 保留最近 25 筆車次紀錄
CONFIG_FILE = "speedo_cfg.json"

SCALES = (
    (144, "1:144"),
    (150, "1:150 JP/TW"),
    (160, "1:160 US/EU"),
)

# =========================================================
# 2. 硬體腳位定義 (EZ Start Kit+)
# =========================================================
PIN_SENSOR_A = 32
PIN_SENSOR_B = 27
PIN_BTN_A = 5
PIN_BTN_B = 36
PIN_LED_RED = 16
PIN_LED_YELLOW = 12
PIN_LED_GREEN = 13
PIN_BUZZER = 14
PIN_I2C_SDA = 21
PIN_I2C_SCL = 22

# =========================================================
# 3. 狀態機常數
# =========================================================
STATE_READY = 0
STATE_TIMING_AB = 1
STATE_TIMING_BA = 2
STATE_COOLDOWN = 3

MODE_MEASURE = 0
MODE_CALIBRATE = 1

# =========================================================
# 4. 5x7 大字體點陣字型 (OLED 放大顯示)
# =========================================================
FONT_5X7 = {
    "0": (0x3E, 0x51, 0x49, 0x45, 0x3E),
    "1": (0x00, 0x42, 0x7F, 0x40, 0x00),
    "2": (0x42, 0x61, 0x51, 0x49, 0x46),
    "3": (0x21, 0x41, 0x45, 0x4B, 0x31),
    "4": (0x18, 0x14, 0x12, 0x7F, 0x10),
    "5": (0x27, 0x45, 0x45, 0x45, 0x39),
    "6": (0x3C, 0x4A, 0x49, 0x49, 0x30),
    "7": (0x01, 0x71, 0x09, 0x05, 0x03),
    "8": (0x36, 0x49, 0x49, 0x49, 0x36),
    "9": (0x06, 0x49, 0x49, 0x29, 0x1E),
    ".": (0x00, 0x60, 0x60, 0x00, 0x00),
    "-": (0x08, 0x08, 0x08, 0x08, 0x08),
    " ": (0x00, 0x00, 0x00, 0x00, 0x00),
}


def draw_big_text(oled, text, x, y, scale=3):
    if oled is None:
        return
    cursor_x = x
    for ch in text:
        cols = FONT_5X7.get(ch, FONT_5X7[" "])
        for col_idx, col_bits in enumerate(cols):
            for row_idx in range(7):
                if col_bits & (1 << row_idx):
                    oled.fill_rect(
                        cursor_x + col_idx * scale,
                        y + row_idx * scale,
                        scale,
                        scale,
                        1,
                    )
        cursor_x += (5 + 1) * scale


# =========================================================
# 5. 硬體初始化
# =========================================================
_sensor_pull = Pin.PULL_DOWN if SENSOR_BLOCKED_LEVEL == 1 else Pin.PULL_UP
sensor_a = Pin(PIN_SENSOR_A, Pin.IN, _sensor_pull)
sensor_b = Pin(PIN_SENSOR_B, Pin.IN, _sensor_pull)

btn_a = Pin(PIN_BTN_A, Pin.IN, Pin.PULL_UP)
btn_b = Pin(PIN_BTN_B, Pin.IN)

led_red = Pin(PIN_LED_RED, Pin.OUT, value=0)
led_yellow = Pin(PIN_LED_YELLOW, Pin.OUT, value=0)
led_green = Pin(PIN_LED_GREEN, Pin.OUT, value=0)

buzzer = PWM(Pin(PIN_BUZZER), freq=1000, duty=0)

oled = None
try:
    import ssd1306
    i2c = SoftI2C(sda=Pin(PIN_I2C_SDA), scl=Pin(PIN_I2C_SCL))
    addrs = i2c.scan()
    if 0x3C in addrs:
        oled = ssd1306.SSD1306_I2C(128, 64, i2c, addr=0x3C)
    elif 0x3D in addrs:
        oled = ssd1306.SSD1306_I2C(128, 64, i2c, addr=0x3D)
    else:
        print("[WARN] 未偵測到 OLED，僅使用終端機與網頁顯示。")
except Exception as e:
    print("[WARN] OLED 初始化失敗:", e)


# =========================================================
# 6. 執行狀態、雙路線獨立速限與持久化設定
# =========================================================
sensor_distance_cm = DEFAULT_DISTANCE_CM
line_idx = 0                 # 0 = 在來線 (預設 130 km/h), 1 = 新幹線 (預設 300 km/h)
line_limits = [LINE_PRESETS[0][2], LINE_PRESETS[1][2]]
scale_idx = 0                # 預設 0 -> 1:144
use_mph = False              # 預設 km/h

state = STATE_READY
mode = MODE_MEASURE

t_start_us = 0
t_end_us = 0
t_timing_start_ms = 0
clear_since_ms = None
result_ready = False

direction_str = "--"
last_transit_us = None
max_speed_kmh = 0.0
run_count = 0
last_is_overspeed = False
status_hint = "READY"
need_redraw = True
history = []                 # 每筆: {"id", "dir", "dt_ms", "kmh", "scale", "line", "lim", "over"}


def get_current_limit():
    return line_limits[line_idx]


def load_config():
    global sensor_distance_cm, line_idx, scale_idx, use_mph
    try:
        with open(CONFIG_FILE, "r") as f:
            cfg = json.load(f)
        d = float(cfg.get("dist_cm", DEFAULT_DISTANCE_CM))
        if 2.0 <= d <= 200.0:
            sensor_distance_cm = d
        li = int(cfg.get("line_idx", 0))
        if 0 <= li < len(LINE_PRESETS):
            line_idx = li
        lims = cfg.get("line_limits")
        if isinstance(lims, list) and len(lims) == len(LINE_PRESETS):
            for i in range(len(LINE_PRESETS)):
                v = float(lims[i])
                if 20.0 <= v <= 600.0:
                    line_limits[i] = v
        si = int(cfg.get("scale_idx", 0))
        if 0 <= si < len(SCALES):
            scale_idx = si
        use_mph = bool(cfg.get("use_mph", False))
        print("[CFG] 已載入設定: dist={}cm, scale={}, line={} ({}km/h)".format(
            sensor_distance_cm, SCALES[scale_idx][1],
            LINE_PRESETS[line_idx][0], get_current_limit()))
    except Exception:
        pass


def save_config():
    try:
        cfg = {
            "dist_cm": sensor_distance_cm,
            "line_idx": line_idx,
            "line_limits": line_limits,
            "scale_idx": scale_idx,
            "use_mph": use_mph,
        }
        with open(CONFIG_FILE, "w") as f:
            json.dump(cfg, f)
    except Exception as e:
        print("[WARN] 儲存設定失敗:", e)


def is_blocked(pin):
    return pin.value() == SENSOR_BLOCKED_LEVEL


def set_leds(r, y, g):
    led_red.value(1 if r else 0)
    led_yellow.value(1 if y else 0)
    led_green.value(1 if g else 0)


def beep(freq=1800, dur_ms=60):
    buzzer.freq(freq)
    buzzer.duty(300)
    time.sleep_ms(dur_ms)
    buzzer.duty(0)


def beep_done(overspeed=False):
    if overspeed:
        beep(2400, 80)
        time.sleep_ms(60)
        beep(2400, 120)
    else:
        beep(1800, 70)


# =========================================================
# 7. 硬體中斷處理 (微秒級計時，不受 Wi-Fi 影響)
# =========================================================
def _irq_sensor_a(pin):
    global state, t_start_us, t_end_us, t_timing_start_ms, direction_str, result_ready
    if mode != MODE_MEASURE:
        return
    if pin.value() != SENSOR_BLOCKED_LEVEL:
        return
    now_us = time.ticks_us()
    if state == STATE_READY:
        t_start_us = now_us
        t_timing_start_ms = time.ticks_ms()
        direction_str = "A->B"
        state = STATE_TIMING_AB
    elif state == STATE_TIMING_BA:
        if time.ticks_diff(now_us, t_start_us) >= MIN_TRANSIT_US:
            t_end_us = now_us
            result_ready = True
            state = STATE_COOLDOWN


def _irq_sensor_b(pin):
    global state, t_start_us, t_end_us, t_timing_start_ms, direction_str, result_ready
    if mode != MODE_MEASURE:
        return
    if pin.value() != SENSOR_BLOCKED_LEVEL:
        return
    now_us = time.ticks_us()
    if state == STATE_READY:
        t_start_us = now_us
        t_timing_start_ms = time.ticks_ms()
        direction_str = "B->A"
        state = STATE_TIMING_BA
    elif state == STATE_TIMING_AB:
        if time.ticks_diff(now_us, t_start_us) >= MIN_TRANSIT_US:
            t_end_us = now_us
            result_ready = True
            state = STATE_COOLDOWN


trigger_edge = Pin.IRQ_RISING if SENSOR_BLOCKED_LEVEL == 1 else Pin.IRQ_FALLING
sensor_a.irq(trigger=trigger_edge, handler=_irq_sensor_a)
sensor_b.irq(trigger=trigger_edge, handler=_irq_sensor_b)


# =========================================================
# 8. 速度計算、動作操作與 OLED 顯示
# =========================================================
def calc_speed_kmh(transit_us, scale_factor):
    if transit_us is None or transit_us <= 0:
        return 0.0
    dist_m = sensor_distance_cm / 100.0
    dt_s = transit_us / 1000000.0
    return (dist_m / dt_s) * 3.6 * scale_factor


def format_display_speed(kmh):
    val = kmh * 0.621371 if use_mph else kmh
    if val >= 100.0:
        return "{:.0f}".format(val)
    return "{:.1f}".format(val)


def recalc_current_display():
    global last_is_overspeed, max_speed_kmh
    if last_transit_us is not None:
        kmh = calc_speed_kmh(last_transit_us, SCALES[scale_idx][0])
        last_is_overspeed = kmh >= get_current_limit()
        if kmh > max_speed_kmh:
            max_speed_kmh = kmh
    else:
        last_is_overspeed = False


def force_ready():
    """手動立即結束冷卻或計時並回到 READY 待命（保留歷史紀錄與最高速）。"""
    global state, clear_since_ms, status_hint, need_redraw
    state = STATE_READY
    clear_since_ms = None
    status_hint = "READY"
    need_redraw = True


def get_cooldown_rem_s():
    """回傳冷卻剩餘秒數 (整數向上取整)。"""
    if state != STATE_COOLDOWN:
        return 0
    if clear_since_ms is None:
        return (CLEAR_HOLD_MS + 999) // 1000
    rem_ms = CLEAR_HOLD_MS - time.ticks_diff(time.ticks_ms(), clear_since_ms)
    if rem_ms <= 0:
        return 0
    return (rem_ms + 999) // 1000


def reset_measurements():
    global state, last_transit_us, max_speed_kmh, direction_str
    global last_is_overspeed, status_hint, clear_since_ms, history, run_count, need_redraw
    state = STATE_READY
    last_transit_us = None
    max_speed_kmh = 0.0
    direction_str = "--"
    last_is_overspeed = False
    status_hint = "READY"
    clear_since_ms = None
    history = []
    run_count = 0
    need_redraw = True


def trigger_simulated_run():
    """依當前路線(在來線/新幹線)的合理速度區間模擬一趟列車通過。"""
    global state, t_start_us, t_end_us, direction_str, result_ready, mode
    mode = MODE_MEASURE
    scale_val = SCALES[scale_idx][0]
    _tag, _cn, _lim, _bar, lo_kmh, hi_kmh = LINE_PRESETS[line_idx]
    span = max(1, hi_kmh - lo_kmh + 1)
    sim_kmh = lo_kmh + (urandom.getrandbits(10) % span)

    dist_m = sensor_distance_cm / 100.0
    model_mps = sim_kmh / (3.6 * scale_val)
    sim_us = int((dist_m / model_mps) * 1000000)

    direction_str = "A->B" if (urandom.getrandbits(1) == 0) else "B->A"
    t_start_us = 0
    t_end_us = sim_us
    result_ready = True
    state = STATE_COOLDOWN
    print("[SIM] {} 模擬通過 ({}, ~{} km/h, dt={} ms)".format(
        _tag, direction_str, sim_kmh, sim_us // 1000))


def update_leds_for_state():
    if mode == MODE_CALIBRATE:
        a_blk = is_blocked(sensor_a)
        b_blk = is_blocked(sensor_b)
        set_leds(1 if (a_blk or b_blk) else 0, 0, 0 if (a_blk or b_blk) else 1)
        return

    if state == STATE_READY:
        set_leds(1 if last_is_overspeed else 0, 0, 1)
    elif state in (STATE_TIMING_AB, STATE_TIMING_BA):
        set_leds(0, 1, 0)
    elif state == STATE_COOLDOWN:
        set_leds(1 if last_is_overspeed else 0, 1, 0)


def show_wifi_splash(has_password=False):
    if oled is None:
        return
    oled.fill(0)
    oled.text("N-SCALE v1.3", 12, 0)
    oled.hline(0, 11, 128, 1)
    oled.text("WiFi AP Ready:", 0, 16)
    oled.text(WIFI_AP_SSID[:16], 0, 28)
    oled.text("SEC: WPA2" if has_password else "SEC: OPEN", 0, 40)
    oled.text("http://" + WIFI_AP_IP, 0, 53)
    oled.show()


def render_oled():
    if oled is None:
        return
    oled.fill(0)

    if mode == MODE_CALIBRATE:
        a_blk = is_blocked(sensor_a)
        b_blk = is_blocked(sensor_b)
        oled.text("LASER ALIGN MODE", 0, 0)
        oled.hline(0, 11, 128, 1)
        oled.text("A(32): " + ("BLOCKED" if a_blk else "OK [OK]"), 0, 18)
        oled.text("B(27): " + ("BLOCKED" if b_blk else "OK [OK]"), 0, 31)
        oled.text("IP:" + WIFI_AP_IP, 0, 44)
        oled.text("Hold B to Exit", 0, 55)
        oled.show()
        return

    scale_val, scale_label = SCALES[scale_idx]
    line_tag = LINE_PRESETS[line_idx][0]
    unit_str = "mph" if use_mph else "km/h"

    # 上方狀態列：比例 + 路線(CONV/SHIN) + 行進方向
    top_left = "{} {}".format(scale_label.split(" ")[0], line_tag)
    oled.text(top_left, 0, 0)
    oled.text(direction_str, 94, 0)
    oled.hline(0, 10, 128, 1)

    if last_transit_us is None:
        draw_big_text(oled, "---", 10, 20, scale=3)
    else:
        kmh = calc_speed_kmh(last_transit_us, scale_val)
        spd_text = format_display_speed(kmh)
        scale_sz = 3 if len(spd_text) <= 4 else 2
        y_pos = 19 if scale_sz == 3 else 23
        draw_big_text(oled, spd_text, 4, y_pos, scale=scale_sz)

    oled.text(unit_str, 94, 33)
    if last_is_overspeed:
        oled.text("FAST!", 90, 18)
    else:
        oled.text("L{:.0f}".format(get_current_limit()), 92, 18)

    oled.hline(0, 48, 128, 1)
    max_val = max_speed_kmh * 0.621371 if use_mph else max_speed_kmh
    oled.text("MAX:{:.0f}".format(max_val), 0, 54)
    oled.text(status_hint, 74, 54)
    oled.show()


# =========================================================
# 9. 按鈕監聽器（防彈跳 + 抗 Wi-Fi 毛刺 + 短按 / 雙擊 / 長按）
# =========================================================
class ButtonWatcher:
    def __init__(self, pin, long_ms=700, dbl_ms=320):
        self.pin = pin
        self.long_ms = long_ms
        self.dbl_ms = dbl_ms
        self.raw = self._read_clean()
        self.stable = self.raw
        self.changed_at = time.ticks_ms()
        self.press_at = 0
        self.long_fired = False
        self.click_count = 0
        self.last_release_at = 0

    def _read_clean(self):
        # 連讀 3 次取多數決，濾除 ESP32 開啟 Wi-Fi 時在 GPIO 36(VP) 產生的 80ns 毛刺 (Errata 3.11)
        v = self.pin.value() + self.pin.value() + self.pin.value()
        return 1 if v >= 2 else 0

    def poll(self):
        now = time.ticks_ms()
        val = self._read_clean()
        if val != self.raw:
            self.raw = val
            self.changed_at = now
        elif self.raw != self.stable and time.ticks_diff(now, self.changed_at) >= 25:
            self.stable = self.raw
            if self.stable == 0:
                self.press_at = now
                self.long_fired = False
            else:
                if not self.long_fired:
                    self.click_count += 1
                    self.last_release_at = now

        if self.stable == 0 and not self.long_fired:
            if time.ticks_diff(now, self.press_at) >= self.long_ms:
                self.long_fired = True
                self.click_count = 0
                return "long"

        if self.click_count > 0 and self.stable == 1:
            if self.click_count >= 2:
                self.click_count = 0
                return "double"
            if time.ticks_diff(now, self.last_release_at) >= self.dbl_ms:
                self.click_count = 0
                return "short"

        return None


# =========================================================
# 10. Wi-Fi AP 與手機即時網頁儀表板 (非阻塞 HTTP 伺服器)
# =========================================================
HTML_DASHBOARD = """<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1">
<title>N 規模型測速儀表板 v1.3</title>
<style>
:root{--bg:#0b1120;--card:#151f33;--bd:#24324d;--tx:#f1f5f9;--sub:#94a3b8;--ok:#22c55e;--warn:#f59e0b;--err:#ef4444;--ac:#38bdf8;--sh:#a855f7}
*{box-sizing:border-box;margin:0;padding:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
body{background:var(--bg);color:var(--tx);padding:12px;max-width:560px;margin:0 auto}
.top{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px}
.title{font-size:17px;font-weight:700;letter-spacing:.5px}
.badge{padding:4px 10px;border-radius:99px;font-size:12px;font-weight:700;background:#1e293b;color:var(--ok)}
.badge.timing{background:#422006;color:var(--warn)}
.badge.wait{background:#451a03;color:#fb923c}
.badge.cal{background:#172554;color:var(--ac)}
.badge.off{background:#450a0a;color:var(--err)}
.card{background:var(--card);border:1px solid var(--bd);border-radius:14px;padding:14px;margin-bottom:12px}
.speed-box{text-align:center;padding:6px 0 4px}
.line-tag{display:inline-block;padding:3px 10px;border-radius:99px;font-size:12px;font-weight:700;background:#0f172a;color:var(--ac);border:1px solid #1e3a5f;margin-bottom:6px}
.line-tag.shin{color:#e9d5ff;background:#2e1065;border-color:#9333ea}
.speed-val{font-size:68px;font-weight:800;line-height:1;font-variant-numeric:tabular-nums;color:var(--tx)}
.speed-val.over{color:var(--err)}
.speed-unit{font-size:16px;color:var(--ac);font-weight:700;margin-top:4px}
.bar-wrap{position:relative;margin:12px 0 10px}
.bar-bg{height:11px;background:#0f172a;border-radius:99px;overflow:hidden}
.bar-fg{height:100%;width:0%;background:linear-gradient(90deg,#22c55e,#f59e0b,#ef4444);transition:width .25s}
.bar-lim{position:absolute;top:-3px;width:2px;height:17px;background:#f87171;box-shadow:0 0 6px #ef4444}
.meta{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;text-align:center;margin-top:6px}
.meta div{background:#0f172a;border-radius:10px;padding:8px 4px}
.meta small{display:block;font-size:11px;color:var(--sub);margin-bottom:2px}
.meta b{font-size:15px}
.sensors{display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:10px}
.s-pill{padding:7px 10px;border-radius:10px;font-size:13px;font-weight:600;text-align:center;background:#052e16;color:#4ade80;border:1px solid #166534}
.s-pill.blk{background:#450a0a;color:#fca5a5;border-color:#991b1b}
.sec-t{font-size:13px;color:var(--sub);font-weight:700;margin-bottom:8px;display:flex;justify-content:space-between;align-items:center}
.row{display:flex;gap:8px;flex-wrap:wrap;margin-bottom:8px}
button{flex:1;min-width:72px;padding:10px 8px;border:1px solid var(--bd);border-radius:10px;background:#1e293b;color:var(--tx);font-size:13px;font-weight:600;cursor:pointer}
button:active{transform:scale(.97)}
button.on{background:#0284c7;border-color:#38bdf8;color:#fff}
button.on-shin{background:#7e22ce;border-color:#c084fc;color:#fff}
button.on-ok{background:#15803d;border-color:#4ade80;color:#fff}
button.act{background:#1d4ed8;border-color:#60a5fa}
button.red{background:#7f1d1d;border-color:#ef4444}
.cfg{display:grid;grid-template-columns:1fr 1fr auto;gap:8px;align-items:end}
.cfg label{font-size:11px;color:var(--sub);display:block;margin-bottom:4px}
.cfg input{width:100%;padding:8px;border-radius:8px;border:1px solid var(--bd);background:#0f172a;color:var(--tx);font-size:14px}
table{width:100%;border-collapse:collapse;font-size:12px}
th,td{padding:7px 3px;border-bottom:1px solid var(--bd);text-align:center}
th{color:var(--sub);font-weight:600}
tr.over td{color:#fca5a5}
.empty{color:var(--sub);text-align:center;padding:16px 0;font-size:13px}
</style>
</head>
<body>
<div class="top">
  <div class="title">N 規模型雷射測速器 v1.3</div>
  <div id="stBadge" class="badge">連線中...</div>
</div>

<div class="card">
  <div class="speed-box">
    <div id="lineTag" class="line-tag">在來線｜速限 130 km/h</div>
    <div id="spdVal" class="speed-val">---</div>
    <div id="spdUnit" class="speed-unit">km/h</div>
  </div>
  <div class="bar-wrap">
    <div class="bar-bg"><div id="spdBar" class="bar-fg"></div></div>
    <div id="limMark" class="bar-lim" style="left:72%"></div>
  </div>
  <div class="meta">
    <div><small>行駛方向</small><b id="dirVal">--</b></div>
    <div><small>歷史最高</small><b id="maxVal">0</b></div>
    <div><small>總車次 / 比例</small><b id="cntScale">0 / 1:144</b></div>
  </div>
  <div class="sensors">
    <div id="saPill" class="s-pill">光閘 A(32): 通光</div>
    <div id="sbPill" class="s-pill">光閘 B(27): 通光</div>
  </div>
</div>

<div class="card">
  <div class="sec-t"><span>路線速限模式（雙路線各自記憶門檻）</span></div>
  <div class="row">
    <button id="ln0" onclick="cmd('line=0')">在來線 (130)</button>
    <button id="ln1" onclick="cmd('line=1')">新幹線 (300)</button>
  </div>
  <div class="sec-t" style="margin-top:4px"><span>比例與系統控制（與開發板即時同步）</span></div>
  <div class="row">
    <button id="sc0" onclick="cmd('scale=0')">1:144</button>
    <button id="sc1" onclick="cmd('scale=1')">1:150 日/台</button>
    <button id="sc2" onclick="cmd('scale=2')">1:160 美/歐</button>
  </div>
  <div class="row">
    <button id="uKmh" onclick="cmd('unit=kmh')">km/h</button>
    <button id="uMph" onclick="cmd('unit=mph')">mph</button>
    <button id="calBtn" onclick="cmd('cal=toggle')">雷射校準</button>
  </div>
  <div class="row">
    <button id="readyBtn" onclick="cmd('ready=1')">立即待命</button>
    <button class="act" onclick="cmd('sim=1')">模擬列車</button>
    <button class="red" onclick="cmd('reset=1')">歸零清除</button>
  </div>
</div>

<div class="card">
  <div class="sec-t"><span>現場參數微調（自動存進 ESP32）</span></div>
  <div class="cfg">
    <div><label>光閘間距 (cm)</label><input id="distIn" type="number" step="0.1" min="2" max="200"></div>
    <div><label id="overLbl">目前路線速限 (km/h)</label><input id="overIn" type="number" step="5" min="20" max="600"></div>
    <button id="saveBtn" class="on" style="min-width:64px" onclick="saveCfg()">套用</button>
  </div>
</div>

<div class="card">
  <div class="sec-t">
    <span>最近車次紀錄（最多 25 筆）</span>
    <button style="flex:0;padding:4px 10px;font-size:12px" onclick="exportCSV()">匯出 CSV</button>
  </div>
  <table>
    <thead><tr><th>#</th><th>路線</th><th>方向</th><th>耗時</th><th>時速</th></tr></thead>
    <tbody id="histBody"><tr><td colspan="5" class="empty">尚無車次紀錄</td></tr></tbody>
  </table>
</div>

<script>
let lastState = null, cfgLoaded = false, lastLineIdx = -1;
async function cmd(q){
  try{ await fetch('/api/cmd?'+q); poll(); }catch(e){}
}
async function saveCfg(){
  const d = parseFloat(document.getElementById('distIn').value);
  const o = parseFloat(document.getElementById('overIn').value);
  if(!isNaN(d) && !isNaN(o)){
    await cmd('dist='+d.toFixed(2)+'&over='+o.toFixed(1));
    const b = document.getElementById('saveBtn');
    b.textContent = '已套用';
    setTimeout(()=>{ b.textContent = '套用'; }, 1200);
  }
}
function exportCSV(){
  if(!lastState || !lastState.hist.length){ alert('尚無紀錄可匯出'); return; }
  let csv = 'Run,Line,Limit_kmh,Direction,Transit_ms,Speed_kmh,Speed_mph,Scale,Overspeed\\n';
  lastState.hist.forEach(r=>{
    csv += `${r.id},${r.line},${r.lim},${r.dir},${r.dt_ms},${r.kmh},${(r.kmh*0.621371).toFixed(1)},${r.scale},${r.over?'YES':'NO'}\\n`;
  });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([csv],{type:'text/csv'}));
  a.download = 'n_scale_speed_log.csv';
  a.click();
}
async function poll(){
  try{
    const res = await fetch('/api/state',{cache:'no-store'});
    const s = await res.json();
    lastState = s;
    const isMph = s.mph;
    const unit = isMph ? 'mph' : 'km/h';
    const limDisp = isMph ? (s.over_lim*0.621371).toFixed(0) : s.over_lim.toFixed(0);

    const lt = document.getElementById('lineTag');
    lt.textContent = `${s.line_cn}｜速限 ${limDisp} ${unit}`;
    lt.className = 'line-tag' + (s.line_idx === 1 ? ' shin' : '');

    const barMax = Math.max(s.bar_max, s.over_lim * 1.2);
    const limPct = Math.min(98, Math.max(5, (s.over_lim / barMax) * 100));
    document.getElementById('limMark').style.left = limPct.toFixed(1) + '%';

    const spdEl = document.getElementById('spdVal');
    if(s.kmh === null){
      spdEl.textContent = '---';
      spdEl.className = 'speed-val';
      document.getElementById('spdBar').style.width = '0%';
    }else{
      const v = isMph ? s.kmh*0.621371 : s.kmh;
      spdEl.textContent = v >= 100 ? v.toFixed(0) : v.toFixed(1);
      spdEl.className = 'speed-val' + (s.over ? ' over' : '');
      const pct = Math.min(100, Math.max(0, (s.kmh / barMax) * 100));
      document.getElementById('spdBar').style.width = pct.toFixed(1) + '%';
    }
    document.getElementById('spdUnit').textContent = unit + (s.over ? '  [超速警示!]' : '');
    document.getElementById('dirVal').textContent = s.dir;
    const mv = isMph ? s.max_kmh*0.621371 : s.max_kmh;
    document.getElementById('maxVal').textContent = mv.toFixed(1) + ' ' + unit;
    document.getElementById('cntScale').textContent = s.cnt + ' / ' + s.scale_lbl.split(' ')[0];

    const b = document.getElementById('stBadge');
    const rb = document.getElementById('readyBtn');
    if(s.mode === 1){ b.textContent='雷射校準中'; b.className='badge cal'; rb.className=''; }
    else if(s.st === 0){ b.textContent='READY 待命'; b.className='badge'; rb.className=''; }
    else if(s.st === 1 || s.st === 2){ b.textContent='測速計時中'; b.className='badge timing'; rb.className='on-ok'; }
    else{ b.textContent=`冷卻中 (${s.cd_s}s)`; b.className='badge wait'; rb.className='on-ok'; }

    const sa = document.getElementById('saPill'), sb = document.getElementById('sbPill');
    sa.textContent = '光閘 A(32): ' + (s.sa ? '遮斷' : '通光 OK');
    sa.className = 's-pill' + (s.sa ? ' blk' : '');
    sb.textContent = '光閘 B(27): ' + (s.sb ? '遮斷' : '通光 OK');
    sb.className = 's-pill' + (s.sb ? ' blk' : '');

    document.getElementById('ln0').textContent = `在來線 (${s.lims[0].toFixed(0)})`;
    document.getElementById('ln1').textContent = `新幹線 (${s.lims[1].toFixed(0)})`;
    document.getElementById('ln0').className = (s.line_idx === 0 ? 'on' : '');
    document.getElementById('ln1').className = (s.line_idx === 1 ? 'on-shin' : '');
    document.getElementById('overLbl').textContent = `${s.line_cn}速限 (km/h)`;

    for(let i=0;i<3;i++) document.getElementById('sc'+i).className = (s.scale_idx===i?'on':'');
    document.getElementById('uKmh').className = (!isMph?'on':'');
    document.getElementById('uMph').className = (isMph?'on':'');
    document.getElementById('calBtn').className = (s.mode===1?'on':'');

    if(!cfgLoaded){
      document.getElementById('distIn').value = s.dist_cm;
      document.getElementById('overIn').value = s.over_lim;
      lastLineIdx = s.line_idx;
      cfgLoaded = true;
    }else if(lastLineIdx !== s.line_idx){
      document.getElementById('overIn').value = s.over_lim;
      lastLineIdx = s.line_idx;
    }

    const tb = document.getElementById('histBody');
    if(!s.hist.length){
      tb.innerHTML = '<tr><td colspan="5" class="empty">尚無車次紀錄</td></tr>';
    }else{
      tb.innerHTML = s.hist.map(r=>{
        const rv = isMph ? (r.kmh*0.621371).toFixed(1)+' mph' : r.kmh.toFixed(1)+' km/h';
        return `<tr class="${r.over?'over':''}"><td>#${r.id}</td><td>${r.line}</td><td>${r.dir}</td><td>${r.dt_ms}ms</td><td><b>${rv}</b></td></tr>`;
      }).join('');
    }
  }catch(e){
    const b = document.getElementById('stBadge');
    b.textContent='連線中斷'; b.className='badge off';
  }
}
poll();
setInterval(poll, 500);
</script>
</body>
</html>"""

HTML_BYTES = HTML_DASHBOARD.encode("utf-8")


def setup_wifi_ap():
    """啟動 ESP32 Wi-Fi AP 熱點（無本機 secrets.py 時預設開放熱點）。"""
    try:
        sta = network.WLAN(network.STA_IF)
        if sta.active():
            sta.active(False)
    except Exception:
        pass

    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    time.sleep_ms(200)

    has_password = bool(WIFI_AP_PASS and len(WIFI_AP_PASS) >= 8)
    if has_password:
        try:
            ap.config(ssid=WIFI_AP_SSID, password=WIFI_AP_PASS, authmode=network.AUTH_WPA_WPA2_PSK)
        except Exception:
            try:
                ap.config(essid=WIFI_AP_SSID, password=WIFI_AP_PASS, authmode=network.AUTH_WPA_WPA2_PSK)
            except Exception as e:
                print("[WARN] WPA2 設定失敗，改為開放熱點:", e)
                has_password = False

    if not has_password:
        try:
            ap.config(ssid=WIFI_AP_SSID, authmode=network.AUTH_OPEN)
        except Exception:
            ap.config(essid=WIFI_AP_SSID, authmode=network.AUTH_OPEN)

    try:
        ap.ifconfig((WIFI_AP_IP, "255.255.255.0", WIFI_AP_IP, WIFI_AP_IP))
    except Exception as e:
        print("[WARN] ifconfig 設定略過:", e)

    ip_now = ap.ifconfig()[0]
    sec_mode = "WPA2 (來自本機 secrets.py)" if has_password else "OPEN (免密碼)"
    print("[WIFI] AP 熱點已啟動 | SSID: {} | 模式: {} | 網址: http://{}".format(
        WIFI_AP_SSID, sec_mode, ip_now))
    return ap, has_password


def start_http_server():
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", HTTP_PORT))
    srv.listen(3)
    srv.setblocking(False)
    poller = select.poll()
    poller.register(srv, select.POLLIN)
    return srv, poller


def parse_query(path):
    params = {}
    if "?" not in path:
        return params
    qs = path.split("?", 1)[1]
    for pair in qs.split("&"):
        if "=" in pair:
            k, v = pair.split("=", 1)
            params[k] = v
    return params


def build_state_json():
    scale_val, scale_lbl = SCALES[scale_idx]
    _tag, line_cn, _def_lim, bar_max, _lo, _hi = LINE_PRESETS[line_idx]
    cur_kmh = round(calc_speed_kmh(last_transit_us, scale_val), 1) if last_transit_us is not None else None
    payload = {
        "kmh": cur_kmh,
        "max_kmh": round(max_speed_kmh, 1),
        "dir": direction_str,
        "st": state,
        "cd_s": get_cooldown_rem_s(),
        "mode": mode,
        "scale_idx": scale_idx,
        "scale_lbl": scale_lbl,
        "line_idx": line_idx,
        "line_cn": line_cn,
        "lims": [round(line_limits[0], 1), round(line_limits[1], 1)],
        "bar_max": bar_max,
        "mph": use_mph,
        "over": last_is_overspeed,
        "over_lim": round(get_current_limit(), 1),
        "dist_cm": round(sensor_distance_cm, 2),
        "cnt": run_count,
        "sa": 1 if is_blocked(sensor_a) else 0,
        "sb": 1 if is_blocked(sensor_b) else 0,
        "hist": history,
    }
    return json.dumps(payload).encode("utf-8")


def apply_web_command(params):
    global scale_idx, line_idx, use_mph, sensor_distance_cm, mode, state, status_hint, need_redraw
    changed_cfg = False

    if "line" in params:
        try:
            li = int(params["line"])
            if 0 <= li < len(LINE_PRESETS):
                line_idx = li
                recalc_current_display()
                beep(2200 if line_idx == 1 else 1400, 40)
                changed_cfg = True
                need_redraw = True
        except Exception:
            pass

    if "scale" in params:
        try:
            idx = int(params["scale"])
            if 0 <= idx < len(SCALES):
                scale_idx = idx
                recalc_current_display()
                beep(1600, 30)
                changed_cfg = True
                need_redraw = True
        except Exception:
            pass

    if "unit" in params:
        u = params["unit"]
        if u in ("kmh", "mph"):
            use_mph = (u == "mph")
            beep(2100, 30)
            changed_cfg = True
            need_redraw = True

    if "dist" in params:
        try:
            d = float(params["dist"])
            if 2.0 <= d <= 200.0:
                sensor_distance_cm = d
                recalc_current_display()
                changed_cfg = True
                need_redraw = True
        except Exception:
            pass

    if "over" in params:
        try:
            o = float(params["over"])
            if 20.0 <= o <= 600.0:
                line_limits[line_idx] = o
                recalc_current_display()
                changed_cfg = True
                need_redraw = True
        except Exception:
            pass

    if "cal" in params:
        if mode == MODE_MEASURE:
            mode = MODE_CALIBRATE
            state = STATE_READY
            beep(2000, 60)
        else:
            mode = MODE_MEASURE
            state = STATE_READY
            status_hint = "READY"
            beep(1400, 60)
        need_redraw = True

    if "ready" in params:
        force_ready()
        beep(1900, 35)

    if "sim" in params:
        trigger_simulated_run()

    if "reset" in params:
        reset_measurements()
        beep(1200, 40)

    if changed_cfg:
        save_config()


def send_http_response(conn, content_type, body_bytes, status="200 OK"):
    header = (
        "HTTP/1.1 {}\r\n"
        "Content-Type: {}\r\n"
        "Content-Length: {}\r\n"
        "Cache-Control: no-store\r\n"
        "Connection: close\r\n\r\n"
    ).format(status, content_type, len(body_bytes)).encode("utf-8")
    conn.sendall(header)
    mv = memoryview(body_bytes)
    total = len(body_bytes)
    sent = 0
    while sent < total:
        chunk = mv[sent:sent + 1024]
        conn.sendall(chunk)
        sent += len(chunk)


def handle_http_once(srv, poller):
    events = poller.poll(0)
    if not events:
        return
    conn = None
    try:
        conn, _addr = srv.accept()
        conn.settimeout(0.8)
        req = conn.recv(512)
        if not req:
            return
        first_line = req.split(b"\r\n", 1)[0].decode("utf-8", "ignore")
        parts = first_line.split(" ")
        path = parts[1] if len(parts) >= 2 else "/"

        if path.startswith("/api/state"):
            send_http_response(conn, "application/json", build_state_json())
        elif path.startswith("/api/cmd"):
            apply_web_command(parse_query(path))
            send_http_response(conn, "application/json", b'{"ok":true}')
        elif path == "/favicon.ico":
            send_http_response(conn, "image/x-icon", b"", status="204 No Content")
        elif path == "/" or path.startswith("/index") or path.startswith("/?"):
            send_http_response(conn, "text/html; charset=utf-8", HTML_BYTES)
        else:
            send_http_response(conn, "text/plain", b"Not Found", status="404 Not Found")
    except Exception:
        pass
    finally:
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass
        gc.collect()


# =========================================================
# 11. 主迴圈
# =========================================================
def main():
    global state, mode, scale_idx, line_idx, use_mph
    global result_ready, last_transit_us, max_speed_kmh, run_count
    global last_is_overspeed, status_hint, clear_since_ms, need_redraw

    load_config()
    _ap, has_password = setup_wifi_ap()
    # ESP32 啟動 Wi-Fi AP 後會動到 ADC/RTC_IO，需重新致能 GPIO 36(VP) 數位輸入
    btn_b.init(Pin.IN)
    watcher_a = ButtonWatcher(btn_a)
    watcher_b = ButtonWatcher(btn_b)
    srv, poller = start_http_server()

    show_wifi_splash(has_password)
    beep(1500, 60)
    time.sleep_ms(50)
    beep(2000, 80)
    time.sleep_ms(2200)

    print("========================================")
    print("N 規模型雷射測速器 v1.3 (10秒冷卻+立即重置+雙速限版) 就緒")
    print("目前路線: {} (速限 {} km/h)".format(LINE_PRESETS[line_idx][1], get_current_limit()))
    print("按鈕初始電位: A(5)={} | B(36)={} (正常未按為 1)".format(btn_a.value(), btn_b.value()))
    print("手機連 Wi-Fi: {} | 網址: http://{}".format(WIFI_AP_SSID, WIFI_AP_IP))
    print("========================================")

    prev_state = -1
    last_calib_draw = 0
    need_redraw = True

    try:
        while True:
            now_ms = time.ticks_ms()

            handle_http_once(srv, poller)

            if result_ready:
                result_ready = False
                dt_us = time.ticks_diff(t_end_us, t_start_us)
                last_transit_us = dt_us
                run_count += 1

                scale_val, scale_label = SCALES[scale_idx]
                cur_lim = get_current_limit()
                line_cn = LINE_PRESETS[line_idx][1]
                kmh = calc_speed_kmh(dt_us, scale_val)
                if kmh > max_speed_kmh:
                    max_speed_kmh = kmh

                last_is_overspeed = kmh >= cur_lim
                clear_since_ms = None
                status_hint = "CD {}s".format((CLEAR_HOLD_MS + 999) // 1000)
                need_redraw = True

                history.insert(0, {
                    "id": run_count,
                    "dir": direction_str,
                    "dt_ms": round(dt_us / 1000.0, 1),
                    "kmh": round(kmh, 1),
                    "scale": scale_label.split(" ")[0],
                    "line": line_cn,
                    "lim": round(cur_lim, 0),
                    "over": last_is_overspeed,
                })
                if len(history) > MAX_HISTORY:
                    history.pop()

                print(
                    "[#{}] {} | {} | dt={:.1f}ms | {} => {:.1f} km/h (限{}){}".format(
                        run_count,
                        line_cn,
                        direction_str,
                        dt_us / 1000.0,
                        scale_label,
                        kmh,
                        int(cur_lim),
                        " [OVERSPEED!]" if last_is_overspeed else "",
                    )
                )
                update_leds_for_state()
                render_oled()
                beep_done(last_is_overspeed)

            if mode == MODE_MEASURE:
                if state in (STATE_TIMING_AB, STATE_TIMING_BA):
                    if state != prev_state:
                        status_hint = "TIMING"
                        need_redraw = True
                    if time.ticks_diff(now_ms, t_timing_start_ms) >= TIMING_TIMEOUT_MS:
                        state = STATE_READY
                        status_hint = "TIMEOUT"
                        print("[INFO] 單邊觸發逾時，自動重設回待命狀態。")
                        need_redraw = True

                elif state == STATE_COOLDOWN:
                    if not is_blocked(sensor_a) and not is_blocked(sensor_b):
                        if clear_since_ms is None:
                            clear_since_ms = now_ms
                        elif time.ticks_diff(now_ms, clear_since_ms) >= CLEAR_HOLD_MS:
                            state = STATE_READY
                            clear_since_ms = None
                            status_hint = "READY"
                            need_redraw = True
                        else:
                            cd_hint = "CD {}s".format(get_cooldown_rem_s())
                            if status_hint != cd_hint:
                                status_hint = cd_hint
                                need_redraw = True
                    else:
                        clear_since_ms = None
                        if status_hint != "TRAIN!":
                            status_hint = "TRAIN!"
                            need_redraw = True

            # 按鈕 A：短按切比例、雙擊切路線(在來線/新幹線)、長按切單位
            ev_a = watcher_a.poll()
            if ev_a == "short" and mode == MODE_MEASURE:
                scale_idx = (scale_idx + 1) % len(SCALES)
                recalc_current_display()
                save_config()
                beep(1600, 35)
                print("[CFG] 比例切換為:", SCALES[scale_idx][1])
                need_redraw = True
            elif ev_a == "double" and mode == MODE_MEASURE:
                line_idx = (line_idx + 1) % len(LINE_PRESETS)
                recalc_current_display()
                save_config()
                beep(2200 if line_idx == 1 else 1400, 45)
                print("[CFG] 路線切換為: {} (速限 {} km/h)".format(
                    LINE_PRESETS[line_idx][1], get_current_limit()))
                need_redraw = True
            elif ev_a == "long" and mode == MODE_MEASURE:
                use_mph = not use_mph
                save_config()
                beep(2200, 50)
                print("[CFG] 顯示單位切換為:", "mph" if use_mph else "km/h")
                need_redraw = True

            # 按鈕 B：冷卻/計時中短按=立即重置待命；待命中短按=歸零清除；雙擊模擬通過；長按校準模式
            ev_b = watcher_b.poll()
            if ev_b == "short" and mode == MODE_MEASURE:
                if state != STATE_READY:
                    force_ready()
                    beep(1900, 35)
                    print("[INFO] 已手動立即解除冷卻，回到 READY 待命。")
                else:
                    reset_measurements()
                    beep(1200, 40)
                    print("[INFO] 已歸零並清除紀錄。")
            elif ev_b == "double" and mode == MODE_MEASURE:
                trigger_simulated_run()
            elif ev_b == "long":
                if mode == MODE_MEASURE:
                    mode = MODE_CALIBRATE
                    state = STATE_READY
                    beep(2000, 80)
                    print("[MODE] 進入雷射對準校準模式")
                else:
                    mode = MODE_MEASURE
                    state = STATE_READY
                    status_hint = "READY"
                    beep(1400, 80)
                    print("[MODE] 退出校準模式")
                need_redraw = True

            if mode == MODE_CALIBRATE and time.ticks_diff(now_ms, last_calib_draw) >= 150:
                last_calib_draw = now_ms
                need_redraw = True

            if state != prev_state:
                prev_state = state
                update_leds_for_state()

            if need_redraw:
                update_leds_for_state()
                render_oled()
                need_redraw = False

            time.sleep_ms(10)

    except KeyboardInterrupt:
        print("\n[INFO] 程式已停止。")
    finally:
        sensor_a.irq(handler=None)
        sensor_b.irq(handler=None)
        try:
            srv.close()
        except Exception:
            pass
        buzzer.duty(0)
        buzzer.deinit()
        set_leds(0, 0, 0)


if __name__ == "__main__":
    main()
