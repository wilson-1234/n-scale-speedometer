"""
N 規模型火車雷射測速器 (EZ Start Kit+ / ESP32 MicroPython)
版本: v1.0 (單機測速版，後續 v1.1 將延伸加入 Wi-Fi 手機即時網頁儀表板)

硬體接線 (對照 ESP-WROOM-32 30-pin 與 EZ Start Kit+):
- 外接感測器 A (起點光敏二極體模組 LM393 DO) -> GPIO 32
- 外接感測器 B (終點光敏二極體模組 LM393 DO) -> GPIO 27
- 外接感測器 VCC / GND -> 3V3 / GND (務必接 3.3V)
- 外接雷射頭 A、B 電源 -> VIN (5V) / GND (通電常亮)
- 板載 OLED (SSD1306 128x64) -> SDA: GPIO 21, SCL: GPIO 22
- 板載按鈕 A -> GPIO 5  (短按切換比例 1:144 / 1:150 / 1:160；長按切換 km/h / mph)
- 板載按鈕 B -> GPIO 36 (短按歸零/清除最高速；長按進入/退出雷射對準校準模式；雙擊模擬列車通過)
- 板載 LED -> 紅: GPIO 16, 黃: GPIO 12, 綠: GPIO 13
- 板載蜂鳴器 -> GPIO 14
"""

from machine import Pin, PWM, SoftI2C
import time
import urandom

# =========================================================
# 1. 使用者可調參數區（裝機量測後請修改 SENSOR_DISTANCE_CM）
# =========================================================
SENSOR_DISTANCE_CM = 15.0    # A、B 兩道雷射光束之間的精確距離 (公分)

# LM393 光敏二極體模組被火車遮斷雷射時的 DO 電位：
# 大多數模組照到光時 DO=0，遮斷時 DO=1；若你的模組相反，請改為 0
SENSOR_BLOCKED_LEVEL = 1

# 超速警示門檻 (km/h)，超過時紅燈亮起並響兩聲
OVERSPEED_KMH = 160.0

# 防車廂縫隙重複誤觸發設定
CLEAR_HOLD_MS = 1200         # 測速完成後，A/B 須同時保持通光至少 1.2 秒才重新待命
TIMING_TIMEOUT_MS = 8000     # 單邊觸發後若超過 8 秒未達另一邊，自動逾時重設
MIN_TRANSIT_US = 10000       # 最短合理通過時間 10ms (過濾瞬時雜訊)

# 比例選項：(倍率, 顯示名稱)，預設第 0 項 1:144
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
PIN_BTN_B = 36               # GPIO 36 僅輸入，EZ Start Kit+ 已有外部上拉
PIN_LED_RED = 16
PIN_LED_YELLOW = 12
PIN_LED_GREEN = 13
PIN_BUZZER = 14
PIN_I2C_SDA = 21
PIN_I2C_SCL = 22

# =========================================================
# 3. 狀態機常數
# =========================================================
STATE_READY = 0              # 待命：等待車頭進入 A 或 B
STATE_TIMING_AB = 1          # 計時中：車頭已遮斷 A，等待遮斷 B
STATE_TIMING_BA = 2          # 計時中：車頭已遮斷 B，等待遮斷 A
STATE_COOLDOWN = 3           # 冷卻鎖定：等待整列車尾離開 A 與 B

MODE_MEASURE = 0             # 正常測速模式
MODE_CALIBRATE = 1           # 雷射對準校準模式

# =========================================================
# 4. 5x7 大字體點陣字型 (用於 OLED 放大顯示速度數字)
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
    """在 OLED 上繪製放大數字，無需額外字型檔。"""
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
# 依觸發準位啟用反相弱上/下拉，避免未接感測器時腳位浮空亂觸發或卡在冷卻狀態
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
        print("[WARN] 未偵測到 OLED，將僅於終端機輸出。")
except Exception as e:
    print("[WARN] OLED 初始化失敗:", e)


# =========================================================
# 6. 全域執行狀態與 IRQ 共享變數
# =========================================================
state = STATE_READY
mode = MODE_MEASURE
scale_idx = 0                # 預設 0 -> 1:144
use_mph = False              # 預設 km/h

t_start_us = 0
t_end_us = 0
t_timing_start_ms = 0
clear_since_ms = None
result_ready = False

direction_str = "--"
last_transit_us = None       # 保留原始通過時間，切換比例/單位時可即時重算顯示
max_speed_kmh = 0.0
run_count = 0
last_is_overspeed = False
status_hint = "READY"
need_redraw = True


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
# 7. 硬體中斷處理 (微秒級精準計時，防車廂縫隙重複觸發)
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
# 8. 速度計算與 OLED 畫面繪製
# =========================================================
def calc_speed_kmh(transit_us, scale_factor):
    if transit_us is None or transit_us <= 0:
        return 0.0
    dist_m = SENSOR_DISTANCE_CM / 100.0
    dt_s = transit_us / 1000000.0
    model_mps = dist_m / dt_s
    return model_mps * 3.6 * scale_factor


def format_display_speed(kmh):
    val = kmh * 0.621371 if use_mph else kmh
    if val >= 100.0:
        return "{:.0f}".format(val)
    return "{:.1f}".format(val)


def update_leds_for_state():
    if mode == MODE_CALIBRATE:
        a_blk = is_blocked(sensor_a)
        b_blk = is_blocked(sensor_b)
        if not a_blk and not b_blk:
            set_leds(0, 0, 1)   # 兩邊都對準 -> 綠燈
        else:
            set_leds(1, 0, 0)   # 任一邊未對準/被遮斷 -> 紅燈
        return

    if state == STATE_READY:
        set_leds(1 if last_is_overspeed else 0, 0, 1)
    elif state in (STATE_TIMING_AB, STATE_TIMING_BA):
        set_leds(0, 1, 0)       # 計時中 -> 黃燈
    elif state == STATE_COOLDOWN:
        set_leds(1 if last_is_overspeed else 0, 1, 0)  # 等待車尾離開 -> 黃燈 (超速加亮紅燈)


def render_oled():
    if oled is None:
        return
    oled.fill(0)

    if mode == MODE_CALIBRATE:
        a_blk = is_blocked(sensor_a)
        b_blk = is_blocked(sensor_b)
        oled.text("LASER ALIGN MODE", 0, 0)
        oled.hline(0, 11, 128, 1)
        oled.text("A(32): " + ("BLOCKED" if a_blk else "OK [OK]"), 0, 20)
        oled.text("B(27): " + ("BLOCKED" if b_blk else "OK [OK]"), 0, 34)
        oled.text("Hold B to Exit", 0, 54)
        oled.show()
        return

    scale_val, scale_label = SCALES[scale_idx]
    unit_str = "mph" if use_mph else "km/h"

    # 上方狀態列：比例與行進方向
    oled.text(scale_label, 0, 0)
    oled.text(direction_str, 94, 0)
    oled.hline(0, 10, 128, 1)

    # 中央大數字區：時速
    if last_transit_us is None:
        draw_big_text(oled, "---", 10, 20, scale=3)
    else:
        kmh = calc_speed_kmh(last_transit_us, scale_val)
        spd_text = format_display_speed(kmh)
        # 依字數自動微調縮放與置中
        scale_sz = 3 if len(spd_text) <= 4 else 2
        y_pos = 19 if scale_sz == 3 else 23
        draw_big_text(oled, spd_text, 4, y_pos, scale=scale_sz)

    # 右側單位與超速標記
    oled.text(unit_str, 94, 33)
    if last_is_overspeed:
        oled.text("FAST!", 90, 18)

    # 下方資訊列：最高速與狀態
    oled.hline(0, 48, 128, 1)
    max_val = max_speed_kmh * 0.621371 if use_mph else max_speed_kmh
    oled.text("MAX:{:.0f}".format(max_val), 0, 54)
    oled.text(status_hint, 74, 54)
    oled.show()


# =========================================================
# 9. 按鈕事件偵測（防彈跳 + 短按 / 長按 / 雙擊）
# =========================================================
class ButtonWatcher:
    def __init__(self, pin, long_ms=700, dbl_ms=320):
        self.pin = pin
        self.long_ms = long_ms
        self.dbl_ms = dbl_ms
        self.raw = pin.value()
        self.stable = self.raw
        self.changed_at = time.ticks_ms()
        self.press_at = 0
        self.long_fired = False
        self.click_count = 0
        self.last_release_at = 0

    def poll(self):
        """回傳 None / 'short' / 'double' / 'long'"""
        now = time.ticks_ms()
        val = self.pin.value()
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

        # 檢查長按
        if self.stable == 0 and not self.long_fired:
            if time.ticks_diff(now, self.press_at) >= self.long_ms:
                self.long_fired = True
                self.click_count = 0
                return "long"

        # 檢查單擊 / 雙擊結算
        if self.click_count > 0 and self.stable == 1:
            if self.click_count >= 2:
                self.click_count = 0
                return "double"
            if time.ticks_diff(now, self.last_release_at) >= self.dbl_ms:
                self.click_count = 0
                return "short"

        return None


def trigger_simulated_run():
    """免外接感測器測試：隨機模擬一趟 60~190 km/h 的列車通過。"""
    global state, t_start_us, t_end_us, direction_str, result_ready
    scale_val = SCALES[scale_idx][0]
    sim_kmh = 60 + (urandom.getrandbits(8) % 131)  # 60 ~ 190 km/h
    dist_m = SENSOR_DISTANCE_CM / 100.0
    model_mps = sim_kmh / (3.6 * scale_val)
    sim_us = int((dist_m / model_mps) * 1000000)

    direction_str = "A->B" if (urandom.getrandbits(1) == 0) else "B->A"
    t_start_us = 0
    t_end_us = sim_us
    result_ready = True
    state = STATE_COOLDOWN
    print("[SIM] 模擬列車通過 ({}, dt={} ms)".format(direction_str, sim_us // 1000))


# =========================================================
# 10. 主迴圈
# =========================================================
def main():
    global state, mode, scale_idx, use_mph
    global result_ready, last_transit_us, max_speed_kmh, run_count
    global last_is_overspeed, status_hint, clear_since_ms, need_redraw, direction_str

    watcher_a = ButtonWatcher(btn_a)
    watcher_b = ButtonWatcher(btn_b)

    print("========================================")
    print("N 規模型雷射測速器 v1.0 啟動完成")
    print("預設比例: {} | 光閘距離: {} cm".format(SCALES[scale_idx][1], SENSOR_DISTANCE_CM))
    print("操作說明:")
    print("  按鈕 A 短按: 切換比例 (1:144 / 1:150 / 1:160)")
    print("  按鈕 A 長按: 切換單位 (km/h <-> mph)")
    print("  按鈕 B 短按: 歸零 / 清除最高速")
    print("  按鈕 B 長按: 進入/退出 雷射對準校準模式")
    print("  按鈕 B 雙擊: 模擬列車通過 (免外接感測器測試)")
    print("========================================")

    beep(1500, 60)
    time.sleep_ms(50)
    beep(2000, 80)

    prev_state = -1
    last_calib_draw = 0

    try:
        while True:
            now_ms = time.ticks_ms()

            # --- 1. 處理測速完成結果 ---
            if result_ready:
                result_ready = False
                dt_us = time.ticks_diff(t_end_us, t_start_us)
                last_transit_us = dt_us
                run_count += 1

                scale_val, scale_label = SCALES[scale_idx]
                kmh = calc_speed_kmh(dt_us, scale_val)
                if kmh > max_speed_kmh:
                    max_speed_kmh = kmh

                last_is_overspeed = kmh >= OVERSPEED_KMH
                status_hint = "WAIT..."
                clear_since_ms = None
                need_redraw = True

                print(
                    "[#{}] {} | dt={:.1f}ms | {} => {:.1f} km/h ({:.1f} mph){}".format(
                        run_count,
                        direction_str,
                        dt_us / 1000.0,
                        scale_label,
                        kmh,
                        kmh * 0.621371,
                        " [OVERSPEED!]" if last_is_overspeed else "",
                    )
                )
                update_leds_for_state()
                render_oled()
                beep_done(last_is_overspeed)

            # --- 2. 狀態機逾時與冷卻解鎖 ---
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
                    # 必須 A、B 兩側都無遮斷連續達 CLEAR_HOLD_MS，才解鎖回 READY
                    if not is_blocked(sensor_a) and not is_blocked(sensor_b):
                        if clear_since_ms is None:
                            clear_since_ms = now_ms
                        elif time.ticks_diff(now_ms, clear_since_ms) >= CLEAR_HOLD_MS:
                            state = STATE_READY
                            clear_since_ms = None
                            status_hint = "READY"
                            need_redraw = True
                    else:
                        # 還有車廂通過中，重設通光計時
                        clear_since_ms = None

            # --- 3. 處理按鈕 A (比例 / 單位) ---
            ev_a = watcher_a.poll()
            if ev_a == "short" and mode == MODE_MEASURE:
                scale_idx = (scale_idx + 1) % len(SCALES)
                # 切換比例後同步重算最高速與目前顯示
                if last_transit_us is not None:
                    new_kmh = calc_speed_kmh(last_transit_us, SCALES[scale_idx][0])
                    last_is_overspeed = new_kmh >= OVERSPEED_KMH
                    if new_kmh > max_speed_kmh:
                        max_speed_kmh = new_kmh
                beep(1600, 35)
                print("[CFG] 比例切換為:", SCALES[scale_idx][1])
                need_redraw = True
            elif ev_a == "long" and mode == MODE_MEASURE:
                use_mph = not use_mph
                beep(2200, 50)
                print("[CFG] 顯示單位切換為:", "mph" if use_mph else "km/h")
                need_redraw = True

            # --- 4. 處理按鈕 B (歸零 / 模擬測試 / 校準模式) ---
            ev_b = watcher_b.poll()
            if ev_b == "short" and mode == MODE_MEASURE:
                state = STATE_READY
                last_transit_us = None
                max_speed_kmh = 0.0
                direction_str = "--"
                last_is_overspeed = False
                status_hint = "READY"
                clear_since_ms = None
                beep(1200, 40)
                print("[INFO] 已歸零並清除最高速紀錄。")
                need_redraw = True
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
                    print("[MODE] 退出校準模式，返回測速")
                need_redraw = True

            # --- 5. 更新 LED 與 OLED ---
            if mode == MODE_CALIBRATE and time.ticks_diff(now_ms, last_calib_draw) >= 120:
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
        buzzer.duty(0)
        buzzer.deinit()
        set_leds(0, 0, 0)


if __name__ == "__main__":
    main()
