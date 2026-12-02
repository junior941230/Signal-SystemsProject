# -*- coding: utf-8 -*-
"""Arduino 紅外光脈搏信號：即時濾波與心率計算。

讀取 analogread.ino 送來的資料（每行 micros,adc，100 Hz），並且：
  - 用 0.5–5 Hz 的 Butterworth 帶通濾波去掉直流、基線飄移和高頻雜訊
    （濾波器一筆一筆處理並保留狀態，適合即時使用）
  - 在濾波後的訊號上找波峰，以最近 8 秒內波峰間隔的中位數算出心率（BPM）
  - 上圖畫原始訊號，下圖畫濾波後訊號並標出偵測到的波峰
  - ADC 持續大於 1000 時判定手指沒放上去，暫停心率計算；
    手指放上後重設濾波器，並等訊號穩定幾秒才開始算心率

用法：
    uv run python pulse_hr.py            # 自動尋找 Arduino 序列埠
    uv run python pulse_hr.py COM6       # 指定序列埠
    uv run python pulse_hr.py --demo     # 不接 Arduino，用模擬的 72 BPM 訊號測試
                                         # （每 20 秒有 3 秒模擬手指沒放上去）
"""
import argparse
import sys
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import butter, find_peaks, sosfilt, sosfilt_zi

# ===== 參數設定 =====
FS = 100.0              # 取樣率（Hz），與 analogread.ino 的 SAMPLE_US 對應
WIN_SEC = 5.0           # 畫面顯示幾秒
HR_SEC = 8.0            # 心率用最近幾秒的資料計算
BAND = (0.5, 5.0)       # 帶通範圍（Hz），約 30–300 BPM
FILTER_ORDER = 2
MAX_BPM = 180           # 兩個波峰至少相隔 60/MAX_BPM 秒
NO_FINGER_ADC = 1000    # ADC 大於這個值表示手指沒放上去
NO_FINGER_SEC = 0.5     # 持續這麼久才切換「有手指／沒手指」，避免偶發的一兩筆誤判
SETTLE_SEC = 2.0        # 手指放上後等這麼久（濾波器與訊號穩定）才開始算心率

BUF_LEN = int(FS * max(WIN_SEC, HR_SEC))


# ===== 資料來源 =====
def find_port():
    """列出所有序列埠，優先回傳說明裡像 Arduino 或 USB 轉序列的那一個。"""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    if not ports:
        sys.exit("找不到序列埠；請檢查 Arduino 的 USB 線是否接好。")
    keywords = ("arduino", "ch340", "ch910", "usb")
    arduino_like = [p for p in ports
                    if any(k in (p.description or "").lower() for k in keywords)]
    port = (arduino_like or ports)[0].device
    print("可用的序列埠：" + "、".join(f"{p.device}（{p.description}）" for p in ports))
    print(f"自動選用序列埠：{port}；選錯時請在指令後面加上埠號，例如 COM6")
    return port


def serial_source(port):
    """讀取 ``micros,adc``，產生 (秒, ADC)；暫時沒有資料時產生 None。"""
    import serial

    ser = serial.Serial(port, 115200, timeout=0.2)
    # 開啟序列埠會讓 Arduino 重新啟動：等它開機，再清掉殘留與第一行不完整的資料。
    time.sleep(2.0)
    ser.reset_input_buffer()
    ser.readline()
    previous_tick = None
    elapsed = 0.0
    try:
        while True:
            raw = ser.readline().decode("ascii", errors="ignore").strip()
            if not raw:
                yield None
                continue
            try:
                tick_text, adc_text = raw.split(",")
                tick, adc = int(tick_text), int(adc_text)
                if not 0 <= adc <= 1023:
                    raise ValueError
            except ValueError:
                continue
            if previous_tick is not None:
                dt_us = (tick - previous_tick) % 2**32   # micros() 回捲時差值仍正確
                elapsed += dt_us / 1e6 if 0 < dt_us < 1_000_000 else 1.0 / FS
            previous_tick = tick
            yield elapsed, adc
    finally:
        ser.close()


def demo_source(bpm=72.0):
    """模擬脈搏訊號：脈波 + 基線飄移 + 雜訊，以真實時間的速度產生。
    每 20 秒的前 3 秒模擬手指沒放上去（ADC 約 1015）。"""
    rng = np.random.default_rng(0)
    n = 0
    t0 = time.perf_counter()
    while True:
        due = int((time.perf_counter() - t0) * FS)
        if n >= due:
            yield None
            time.sleep(0.005)
            continue
        t = n / FS
        phase = (t * bpm / 60.0) % 1.0
        pulse = 40 * np.exp(-((phase - 0.2) / 0.06) ** 2) \
            + 15 * np.exp(-((phase - 0.45) / 0.08) ** 2)
        drift = 30 * np.sin(2 * np.pi * 0.1 * t)
        adc = int(np.clip(500 + pulse + drift + rng.normal(0, 3), 0, 1023))
        if t % 20 < 3:           # 每 20 秒的前 3 秒模擬手指沒放上去
            adc = int(np.clip(1015 + rng.normal(0, 2), 0, 1023))
        n += 1
        yield t, adc


# ===== 訊號處理 =====
class RealtimeBandpass:
    """一筆一筆處理的帶通濾波器，保留濾波器狀態，所以可以接續處理串流資料。"""

    def __init__(self, fs=FS, band=BAND, order=FILTER_ORDER):
        self.sos = butter(order, band, btype="bandpass", fs=fs, output="sos")
        self.zi = None

    def reset(self):
        """下一筆資料會重新初始化狀態（例如手指剛放上去，訊號大幅跳動時）。"""
        self.zi = None

    def __call__(self, x):
        if self.zi is None:
            # 以第一筆數值初始化狀態，避免一開始出現很大的暫態
            self.zi = sosfilt_zi(self.sos) * x
        y, self.zi = sosfilt(self.sos, [x], zi=self.zi)
        return y[0]


class FingerDetector:
    """依 ADC 判斷手指有沒有放上去：持續 NO_FINGER_SEC 秒都大於 / 都不大於門檻才切換。"""

    def __init__(self):
        self.on = False          # 目前是否有手指
        self.since = None        # 手指這次放上去的時間
        self.run_high = None     # 目前這段「連續偏高」的起點
        self.run_low = None      # 目前這段「連續正常」的起點

    def update(self, t, adc):
        """更新狀態；回傳 True 表示這一筆是新一段正常訊號的開頭（可以重設濾波器）。"""
        new_low_run = False
        if adc > NO_FINGER_ADC:
            self.run_low = None
            if self.run_high is None:
                self.run_high = t
            if self.on and t - self.run_high >= NO_FINGER_SEC:
                self.on = False
                print(f"t={t:6.1f}s  手指移開了")
        else:
            self.run_high = None
            if self.run_low is None:
                self.run_low = t
                new_low_run = not self.on
            if not self.on and t - self.run_low >= NO_FINGER_SEC:
                self.on = True
                self.since = self.run_low
                print(f"t={t:6.1f}s  偵測到手指")
        return new_low_run


def detect_peaks(t, y, fs=FS):
    """在濾波後的訊號上找脈搏波峰，回傳波峰的索引。"""
    if len(y) < fs:
        return np.array([], dtype=int)
    spread = np.percentile(y, 95) - np.percentile(y, 5)
    if spread <= 0:
        return np.array([], dtype=int)
    peaks, _ = find_peaks(y, distance=int(fs * 60 / MAX_BPM), prominence=0.3 * spread)
    return peaks


def heart_rate(t_peaks):
    """以波峰間隔的中位數算 BPM；波峰太少時回傳 None。"""
    if len(t_peaks) < 3:
        return None
    intervals = np.diff(t_peaks)
    intervals = intervals[(intervals > 60 / MAX_BPM) & (intervals < 60 / 30)]
    if len(intervals) < 2:
        return None
    return 60.0 / np.median(intervals)


# ===== 主程式 =====
def parse_args():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", nargs="?", help="序列埠；省略時自動尋找")
    parser.add_argument("--demo", action="store_true", help="使用模擬訊號，不需要 Arduino")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.demo:
        source = demo_source()
    else:
        source = serial_source(args.port or find_port())

    bandpass = RealtimeBandpass()
    finger = FingerDetector()
    ts = deque(maxlen=BUF_LEN)
    raw = deque(maxlen=BUF_LEN)
    filt = deque(maxlen=BUF_LEN)

    fig, (ax_raw, ax_f) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    line_raw, = ax_raw.plot([], [], "b-", lw=1.0)
    line_f, = ax_f.plot([], [], "r-", lw=1.0)
    dots, = ax_f.plot([], [], "ko", ms=5)
    ax_raw.set_ylabel("ADC value")
    ax_raw.set_title("Raw signal")
    ax_f.set_ylabel("filtered")
    ax_f.set_xlabel("t [s]")
    ax_f.set_title(f"Band-pass {BAND[0]}-{BAND[1]} Hz")
    for ax in (ax_raw, ax_f):
        ax.grid(True)
    hr_text = fig.suptitle("HR: -- BPM", fontsize=14)
    fig.tight_layout()
    plt.show(block=False)

    print("plotting data...（關閉視窗或按 Ctrl-C 結束）")
    last_print = 0.0
    try:
        while plt.fignum_exists(fig.number):
            for _ in range(10):
                sample = next(source)
                if sample is None:
                    break
                t, adc = sample
                if finger.update(t, adc):
                    bandpass.reset()     # 手指剛放上：避免訊號從 1000 多掉下來造成濾波暫態
                ts.append(t)
                raw.append(adc)
                filt.append(bandpass(adc))

            if len(ts) > 1:
                t = np.fromiter(ts, float)
                r = np.fromiter(raw, float)
                f = np.fromiter(filt, float)

                # 心率：只用手指放上 SETTLE_SEC 秒之後、最近 HR_SEC 秒的濾波訊號
                if finger.on:
                    start = max(t[-1] - HR_SEC, finger.since + SETTLE_SEC)
                    idx = np.flatnonzero(t >= start)
                else:
                    idx = np.array([], dtype=int)
                peaks = idx[detect_peaks(t[idx], f[idx])] if len(idx) else idx
                bpm = heart_rate(t[peaks])

                # 畫面只顯示最近 WIN_SEC 秒
                show = t >= t[-1] - WIN_SEC
                line_raw.set_data(t[show], r[show])
                line_f.set_data(t[show], f[show])
                pk = peaks[t[peaks] >= t[-1] - WIN_SEC]
                dots.set_data(t[pk], f[pk])
                x0 = t[show][0]
                ax_f.set_xlim(x0, max(x0 + WIN_SEC, t[-1]))
                ax_raw.set_ylim(r[show].min() - 5, r[show].max() + 5)
                fmin, fmax = f[show].min(), f[show].max()
                pad = 0.1 * (fmax - fmin) + 1e-6
                ax_f.set_ylim(fmin - pad, fmax + pad)

                if not finger.on:
                    label, color, status = "No finger - place finger on sensor", "red", "沒有手指"
                elif bpm is None:
                    label, color, status = "HR: -- BPM (measuring...)", "black", "量測中"
                else:
                    label, color, status = f"HR: {bpm:.0f} BPM", "black", f"{bpm:.0f} BPM"
                hr_text.set_text(label)
                hr_text.set_color(color)

                if t[-1] - last_print >= 2.0:
                    last_print = t[-1]
                    print(f"t={t[-1]:6.1f}s  HR={status}")

                fig.canvas.draw()
            fig.canvas.flush_events()
    except (KeyboardInterrupt, StopIteration):
        print("\nexiting")
    finally:
        source.close()


if __name__ == "__main__":
    main()
