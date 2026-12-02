# -*- coding: utf-8 -*-
"""Arduino 紅外光脈搏信號：即時濾波與心率計算。

讀取 analogread.ino 送來的資料（每行 micros,adc，100 Hz），並且：
  - 用 0.5–5 Hz 的 Butterworth 帶通濾波去掉直流、基線飄移和高頻雜訊
    （濾波器一筆一筆處理並保留狀態，適合即時使用）
  - 在濾波後的訊號上找波峰，以最近 8 秒內波峰間隔的中位數算出心率（BPM）
  - 上圖畫原始訊號，下圖畫濾波後訊號並標出偵測到的波峰
  - ADC 持續大於 1000 時判定手指沒放上去，暫停心率計算；
    手指放上後重設濾波器，並等訊號穩定幾秒才開始算心率

用法（先 conda activate lesson10）：
    python pulse_hr.py            # 自動尋找 Arduino 序列埠
    python pulse_hr.py COM6       # 指定序列埠
    python pulse_hr.py --demo     # 不接 Arduino，用模擬的 72 BPM 訊號測試
                                  # （每 20 秒有 3 秒模擬手指沒放上去）
"""
# ---------------------------------------------------------------------------
# 整體資料流程：
#
#   資料來源（serial_source 或 demo_source）
#       │  每次產生一筆 (時間秒數, ADC 值)，暫時沒資料時產生 None
#       ▼
#   FingerDetector ── 判斷手指有沒有放上去；剛放上去時通知重設濾波器
#       ▼
#   RealtimeBandpass ── 一筆進、一筆出的帶通濾波
#       ▼
#   環形緩衝區 ts / raw / filt（deque，只保留最近 BUF_LEN 筆）
#       ▼
#   detect_peaks → heart_rate ── 在最近 HR_SEC 秒的濾波訊號上找波峰、算 BPM
#       ▼
#   matplotlib 即時更新兩張圖與標題上的心率
# ---------------------------------------------------------------------------
import argparse
import sys
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import butter, find_peaks, sosfilt, sosfilt_zi

# ===== 參數設定 =====
# 想調整行為時，通常只需要改這一區。
FS = 100.0              # 取樣率（Hz），與 analogread.ino 的 SAMPLE_US 對應
WIN_SEC = 5.0           # 畫面顯示幾秒
HR_SEC = 8.0            # 心率用最近幾秒的資料計算（越長越穩定，但對心率變化反應越慢）
BAND = (0.5, 5.0)       # 帶通範圍（Hz），約 30–300 BPM
                        #   下限 0.5 Hz：去掉直流成分與呼吸、手指移動造成的緩慢基線飄移
                        #   上限 5 Hz：保留脈搏波形的主要諧波，濾掉電源與量化等高頻雜訊
FILTER_ORDER = 2        # Butterworth 階數；帶通濾波器實際是 2×階數 = 4 階
MAX_BPM = 180           # 兩個波峰至少相隔 60/MAX_BPM 秒
NO_FINGER_ADC = 1000    # ADC 大於這個值表示手指沒放上去
                        #   （沒有手指擋光時光電晶體接近飽和，讀值會貼近 1023）
NO_FINGER_SEC = 0.5     # 持續這麼久才切換「有手指／沒手指」，避免偶發的一兩筆誤判
SETTLE_SEC = 2.0        # 手指放上後等這麼久（濾波器與訊號穩定）才開始算心率

# 緩衝區長度：要同時夠畫面顯示（WIN_SEC）和心率計算（HR_SEC）使用，取兩者較長者。
# 100 Hz × 8 秒 = 800 筆。
BUF_LEN = int(FS * max(WIN_SEC, HR_SEC))


# ===== 資料來源 =====
# 兩種資料來源都寫成 generator，介面相同：
#   - 有新資料時 yield (t, adc)，t 是從開始量測起算的秒數
#   - 暫時沒有資料時 yield None，讓主迴圈有機會去更新畫面，不會卡住
# 這樣主程式不需要知道資料是真的從 Arduino 來，還是模擬出來的。

def find_port():
    """列出所有序列埠，優先回傳說明裡像 Arduino 或 USB 轉序列的那一個。"""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    if not ports:
        sys.exit("找不到序列埠；請檢查 Arduino 的 USB 線是否接好。")
    # 原廠 Arduino 的說明通常含 "Arduino"；相容板常用 CH340 等 USB 轉序列晶片。
    keywords = ("arduino", "ch340", "ch910", "usb")
    arduino_like = [p for p in ports
                    if any(k in (p.description or "").lower() for k in keywords)]
    # 有符合關鍵字的就取第一個，否則退而求其次，取所有序列埠中的第一個。
    port = (arduino_like or ports)[0].device
    print("可用的序列埠：" + "、".join(f"{p.device}（{p.description}）" for p in ports))
    print(f"自動選用序列埠：{port}；選錯時請在指令後面加上埠號，例如 COM6")
    return port


def serial_source(port):
    """讀取 ``micros,adc``，產生 (秒, ADC)；暫時沒有資料時產生 None。"""
    import serial

    # 鮑率要和 Arduino 程式裡的 Serial.begin(115200) 一致。
    # timeout=0.2：readline() 最多等 0.2 秒，沒等到完整一行就回傳空字串。
    ser = serial.Serial(port, 115200, timeout=0.2)
    # 開啟序列埠會讓 Arduino 重新啟動：等它開機，再清掉殘留與第一行不完整的資料。
    time.sleep(2.0)
    ser.reset_input_buffer()
    ser.readline()
    previous_tick = None     # 上一筆的 micros() 值
    elapsed = 0.0            # 從第一筆資料起累計經過的秒數
    try:
        while True:
            raw = ser.readline().decode("ascii", errors="ignore").strip()
            if not raw:
                # 逾時沒讀到資料：回報「暫時沒資料」，讓主迴圈先去更新畫面。
                yield None
                continue
            try:
                # 預期格式為 "1234567,512"：Arduino 的 micros() 時間戳記, ADC 讀值
                tick_text, adc_text = raw.split(",")
                tick, adc = int(tick_text), int(adc_text)
                if not 0 <= adc <= 1023:      # Arduino UNO 的 ADC 是 10 位元
                    raise ValueError
            except ValueError:
                # 傳輸中斷或雜訊造成的壞資料（欄位數不對、不是數字、超出範圍）直接丟掉。
                continue
            if previous_tick is not None:
                # 用 Arduino 自己的時間戳記算時間間隔，而不是用電腦收到資料的時間，
                # 因為 USB 傳輸會一批一批送到，電腦端的時間不均勻。
                # micros() 是 32 位元無號整數，大約 71.6 分鐘會回捲到 0；
                # 對 2**32 取餘數後，即使跨過回捲點，差值仍然正確。
                dt_us = (tick - previous_tick) % 2**32   # micros() 回捲時差值仍正確
                # 間隔不合理（0 或超過 1 秒，例如資料遺失）時，改用理想取樣間隔 1/FS。
                elapsed += dt_us / 1e6 if 0 < dt_us < 1_000_000 else 1.0 / FS
            previous_tick = tick
            yield elapsed, adc
    finally:
        # 主程式結束時會呼叫 source.close()，觸發這裡，確保序列埠被關閉。
        ser.close()


def demo_source(bpm=72.0):
    """模擬脈搏訊號：脈波 + 基線飄移 + 雜訊，以真實時間的速度產生。
    每 20 秒的前 3 秒模擬手指沒放上去（ADC 約 1015）。"""
    rng = np.random.default_rng(0)     # 固定亂數種子，每次執行的雜訊都一樣，方便重現
    n = 0                              # 已經產生的樣本數
    t0 = time.perf_counter()
    while True:
        # 依照真實經過的時間，計算「到現在為止應該產生幾筆」；
        # 已經追上進度就先 yield None 並小睡一下，模擬 100 Hz 的即時資料。
        due = int((time.perf_counter() - t0) * FS)
        if n >= due:
            yield None
            time.sleep(0.005)
            continue
        t = n / FS
        # phase：目前在一次心跳週期中的位置（0～1）
        phase = (t * bpm / 60.0) % 1.0
        # 用兩個高斯波形模擬一次脈搏：
        #   phase 0.2 的大峰是收縮期主波，phase 0.45 的小峰模擬重搏波（dicrotic wave）
        pulse = 40 * np.exp(-((phase - 0.2) / 0.06) ** 2) \
            + 15 * np.exp(-((phase - 0.45) / 0.08) ** 2)
        # 0.1 Hz 的正弦波模擬呼吸等造成的緩慢基線飄移（會被帶通濾波器的 0.5 Hz 下限去掉）
        drift = 30 * np.sin(2 * np.pi * 0.1 * t)
        # 基準值 500 + 脈波 + 飄移 + 標準差 3 的高斯雜訊，再限制在 ADC 範圍 0～1023 內
        adc = int(np.clip(500 + pulse + drift + rng.normal(0, 3), 0, 1023))
        if t % 20 < 3:           # 每 20 秒的前 3 秒模擬手指沒放上去
            adc = int(np.clip(1015 + rng.normal(0, 2), 0, 1023))
        n += 1
        yield t, adc


# ===== 訊號處理 =====
class RealtimeBandpass:
    """一筆一筆處理的帶通濾波器，保留濾波器狀態，所以可以接續處理串流資料。"""

    def __init__(self, fs=FS, band=BAND, order=FILTER_ORDER):
        # 以 SOS（second-order sections，串接的二階節）形式設計濾波器。
        # 比起傳統的 b, a 係數，SOS 在數值上更穩定，低截止頻率時也不容易出問題。
        self.sos = butter(order, band, btype="bandpass", fs=fs, output="sos")
        # zi：濾波器內部狀態（延遲單元裡存的值）。
        # 每筆資料處理完都把狀態存下來，下一筆接著用，效果等同一次濾整段訊號。
        self.zi = None

    def reset(self):
        """下一筆資料會重新初始化狀態（例如手指剛放上去，訊號大幅跳動時）。"""
        self.zi = None

    def __call__(self, x):
        if self.zi is None:
            # 以第一筆數值初始化狀態，避免一開始出現很大的暫態
            # sosfilt_zi 算出「輸入一直是 1 時」的穩態狀態，乘上 x 就是「輸入一直是 x」的穩態，
            # 等於假設在這之前訊號一直維持在 x，濾波器就不會把第一筆當成突然的跳變。
            self.zi = sosfilt_zi(self.sos) * x
        # 只濾一筆資料：輸入長度 1 的陣列，傳入上次的狀態，同時取回新的狀態。
        y, self.zi = sosfilt(self.sos, [x], zi=self.zi)
        return y[0]


class FingerDetector:
    """依 ADC 判斷手指有沒有放上去：持續 NO_FINGER_SEC 秒都大於 / 都不大於門檻才切換。"""
    # 這是一個帶「去彈跳」（debounce）的狀態機：
    #   - 讀值偏高（> NO_FINGER_ADC）持續 NO_FINGER_SEC 秒 → 切換為「沒手指」
    #   - 讀值正常（≤ NO_FINGER_ADC）持續 NO_FINGER_SEC 秒 → 切換為「有手指」
    # 只要中途有一筆讀值越過門檻，對應的計時就重來，所以短暫的雜訊不會造成狀態跳動。

    def __init__(self):
        self.on = False          # 目前是否有手指
        self.since = None        # 手指這次放上去的時間
        self.run_high = None     # 目前這段「連續偏高」的起點
        self.run_low = None      # 目前這段「連續正常」的起點

    def update(self, t, adc):
        """更新狀態；回傳 True 表示這一筆是新一段正常訊號的開頭（可以重設濾波器）。"""
        new_low_run = False
        if adc > NO_FINGER_ADC:
            # 讀值偏高：中斷「連續正常」的計時，開始或延續「連續偏高」的計時。
            self.run_low = None
            if self.run_high is None:
                self.run_high = t
            if self.on and t - self.run_high >= NO_FINGER_SEC:
                self.on = False
                print(f"t={t:6.1f}s  手指移開了")
        else:
            # 讀值正常：中斷「連續偏高」的計時，開始或延續「連續正常」的計時。
            self.run_high = None
            if self.run_low is None:
                self.run_low = t
                # 在「沒手指」狀態下出現第一筆正常值，代表手指可能剛放上去。
                # 這時就回傳 True 讓主程式重設濾波器（不等 0.5 秒確認），
                # 這樣濾波器是從正常的讀值開始，而不是從 1000 多的讀值一路掉下來。
                new_low_run = not self.on
            if not self.on and t - self.run_low >= NO_FINGER_SEC:
                self.on = True
                # 手指放上的時間記為這段正常訊號的「起點」，而不是確認的這一刻，
                # 主程式再從這個時間加上 SETTLE_SEC 才開始算心率。
                self.since = self.run_low
                print(f"t={t:6.1f}s  偵測到手指")
        return new_low_run


def detect_peaks(t, y, fs=FS):
    """在濾波後的訊號上找脈搏波峰，回傳波峰的索引。"""
    # 資料不到 1 秒，連一次完整心跳都可能不到，不找。
    if len(y) < fs:
        return np.array([], dtype=int)
    # 用第 95 與第 5 百分位數的差估計訊號振幅；
    # 比 max - min 更不受少數極端值（例如手指晃動造成的尖峰）影響。
    spread = np.percentile(y, 95) - np.percentile(y, 5)
    if spread <= 0:
        return np.array([], dtype=int)
    # find_peaks 的兩個條件：
    #   distance：兩個波峰至少相隔幾筆樣本，對應心率上限 MAX_BPM
    #             （100 Hz、180 BPM → 至少隔 33 筆），避免把一次心跳裡的小波動當成兩個峰
    #   prominence：波峰要比周圍低點高出振幅的 30% 以上，排除重搏波和雜訊造成的小峰
    peaks, _ = find_peaks(y, distance=int(fs * 60 / MAX_BPM), prominence=0.3 * spread)
    return peaks


def heart_rate(t_peaks):
    """以波峰間隔的中位數算 BPM；波峰太少時回傳 None。"""
    if len(t_peaks) < 3:
        return None
    # 相鄰波峰的時間差，就是每一次心跳的週期（秒），也稱為 RR 間期。
    intervals = np.diff(t_peaks)
    # 只保留落在 30～MAX_BPM BPM 範圍內的間隔；
    # 漏抓一個波峰（間隔變兩倍）或多抓一個（間隔變一半）造成的異常值會被排除。
    intervals = intervals[(intervals > 60 / MAX_BPM) & (intervals < 60 / 30)]
    if len(intervals) < 2:
        return None
    # 用中位數而不是平均：就算還有少數錯誤的間隔，也不太會影響結果。
    return 60.0 / np.median(intervals)


# ===== 主程式 =====
def parse_args():
    # 直接用模組最上面的 docstring 當作 --help 的說明文字；
    # RawDescriptionHelpFormatter 保留原本的換行與縮排。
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
    # 三個等長的環形緩衝區：時間、原始 ADC、濾波後數值。
    # deque 設了 maxlen，滿了之後 append 新資料會自動丟掉最舊的一筆。
    ts = deque(maxlen=BUF_LEN)
    raw = deque(maxlen=BUF_LEN)
    filt = deque(maxlen=BUF_LEN)

    # ----- 建立圖表：上圖原始訊號，下圖濾波後訊號；兩圖共用 x 軸 -----
    fig, (ax_raw, ax_f) = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    # 先建立空的線條物件，之後每次更新只用 set_data 換資料，比每次重畫整張圖快很多。
    line_raw, = ax_raw.plot([], [], "b-", lw=1.0)
    line_f, = ax_f.plot([], [], "r-", lw=1.0)
    dots, = ax_f.plot([], [], "ko", ms=5)      # 偵測到的波峰，用黑點標示
    ax_raw.set_ylabel("ADC value")
    ax_raw.set_title("Raw signal")
    ax_f.set_ylabel("filtered")
    ax_f.set_xlabel("t [s]")
    ax_f.set_title(f"Band-pass {BAND[0]}-{BAND[1]} Hz")
    for ax in (ax_raw, ax_f):
        ax.grid(True)
    hr_text = fig.suptitle("HR: -- BPM", fontsize=14)
    fig.tight_layout()
    # block=False：顯示視窗後馬上回到程式，讓下面的迴圈可以持續讀資料、更新畫面。
    plt.show(block=False)

    print("plotting data...（關閉視窗或按 Ctrl-C 結束）")
    last_print = 0.0      # 上次在終端機印出心率的時間
    try:
        # 視窗被關掉時 fignum_exists 會變成 False，迴圈就結束。
        while plt.fignum_exists(fig.number):
            # ----- 1. 讀資料：每次最多讀 10 筆就去更新畫面 -----
            # 100 Hz 下 10 筆約 0.1 秒，畫面大約每秒更新 10 次；
            # 一遇到 None（暫時沒資料）就提早跳出，先去更新畫面。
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
                # 把 deque 轉成 numpy 陣列，方便後面用布林遮罩挑資料。
                t = np.fromiter(ts, float)
                r = np.fromiter(raw, float)
                f = np.fromiter(filt, float)

                # ----- 2. 計算心率 -----
                # 心率：只用手指放上 SETTLE_SEC 秒之後、最近 HR_SEC 秒的濾波訊號
                # 起點取兩者較晚的：最近 HR_SEC 秒的開頭，或手指放上後 SETTLE_SEC 秒，
                # 這樣剛放上手指時濾波器還在穩定的那段訊號就不會被拿來算。
                if finger.on:
                    start = max(t[-1] - HR_SEC, finger.since + SETTLE_SEC)
                    idx = np.flatnonzero(t >= start)
                else:
                    idx = np.array([], dtype=int)
                # detect_peaks 回傳的是「在 idx 這段子陣列裡」的索引，
                # 用 idx[...] 換回整個緩衝區的索引，畫圖時才對得上。
                peaks = idx[detect_peaks(t[idx], f[idx])] if len(idx) else idx
                bpm = heart_rate(t[peaks])

                # ----- 3. 更新圖表 -----
                # 畫面只顯示最近 WIN_SEC 秒
                show = t >= t[-1] - WIN_SEC
                line_raw.set_data(t[show], r[show])
                line_f.set_data(t[show], f[show])
                pk = peaks[t[peaks] >= t[-1] - WIN_SEC]    # 只標出畫面範圍內的波峰
                dots.set_data(t[pk], f[pk])
                # x 軸：剛開始資料不足 WIN_SEC 秒時，仍固定顯示 WIN_SEC 秒寬，避免畫面一直縮放。
                x0 = t[show][0]
                ax_f.set_xlim(x0, max(x0 + WIN_SEC, t[-1]))
                # y 軸：依畫面中的資料自動縮放，上下留一點空白。
                ax_raw.set_ylim(r[show].min() - 5, r[show].max() + 5)
                fmin, fmax = f[show].min(), f[show].max()
                pad = 0.1 * (fmax - fmin) + 1e-6       # 加 1e-6：訊號完全平坦時上下限才不會相等
                ax_f.set_ylim(fmin - pad, fmax + pad)

                # 標題用英文（避免 matplotlib 預設字型缺中文字），終端機訊息用中文。
                if not finger.on:
                    label, color, status = "No finger - place finger on sensor", "red", "沒有手指"
                elif bpm is None:
                    label, color, status = "HR: -- BPM (measuring...)", "black", "量測中"
                else:
                    label, color, status = f"HR: {bpm:.0f} BPM", "black", f"{bpm:.0f} BPM"
                hr_text.set_text(label)
                hr_text.set_color(color)

                # 終端機每 2 秒（以訊號時間計）印一次狀態，避免洗版。
                if t[-1] - last_print >= 2.0:
                    last_print = t[-1]
                    print(f"t={t[-1]:6.1f}s  HR={status}")

                fig.canvas.draw()
            # 處理視窗事件（重繪、拖曳、關閉等）；沒有這行視窗會卡住沒有回應。
            fig.canvas.flush_events()
    except (KeyboardInterrupt, StopIteration):
        print("\nexiting")
    finally:
        # 關閉 generator，會執行 serial_source 裡的 finally，把序列埠關掉。
        source.close()


if __name__ == "__main__":
    main()
