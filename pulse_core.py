# -*- coding: utf-8 -*-
"""脈搏量測的「邏輯」：背景讀資料、濾波、找波峰算心率、算頻譜、記錄心率趨勢。

這個檔案完全不用 Qt。給它一筆筆 (時間, ADC)，它回傳一份 Snapshot：
「現在的心率、頻譜、波形和趨勢是多少」。畫面要怎麼畫交給 pulse_ui.py，
所以這裡的東西不開視窗也能測試，也能拿到別的程式（例如文字介面、存檔分析）使用。

基本的訊號處理（帶通濾波、手指偵測、找波峰、算心率）沿用 pulse_hr.py。

不開視窗、只用文字跑 15 秒 Demo：
    uv run python pulse_core.py
"""
# ---------------------------------------------------------------------------
# 資料流程：
#
#   SourceReader（背景執行緒）── 跑 serial_source / demo_source，把 (t, adc) 放進 queue
#       ▼  畫面每隔一小段時間呼叫 reader.drain()，一次取出所有新資料
#   PulseAnalyzer.add_samples ── FingerDetector → RealtimeBandpass → 環形緩衝區
#       ▼
#   PulseAnalyzer.analyze ── 找波峰算心率、算頻譜、記錄趨勢 → 回傳 Snapshot
#
# 讀序列埠會卡住（readline 最多等 0.2 秒，開埠時還要等 Arduino 重開機 2 秒），
# 所以放在背景執行緒，視窗才不會凍住。
# ---------------------------------------------------------------------------
import queue
import threading
import time
from collections import deque
from dataclasses import dataclass

import numpy as np
from scipy.signal import sosfilt, sosfilt_zi

from pulse_hr import (BAND, FILTER_ORDER, FS, HR_SEC, MAX_BPM, SETTLE_SEC, FingerDetector, RealtimeBandpass,
                      demo_source, detect_peaks, heart_rate)

# ===== 參數設定 =====
WIN_CHOICES = (5, 10, 20, 30)   # 波形「每畫面幾秒」的選項；秒數越多，波形捲得越慢
DEFAULT_WIN_SEC = 10            # 預設每畫面 10 秒
SPEC_SEC = 10.0         # 頻譜用最近幾秒的資料（越長頻率解析度越好，但反應越慢）
MIN_SPEC_SEC = 4.0      # 有效資料少於這麼多秒就先不算頻譜
SPEC_UPDATE_SEC = 0.25  # 頻譜每隔幾秒重算一次：用的是 10 秒的資料，變化很慢，不必每次都重算
NFFT = 8192             # FFT 點數（補零）：100 Hz / 8192 ≈ 0.012 Hz，約 0.7 BPM 一格
SPEC_FMAX = 8.0         # 頻譜只回傳 0 到幾 Hz（畫面也顯示這個範圍）
TREND_SEC = 120.0       # 心率趨勢保留最近幾秒
TREND_STEP = 0.5        # 心率趨勢每隔幾秒記一點
BEAT_MIN_GAP = 0.25     # 兩次「心跳」通知至少隔幾秒，同一個波峰才不會重複通知
# 緩衝區比頻譜視窗多留 5 秒：調整濾波器重算時，開頭的暫態會落在分析範圍之外。
BUF_LEN = int(FS * (max(max(WIN_CHOICES), HR_SEC, SPEC_SEC) + 5.0))

_EMPTY = np.array([])


# ===== 背景讀資料 =====
class SourceReader:
    """在背景執行緒跑資料來源（serial_source / demo_source），把每筆 (t, adc) 放進 queue。

    make_source：呼叫後回傳 generator 的函式，例如 demo_source 或 lambda: serial_source("COM6")。
    出錯（例如序列埠被占用）時，錯誤訊息會存在 self.error，由畫面那邊定期檢查。
    """

    def __init__(self, make_source):
        self.make_source = make_source
        self.samples = queue.SimpleQueue()
        self.error = None
        self._stop_requested = False
        # daemon：萬一序列埠卡住，關掉程式時也不會被這個執行緒拖住
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self, timeout=3.0):
        """請背景執行緒停下來，最多等 timeout 秒。"""
        self._stop_requested = True
        self._thread.join(timeout)

    def drain(self):
        """取出目前 queue 裡所有的新資料（list of (t, adc)）。"""
        out = []
        while True:
            try:
                out.append(self.samples.get_nowait())
            except queue.Empty:
                return out

    def _run(self):
        try:
            source = self.make_source()
            try:
                # 兩種來源暫時沒資料時都會 yield None，所以就算沒資料也能定期檢查要不要停。
                for sample in source:
                    if self._stop_requested:
                        break
                    if sample is not None:
                        self.samples.put(sample)
            finally:
                # generator 只能在同一個執行緒關閉；這會觸發 serial_source 裡關序列埠的 finally。
                source.close()
        except Exception as exc:          # noqa: BLE001 - 任何錯誤都回報給畫面
            self.error = str(exc)


# ===== 頻譜 =====
def amplitude_spectrum(x, fs=FS, nfft=NFFT):
    """去掉平均值、加 Hann 窗後做 FFT，回傳 (頻率, 振幅)。"""
    x = np.asarray(x, float)
    x = x - x.mean()                       # 去直流，不然 0 Hz 的峰會蓋過一切
    window = np.hanning(len(x))            # 加窗減少頻譜洩漏（視窗兩端被截斷造成的旁瓣）
    n = max(nfft, len(x))                  # 補零到 nfft 點：頻譜曲線更平滑，峰值位置更準
    spec = np.fft.rfft(x * window, n=n)
    freqs = np.fft.rfftfreq(n, 1.0 / fs)
    amp = 2.0 * np.abs(spec) / window.sum()  # 換算成和原訊號同單位的正弦振幅
    return freqs, amp


def dominant_freq(freqs, amp):
    """在合理心率範圍（30 ~ MAX_BPM BPM）內找振幅最大的頻率，回傳它在陣列裡的索引。"""
    band = np.flatnonzero((freqs >= 0.5) & (freqs <= MAX_BPM / 60.0))
    return band[np.argmax(amp[band])]


# ===== 分析結果 =====
@dataclass
class Spectrum:
    """一次頻譜分析的結果。"""
    freqs: np.ndarray      # 頻率（Hz），只到 SPEC_FMAX
    amp: np.ndarray        # 各頻率的振幅（濾波後或原始訊號，看 analyze 的 spectrum_from_raw）
    peak_freq: float       # 主頻（Hz）：一律在濾波後訊號的頻譜上找
    peak_amp: float        # 主頻在 amp 上的振幅（畫星號用）
    duration: float        # 用了最近幾秒的資料
    df: float              # 頻率解析度：補零後相鄰兩點差幾 Hz

    @property
    def bpm(self):
        return self.peak_freq * 60


@dataclass
class Snapshot:
    """analyze() 的結果：畫面需要的所有數字和陣列。"""
    now: float               # 最新一筆的時間（秒）
    finger_on: bool          # 手指有沒有放上去
    settled: bool            # 手指放上後是否已經等了 SETTLE_SEC 秒
    bpm: float | None        # 找波峰算出的心率（最近 HR_SEC 秒）；算不出來是 None
    fft_bpm: float | None    # 頻譜主頻換算的心率（最近一次算頻譜的結果）
    new_beat: bool           # 上次 analyze 之後是否偵測到新的心跳（讓愛心跳一下）
    # 波形：最近 win_sec 秒，完整解析度
    t: np.ndarray
    raw: np.ndarray
    filt: np.ndarray
    first_index: int         # t[0] 是從連線起的第幾筆（畫圖減少點數時對齊用）
    peak_t: np.ndarray       # 畫面範圍內偵測到的波峰
    peak_y: np.ndarray
    # 頻譜：spectrum_updated 為 True 才表示這次有重算；重算了但資料不夠時 spectrum 是 None
    spectrum_updated: bool
    spectrum: Spectrum | None
    # 心率趨勢：trend_updated 為 True 才表示多了一點（陣列裡的 NaN 表示當時沒有值）
    trend_updated: bool
    trend_t: np.ndarray
    trend_peak: np.ndarray
    trend_fft: np.ndarray

    @property
    def status(self):
        """量測狀態："no_finger"（沒手指）、"settling"（等訊號穩定）、"measuring"（還算不出心率）、"ok"。"""
        if not self.finger_on:
            return "no_finger"
        if not self.settled:
            return "settling"
        if self.bpm is None:
            return "measuring"
        return "ok"


# ===== 分析器 =====
class PulseAnalyzer:
    """保存最近的資料，算出心率、頻譜和趨勢。

    用法：
        analyzer = PulseAnalyzer()
        analyzer.add_samples([(t, adc), ...])     # 有新資料就丟進來
        snap = analyzer.analyze(win_sec=10)       # 需要更新畫面時取結果
    """

    def __init__(self, band=BAND, order=FILTER_ORDER):
        self.band = band          # 帶通範圍（Hz）
        self.order = order        # Butterworth 階數
        self.reset()

    def reset(self):
        """清掉所有資料，從頭開始（重新連線時呼叫）。"""
        self.finger = FingerDetector()
        self.bandpass = RealtimeBandpass(band=self.band, order=self.order)
        self.ts = deque(maxlen=BUF_LEN)        # 時間（秒）
        self.raw = deque(maxlen=BUF_LEN)       # 原始 ADC
        self.filt = deque(maxlen=BUF_LEN)      # 濾波後
        self.resets = deque(maxlen=BUF_LEN)    # 這一筆是否重設了濾波器（重濾時要用）
        trend_len = int(TREND_SEC / TREND_STEP) + 10
        self.trend_t = deque(maxlen=trend_len)
        self.trend_peak = deque(maxlen=trend_len)
        self.trend_fft = deque(maxlen=trend_len)
        self.next_trend_t = 0.0
        self.last_beat_t = -1.0
        self.n_samples = 0                     # 從連線起總共收到幾筆
        self.last_spec_t = -np.inf             # 上次重算頻譜的時間
        self.fft_bpm = None                    # 上次頻譜估計的心率

    @property
    def has_data(self):
        """資料夠不夠分析（至少兩筆）。"""
        return len(self.ts) > 1

    # ----- 輸入 -----
    def add_samples(self, samples):
        """處理新資料：手指偵測 → 帶通濾波 → 存進緩衝區。回傳處理了幾筆。"""
        for t, adc in samples:
            reset = self.finger.update(t, adc)
            if reset:
                self.bandpass.reset()      # 手指剛放上：避免訊號從 1000 多掉下來造成濾波暫態
            self.ts.append(t)
            self.raw.append(adc)
            self.filt.append(self.bandpass(adc))
            self.resets.append(reset)
            self.n_samples += 1
        return len(samples)

    def set_filter(self, band, order):
        """換一組帶通參數，並把緩衝區裡的資料整段重濾，結果立刻反映新參數。"""
        self.band, self.order = band, order
        self.bandpass = RealtimeBandpass(band=band, order=order)
        self._refilter()

    def _refilter(self):
        if not self.raw:
            return
        r = np.fromiter(self.raw, float)
        starts = np.flatnonzero(np.fromiter(self.resets, bool))
        if len(starts) == 0 or starts[0] != 0:
            starts = np.r_[0, starts]
        ends = np.r_[starts[1:], len(r)]
        out = np.empty_like(r)
        sos = self.bandpass.sos
        zi = None
        # 在原本重設過濾波器的地方（手指剛放上）同樣重新開始，和即時處理的結果一致。
        for s, e in zip(starts, ends):
            seg = r[s:e]
            out[s:e], zi = sosfilt(sos, seg, zi=sosfilt_zi(sos) * seg[0])
        self.filt = deque(out, maxlen=BUF_LEN)
        self.bandpass.zi = zi        # 接著即時濾下去時，從重算完的狀態繼續

    # ----- 輸出 -----
    def analyze(self, win_sec, spectrum_from_raw=False, force_spectrum=False):
        """算出目前的心率、頻譜和趨勢，回傳 Snapshot；資料不到兩筆時回傳 None。

        win_sec：波形要回傳最近幾秒
        spectrum_from_raw：頻譜振幅改用原始訊號（去直流）；主頻仍用濾波後訊號找
        force_spectrum：頻譜馬上重算（平常每 SPEC_UPDATE_SEC 秒才算一次）
        """
        if not self.has_data:
            return None
        t = np.fromiter(self.ts, float)
        r = np.fromiter(self.raw, float)
        f = np.fromiter(self.filt, float)
        now = t[-1]
        finger_on = self.finger.on
        # 手指放上後要等 SETTLE_SEC 秒，濾波器和訊號穩定了才拿來算
        valid_start = self.finger.since + SETTLE_SEC if finger_on else np.inf
        settled = now >= valid_start

        # ----- 1. 找波峰算心率（和 pulse_hr.py 一樣）-----
        idx = np.flatnonzero(t >= max(now - HR_SEC, valid_start))
        peaks = idx[detect_peaks(t[idx], f[idx])] if len(idx) else idx
        bpm = heart_rate(t[peaks])
        new_beat = False
        if len(peaks) and t[peaks[-1]] > self.last_beat_t + BEAT_MIN_GAP:
            self.last_beat_t = t[peaks[-1]]
            new_beat = True

        # ----- 2. 頻譜：每 SPEC_UPDATE_SEC 秒重算一次 -----
        spectrum_updated = force_spectrum or not (0 <= now - self.last_spec_t < SPEC_UPDATE_SEC)
        spectrum = None
        if spectrum_updated:
            self.last_spec_t = now
            spectrum = self._spectrum(t, r, f, now, valid_start, spectrum_from_raw)
            self.fft_bpm = spectrum.bpm if spectrum is not None else None

        # ----- 3. 波形：最近 win_sec 秒 -----
        show = t >= now - win_sec
        first_index = self.n_samples - len(t) + int(np.argmax(show))   # 畫面第一點的樣本編號
        # 波峰點：畫面比 HR_SEC 寬時，另外在整個畫面範圍（手指放穩之後）找波峰，
        # 不然只有右邊最近 HR_SEC 秒才有點。心率仍然只用上面最近 HR_SEC 秒的結果。
        if win_sec > HR_SEC:
            vidx = np.flatnonzero(t >= max(now - win_sec, valid_start))
            shown_peaks = vidx[detect_peaks(t[vidx], f[vidx])] if len(vidx) else vidx
        else:
            shown_peaks = peaks
        pk = shown_peaks[t[shown_peaks] >= now - win_sec]

        # ----- 4. 心率趨勢：每 TREND_STEP 秒記一點 -----
        trend_updated = now >= self.next_trend_t
        if trend_updated:
            self.next_trend_t = now + TREND_STEP
            self.trend_t.append(now)
            self.trend_peak.append(bpm if bpm is not None else np.nan)
            self.trend_fft.append(self.fft_bpm if self.fft_bpm is not None else np.nan)

        return Snapshot(
            now=now, finger_on=finger_on, settled=settled, bpm=bpm, fft_bpm=self.fft_bpm, new_beat=new_beat,
            t=t[show], raw=r[show], filt=f[show], first_index=first_index, peak_t=t[pk], peak_y=f[pk],
            spectrum_updated=spectrum_updated, spectrum=spectrum, trend_updated=trend_updated,
            trend_t=np.fromiter(self.trend_t, float) if trend_updated else _EMPTY,
            trend_peak=np.fromiter(self.trend_peak, float) if trend_updated else _EMPTY,
            trend_fft=np.fromiter(self.trend_fft, float) if trend_updated else _EMPTY,
        )

    @staticmethod
    def _spectrum(t, r, f, now, valid_start, from_raw):
        """用最近 SPEC_SEC 秒（手指放穩之後）的資料算頻譜；資料不夠時回傳 None。"""
        sidx = np.flatnonzero(t >= max(now - SPEC_SEC, valid_start))
        if len(sidx) < MIN_SPEC_SEC * FS:
            return None
        freqs, amp_f = amplitude_spectrum(f[sidx])
        i0 = dominant_freq(freqs, amp_f)      # 心率一律用濾波後的頻譜來估計
        amp = amplitude_spectrum(r[sidx])[1] if from_raw else amp_f
        keep = freqs <= SPEC_FMAX
        return Spectrum(freqs=freqs[keep], amp=amp[keep], peak_freq=freqs[i0], peak_amp=amp[i0],
                        duration=len(sidx) / FS, df=FS / max(NFFT, len(sidx)))


# ===== 不開視窗的文字 Demo =====
def text_demo(seconds=15):
    """跑 Demo 訊號 seconds 秒，每秒印一次心率：證明這些邏輯不需要視窗也能用。"""
    reader = SourceReader(demo_source)
    analyzer = PulseAnalyzer()
    reader.start()
    try:
        for _ in range(seconds):
            time.sleep(1.0)
            analyzer.add_samples(reader.drain())
            snap = analyzer.analyze(DEFAULT_WIN_SEC)
            if snap is None:
                continue
            bpm = f"{snap.bpm:.0f}" if snap.bpm else "--"
            fft = f"{snap.fft_bpm:.0f}" if snap.fft_bpm else "--"
            print(f"t = {snap.now:5.1f} 秒　找波峰 {bpm:>3} BPM　頻譜 {fft:>3} BPM　狀態 {snap.status}")
    finally:
        reader.stop()


if __name__ == "__main__":
    text_demo()
