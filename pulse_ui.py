# -*- coding: utf-8 -*-
"""脈搏量測 UI：即時波形、頻譜與心率趨勢（PySide6 + pyqtgraph，手繪蠟筆風格）。

功能：
  - 序列埠下拉選單、連線／斷線、Demo 模擬訊號
  - 原始訊號、帶通濾波後訊號（黃點是偵測到的波峰）；右上角可選每畫面 5 / 10 / 20 / 30 秒
  - 沒放手指時，左上角是手指伸向紅圈（感測器）的動畫；放上手指後變成跟著心跳跳動的愛心
  - 圖表線條是蠟筆質感（顆粒紋理、疊好幾筆），頻譜和通帶用蠟筆斜線塗色；
    右上角「蠟筆線條」取消勾選就改回一般線條
  - 頻譜（FFT）：星號標出主頻並換算成 BPM；綠色區塊是帶通濾波器的通帶
  - 心率趨勢：「找波峰」與「頻譜主頻」兩種算法的 BPM 隨時間變化
  - 滑桿即時調整帶通上下限與階數：整段緩衝區會用新濾波器重算，波形和頻譜立刻更新

程式分成四個檔案，這個檔案只管「視窗」：
  pulse_hr.py        基本訊號處理：讀序列埠、Demo 訊號、帶通濾波、手指偵測、找波峰、算心率
  pulse_core.py      邏輯：背景讀資料、緩衝區、算心率／頻譜／趨勢（不用 Qt，不開視窗也能跑）
  sketch_widgets.py  外觀：配色、字型、鉛筆線框、蠟筆塗色、蠟筆線條和各種手繪元件
  pulse_ui.py        視窗：排版、按鈕和滑桿，把 pulse_core 算好的結果顯示到圖上

用法：
    uv run python pulse_ui.py            # 開視窗後自己選序列埠或勾 Demo
    uv run python pulse_ui.py --demo     # 直接開始 Demo
    uv run python pulse_ui.py COM6       # 直接連 COM6
（用 conda 的話先 conda activate lesson10，再把指令前面的 uv run 拿掉）

手寫字型：英文和數字用 Windows 內建的 Ink Free。想讓中文也是手寫風，
把字型檔（.ttf / .otf，例如免費的 jf open 粉圓）放進 fonts/ 資料夾，程式會自動載入。
"""
# ---------------------------------------------------------------------------
# 整體架構：
#
#   按「連線」── 建立 SourceReader（pulse_core），在背景執行緒讀資料
#   QTimer 每 UPDATE_MS 毫秒呼叫 on_tick（主執行緒）：
#       reader.drain()          取出所有新資料
#       analyzer.add_samples()  手指偵測、濾波、存進緩衝區
#       analyzer.analyze()      算心率、頻譜、趨勢，回傳 Snapshot
#       _show_*()               把 Snapshot 顯示到四張圖和左側的心率數字
#
# 這個檔案不做訊號計算：要改演算法看 pulse_core.py，要改外觀看 sketch_widgets.py。
# 畫圖一定要在主執行緒做，所以只有讀資料放在背景執行緒。
# ---------------------------------------------------------------------------
import argparse
import sys

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QGridLayout, QHBoxLayout, QLabel,
                               QMainWindow, QMessageBox, QSizePolicy, QSlider, QVBoxLayout, QWidget)

from pulse_core import DEFAULT_WIN_SEC, SPEC_FMAX, TREND_SEC, WIN_CHOICES, PulseAnalyzer, SourceReader
from pulse_hr import BAND, FILTER_ORDER, FS, demo_source, serial_source
from sketch_widgets import (CORAL, GRASS, GRASS_DARK, GRAY, INK, MUSTARD, MUSTARD_DARK, PURPLE, SKY, TAN, WATER,
                            CrayonCurve, HatchRegion, PaperBackground, PulseIcon, SketchButton, SketchPanel,
                            StatusChip, TitleBanner, app_icon, apply_style, hand_font, make_plot)

# ===== 參數設定 =====
UPDATE_MS = 40          # 畫面更新間隔（毫秒），25 張/秒；只影響順不順，不影響捲動速度
PX_PER_SEGMENT = 4      # 波形減少點數時，每段（留最低、最高兩點）約占幾個像素寬
MIN_BAND_GAP = 0.5      # 帶通上下限至少差幾 Hz

# 量測狀態（Snapshot.status）→ 左側狀態標籤的文字和顏色
STATUS_STYLE = {
    "no_finger": ("沒有手指，請放上感測器", CORAL),
    "settling": ("訊號穩定中…", MUSTARD),
    "measuring": ("量測中…", SKY),
    "ok": ("量測中 ♥", GRASS),
}


# ===== 畫圖小工具 =====
def minmax_decimate(x, y, size, first_index):
    """點比像素還多時減少點數：每 size 個點只留最低和最高兩點（照時間順序），波峰波谷不會被削掉。

    first_index 是 x[0] 從開始量測算起的樣本編號。分段對齊這個絕對編號，
    波形往左捲動時每一段的內容不變，線條才不會一直閃動。
    """
    if size < 3:                       # 每段少於 3 點，減了也省不了多少
        return x, y
    head = (-first_index) % size       # 開頭幾點湊不滿一段：原樣保留
    if head == 0:
        head = size                    # 第一點一定要留，畫面左緣才不會缺一小段
    n_seg = (len(x) - head - 1) // size  # -1：最新的一點一定留在結尾，畫面右緣才接得上
    if n_seg < 1:
        return x, y
    body = slice(head, head + n_seg * size)
    xs, ys = x[body].reshape(n_seg, size), y[body].reshape(n_seg, size)
    i_min, i_max = ys.argmin(axis=1), ys.argmax(axis=1)
    cols = np.stack([np.minimum(i_min, i_max), np.maximum(i_min, i_max)], axis=1)  # 每段兩點，照時間順序
    rows = np.arange(n_seg)[:, None]
    tail = slice(head + n_seg * size, None)     # 結尾湊不滿一段的最新資料：原樣保留
    return (np.r_[x[:head], xs[rows, cols].ravel(), x[tail]],
            np.r_[y[:head], ys[rows, cols].ravel(), y[tail]])


# ===== 主視窗 =====
class PulseWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Pulse Lab 脈搏實驗室")
        self.resize(1320, 880)
        self.analyzer = PulseAnalyzer()    # 所有計算都在這裡（pulse_core.py）
        self.reader = None                 # 連線中才有：在背景讀資料的 SourceReader
        self.got_data = False              # 這次連線收到資料了沒
        self.win_sec = DEFAULT_WIN_SEC     # 波形圖每畫面幾秒
        self.timer = QTimer(self)
        self.timer.setInterval(UPDATE_MS)
        self.timer.timeout.connect(self.on_tick)
        self._build_ui()
        self.refresh_ports()
        self._reset_state()
        self._set_connected(False)

    # ----- 介面 -----
    def _build_ui(self):
        root = PaperBackground()
        self.setCentralWidget(root)
        outer = QVBoxLayout(root)
        outer.setContentsMargins(14, 8, 14, 14)
        outer.setSpacing(4)
        top = QHBoxLayout()
        top.addWidget(TitleBanner("PULSE LAB", "脈搏實驗室 · 即時波形、頻譜與心率"), 1)
        # 右上角：波形每畫面顯示幾秒（秒數越多，波形捲動越慢）
        top.addWidget(QLabel("波形每畫面"))
        self.win_combo = QComboBox()
        for sec in WIN_CHOICES:
            self.win_combo.addItem(f"{sec} 秒", sec)
        self.win_combo.setCurrentIndex(WIN_CHOICES.index(DEFAULT_WIN_SEC))
        self.win_combo.currentIndexChanged.connect(self._on_win_changed)
        top.addWidget(self.win_combo)
        top.addSpacing(18)
        # 右上角：蠟筆線條開關（關掉就是一般線條，畫圖最省電腦資源）
        self.crayon_check = QCheckBox("蠟筆線條")
        self.crayon_check.setChecked(True)
        self.crayon_check.toggled.connect(self._on_crayon_toggled)
        top.addWidget(self.crayon_check)
        top.addSpacing(10)
        outer.addLayout(top)
        main = QHBoxLayout()
        main.setSpacing(6)
        outer.addLayout(main, 1)

        left = QVBoxLayout()
        left.setSpacing(6)
        left.addWidget(self._build_hr_panel())
        left.addWidget(self._build_connect_panel())
        left.addWidget(self._build_filter_panel())
        left.addStretch(1)
        left_box = QWidget()
        left_box.setLayout(left)
        left_box.setFixedWidth(310)
        main.addWidget(left_box)

        grid = QGridLayout()
        grid.setSpacing(6)
        main.addLayout(grid, 1)

        # 原始訊號
        self.raw_panel = SketchPanel("RAW · 原始訊號", SKY)
        self.pw_raw = make_plot(self.raw_panel, "t [s]", "ADC")
        self.curve_raw = CrayonCurve(WATER, seed=1)
        self.pw_raw.addItem(self.curve_raw)
        grid.addWidget(self.raw_panel, 0, 0, 1, 2)

        # 濾波後訊號 + 波峰
        self.filt_panel = SketchPanel("", PURPLE)
        self.pw_filt = make_plot(self.filt_panel, "t [s]", "filtered")
        self.pw_filt.setXLink(self.pw_raw)
        self.curve_filt = CrayonCurve(PURPLE, seed=2)
        self.pw_filt.addItem(self.curve_filt)
        self.peak_dots = self.pw_filt.plot(pen=None, symbol="o", symbolSize=12, symbolBrush=MUSTARD,
                                           symbolPen=pg.mkPen(INK, width=1.8))
        grid.addWidget(self.filt_panel, 1, 0, 1, 2)

        # 頻譜
        self.spec_panel = SketchPanel("SPECTRUM · 頻譜", MUSTARD)
        row = QHBoxLayout()
        row.addWidget(QLabel("來源"))
        self.spec_source = QComboBox()
        self.spec_source.addItems(["濾波後", "原始（去直流）"])
        row.addWidget(self.spec_source)
        self.log_check = QCheckBox("對數刻度")
        row.addWidget(self.log_check)
        self.spec_info = QLabel()
        self.spec_info.setObjectName("muted")
        # 文字長短變化時不要把面板撐寬（放不下就截掉）
        self.spec_info.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        self.spec_info.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        row.addWidget(self.spec_info, 1)    # 占掉這一列剩下的寬度，靠右顯示
        self.spec_panel.body.addLayout(row)
        self.pw_spec = make_plot(self.spec_panel, "f [Hz]", "amplitude")
        self.band_region = HatchRegion(GRASS, values=self.analyzer.band, movable=False,
                                       pen=pg.mkPen(GRASS_DARK, width=1.6, style=Qt.DashLine))
        self.band_region.setZValue(-10)        # 通帶色塊放在曲線後面
        self.pw_spec.addItem(self.band_region)
        self.curve_spec = CrayonCurve(MUSTARD_DARK, fill_color=MUSTARD, seed=3)
        self.pw_spec.addItem(self.curve_spec)
        self.spec_star = self.pw_spec.plot(pen=None, symbol="star", symbolSize=20, symbolBrush=PURPLE,
                                           symbolPen=pg.mkPen(INK, width=1.6))
        self.spec_text = pg.TextItem(color=INK, anchor=(-0.08, 0.9))
        self.spec_text.setFont(hand_font(12, bold=True))
        self.pw_spec.addItem(self.spec_text)
        self.pw_spec.setXRange(0, SPEC_FMAX, padding=0)
        self.pw_spec.enableAutoRange(axis="y", enable=True)
        self.spec_source.currentIndexChanged.connect(self._refresh_if_data)
        self.log_check.toggled.connect(self._on_log_toggled)
        grid.addWidget(self.spec_panel, 2, 0)

        # 心率趨勢
        self.trend_panel = SketchPanel("TREND · 心率趨勢", GRASS)
        legend = QLabel(f'<span style="color:{PURPLE}; font-weight:bold">━━</span> 找波峰　　'
                        f'<span style="color:{MUSTARD_DARK}; font-weight:bold">╍╍</span> 頻譜主頻')
        self.trend_panel.body.addWidget(legend)
        self.pw_trend = make_plot(self.trend_panel, "t [s]", "BPM")
        self.curve_tr_peak = CrayonCurve(PURPLE, width=3.0, seed=4)
        self.curve_tr_fft = CrayonCurve(MUSTARD_DARK, width=3.0, dash=True, seed=6)
        self.pw_trend.addItem(self.curve_tr_peak)
        self.pw_trend.addItem(self.curve_tr_fft)
        grid.addWidget(self.trend_panel, 2, 1)

        grid.setRowStretch(0, 1)
        grid.setRowStretch(1, 1)
        grid.setRowStretch(2, 1)
        grid.setColumnStretch(0, 1)         # 頻譜和趨勢固定各占一半寬
        grid.setColumnStretch(1, 1)
        self._update_filter_labels()

    def _build_hr_panel(self):
        panel = SketchPanel("HEART RATE · 心率", CORAL)
        row = QHBoxLayout()
        self.heart = PulseIcon()
        row.addWidget(self.heart)
        col = QVBoxLayout()
        col.setSpacing(0)
        self.bpm_label = QLabel("--")
        self.bpm_label.setFont(hand_font(42, bold=True))
        col.addWidget(self.bpm_label)
        unit = QLabel("BPM")
        unit.setFont(hand_font(13, bold=True))
        unit.setObjectName("muted")
        col.addWidget(unit)
        row.addLayout(col)
        row.addStretch(1)
        panel.body.addLayout(row)
        self.fft_label = QLabel("頻譜估計：-- BPM")
        self.fft_label.setObjectName("muted")
        panel.body.addWidget(self.fft_label)
        self.status_chip = StatusChip()
        panel.body.addWidget(self.status_chip)
        return panel

    def _build_connect_panel(self):
        panel = SketchPanel("CONNECT · 連線", SKY)
        self.demo_check = QCheckBox("用模擬訊號（Demo）")
        self.demo_check.toggled.connect(self._update_port_enabled)
        panel.body.addWidget(self.demo_check)
        row = QHBoxLayout()
        self.port_combo = QComboBox()
        row.addWidget(self.port_combo, 1)
        self.refresh_btn = SketchButton("↻", TAN)
        self.refresh_btn.setFixedWidth(52)
        self.refresh_btn.setToolTip("重新掃描序列埠")
        self.refresh_btn.clicked.connect(self.refresh_ports)
        row.addWidget(self.refresh_btn)
        panel.body.addLayout(row)
        self.connect_btn = SketchButton("連線", GRASS)
        self.connect_btn.clicked.connect(self.toggle_connection)
        panel.body.addWidget(self.connect_btn)
        self.conn_label = QLabel()
        self.conn_label.setObjectName("muted")
        self.conn_label.setWordWrap(True)
        panel.body.addWidget(self.conn_label)
        return panel

    def _build_filter_panel(self):
        panel = SketchPanel("FILTER · 帶通濾波器", PURPLE)

        def add_slider(lo, hi, value):
            label = QLabel()
            slider = QSlider(Qt.Horizontal)
            slider.setRange(lo, hi)
            slider.setValue(value)
            slider.valueChanged.connect(self._on_filter_changed)
            panel.body.addWidget(label)
            panel.body.addWidget(slider)
            return label, slider

        # QSlider 只能是整數，所以頻率用「0.1 Hz 為一格」表示。
        self.lo_label, self.lo_slider = add_slider(1, 30, round(BAND[0] * 10))
        self.hi_label, self.hi_slider = add_slider(10, 200, round(BAND[1] * 10))
        self.order_label, self.order_slider = add_slider(1, 6, FILTER_ORDER)
        reset_btn = SketchButton("恢復預設", MUSTARD)
        reset_btn.clicked.connect(self._reset_filter)
        panel.body.addWidget(reset_btn)
        return panel

    # ----- 連線 -----
    def refresh_ports(self):
        from serial.tools import list_ports

        ports = list(list_ports.comports())
        # 和 pulse_hr.find_port 一樣：說明像 Arduino 或 USB 轉序列的排前面
        keywords = ("arduino", "ch340", "ch910", "usb")
        ports.sort(key=lambda p: not any(k in (p.description or "").lower() for k in keywords))
        self.port_combo.clear()
        for p in ports:
            self.port_combo.addItem(f"{p.device}  {p.description}", p.device)
        if not ports:
            self.port_combo.addItem("（找不到序列埠）", None)
            self.demo_check.setChecked(True)

    def toggle_connection(self):
        if self.reader is not None:
            self.disconnect_source()
            return
        if self.demo_check.isChecked():
            make_source, label = demo_source, "Demo 模擬訊號執行中（每 20 秒有 3 秒模擬手指移開）"
        else:
            port = self.port_combo.currentData()
            if not port:
                QMessageBox.information(self, "沒有序列埠", "找不到序列埠：請接上 Arduino 後按 ↻，或勾選 Demo。")
                return
            make_source = lambda: serial_source(port)       # noqa: E731
            label = f"連線 {port} 中…（Arduino 重新開機約 2 秒）"
        self._reset_state()
        self.reader = SourceReader(make_source)
        self.reader.start()
        self.timer.start()
        self._set_connected(True, label)

    def disconnect_source(self):
        reader, self.reader = self.reader, None
        if reader is not None:
            reader.stop()                      # 等背景執行緒結束（最多 3 秒）
        self.timer.stop()
        self.heart.scale = 1.0
        self._set_connected(False)

    def _set_connected(self, connected, label=""):
        self.connect_btn.setText("斷線" if connected else "連線")
        self.connect_btn.set_color(CORAL if connected else GRASS)
        self.demo_check.setEnabled(not connected)
        self.refresh_btn.setEnabled(not connected)
        self._update_port_enabled()
        self.conn_label.setText(label or "選好序列埠後按「連線」，或勾選 Demo 不接 Arduino 試玩。")
        # 剛連線時還沒偵測到手指：手指開始點；未連線：灰色不動的手指
        self.heart.set_mode("finger", active=connected)
        if not connected:
            self.status_chip.set_status("未連線", GRAY)

    def _update_port_enabled(self):
        self.port_combo.setEnabled(self.reader is None and not self.demo_check.isChecked())

    def closeEvent(self, event):
        self.disconnect_source()
        super().closeEvent(event)

    # ----- 選項與濾波器參數 -----
    def _on_filter_changed(self):
        lo, hi = self.lo_slider.value() / 10, self.hi_slider.value() / 10
        if hi - lo < MIN_BAND_GAP:
            # 上下限差太少：把「沒在動的那一個」推開。setValue 會再觸發一次這個函式。
            if self.sender() is self.lo_slider:
                self.hi_slider.setValue(round((lo + MIN_BAND_GAP) * 10))
            else:
                self.lo_slider.setValue(round((hi - MIN_BAND_GAP) * 10))
            return
        self.analyzer.set_filter((lo, hi), self.order_slider.value())
        self._update_filter_labels()
        self._refresh_if_data()

    def _reset_filter(self):
        self.lo_slider.setValue(round(BAND[0] * 10))
        self.hi_slider.setValue(round(BAND[1] * 10))
        self.order_slider.setValue(FILTER_ORDER)

    def _update_filter_labels(self):
        lo, hi = self.analyzer.band
        order = self.analyzer.order
        self.lo_label.setText(f"低截止　{lo:.1f} Hz（{lo * 60:.0f} BPM）")
        self.hi_label.setText(f"高截止　{hi:.1f} Hz")
        self.order_label.setText(f"階數　{order}（帶通實際 {2 * order} 階）")
        self.filt_panel.set_title(f"FILTERED · 濾波後 {lo:.1f}–{hi:.1f} Hz")
        self.band_region.setRegion(self.analyzer.band)

    def _on_crayon_toggled(self, on):
        for item in (self.curve_raw, self.curve_filt, self.curve_spec, self.curve_tr_peak, self.curve_tr_fft,
                     self.band_region):
            item.set_crayon(on)

    def _on_win_changed(self):
        self.win_sec = self.win_combo.currentData()
        self._refresh_if_data()

    def _on_log_toggled(self, checked):
        self.pw_spec.setLogMode(x=False, y=checked)
        # setLogMode 會把 x、y 都改回自動縮放；x 要固定在 0~SPEC_FMAX，
        # 不然沒資料時 x 軸會縮成只剩通帶色塊的範圍
        self.pw_spec.setXRange(0, SPEC_FMAX, padding=0)
        self.pw_spec.enableAutoRange(axis="y", enable=True)
        self.curve_spec.set_fill_level(None if checked else 0.0)   # 對數刻度下不塗色
        self._refresh_if_data()

    # ----- 資料進來、更新畫面 -----
    def _reset_state(self):
        """清掉所有資料和圖（每次連線前）。"""
        self.analyzer.reset()
        self.got_data = False
        for curve in (self.curve_raw, self.curve_filt, self.peak_dots, self.curve_spec, self.spec_star,
                      self.curve_tr_peak, self.curve_tr_fft):
            curve.setData([], [])
        self.spec_text.setText("")
        self.bpm_label.setText("--")
        self.fft_label.setText("頻譜估計：-- BPM")
        self.spec_info.setText("")

    def on_tick(self):
        self.heart.decay()
        reader = self.reader
        if reader is None:
            return
        samples = reader.drain()
        if samples:
            if not self.got_data and not self.demo_check.isChecked():
                self.conn_label.setText(f"已連線 {self.port_combo.currentData()}，資料傳輸中")
            self.got_data = True
            self.analyzer.add_samples(samples)
            self._refresh()
        if reader.error is not None:           # 背景讀資料出錯（例如序列埠被拔掉）
            self.disconnect_source()
            QMessageBox.warning(self, "連線失敗", f"無法讀取序列埠：\n{reader.error}")

    def _refresh_if_data(self):
        """參數或選項改變時呼叫：有資料就立刻重畫（頻譜也馬上重算）。"""
        if self.analyzer.has_data:
            self._refresh(force_spectrum=True)

    def _refresh(self, force_spectrum=False):
        """請 analyzer 算出最新結果，再一項項顯示出來。"""
        snap = self.analyzer.analyze(self.win_sec, spectrum_from_raw=self.spec_source.currentIndex() == 1,
                                     force_spectrum=force_spectrum)
        if snap is None:
            return
        if snap.new_beat:
            self.heart.beat()
        if snap.spectrum_updated:
            self._show_spectrum(snap.spectrum)
        self._show_waveforms(snap)
        if snap.trend_updated:
            self._show_trend(snap)
        self._show_status(snap)

    def _show_waveforms(self, snap):
        win = self.win_sec
        # 蠟筆線每一點都要畫好幾筆，點數比像素多時先減少點數（每段只留最高、最低點）。
        # 段長只看「每畫面幾秒」和圖寬，固定不變，捲動時才不會閃。
        seg = int(win * FS / max(1.0, self.pw_raw.width() / PX_PER_SEGMENT))
        self.curve_raw.setData(*minmax_decimate(snap.t, snap.raw, seg, snap.first_index))
        self.curve_filt.setData(*minmax_decimate(snap.t, snap.filt, seg, snap.first_index))
        self.peak_dots.setData(snap.peak_t, snap.peak_y)
        x0 = snap.t[0]
        # 剛開始資料還不滿一個畫面時，仍固定顯示 win 秒寬，避免畫面一直縮放
        self.pw_raw.setXRange(x0, max(x0 + win, snap.now), padding=0)

    def _show_spectrum(self, spec):
        if spec is None:                       # 手指剛放上、資料還不夠
            self.curve_spec.setData([], [])
            self.spec_star.setData([], [])
            self.spec_text.setText("")
            self._set_text(self.spec_info, "等手指放穩幾秒…")
            return
        log = self.log_check.isChecked()
        amp, peak = spec.amp, spec.peak_amp
        if log:
            amp, peak = np.maximum(amp, 1e-4), max(peak, 1e-4)   # 取對數前避免 0
        # 星號（PlotDataItem）會自動套用對數刻度；蠟筆曲線和 TextItem 不會，要自己取 log10
        self.curve_spec.setData(spec.freqs, np.log10(amp) if log else amp)
        self.spec_star.setData([spec.peak_freq], [peak])
        self.spec_text.setPos(spec.peak_freq, np.log10(peak) if log else peak)
        self.spec_text.setText(f"{spec.peak_freq:.2f} Hz ≈ {spec.bpm:.0f} BPM")
        self._set_text(self.spec_info, f"近 {spec.duration:.0f} 秒 · Δf {spec.df:.3f} Hz")

    def _show_trend(self, snap):
        # NaN（沒手指、量測中）的地方斷開，不要畫成一條直線連過去
        self.curve_tr_peak.setData(snap.trend_t, snap.trend_peak, connect="finite")
        self.curve_tr_fft.setData(snap.trend_t, snap.trend_fft, connect="finite")
        self.pw_trend.setXRange(max(0.0, snap.now - TREND_SEC), max(snap.now, 30.0), padding=0.02)
        values = np.r_[snap.trend_peak, snap.trend_fft]
        finite = values[np.isfinite(values)]
        lo = min(40.0, finite.min() - 5) if len(finite) else 40.0
        hi = max(140.0, finite.max() + 5) if len(finite) else 140.0
        self.pw_trend.setYRange(lo, hi, padding=0)

    def _show_status(self, snap):
        self.heart.set_mode("heart" if snap.finger_on else "finger")
        bpm, fft_bpm = snap.bpm, snap.fft_bpm
        self._set_text(self.bpm_label, f"{bpm:.0f}" if bpm is not None else "--")
        self._set_text(self.fft_label, f"頻譜估計：{fft_bpm:.0f} BPM" if fft_bpm else "頻譜估計：-- BPM")
        self.status_chip.set_status(*STATUS_STYLE[snap.status])

    @staticmethod
    def _set_text(label, text):
        if label.text() != text:          # 文字沒變就不要觸發重畫
            label.setText(text)


# ===== 主程式 =====
APP_ID = "lesson10.PulseLab"   # Windows 工作列用來辨認這個程式的名字


def create_app(argv):
    """建立 QApplication，套用手繪風（字型、樣式表）和程式圖示（心跳中的愛心）。"""
    if sys.platform == "win32":
        # Windows 預設把這個程式當成「python.exe」，工作列會顯示 Python 的圖示；
        # 給它自己的 ID，工作列才會改用下面設定的愛心圖示。
        import ctypes
        try:
            ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(APP_ID)
        except (AttributeError, OSError):
            pass
    app = QApplication.instance() or QApplication(argv)
    apply_style(app)
    app.setWindowIcon(app_icon())
    return app


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", nargs="?", help="直接連線這個序列埠，例如 COM6")
    parser.add_argument("--demo", action="store_true", help="直接開始 Demo 模擬訊號")
    return parser.parse_args()


def main():
    args = parse_args()
    app = create_app(sys.argv)
    window = PulseWindow()
    window.show()
    if args.demo:
        window.demo_check.setChecked(True)
        window.toggle_connection()
    elif args.port:
        window.demo_check.setChecked(False)
        i = window.port_combo.findData(args.port)
        if i < 0:                          # 清單裡沒有（例如還沒插好）也照樣試著連
            window.port_combo.addItem(args.port, args.port)
            i = window.port_combo.count() - 1
        window.port_combo.setCurrentIndex(i)
        window.toggle_connection()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
