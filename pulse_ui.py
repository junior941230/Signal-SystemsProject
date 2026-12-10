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

訊號處理（濾波、手指偵測、找波峰、算心率）全部沿用 pulse_hr.py。

用法（先 conda activate lesson10）：
    python pulse_ui.py            # 開視窗後自己選序列埠或勾 Demo
    python pulse_ui.py --demo     # 直接開始 Demo
    python pulse_ui.py COM6       # 直接連 COM6

手寫字型：英文和數字用 Windows 內建的 Ink Free。想讓中文也是手寫風，
把字型檔（.ttf / .otf，例如免費的 jf open 粉圓）放進 fonts/ 資料夾，程式會自動載入。
"""
# ---------------------------------------------------------------------------
# 整體架構：
#
#   SourceThread（背景執行緒）── 跑 serial_source / demo_source，把 (t, adc) 放進 queue
#       ▼
#   QTimer 每 UPDATE_MS 毫秒呼叫 on_tick（主執行緒）── 取出 queue 裡所有新資料
#       ▼  FingerDetector → RealtimeBandpass → 環形緩衝區（和 pulse_hr.py 相同）
#   _refresh ── 找波峰算心率、算頻譜、更新四張圖和左側的心率數字
#
# 讀序列埠會卡住（readline 最多等 0.2 秒，開埠時還要等 Arduino 重開機 2 秒），
# 所以放在背景執行緒，視窗才不會凍住；而畫圖一定要在主執行緒做。
#
# 手繪風格：Qt 沒有現成的「手繪」元件，這裡自己用 QPainter 畫——
#   - 鉛筆線框：每條邊切成幾段、加一點隨機抖動，起訖點稍微超出角落，再畫兩次
#   - 蠟筆塗色：一層淡淡的底色，加上一條條粗細、深淺都隨機的斜線
#   亂數都用固定的 seed，所以每次重畫的筆觸都一樣，不會閃爍。
# ---------------------------------------------------------------------------
import argparse
import math
import queue
import random
import sys
from collections import deque
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QPointF, QRectF, Qt, QThread, QTimer, Signal
from PySide6.QtGui import (QBrush, QColor, QFont, QFontDatabase, QFontMetricsF, QImage, QPainter, QPainterPath,
                           QPen, QPixmap)
from PySide6.QtWidgets import (QApplication, QCheckBox, QComboBox, QGridLayout, QHBoxLayout, QLabel,
                               QMainWindow, QMessageBox, QPushButton, QSizePolicy, QSlider, QVBoxLayout,
                               QWidget)
from scipy.signal import sosfilt, sosfilt_zi

from pulse_hr import (BAND, FILTER_ORDER, FS, HR_SEC, MAX_BPM, SETTLE_SEC, FingerDetector,
                      RealtimeBandpass, demo_source, detect_peaks, heart_rate, serial_source)

# ===== 參數設定 =====
UPDATE_MS = 40          # 畫面更新間隔（毫秒），25 張/秒；只影響順不順，不影響捲動速度
PX_PER_SEGMENT = 4      # 波形減少點數時，每段（留最低、最高兩點）約占幾個像素寬
WIN_CHOICES = (5, 10, 20, 30)   # 波形圖「每畫面幾秒」的選項；秒數越多，波形捲得越慢
DEFAULT_WIN_SEC = 10            # 預設每畫面 10 秒
SPEC_SEC = 10.0         # 頻譜用最近幾秒的資料（越長頻率解析度越好，但反應越慢）
MIN_SPEC_SEC = 4.0      # 有效資料少於這麼多秒就先不畫頻譜
SPEC_UPDATE_SEC = 0.25  # 頻譜每隔幾秒重算一次：用的是 10 秒的資料，變化很慢，不必每格都重畫
NFFT = 8192             # FFT 點數（補零）：100 Hz / 8192 ≈ 0.012 Hz，約 0.7 BPM 一格
SPEC_XMAX = 8.0         # 頻譜圖顯示 0 到幾 Hz
TREND_SEC = 120.0       # 心率趨勢圖顯示最近幾秒
TREND_STEP = 0.5        # 心率趨勢每隔幾秒記一點
# 緩衝區比頻譜視窗多留 5 秒：調整濾波器重算時，開頭的暫態會落在分析範圍之外。
BUF_LEN = int(FS * (max(max(WIN_CHOICES), HR_SEC, SPEC_SEC) + 5.0))

# ===== 配色：奶油色畫紙、深褐墨線、蠟筆色 =====
PAPER = "#FAF5E9"         # 視窗底色（畫紙）
PANEL = "#FFFDF6"         # 面板與圖表底色
INK = "#2F2A25"           # 線條、文字
MUTED = "#8A7E70"         # 次要文字
SKY = "#9CC3E6"           # 天空藍
WATER = "#4F8BC9"         # 湖水藍：原始訊號
GRASS = "#8CC56A"         # 草地綠
GRASS_DARK = "#4F9A3C"
PURPLE = "#8E6CC0"        # 紫旗：濾波後訊號、找波峰的心率
MUSTARD = "#F2BD38"       # 黃旗：波峰點、頻譜
MUSTARD_DARK = "#C98F0E"
TAN = "#E6CFA6"           # 城堡的米色
CORAL = "#E8695D"         # 愛心、斷線鈕、紅外光 LED
SKIN = "#F5C6A5"          # 手指膚色
FINGER_BROWN = "#B07850"  # 手指線條（照草圖的咖啡色）
SENSOR_RED = "#E23B30"    # 感測器紅圈
GRAY = "#CFC7BA"

# 英文手寫字型依序找第一個裝了的；中文則用 fonts/ 裡的字型，沒有就退回正黑體。
LATIN_HAND_FONTS = ["Ink Free", "Segoe Print", "Comic Sans MS"]
CJK_FALLBACK_FONTS = ["Microsoft JhengHei UI", "Microsoft JhengHei", "PingFang TC", "Noto Sans CJK TC"]
FONT_FAMILIES = []        # init_fonts() 填入；QFont 會依序找有該字的字型
FONT_CSS = ""             # 同一份清單的 CSS 寫法，給 pyqtgraph 的軸標籤用


# ===== 字型 =====
def init_fonts():
    """載入 fonts/ 資料夾裡的字型，決定手寫字型的優先順序（要在 QApplication 建立之後呼叫）。"""
    global FONT_CSS
    extra = []
    font_dir = Path(__file__).with_name("fonts")
    if font_dir.is_dir():
        for path in sorted(font_dir.glob("*.[ot]tf")):
            font_id = QFontDatabase.addApplicationFont(str(path))
            if font_id >= 0:
                extra += QFontDatabase.applicationFontFamilies(font_id)
    installed = set(QFontDatabase.families())
    latin = [f for f in LATIN_HAND_FONTS if f in installed][:1]
    # 英文手寫字型放最前面：它沒有中文字，中文會自動往後找 fonts/ 的字型或正黑體。
    FONT_FAMILIES[:] = latin + extra + [f for f in CJK_FALLBACK_FONTS if f in installed]
    FONT_CSS = ", ".join(f"'{f}'" for f in FONT_FAMILIES)


def hand_font(size, bold=False):
    font = QFont()
    font.setFamilies(FONT_FAMILIES)
    font.setPointSizeF(size)
    font.setBold(bold)
    return font


# ===== 手繪筆觸 =====
def qcolor(color, alpha=None):
    c = QColor(color)
    if alpha is not None:
        c.setAlpha(alpha)
    return c


def _pencil_stroke(path, ax, ay, bx, by, rng, wobble=1.2, overshoot=3.0):
    """在 path 裡加一筆從 (ax, ay) 到 (bx, by) 的抖動鉛筆線。"""
    dx, dy = bx - ax, by - ay
    length = math.hypot(dx, dy) or 1.0
    ux, uy = dx / length, dy / length          # 沿線方向的單位向量
    nx, ny = -uy, ux                           # 垂直方向：抖動往這個方向偏
    # 手畫的線通常會稍微超出端點，整條線也會微微彎曲（bow）
    o1, o2 = rng.uniform(0, overshoot), rng.uniform(0, overshoot)
    path.moveTo(ax - ux * o1 + nx * rng.uniform(-wobble, wobble),
                ay - uy * o1 + ny * rng.uniform(-wobble, wobble))
    bow = rng.uniform(-1.5, 1.5) * wobble
    steps = max(2, int(length / 28))
    for i in range(1, steps):
        f = i / steps
        off = bow * math.sin(math.pi * f) + rng.uniform(-0.4, 0.4) * wobble
        path.lineTo(ax + dx * f + nx * off, ay + dy * f + ny * off)
    path.lineTo(bx + ux * o2 + nx * rng.uniform(-wobble, wobble),
                by + uy * o2 + ny * rng.uniform(-wobble, wobble))


def sketch_rect_path(rect, seed, wobble=1.2, overshoot=3.0):
    """四條各自獨立的抖動線組成的方框。"""
    rng = random.Random(seed)
    path = QPainterPath()
    l, t, r, b = rect.left(), rect.top(), rect.right(), rect.bottom()
    for ax, ay, bx, by in ((l, t, r, t), (r, t, r, b), (r, b, l, b), (l, b, l, t)):
        _pencil_stroke(path, ax, ay, bx, by, rng, wobble, overshoot)
    return path


def sketch_line_path(a, b, seed, wobble=1.0):
    path = QPainterPath()
    _pencil_stroke(path, a.x(), a.y(), b.x(), b.y(), random.Random(seed), wobble, overshoot=2.0)
    return path


def draw_pencil(painter, make_path, seed, color=INK, width=2.0):
    """同一個形狀用不同亂數畫兩次（一粗一細），就有鉛筆描了兩遍的感覺。"""
    for k, (w, alpha) in enumerate(((width, 235), (width * 0.55, 120))):
        pen = QPen(qcolor(color, alpha), w)
        pen.setCapStyle(Qt.RoundCap)
        pen.setJoinStyle(Qt.RoundJoin)
        painter.setPen(pen)
        painter.setBrush(Qt.NoBrush)
        painter.drawPath(make_path(seed + 101 * k))


def crayon_fill(painter, rect, color, seed, wash=0.5, spacing=4.5, clip=None, stroke_alpha=(70, 170)):
    """蠟筆塗色：一層淡底色 + 一條條隨機深淺（stroke_alpha 範圍）、粗細的斜線。"""
    rng = random.Random(seed)
    painter.save()
    if clip is None:
        clip = QPainterPath()
        clip.addRoundedRect(rect, 6, 6)
    painter.setClipPath(clip)
    painter.fillRect(rect, qcolor(color, int(255 * wash)))
    pen = QPen()
    pen.setCapStyle(Qt.RoundCap)
    slant = rect.height() * 0.6                # 斜線往右上偏移的量（約 60 度）
    x = rect.left() - slant
    while x < rect.right() + 2:
        pen.setColor(qcolor(color, rng.randint(*stroke_alpha)))
        pen.setWidthF(rng.uniform(1.2, 2.6))
        painter.setPen(pen)
        jitter = rng.uniform(-1.5, 1.5)
        painter.drawLine(QPointF(x + jitter, rect.bottom() + 2),
                         QPointF(x + slant + jitter + rng.uniform(-2, 2), rect.top() - 2))
        x += spacing * rng.uniform(0.7, 1.4)
    painter.restore()


def heart_path(size):
    """以 (0, 0) 為中心的愛心形狀。"""
    s = size
    path = QPainterPath()
    path.moveTo(0, s * 0.85)
    path.cubicTo(-s * 1.5, -s * 0.1, -s * 0.85, -s * 1.25, 0, -s * 0.45)
    path.cubicTo(s * 0.85, -s * 1.25, s * 1.5, -s * 0.1, 0, s * 0.85)
    return path


def smooth_path(points, closed=False):
    """畫一條平滑通過所有點的曲線（Catmull-Rom 曲線，換算成三次貝茲曲線）。"""
    pts = [QPointF(x, y) for x, y in points]
    n = len(pts)
    path = QPainterPath(pts[0])
    for i in range(n if closed else n - 1):
        p0 = pts[(i - 1) % n] if (closed or i > 0) else pts[i]
        p1, p2 = pts[i], pts[(i + 1) % n]
        p3 = pts[(i + 2) % n] if (closed or i + 2 < n) else p2
        # 每一段的兩個控制點：沿著前後兩點連線的方向，讓曲線在每個點都平順地轉彎
        path.cubicTo(p1 + (p2 - p0) / 6, p2 - (p3 - p1) / 6, p2)
    if closed:
        path.closeSubpath()
    return path


# 「放手指」圖示的草圖座標（照使用者畫的草圖描下來；原圖約 800×600，畫時再縮小平移）：
# 手指從右下往左上斜伸，指尖旁邊的紅圈是感測器。
FINGER_OUTLINE = [(448, 488), (415, 425), (378, 365), (350, 315), (336, 265), (331, 215), (333, 178),
                  (345, 157), (368, 143), (398, 138), (428, 150), (458, 178), (490, 212), (515, 255),
                  (535, 305), (555, 360), (572, 410), (585, 442), (598, 460)]
FINGER_NAIL = [(380, 178), (398, 164), (425, 168), (450, 198), (480, 243), (455, 252), (425, 259),
               (396, 268), (384, 258), (378, 220)]
FINGER_CREASES = [((474, 295), (437, 333)), ((502, 325), (458, 377)), ((512, 362), (468, 410)),
                  ((537, 407), (506, 446))]
SENSOR_CENTER, SENSOR_RADIUS = (270, 168), 37
SKETCH_CENTER, SKETCH_SCALE = (415, 300), 0.25     # 草圖的中心點、縮小倍率


# ===== 蠟筆紋理 =====
# 蠟筆線條的質感來自紋理：把顏色塗在一張「有顆粒、有沒塗到的小白點」的小圖上，
# 再拿這張圖當畫筆的筆刷。紋理用 np.roll 做平滑，所以左右、上下可以無縫拼接。
_texture_cache = {}


def _rgba_pixmap(color, alpha):
    """單一顏色 + 每個像素各自的透明度（0~1 的 2D 陣列）→ QPixmap。"""
    c = QColor(color)
    h, w = alpha.shape
    arr = np.empty((h, w, 4), np.uint8)
    arr[..., 0], arr[..., 1], arr[..., 2] = c.blue(), c.green(), c.red()   # ARGB32 在記憶體裡是 B, G, R, A
    arr[..., 3] = np.clip(alpha * 255, 0, 255).astype(np.uint8)
    image = QImage(arr.data, w, h, 4 * w, QImage.Format_ARGB32).copy()   # copy：不要共用 numpy 的記憶體
    return QPixmap.fromImage(image)


def crayon_grain(color, strength=1.0, seed=0, size=96):
    """蠟筆顆粒紋理：沿斜線方向拉長的顆粒，加上零星沒塗到的小白點。"""
    key = ("grain", color, strength, seed)
    if key not in _texture_cache:
        rng = np.random.default_rng(seed)
        noise = rng.random((size, size))
        # 沿對角線把雜訊平均，顆粒就會拉成斜斜的紋路，像蠟筆在紙紋上擦過
        streak = sum(np.roll(noise, (k, k), axis=(0, 1)) for k in range(-3, 4)) / 7.0
        z = (streak - 0.5) / 0.11                        # 標準化：平均 0、標準差約 1
        fine = rng.random((size, size))
        alpha = np.clip(0.78 + 0.22 * z, 0.2, 1.0) * (0.8 + 0.2 * fine)
        alpha[fine < 0.07] *= 0.3                        # 沒塗到的小白點
        _texture_cache[key] = _rgba_pixmap(color, alpha * strength)
    return _texture_cache[key]


def crayon_hatch(color, strength=1.0, seed=0, size=48, spacing=6):
    """蠟筆斜線塗色紋理（往右上的斜線，每條深淺不同），用來填滿面積。"""
    key = ("hatch", color, strength, seed)
    if key not in _texture_cache:
        rng = np.random.default_rng(seed)
        y, x = np.mgrid[0:size, 0:size]
        d = (x + y) % spacing                            # 到最近一條斜線的距離
        line_id = ((x + y) // spacing) % (size // spacing)
        line_alpha = rng.uniform(0.35, 0.8, size // spacing)[line_id]
        stroke = np.clip(1.6 - np.abs(d - 1.5), 0.0, 1.0)  # 約 2~3 px 寬、邊緣柔和
        grain = 0.75 + 0.25 * rng.random((size, size))
        alpha = (0.18 + stroke * line_alpha) * grain     # 0.18：線和線之間的淡淡底色
        _texture_cache[key] = _rgba_pixmap(color, alpha * strength)
    return _texture_cache[key]


class CrayonCurve(pg.PlotCurveItem):
    """蠟筆質感的曲線（可選擇在曲線下方塗上蠟筆斜線）；set_crayon(False) 會改回一般線條。

    pyqtgraph 平常是在「資料座標」裡畫線，再整個縮放到螢幕上；
    紋理筆刷也會被一起縮放，變成一大片色塊。所以這裡改成先把路徑換算成螢幕像素，
    再用紋理筆刷畫，顆粒才會保持原本大小。每條線這樣畫：
      1. 寬而淡的一筆：蠟筆邊緣暈開的蠟（不開反鋸齒，看不出差別但快很多）
      2. 五筆 1 像素寬、往不同方向錯開一點點的細線：疊起來就是一條粗線，
         邊緣參差不齊，像蠟筆來回塗了好幾下。
    為什麼用五條細線而不是一條粗線：Qt 畫 1 像素寬的線有專門的快速做法，
    實測比畫一條 2.8 像素寬的線快約 10 倍，五條加起來還是快很多。
    """

    # 五條細線各自往哪裡錯開（像素）；疊起來約 2.5 像素粗
    STROKE_OFFSETS = ((0.0, 0.0), (0.8, 0.6), (-0.7, 0.8), (0.6, -0.8), (-0.8, -0.5))

    def __init__(self, color, width=2.8, dash=False, fill_color=None, seed=0):
        super().__init__()
        self.color, self.width, self.dash, self.fill_color = color, width, dash, fill_color
        halo_w = width * 2.2

        def make_pen(strength, w):
            pen = QPen(QBrush(crayon_grain(color, strength, seed)), w)
            pen.setCapStyle(Qt.RoundCap)
            pen.setJoinStyle(Qt.BevelJoin)       # 斜角接頭比圓角接頭快約三成，這麼細看不出差別
            if dash:
                # 虛線長度以「線寬」為單位，換算成固定的 10 px 線、8 px 空白，每一筆才對得齊
                pen.setDashPattern([10 / w, 8 / w])
            return pen

        # (畫筆, 錯開量, 是否反鋸齒)
        self.passes = [(make_pen(0.25, halo_w), QPointF(0, 0), False)]
        thin = make_pen(0.75, 1.0)
        # cosmetic：線寬固定是螢幕上的 1 個實際像素。Windows 顯示比例 125% 時，
        # 一般的 1 像素線在螢幕上其實是 1.25 像素，就用不到 Qt 的快速畫法（實測慢好幾倍）。
        thin.setCosmetic(True)
        self.passes += [(thin, QPointF(*off), True) for off in self.STROKE_OFFSETS]
        self.fill_brush = QBrush(crayon_hatch(fill_color, 1.0, seed + 1)) if fill_color else None
        self.fill_level = 0.0 if fill_color else None
        self.crayon = True
        self.set_crayon(True)

    def set_crayon(self, on):
        """切換蠟筆線條 / 一般線條。"""
        self.crayon = on
        if on:
            # 這支 pen 不拿來畫，只是讓 pyqtgraph 算邊界時預留夠寬的邊（最寬那筆的寬度）
            self.setPen(pg.mkPen(self.color, width=self.width * 2.2))
            self.setFillLevel(None)
        else:
            # 一般線條：交給 pyqtgraph 自己畫（最快）
            pen = pg.mkPen(self.color, width=2.0, style=Qt.DashLine if self.dash else Qt.SolidLine)
            self.setPen(pen)
            if self.fill_color is not None:
                self.setBrush(pg.mkBrush(qcolor(self.fill_color, 90)))
                self.setFillLevel(self.fill_level)
        self.update()

    def set_fill_level(self, level):
        """曲線下方塗色塗到哪個 y 值；None 表示不塗。"""
        self.fill_level = level
        if not self.crayon and self.fill_color is not None:
            self.setFillLevel(level)
        self.update()

    def paint(self, p, opt, widget):
        if not self.crayon:
            super().paint(p, opt, widget)
            return
        x, y = self.getData()
        if x is None or len(x) < 2:
            return
        to_screen = p.transform()                 # 資料座標 → 螢幕像素
        data_path = self.getPath()
        path = to_screen.map(data_path)
        p.save()
        p.resetTransform()                        # 之後都直接用螢幕像素畫
        p.setRenderHint(QPainter.Antialiasing, True)
        if self.fill_brush is not None and self.fill_level is not None:
            fill = QPainterPath(data_path)
            fill.lineTo(x[-1], self.fill_level)
            fill.lineTo(x[0], self.fill_level)
            fill.closeSubpath()
            p.fillPath(to_screen.map(fill), self.fill_brush)
        for pen, offset, antialias in self.passes:
            p.setRenderHint(QPainter.Antialiasing, antialias)
            p.setPen(pen)
            p.drawPath(path.translated(offset))
        p.restore()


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


class HatchRegion(pg.LinearRegionItem):
    """用蠟筆斜線塗色的區間色塊（頻譜圖上的濾波器通帶）。"""

    def __init__(self, color, **kwargs):
        super().__init__(**kwargs)
        self.color = color
        self.texture = crayon_hatch(color, 0.55, seed=5)
        self.crayon = True

    def set_crayon(self, on):
        self.crayon = on
        self.update()

    def paint(self, p, *args):
        if not self.crayon:                       # 一般模式：平塗淡綠色
            p.setBrush(qcolor(self.color, 60))
            p.setPen(Qt.NoPen)
            p.drawRect(self.boundingRect())
            return
        brush = QBrush(self.texture)
        # 筆刷套上「反向」的座標轉換，抵消資料座標的縮放，斜線才會維持固定粗細
        inverse, _ = p.transform().inverted()
        brush.setTransform(inverse)
        p.setBrush(brush)
        p.setPen(Qt.NoPen)
        p.drawRect(self.boundingRect())


# ===== 手繪風元件 =====
class PaperBackground(QWidget):
    """視窗底：奶油色畫紙 + 細小紙紋斑點，頂端一抹淡淡的天空藍蠟筆。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._cache = None

    def paintEvent(self, event):
        dpr = self.devicePixelRatioF()
        size = (max(1, int(self.width() * dpr)), max(1, int(self.height() * dpr)))
        # 背景只在視窗大小改變時重畫一次，平常直接貼快取的圖，圖表更新才不會變慢。
        if self._cache is None or (self._cache.width(), self._cache.height()) != size:
            self._cache = QPixmap(*size)
            self._cache.setDevicePixelRatio(dpr)
            p = QPainter(self._cache)
            p.setRenderHint(QPainter.Antialiasing)
            p.fillRect(self.rect(), QColor(PAPER))
            rng = random.Random(7)
            w, h = self.width(), self.height()
            for alpha in (14, 22, 30):           # 三種深淺的紙紋斑點
                p.setPen(QPen(QColor(110, 90, 60, alpha), 1.2))
                p.drawPoints([QPointF(rng.uniform(0, w), rng.uniform(0, h)) for _ in range(w * h // 1200)])
            pen = QPen()
            pen.setCapStyle(Qt.RoundCap)
            for _ in range(w // 3):              # 頂端天空：越往下越淡
                y0 = rng.uniform(0, 90)
                pen.setColor(qcolor(SKY, int(70 * (1 - y0 / 90))))
                pen.setWidthF(rng.uniform(1.5, 3.0))
                p.setPen(pen)
                x0 = rng.uniform(-20, w)
                p.drawLine(QPointF(x0, y0 + 14), QPointF(x0 + 12, y0 - 6))
            p.end()
        QPainter(self).drawPixmap(0, 0, self._cache)


class TitleBanner(QWidget):
    """標題：手寫大字 + 兩條抖動底線，左邊插一面紫色小旗。"""

    def __init__(self, title, subtitle, parent=None):
        super().__init__(parent)
        self.title, self.subtitle = title, subtitle
        self.setFixedHeight(72)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        # 小旗子：旗桿 + 蠟筆塗色的三角旗
        draw_pencil(p, lambda s: sketch_line_path(QPointF(26, 60), QPointF(26, 14), s), 3, width=2.2)
        flag = QPainterPath()
        flag.moveTo(27, 15)
        flag.lineTo(50, 22)
        flag.lineTo(27, 30)
        flag.closeSubpath()
        crayon_fill(p, flag.boundingRect(), PURPLE, 4, wash=0.6, spacing=3, clip=flag)
        p.setPen(QPen(QColor(INK), 1.6))
        p.drawPath(flag)
        # 標題文字與底線
        font = hand_font(24, bold=True)
        p.setFont(font)
        p.setPen(QColor(INK))
        x, baseline = 62, 44
        p.drawText(QPointF(x, baseline), self.title)
        width = QFontMetricsF(font).horizontalAdvance(self.title)
        for k, dy in enumerate((9, 13)):
            y = baseline + dy
            draw_pencil(p, lambda s, y=y: sketch_line_path(QPointF(x - 4, y), QPointF(x + width + 8, y), s),
                        20 + k, width=2.0)
        p.setFont(hand_font(13))
        p.setPen(QColor(MUTED))
        p.drawText(QPointF(x + width + 26, baseline), self.subtitle)


class SketchPanel(QWidget):
    """面板：鉛筆框 + 蠟筆塗色的標題列；內容放進 self.body 這個 layout。"""

    HEADER_H = 34

    def __init__(self, title, accent, parent=None):
        super().__init__(parent)
        self.title, self.accent = title, accent
        self._seed = random.randrange(10**6)
        self._cache = None
        self.body = QVBoxLayout(self)
        self.body.setContentsMargins(18, self.HEADER_H + 18, 18, 16)
        self.body.setSpacing(8)

    def set_title(self, title):
        if title != self.title:
            self.title = title
            self._cache = None
            self.update()

    def paintEvent(self, event):
        dpr = self.devicePixelRatioF()
        size = (max(1, int(self.width() * dpr)), max(1, int(self.height() * dpr)))
        if self._cache is None or (self._cache.width(), self._cache.height()) != size:
            self._cache = self._render(size, dpr)
        QPainter(self).drawPixmap(0, 0, self._cache)

    def _render(self, size, dpr):
        pm = QPixmap(*size)
        pm.setDevicePixelRatio(dpr)
        pm.fill(Qt.transparent)
        p = QPainter(pm)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(7, 7, -9, -9)     # 留邊給超出角落的筆觸和陰影
        shadow = QPainterPath()
        shadow.addRoundedRect(r.translated(4, 4), 8, 8)
        p.fillPath(shadow, QColor(47, 42, 37, 22))
        body = QPainterPath()
        body.addRoundedRect(r, 8, 8)
        p.fillPath(body, QColor(PANEL))
        header = QRectF(r.left() + 2, r.top() + 2, r.width() - 4, self.HEADER_H)
        crayon_fill(p, header, self.accent, self._seed, wash=0.35)
        p.setFont(hand_font(14, bold=True))
        p.setPen(QColor(INK))
        p.drawText(header.adjusted(14, 0, -8, 0), Qt.AlignVCenter | Qt.AlignLeft, self.title)
        draw_pencil(p, lambda s: sketch_line_path(header.bottomLeft(), header.bottomRight(), s),
                    self._seed + 7, width=1.6)
        draw_pencil(p, lambda s: sketch_rect_path(r, s), self._seed, width=2.2)
        p.end()
        return pm


class SketchButton(QPushButton):
    """蠟筆塗色 + 鉛筆框的按鈕。"""

    def __init__(self, text, color, parent=None):
        super().__init__(text, parent)
        self.color = color
        self._seed = random.randrange(10**6)
        self._hover = False
        self.setCursor(Qt.PointingHandCursor)
        self.setMinimumHeight(40)
        self.setFont(hand_font(12, bold=True))

    def set_color(self, color):
        self.color = color
        self.update()

    def enterEvent(self, event):
        self._hover = True
        self.update()
        super().enterEvent(event)

    def leaveEvent(self, event):
        self._hover = False
        self.update()
        super().leaveEvent(event)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(5, 5, -5, -5)
        if self.isDown():
            r.translate(1, 1)                  # 按下時往右下沉一點
        if not self.isEnabled():
            color = GRAY
        else:
            color = QColor(self.color).lighter(110).name() if self._hover else self.color
        crayon_fill(p, r, color, self._seed, wash=0.55)
        draw_pencil(p, lambda s: sketch_rect_path(r, s, wobble=0.9, overshoot=2.5), self._seed, width=2.0)
        p.setFont(self.font())
        p.setPen(QColor(INK if self.isEnabled() else MUTED))
        p.drawText(r, Qt.AlignCenter, self.text())


class StatusChip(QWidget):
    """顯示手指狀態的小標籤：顏色代表狀態。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.text, self.color = "", GRAY
        self.setFixedHeight(36)

    def set_status(self, text, color):
        if (text, color) != (self.text, self.color):
            self.text, self.color = text, color
            self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        r = QRectF(self.rect()).adjusted(4, 4, -4, -4)
        crayon_fill(p, r, self.color, 11, wash=0.45, spacing=5)
        draw_pencil(p, lambda s: sketch_rect_path(r, s, wobble=0.8, overshoot=2), 12, width=1.8)
        p.setFont(hand_font(12, bold=True))
        p.setPen(QColor(INK))
        p.drawText(r, Qt.AlignCenter, self.text)


class PulseIcon(QWidget):
    """左上角的圖示，有兩種模式：

    - "heart"：手指放著時，蠟筆愛心跟著每次心跳「撲通」放大，兩側冒出小線條
    - "finger"：沒放手指時，一根手指上下點向感測器，提醒把手指放上去
      （未連線時手指是灰色、不動）
    """

    SIZE = 24                  # 愛心大小
    TAP_PERIOD = 2.6           # 手指伸過去、碰一下、退回來的一個來回要幾秒（越大越慢）
    ANIM_MS = 40               # 手指動畫的更新間隔（毫秒）

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setFixedSize(112, 92)
        self.scale = 1.0
        self.mode = "finger"
        self.active = False
        self.phase = 0.0
        # 手指動畫用自己的計時器：未連線時主畫面的計時器是停的，動畫也要能跑
        self.anim = QTimer(self)
        self.anim.setInterval(self.ANIM_MS)
        self.anim.timeout.connect(self._step)

    def set_mode(self, mode, active=True):
        if (mode, active) == (self.mode, self.active):
            return
        self.mode, self.active = mode, active
        if mode == "finger" and active:
            self.anim.start()
        else:
            self.anim.stop()
        self.update()

    def _step(self):
        self.phase = (self.phase + 2 * math.pi * self.ANIM_MS / 1000 / self.TAP_PERIOD) % (2 * math.pi)
        self.update()

    def beat(self):
        self.scale = 1.28
        self.update()

    def decay(self):
        """每次畫面更新呼叫一次，讓放大的愛心慢慢縮回原尺寸。"""
        if self.scale > 1.0:
            self.scale = 1.0 + (self.scale - 1.0) * 0.82
            if self.scale < 1.01:
                self.scale = 1.0
            self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        if self.mode == "finger":
            p.translate(self.width() / 2, self.height() / 2)
            self._paint_finger(p)
        else:
            p.translate(self.width() / 2, self.height() / 2 + 4)
            self._paint_heart(p)

    def _paint_finger(self, p):
        """照使用者的草圖：手指從右下斜伸過來，指尖去碰左上角的紅圈（感測器）。"""
        # s：手指靠近的程度，0 = 最遠、1 = 碰到紅圈；用 cos 讓來回動作有緩衝
        s = 0.5 - 0.5 * math.cos(self.phase) if self.active else 0.3
        brown = FINGER_BROWN if self.active else "#B9AFA4"
        red = SENSOR_RED if self.active else "#BDB4A9"
        touching = self.active and s > 0.85
        # 手指沿著自己的方向往右下退開、往左上伸過去（單位：像素）
        dx, dy = 8 - 15 * s, 9 - 8 * s
        cx, cy = SKETCH_CENTER

        def to_px(points, ox=0.0, oy=0.0):
            """草圖座標 → 畫面像素（以圖示中心為原點），再加上位移。"""
            return [((x - cx) * SKETCH_SCALE + ox, (y - cy) * SKETCH_SCALE + oy) for x, y in points]

        def pencil(path, color, width=2.2):
            """草圖風的線：主線 + 稍微錯開的淡淡第二筆。"""
            for w, alpha, off in ((width, 235, QPointF(0, 0)), (width * 0.5, 120, QPointF(0.8, 0.6))):
                pen = QPen(qcolor(color, alpha), w)
                pen.setCapStyle(Qt.RoundCap)
                pen.setJoinStyle(Qt.RoundJoin)
                p.setPen(pen)
                p.setBrush(Qt.NoBrush)
                p.drawPath(path.translated(off))

        # ----- 紅圈（感測器）：手畫的圓，起點和終點稍微重疊 -----
        (scx, scy), = to_px([SENSOR_CENTER])
        radius = SENSOR_RADIUS * SKETCH_SCALE
        rng = random.Random(41)
        circle_pts = []
        for i in range(12):
            a = math.radians(-100 + i * 380 / 11)          # 繞 380 度：頭尾重疊一小段
            r = radius * rng.uniform(0.93, 1.07)
            circle_pts.append((scx + r * math.cos(a), scy + r * math.sin(a)))
        circle = smooth_path(circle_pts)
        if touching:                                        # 碰到時紅圈亮起來
            glow = QPainterPath()
            glow.addEllipse(QPointF(scx, scy), radius, radius)
            p.setPen(Qt.NoPen)
            p.setBrush(qcolor(red, 40))
            p.drawEllipse(QPointF(scx, scy), radius + 5, radius + 5)
            crayon_fill(p, glow.boundingRect(), red, 42, wash=0.35, spacing=3, clip=glow)
        pencil(circle, red, 2.0)

        # ----- 手指 -----
        outline = smooth_path(to_px(FINGER_OUTLINE, dx, dy))
        body = QPainterPath(outline)
        body.closeSubpath()                                 # 塗色用：底部直接封起來（在圖示外面看不到）
        crayon_fill(p, body.boundingRect(), SKIN if self.active else GRAY, 43, wash=0.22, spacing=4,
                    clip=body, stroke_alpha=(25, 75))       # 很淡的膚色，保留草圖的感覺
        pencil(outline, brown)
        nail = smooth_path(to_px(FINGER_NAIL, dx, dy), closed=True)
        p.fillPath(nail, qcolor("#FFF9F5", 230))
        pencil(nail, brown, 1.6)
        for a, b in FINGER_CREASES:                         # 指節上斜斜的皺褶
            (x0, y0), (x1, y1) = to_px([a, b], dx, dy)
            crease = QPainterPath(QPointF(x0, y0))
            crease.lineTo(x1, y1)
            pencil(crease, brown, 1.4)

        # ----- 碰到時，紅圈外側冒出「點」的小線條 -----
        if touching:
            pen = QPen(qcolor(red, 220), 2.2)
            pen.setCapStyle(Qt.RoundCap)
            p.setPen(pen)
            for deg in (150, 195, 240):
                a = math.radians(deg)
                p.drawLine(QPointF(scx + (radius + 4) * math.cos(a), scy + (radius + 4) * math.sin(a)),
                           QPointF(scx + (radius + 10) * math.cos(a), scy + (radius + 10) * math.sin(a)))

    def _paint_heart(self, p):
        if self.scale > 1.08:
            # 跳動時兩側的小線條（像漫畫裡的「啵」）
            pen = QPen(QColor(MUSTARD_DARK), 2.4)
            pen.setCapStyle(Qt.RoundCap)
            p.setPen(pen)
            r0, r1 = self.SIZE * 1.55, self.SIZE * 1.55 + 16 * (self.scale - 1.0) / 0.28
            for deg in (150, 180, 210, -30, 0, 30):
                a = math.radians(deg)
                p.drawLine(QPointF(r0 * math.cos(a), r0 * math.sin(a)),
                           QPointF(r1 * math.cos(a), r1 * math.sin(a)))
        p.scale(self.scale, self.scale)
        heart = heart_path(self.SIZE)
        crayon_fill(p, heart.boundingRect(), CORAL, 21, wash=0.55, spacing=3.5, clip=heart)
        pen = QPen(QColor(INK), 2.2)
        pen.setJoinStyle(Qt.RoundJoin)
        p.setPen(pen)
        p.setBrush(Qt.NoBrush)
        p.drawPath(heart)
        p.setPen(QPen(qcolor(INK, 110), 1.2))   # 第二筆稍微錯開，像描了兩次
        p.drawPath(heart.translated(1.2, 0.8))


STYLE_SHEET = f"""
QWidget {{ color: {INK}; }}
QLabel#muted {{ color: {MUTED}; }}
QComboBox {{
    background: {PANEL}; border: 2px solid {INK}; border-radius: 9px; padding: 4px 10px;
}}
QComboBox:disabled {{ color: {MUTED}; border-color: {GRAY}; }}
QComboBox::drop-down {{ border: none; width: 24px; }}
QComboBox QAbstractItemView {{
    background: {PANEL}; border: 2px solid {INK};
    selection-background-color: {SKY}; selection-color: {INK};
}}
QCheckBox {{ spacing: 8px; }}
QCheckBox:disabled {{ color: {MUTED}; }}
QCheckBox::indicator {{
    width: 16px; height: 16px; border: 2px solid {INK}; border-radius: 5px; background: {PANEL};
}}
QCheckBox::indicator:checked {{ background: {GRASS}; }}
QSlider::groove:horizontal {{
    height: 8px; background: {TAN}; border: 2px solid {INK}; border-radius: 5px;
}}
QSlider::sub-page:horizontal {{
    background: {GRASS}; border: 2px solid {INK}; border-radius: 5px;
}}
QSlider::handle:horizontal {{
    width: 18px; height: 18px; margin: -7px 0; background: {MUSTARD};
    border: 2px solid {INK}; border-radius: 10px;
}}
QToolTip {{ background: {PANEL}; color: {INK}; border: 2px solid {INK}; }}
"""


# ===== 資料來源執行緒 =====
class SourceThread(QThread):
    """在背景跑 serial_source / demo_source，把每筆 (t, adc) 放進 self.samples。"""

    failed = Signal(str)        # 出錯（例如序列埠被占用）時把錯誤訊息送回主執行緒

    def __init__(self, make_source):
        super().__init__()
        self.make_source = make_source
        self.samples = queue.SimpleQueue()
        self._stop_requested = False

    def stop(self):
        self._stop_requested = True

    def run(self):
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
        except Exception as exc:          # noqa: BLE001 - 任何錯誤都回報到視窗上
            self.failed.emit(str(exc))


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


# ===== 主視窗 =====
class PulseWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Pulse Lab 脈搏實驗室")
        self.resize(1320, 880)
        self.band = BAND
        self.order = FILTER_ORDER
        self.win_sec = DEFAULT_WIN_SEC     # 波形圖每畫面幾秒
        self.source_thread = None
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
        self.pw_raw = self._make_plot(self.raw_panel, "t [s]", "ADC")
        self.curve_raw = CrayonCurve(WATER, seed=1)
        self.pw_raw.addItem(self.curve_raw)
        grid.addWidget(self.raw_panel, 0, 0, 1, 2)

        # 濾波後訊號 + 波峰
        self.filt_panel = SketchPanel("", PURPLE)
        self.pw_filt = self._make_plot(self.filt_panel, "t [s]", "filtered")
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
        self.pw_spec = self._make_plot(self.spec_panel, "f [Hz]", "amplitude")
        self.band_region = HatchRegion(GRASS, values=self.band, movable=False,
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
        self.pw_spec.setXRange(0, SPEC_XMAX, padding=0)
        self.pw_spec.enableAutoRange(axis="y", enable=True)
        self.spec_source.currentIndexChanged.connect(self._refresh_if_data)
        self.log_check.toggled.connect(self._on_log_toggled)
        grid.addWidget(self.spec_panel, 2, 0)

        # 心率趨勢
        self.trend_panel = SketchPanel("TREND · 心率趨勢", GRASS)
        legend = QLabel(f'<span style="color:{PURPLE}; font-weight:bold">━━</span> 找波峰　　'
                        f'<span style="color:{MUSTARD_DARK}; font-weight:bold">╍╍</span> 頻譜主頻')
        self.trend_panel.body.addWidget(legend)
        self.pw_trend = self._make_plot(self.trend_panel, "t [s]", "BPM")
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

    def _make_plot(self, panel, xlabel, ylabel):
        """建立一張配合手繪風的圖：紙色底、墨色座標軸、手寫字型。"""
        pw = pg.PlotWidget(background=PANEL)
        pi = pw.getPlotItem()
        label_style = {"color": INK, "font-size": "11pt", "font-family": FONT_CSS}
        for side, text in (("bottom", xlabel), ("left", ylabel)):
            axis = pi.getAxis(side)
            axis.setPen(pg.mkPen(INK, width=1.6))
            axis.setTextPen(INK)
            axis.setStyle(tickFont=hand_font(10), tickTextOffset=6)
            pi.setLabel(side, text, **label_style)
        pi.showGrid(x=True, y=True, alpha=0.18)
        pi.setMouseEnabled(x=False, y=False)     # 即時圖不需要拖曳縮放，避免誤觸
        pi.setMenuEnabled(False)
        pi.hideButtons()
        pi.getViewBox().setAutoVisible(y=True)   # y 軸只依畫面內看得到的資料縮放
        panel.body.addWidget(pw, 1)
        return pw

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
        if self.source_thread is not None:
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
        thread = SourceThread(make_source)
        thread.failed.connect(lambda msg, th=thread: self._on_source_failed(th, msg))
        thread.start()
        self.source_thread = thread
        self.timer.start()
        self._set_connected(True, label)

    def disconnect_source(self):
        thread, self.source_thread = self.source_thread, None
        if thread is not None:
            thread.stop()
            thread.wait(3000)
        self.timer.stop()
        self.heart.scale = 1.0
        self._set_connected(False)

    def _on_source_failed(self, thread, message):
        if thread is not self.source_thread:     # 已經斷線或換了新連線，舊的錯誤不用理
            return
        self.disconnect_source()
        QMessageBox.warning(self, "連線失敗", f"無法讀取序列埠：\n{message}")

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
        self.port_combo.setEnabled(self.source_thread is None and not self.demo_check.isChecked())

    def closeEvent(self, event):
        self.disconnect_source()
        super().closeEvent(event)

    # ----- 濾波器參數 -----
    def _on_filter_changed(self):
        lo, hi = self.lo_slider.value() / 10, self.hi_slider.value() / 10
        if hi - lo < 0.5:
            # 上下限至少差 0.5 Hz：把「沒在動的那一個」推開。setValue 會再觸發一次這個函式。
            if self.sender() is self.lo_slider:
                self.hi_slider.setValue(round((lo + 0.5) * 10))
            else:
                self.lo_slider.setValue(round((hi - 0.5) * 10))
            return
        self.band = (lo, hi)
        self.order = self.order_slider.value()
        self.bandpass = RealtimeBandpass(band=self.band, order=self.order)
        self._refilter()
        self._update_filter_labels()
        self._refresh_if_data()

    def _reset_filter(self):
        self.lo_slider.setValue(round(BAND[0] * 10))
        self.hi_slider.setValue(round(BAND[1] * 10))
        self.order_slider.setValue(FILTER_ORDER)

    def _update_filter_labels(self):
        lo, hi = self.band
        self.lo_label.setText(f"低截止　{lo:.1f} Hz（{lo * 60:.0f} BPM）")
        self.hi_label.setText(f"高截止　{hi:.1f} Hz")
        self.order_label.setText(f"階數　{self.order}（帶通實際 {2 * self.order} 階）")
        self.filt_panel.set_title(f"FILTERED · 濾波後 {lo:.1f}–{hi:.1f} Hz")
        self.band_region.setRegion(self.band)

    def _refilter(self):
        """用新的濾波器把緩衝區裡的原始資料整段重濾一次，畫面才會立刻反映新參數。"""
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

    # ----- 資料處理 -----
    def _reset_state(self):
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
        self.n_samples = 0                     # 從連線起總共收到幾筆（減少點數時對齊用）
        self.last_spec_t = -np.inf             # 上次重算頻譜的時間
        self.fft_bpm = None                    # 上次頻譜估計的心率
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
        thread = self.source_thread
        if thread is None:
            return
        got = False
        while True:
            try:
                t, adc = thread.samples.get_nowait()
            except queue.Empty:
                break
            reset = self.finger.update(t, adc)
            if reset:
                self.bandpass.reset()      # 手指剛放上：避免訊號從 1000 多掉下來造成濾波暫態
            self.ts.append(t)
            self.raw.append(adc)
            self.filt.append(self.bandpass(adc))
            self.resets.append(reset)
            self.n_samples += 1
            got = True
        if got:
            if not self.got_data and not self.demo_check.isChecked():
                self.conn_label.setText(f"已連線 {self.port_combo.currentData()}，資料傳輸中")
            self.got_data = True
            self._refresh()

    def _on_crayon_toggled(self, on):
        for item in (self.curve_raw, self.curve_filt, self.curve_spec, self.curve_tr_peak, self.curve_tr_fft,
                     self.band_region):
            item.set_crayon(on)

    def _on_win_changed(self):
        self.win_sec = self.win_combo.currentData()
        self._refresh_if_data()

    def _refresh_if_data(self):
        """參數或選項改變時呼叫：有資料就立刻重畫（頻譜也馬上重算）。"""
        if len(self.ts) > 1:
            self._refresh(force_spectrum=True)

    def _on_log_toggled(self, checked):
        self.pw_spec.setLogMode(x=False, y=checked)
        # setLogMode 會把 x、y 都改回自動縮放；x 要固定在 0~SPEC_XMAX，
        # 不然沒資料時 x 軸會縮成只剩通帶色塊的範圍
        self.pw_spec.setXRange(0, SPEC_XMAX, padding=0)
        self.pw_spec.enableAutoRange(axis="y", enable=True)
        self.curve_spec.set_fill_level(None if checked else 0.0)   # 對數刻度下不塗色
        self._refresh_if_data()

    def _refresh(self, force_spectrum=False):
        if len(self.ts) < 2:
            return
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
        if len(peaks) and t[peaks[-1]] > self.last_beat_t + 0.25:
            self.last_beat_t = t[peaks[-1]]
            self.heart.beat()

        # ----- 2. 頻譜：每 SPEC_UPDATE_SEC 秒重算一次 -----
        if force_spectrum or not (0 <= now - self.last_spec_t < SPEC_UPDATE_SEC):
            self.last_spec_t = now
            self.fft_bpm = self._update_spectrum(t, r, f, now, valid_start)
        fft_bpm = self.fft_bpm

        # ----- 3. 波形：只顯示最近 win 秒 -----
        win = self.win_sec
        show = t >= now - win
        # 蠟筆線每一點都要畫好幾筆，點數比像素多時先減少點數（每段只留最高、最低點）。
        # 段長只看「每畫面幾秒」和圖寬，固定不變，捲動時才不會閃。
        seg = int(win * FS / max(1.0, self.pw_raw.width() / PX_PER_SEGMENT))
        first = self.n_samples - len(t) + int(np.argmax(show))   # 畫面第一點的樣本編號
        self.curve_raw.setData(*minmax_decimate(t[show], r[show], seg, first))
        self.curve_filt.setData(*minmax_decimate(t[show], f[show], seg, first))
        # 黃點：畫面比 HR_SEC 寬時，另外在整個畫面範圍（手指放穩之後）找波峰，
        # 不然只有右邊最近 HR_SEC 秒才有點。心率仍然只用上面最近 HR_SEC 秒的結果。
        if win > HR_SEC:
            vidx = np.flatnonzero(t >= max(now - win, valid_start))
            shown_peaks = vidx[detect_peaks(t[vidx], f[vidx])] if len(vidx) else vidx
        else:
            shown_peaks = peaks
        pk = shown_peaks[t[shown_peaks] >= now - win]
        self.peak_dots.setData(t[pk], f[pk])
        x0 = t[show][0]
        # 剛開始資料還不滿一個畫面時，仍固定顯示 win 秒寬，避免畫面一直縮放
        self.pw_raw.setXRange(x0, max(x0 + win, now), padding=0)

        # ----- 4. 心率趨勢 -----
        if now >= self.next_trend_t:
            self.next_trend_t = now + TREND_STEP
            self.trend_t.append(now)
            self.trend_peak.append(bpm if bpm is not None else np.nan)
            self.trend_fft.append(fft_bpm if fft_bpm is not None else np.nan)
            tt = np.fromiter(self.trend_t, float)
            yp = np.fromiter(self.trend_peak, float)
            yf = np.fromiter(self.trend_fft, float)
            # NaN（沒手指、量測中）的地方斷開，不要畫成一條直線連過去
            self.curve_tr_peak.setData(tt, yp, connect="finite")
            self.curve_tr_fft.setData(tt, yf, connect="finite")
            self.pw_trend.setXRange(max(0.0, now - TREND_SEC), max(now, 30.0), padding=0.02)
            finite = np.r_[yp[np.isfinite(yp)], yf[np.isfinite(yf)]]
            lo = min(40.0, finite.min() - 5) if len(finite) else 40.0
            hi = max(140.0, finite.max() + 5) if len(finite) else 140.0
            self.pw_trend.setYRange(lo, hi, padding=0)

        # ----- 5. 左側心率與狀態 -----
        self.heart.set_mode("heart" if finger_on else "finger")
        self._set_text(self.bpm_label, f"{bpm:.0f}" if bpm is not None else "--")
        self._set_text(self.fft_label, f"頻譜估計：{fft_bpm:.0f} BPM" if fft_bpm else "頻譜估計：-- BPM")
        if not finger_on:
            self.status_chip.set_status("沒有手指，請放上感測器", CORAL)
        elif not settled:
            self.status_chip.set_status("訊號穩定中…", MUSTARD)
        elif bpm is None:
            self.status_chip.set_status("量測中…", SKY)
        else:
            self.status_chip.set_status("量測中 ♥", GRASS)

    def _update_spectrum(self, t, r, f, now, valid_start):
        """更新頻譜圖，回傳由濾波後訊號主頻算出的 BPM（資料不夠時回傳 None）。"""
        sidx = np.flatnonzero(t >= max(now - SPEC_SEC, valid_start))
        if len(sidx) < MIN_SPEC_SEC * FS:
            self.curve_spec.setData([], [])
            self.spec_star.setData([], [])
            self.spec_text.setText("")
            self._set_text(self.spec_info, "等手指放穩幾秒…")
            return None
        freqs, amp_f = amplitude_spectrum(f[sidx])
        i0 = dominant_freq(freqs, amp_f)      # 心率一律用濾波後的頻譜來估計
        f0 = freqs[i0]
        amp = amp_f if self.spec_source.currentIndex() == 0 else amplitude_spectrum(r[sidx])[1]
        keep = freqs <= SPEC_XMAX
        log = self.log_check.isChecked()
        if log:
            amp = np.maximum(amp, 1e-4)       # 取對數前避免 0
        # 星號（PlotDataItem）會自動套用對數刻度；蠟筆曲線和 TextItem 不會，要自己取 log10
        self.curve_spec.setData(freqs[keep], np.log10(amp[keep]) if log else amp[keep])
        self.spec_star.setData([f0], [amp[i0]])
        self.spec_text.setPos(f0, np.log10(amp[i0]) if log else amp[i0])
        self.spec_text.setText(f"{f0:.2f} Hz ≈ {f0 * 60:.0f} BPM")
        # Δf：補零後的頻率解析度（相鄰兩點差幾 Hz）
        self._set_text(self.spec_info, f"近 {len(sidx) / FS:.0f} 秒 · Δf {FS / max(NFFT, len(sidx)):.3f} Hz")
        return f0 * 60

    @staticmethod
    def _set_text(label, text):
        if label.text() != text:          # 文字沒變就不要觸發重畫
            label.setText(text)


# ===== 主程式 =====
def create_app(argv):
    """建立 QApplication 並套用手繪風（字型、樣式表）。"""
    app = QApplication.instance() or QApplication(argv)
    pg.setConfigOptions(antialias=True)
    init_fonts()
    app.setStyle("Fusion")
    app.setFont(hand_font(11))
    app.setStyleSheet(STYLE_SHEET)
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
