# -*- coding: utf-8 -*-
"""手繪蠟筆風格的外觀：配色、字型、鉛筆線框、蠟筆塗色、蠟筆線條和各種小元件。

這個檔案只管「長什麼樣子」，不管資料怎麼算（計算在 pulse_core.py）。
Qt 沒有現成的「手繪」元件，這裡自己用 QPainter 畫：
  - 鉛筆線框：每條邊切成幾段、加一點隨機抖動，起訖點稍微超出角落，再畫兩次
  - 蠟筆塗色：一層淡淡的底色，加上一條條粗細、深淺都隨機的斜線
  - 蠟筆線條（圖表裡的曲線）：用有顆粒的小圖當筆刷，疊好幾筆細線
亂數都用固定的 seed，所以每次重畫的筆觸都一樣，不會閃爍。

使用方式：建立 QApplication 之後先呼叫 apply_style(app)，載入手寫字型和樣式表。
"""
import math
import random
from pathlib import Path

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer
from PySide6.QtGui import (QBrush, QColor, QFont, QFontDatabase, QFontMetricsF, QIcon, QImage, QPainter, QPainterPath,
                           QPen, QPixmap)
from PySide6.QtWidgets import QPushButton, QVBoxLayout, QWidget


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
        self.scale = BEAT_SCALE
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
        draw_heart(p, self.SIZE, self.scale)


BEAT_SCALE = 1.28          # 心跳那一瞬間愛心放大的倍數


def draw_heart(p, size, scale=1.0, burst=None, line_width=2.4, ink_width=2.2, paper=None):
    """以 (0, 0) 為中心畫蠟筆愛心；scale > 1.08 時（正在跳）兩側冒出小線條。

    畫面左上角的愛心和程式圖示（icon_pixmap）都用這個函式畫。後面幾個參數是給圖示調整用的：
      burst：兩側小線條從多遠畫到多遠 (內半徑, 外半徑)；None 表示照 scale 決定
      line_width、ink_width：小線條、愛心外框的粗細
      paper：先用這個顏色把愛心塗滿（不透明），放在深色背景上才不會透出底色
    """
    if burst is None and scale > 1.08:
        r0 = size * 1.55
        burst = (r0, r0 + 16 * (scale - 1.0) / (BEAT_SCALE - 1.0))
    if burst is not None:
        # 跳動時兩側的小線條（像漫畫裡的「啵」）
        pen = QPen(QColor(MUSTARD_DARK), line_width)
        pen.setCapStyle(Qt.RoundCap)
        p.setPen(pen)
        r0, r1 = burst
        for deg in (150, 180, 210, -30, 0, 30):
            a = math.radians(deg)
            p.drawLine(QPointF(r0 * math.cos(a), r0 * math.sin(a)),
                       QPointF(r1 * math.cos(a), r1 * math.sin(a)))
    p.save()
    p.scale(scale, scale)
    heart = heart_path(size)
    if paper is not None:
        p.fillPath(heart, QColor(paper))
    crayon_fill(p, heart.boundingRect(), CORAL, 21, wash=0.55, spacing=3.5, clip=heart)
    pen = QPen(QColor(INK), ink_width)
    pen.setJoinStyle(Qt.RoundJoin)
    p.setPen(pen)
    p.setBrush(Qt.NoBrush)
    p.drawPath(heart)
    second = ink_width * 6 / 11              # 第二筆稍微錯開，像描了兩次
    p.setPen(QPen(qcolor(INK, 110), second))
    p.drawPath(heart.translated(second, second * 2 / 3))
    p.restore()


# ===== 程式圖示 =====
ICON_SIZES = (16, 20, 24, 32, 40, 48, 64, 128, 256)   # 標題列、工作列、Alt+Tab 等各種大小


def icon_pixmap(px):
    """畫一張 px × px 的程式圖示：正在跳的蠟筆愛心（透明背景）。"""
    pm = QPixmap(px, px)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing)
    k = px / 100.0                       # 圖示座標：100 × 100，中心是 (0, 0)
    p.translate(px / 2, px / 2 + 2 * k)
    p.scale(k, k)
    # 圖示很小時線條也跟著變細，所以設最小寬度（換算成實際像素約 1.3 px），才看得清楚
    line_w = max(4.0, 1.4 / k)
    ink_w = max(3.2, 1.25 / k)
    draw_heart(p, 31, burst=(39.0, 49.0 - line_w / 2), line_width=line_w, ink_width=ink_w, paper=PANEL)
    p.end()
    return pm


def app_icon():
    """程式圖示（各種尺寸都準備好，Windows 會挑最接近的來用）。"""
    icon = QIcon()
    for px in ICON_SIZES:
        icon.addPixmap(icon_pixmap(px))
    return icon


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


# ===== 圖表與整體樣式 =====
def make_plot(panel, xlabel, ylabel):
    """在 panel 裡建立一張配合手繪風的圖：紙色底、墨色座標軸、手寫字型。"""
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


def apply_style(app):
    """把手繪風套用到整個程式：反鋸齒、手寫字型、Fusion 樣式和樣式表（建立 QApplication 之後呼叫）。"""
    pg.setConfigOptions(antialias=True)
    init_fonts()
    app.setStyle("Fusion")
    app.setFont(hand_font(11))
    app.setStyleSheet(STYLE_SHEET)
