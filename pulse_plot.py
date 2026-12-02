# -*- coding: utf-8 -*-
# pulse_plot.py - 讀取 Arduino 送來的「micros,adc」，即時畫出滾動波形
import time
from collections import deque

import matplotlib.pyplot as plt
import serial

# ===== 參數設定 =====
strPort = 'COM6'          # 改成你的 Arduino 序列埠
WIN_SEC = 5               # 畫面顯示幾秒的資料
MAXLEN = int(100 * WIN_SEC)   # 取樣率 100 Hz，畫面內的樣本數

ts = deque(maxlen=MAXLEN)   # 時間（秒）
ys = deque(maxlen=MAXLEN)   # ADC 值

# 開啟序列埠會讓 Arduino 重新啟動。先等 2 秒讓它開機完成，
# 再清掉緩衝裡殘留的舊資料，並丟掉第一行（可能只收到半行）。
ser = serial.Serial(strPort, 115200, timeout=0.2)
time.sleep(2)
ser.reset_input_buffer()
ser.readline()

fig, ax = plt.subplots()
line, = ax.plot([], [], 'b-')
ax.set_xlabel('t [s]')
ax.set_ylabel('ADC value')
ax.grid(True)
plt.show(block=False)

print('plotting data...（關閉視窗或按 Ctrl-C 結束）')
first_tick = None
try:
    while plt.fignum_exists(fig.number):
        for ii in range(10):
            raw = ser.readline()
            if not raw:
                break                     # 暫時沒有資料：先去更新畫面
            try:
                tick_text, adc_text = raw.decode().strip().split(',')
                tick = int(tick_text)     # Arduino 的 micros()，單位是微秒
                adc = int(adc_text)
            except ValueError:
                continue                  # 殘缺的資料行直接跳過
            if first_tick is None:
                first_tick = tick
            ts.append((tick - first_tick) / 1e6)   # 換算成從開始算起的秒數
            ys.append(adc)

        if len(ts) > 1:
            line.set_data(ts, ys)
            ax.set_xlim(ts[0], ts[0] + WIN_SEC)
            ax.set_ylim(min(ys) - 5, max(ys) + 5)  # 縱軸依資料自動縮放
            fig.canvas.draw()
        fig.canvas.flush_events()
except KeyboardInterrupt:
    print('exiting')
finally:
    ser.close()                           # 不論怎麼結束，都把序列埠關掉
