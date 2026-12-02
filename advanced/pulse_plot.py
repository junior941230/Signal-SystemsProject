# -*- coding: utf-8 -*-
"""Arduino 紅外光脈搏信號即時顯示（進階版）。

與講義的 pulse_plot.py 讀同一種資料（每行 micros,adc），多做了這些事：
  - 未指定埠號時自動偵測，優先選說明含 Arduino 或 USB 的序列埠
  - micros() 約 70 分鐘回捲一次、Arduino 中途重新啟動時，時間軸仍然連續
  - 統計並提示被丟棄的殘缺資料行

用法：
    python pulse_plot.py
    python pulse_plot.py COM4
"""
import argparse
import sys
import time
from collections import deque

import matplotlib.pyplot as plt
import numpy as np

FS_NOMINAL = 100.0
WIN_SEC = 5.0
MAXLEN = int(FS_NOMINAL * WIN_SEC)


def find_port():
    """列出所有序列埠，優先回傳說明裡像 Arduino 或 USB 轉序列的那一個。"""
    from serial.tools import list_ports

    ports = list(list_ports.comports())
    if not ports:
        sys.exit("找不到序列埠；請檢查 Arduino 的 USB 線是否接好。")
    # Windows 上常有主機板內建的 COM1；優先選說明裡像 Arduino 或 USB 轉序列的埠
    keywords = ("arduino", "ch340", "ch910", "usb")
    arduino_like = [p for p in ports
                    if any(k in (p.description or "").lower() for k in keywords)]
    port = (arduino_like or ports)[0].device
    print("可用的序列埠：" + "、".join(f"{p.device}（{p.description}）" for p in ports))
    print(f"自動選用序列埠：{port}；選錯時請在指令後面加上埠號，例如 COM4")
    return port


def serial_source(port):
    """讀取 Arduino 的 ``micros,adc`` 資料，產生 (秒, ADC)；暫時沒有資料時產生 None。"""
    import serial

    ser = serial.Serial(port, 115200, timeout=0.2)
    # 開啟序列埠會讓 Arduino 重新啟動，micros() 從 0 開始計時。
    # 等它開機完成，再清掉開機前殘留的資料與第一行可能不完整的資料。
    time.sleep(2.0)
    ser.reset_input_buffer()
    ser.readline()
    previous_tick = None
    elapsed = 0.0
    dropped = 0
    try:
        while True:
            raw = ser.readline().decode("ascii", errors="ignore").strip()
            if not raw:
                yield None        # 暫時沒有資料：讓主迴圈去更新畫面，視窗才不會沒有回應
                continue
            try:
                tick_text, adc_text = raw.split(",")
                tick = int(tick_text)
                adc = int(adc_text)
                if not 0 <= adc <= 1023:
                    raise ValueError("ADC out of range")
            except ValueError:
                dropped += 1
                if dropped % 50 == 1:
                    print(f"[warn] 已丟棄 {dropped} 行無法解析的資料：{raw!r}")
                continue
            if previous_tick is not None:
                # 以 2**32 取餘數求相鄰時間差，micros() 回捲時差值仍然正確。
                dt_us = (tick - previous_tick) % 2**32
                if 0 < dt_us < 1_000_000:
                    elapsed += dt_us / 1e6
                else:
                    # 時間差為 0 或超過 1 秒：Arduino 重新啟動或資料錯誤，
                    # 以標稱取樣間隔接續，不讓時間軸跳躍。
                    print(f"[warn] 時間戳不連續（{previous_tick} -> {tick}），以 "
                          f"{1/FS_NOMINAL:.3f} s 接續")
                    elapsed += 1.0 / FS_NOMINAL
            previous_tick = tick
            yield elapsed, adc
    finally:
        ser.close()


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", nargs="?", help="序列埠；省略時自動尋找")
    return parser.parse_args()


def main():
    args = parse_args()
    port = args.port or find_port()
    source = serial_source(port)
    ts = deque(maxlen=MAXLEN)
    ys = deque(maxlen=MAXLEN)

    fig, ax = plt.subplots(figsize=(9, 4))
    line, = ax.plot([], [], "b-", lw=1.0)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("ADC value")
    ax.set_title("Raw signal")
    ax.grid(True)
    fig.tight_layout()
    plt.show(block=False)

    print("plotting data...（關閉視窗或按 Ctrl-C 結束）")
    try:
        while plt.fignum_exists(fig.number):
            for _ in range(10):
                sample = next(source)
                if sample is None:
                    break
                ts.append(sample[0])
                ys.append(sample[1])

            if len(ts) > 1:
                t = np.fromiter(ts, float)
                y = np.fromiter(ys, float)
                line.set_data(t, y)
                ax.set_xlim(t[0], max(t[0] + WIN_SEC, t[-1]))
                ax.set_ylim(y.min() - 5, y.max() + 5)
                fig.canvas.draw()
            fig.canvas.flush_events()
    except (KeyboardInterrupt, StopIteration):
        print("\nexiting")
    finally:
        source.close()


if __name__ == "__main__":
    main()
