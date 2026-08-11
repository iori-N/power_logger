#!/usr/bin/env python3
"""
プログラム②  ミニPC側ロガー
ESP32からシリアルで届くCSVを受信し、受信時刻を付けてファイルに保存する。

準備:  pip install pyserial
実行:  python pc_logger.py
停止:  Ctrl + C
"""

import os
import csv
from datetime import datetime

import serial
import serial.tools.list_ports

time = datetime.now()

# === 設定（自分の環境に合わせる）===
PORT    = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_c8a87815484fea1185da8b8b7d77156c-if00-port0"            # Windows例。Linux:"/dev/ttyUSB0"  Mac:"/dev/cu.usbserial-XXXX"
BAUD    = 115200            # ★ESP32側 Serial.begin() と必ず一致させる
OUTFILE = f"{time.year}-{time.month}-{time.day}-{time.hour}-{time.minute}-{time.second}-powerlog.csv"
# ===================================


def show_ports():
    """接続中のシリアルポート一覧。PORTが分からないとき確認に使う。"""
    print("見つかったシリアルポート:")
    found = list(serial.tools.list_ports.comports())
    if not found:
        print("  （なし。USBケーブルとドライバを確認）")
    for p in found:
        print(f"  {p.device}  ({p.description})")
    print()


def main():
    show_ports()
    print(f"{PORT} を {BAUD}bps で開きます ...")
    ser = serial.Serial(PORT, BAUD, timeout=1)

    # ファイルが無い/空のときだけヘッダを書く（追記運用に対応）
    need_header = (not os.path.exists(OUTFILE)) or os.path.getsize(OUTFILE) == 0

    with open(OUTFILE, "a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        if need_header:
            writer.writerow(["pc_time", "esp_ms", "bus_V", "current_A", "power_W"])
            f.flush()

        print("記録開始。停止は Ctrl + C\n")
        try:
            while True:
                line = ser.readline().decode("utf-8", errors="ignore").strip()

                if not line or line.startswith("#"):
                    continue                       # 空行・ヘッダ/コメント行は飛ばす

                cols = line.split(",")
                if len(cols) != 4:
                    continue                       # 列数が合わない壊れ行は捨てる

                pc_time = datetime.now().isoformat(timespec="milliseconds")
                writer.writerow([pc_time, *cols])
                f.flush()                          # 即ディスクへ（電源断対策）

                print(pc_time, line)               # 確認用。重ければこの行を消す
        except KeyboardInterrupt:
            print("\n停止しました。")
        finally:
            ser.close()


if __name__ == "__main__":
    main()
