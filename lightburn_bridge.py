"""LightBurn用 中継ソフト（A軸連動ブリッジ）

LightBurn はXの命令しか送れないため、A軸ドライバーに挿した2本目のモーターが
動かない。このソフトが LightBurn と基板の間に入り、X座標を含む行に同じ値の
A座標を足して基板へ送る（plasma-cam の「A軸をX軸に連動させる」と同じ処理）。

使い方:
  1. plasma-cam を閉じる（USBシリアルは同時に1つのソフトしか使えない）
  2. python lightburn_bridge.py --port COM5
  3. LightBurn の機器設定で、接続を「Ethernet/TCP」、アドレス 127.0.0.1、
     ポート 23（--listen-port を変えたときはそのポート）にする
  ※ plasma-cam 側の「A軸連動」は、plasma-cam を使うときだけ使う（二重に足さない）

リアルタイム命令（? ! ~ Ctrl-X など）は加工せず即座に通す。
"""
import argparse
import re
import socket
import sys
import threading
import time

import serial

# GRBLのリアルタイム1バイト命令（行の途中でも即座に処理される）
_REALTIME = {ord('?'), ord('!'), ord('~'), 0x18}
_X_RE = re.compile(r'X(-?\d+\.?\d*|-?\.\d+)')
_A_RE = re.compile(r'A-?[\d.]')


def is_realtime(b: int) -> bool:
    """リアルタイム命令か（0x80以上の拡張命令を含む）"""
    return b in _REALTIME or b >= 0x80


def add_a_axis(line: str) -> str:
    """X座標を含む行に、同じ値のA座標を足す。
    plasma-cam の _sync_a_axis_line と同じ規則:
    すでにAの指定がある行・コメント行・$系（ジョグ $J= 以外）は触らない。"""
    s = line.strip()
    if not s or s[0] in '(;':
        return line
    if s[0] == '$' and not s.upper().startswith('$J='):
        return line
    if _A_RE.search(s):
        return line
    m = _X_RE.search(s)
    if not m:
        return line
    return f'{s} A{m.group(1)}'


class Bridge:
    def __init__(self, ser: serial.Serial, verbose: bool):
        self.ser = ser
        self.verbose = verbose
        self.write_lock = threading.Lock()
        self.client = None          # 接続中のLightBurn側ソケット
        self.client_lock = threading.Lock()
        self.alive = True

    # ---- 基板 → LightBurn（そのまま通す） ----
    def serial_to_client(self):
        while self.alive:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except (serial.SerialException, OSError) as e:
                print(f'❌ シリアル切断: {e}')
                self.alive = False
                return
            if not data:
                continue
            with self.client_lock:
                c = self.client
            if c is None:
                continue          # LightBurn未接続の間の応答は捨てる
            try:
                c.sendall(data)
            except OSError:
                pass              # 切断は client_to_serial 側で処理する

    # ---- LightBurn → 基板（行にAを足す） ----
    def client_to_serial(self, conn: socket.socket):
        buf = b''
        while self.alive:
            try:
                data = conn.recv(1024)
            except OSError:
                break
            if not data:
                break
            out = bytearray()
            for b in data:
                if is_realtime(b):
                    if b == 0x18:
                        buf = b''     # ソフトリセット: 書きかけの行は破棄
                    out.append(b)     # リアルタイム命令は即時そのまま
                elif b in (10, 13):
                    if buf:
                        line = buf.decode('ascii', errors='replace')
                        new = add_a_axis(line)
                        if self.verbose and new != line:
                            print(f'  {line.strip()}  →  {new}')
                        out += new.encode('ascii', errors='replace') + b'\n'
                        buf = b''
                else:
                    buf += bytes([b])
            if out:
                try:
                    with self.write_lock:
                        self.ser.write(bytes(out))
                except (serial.SerialException, OSError) as e:
                    print(f'❌ シリアル書き込み失敗: {e}')
                    self.alive = False
                    break

    def serve(self, listen_port: int):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # 自分のPC内からの接続だけ受け付ける
        srv.bind(('127.0.0.1', listen_port))
        srv.listen(1)
        srv.settimeout(1.0)
        print(f'待機中: LightBurn を 127.0.0.1:{listen_port} (Ethernet/TCP) につないでください')
        threading.Thread(target=self.serial_to_client, daemon=True).start()
        while self.alive:
            try:
                conn, addr = srv.accept()
            except socket.timeout:
                continue
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            print('LightBurn 接続')
            with self.client_lock:
                self.client = conn
            self.client_to_serial(conn)
            with self.client_lock:
                self.client = None
            conn.close()
            print('LightBurn 切断')


def main():
    ap = argparse.ArgumentParser(description='LightBurn用 A軸連動ブリッジ')
    ap.add_argument('--port', required=True, help='基板のCOMポート 例: COM5')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--listen-port', type=int, default=23)
    ap.add_argument('--verbose', action='store_true', help='Aを足した行を表示')
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1, write_timeout=1)
    except serial.SerialException as e:
        print(f'❌ {args.port} を開けません（plasma-cam等が使用中では？）: {e}')
        sys.exit(1)
    print(f'基板に接続: {args.port} @ {args.baud}')
    try:
        Bridge(ser, args.verbose).serve(args.listen_port)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == '__main__':
    main()
