#!/usr/bin/env python3
"""
serve.py — мост «последовательный порт → браузер» для живой визуализации.

Читает CSV-строки от скетча tilt_compass, складывает последнее значение и
короткую историю, отдаёт их странице index.html по HTTP. Браузеру ничего
устанавливать не нужно, Web Serial не требуется — работает в любом браузере,
включая Firefox.

Запуск:
    python3 serve.py                      # порт /dev/ttyUSB0, страница на 8000
    python3 serve.py --port COM3          # Windows
    python3 serve.py --port /dev/ttyUSB0 --http 8080

Открыть в браузере: http://127.0.0.1:8000
Остановить: Ctrl+C
"""

import argparse
import csv
import json
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial
except ImportError:                      # pyserial не установлен — берём вложенный
    import sys
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "vendor"))
    import serial

HERE = os.path.dirname(os.path.abspath(__file__))
HISTORY_LEN = 900          # сколько точек хранить (5 Гц × 900 ≈ 3 минуты)

_lock = threading.Lock()
_history = deque(maxlen=HISTORY_LEN)
_state = {"ok": False, "sample": None, "last_rx": 0.0, "error": ""}
_log_file = None
_log_writer = None


def _publish(vals):
    """vals = [t, roll, pitch, hdr, hdrt, mx, my, mz, mod]"""
    sample = {
        "t": vals[0],
        "roll": vals[1],
        "pitch": vals[2],
        "hdr": vals[3],
        "hdrt": vals[4],
        "mx": vals[5],
        "my": vals[6],
        "mz": vals[7],
        "mod": vals[8],
    }
    with _lock:
        _state["sample"] = sample
        _state["ok"] = True
        _state["last_rx"] = time.time()
        _state["error"] = ""
        _history.append([vals[0], vals[1], vals[2], vals[3], vals[8]])
    if _log_writer is not None:
        _log_writer.writerow(vals)
        _log_file.flush()


def reader_loop(ser, baud):
    """Читает строки, включает CSV-режим, при перезагрузке платы включает снова."""
    ser.reset_input_buffer()
    time.sleep(2.5)                 # плата перезагружается при открытии порта
    ser.write(b"v")                 # включить CSV

    while True:
        try:
            raw = ser.readline()
        except serial.SerialException as exc:
            with _lock:
                _state["ok"] = False
                _state["error"] = "порт пропал: %s" % exc
            time.sleep(1.0)
            continue

        if not raw:
            with _lock:
                if _state["last_rx"] and time.time() - _state["last_rx"] > 3.0:
                    _state["ok"] = False
            continue

        line = raw.decode("utf-8", "ignore").strip()
        if not line:
            continue

        # служебные строки и шапка при перезагрузке
        if line.startswith("#"):
            continue
        if "Компас" in line or "Пошли измерения" in line:
            ser.write(b"v")
            continue

        parts = line.split(",")
        if len(parts) != 9:
            continue
        try:
            vals = [float(p) for p in parts]
        except ValueError:
            continue
        _publish(vals)


class Handler(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path.startswith("/data"):
            with _lock:
                payload = {
                    "ok": _state["ok"],
                    "error": _state["error"],
                    "age": (time.time() - _state["last_rx"]) if _state["last_rx"] else None,
                    "sample": _state["sample"],
                    "history": list(_history),
                }
            self._send(200, json.dumps(payload))
            return

        path = os.path.join(HERE, "index.html")
        try:
            with open(path, "rb") as f:
                self._send(200, f.read(), "text/html; charset=utf-8")
        except OSError:
            self._send(500, "index.html рядом со serve.py не найден")

    def log_message(self, *args):
        pass


def main():
    ap = argparse.ArgumentParser(description="Компас: порт → браузер")
    ap.add_argument("--port", default="/dev/ttyUSB0", help="последовательный порт")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--http", type=int, default=8000)
    ap.add_argument("--log", default="", help="файл CSV для записи (пусто — не писать)")
    args = ap.parse_args()

    global _log_file, _log_writer
    if args.log:
        _log_file = open(args.log, "a", newline="", encoding="utf-8")
        _log_writer = csv.writer(_log_file)
        if _log_file.tell() == 0:
            _log_writer.writerow(["t_ms", "roll", "pitch", "hdr_mag", "hdr_true",
                                  "mx", "my", "mz", "mod"])
        print("запись в файл:", args.log)

    try:
        ser = serial.Serial(args.port, args.baud, timeout=1,
                            rtscts=False, dsrdtr=False)
    except serial.SerialException as exc:
        print("не удалось открыть порт %s: %s" % (args.port, exc))
        print("проверьте порт и права: ls -l %s" % args.port)
        return 1

    t = threading.Thread(target=reader_loop, args=(ser, args.baud), daemon=True)
    t.start()

    srv = ThreadingHTTPServer(("127.0.0.1", args.http), Handler)
    print("данные с %s, страница: http://127.0.0.1:%d" % (args.port, args.http))
    print("остановить: Ctrl+C")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nостановлено")
    finally:
        srv.server_close()
        ser.close()
        if _log_file:
            _log_file.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
