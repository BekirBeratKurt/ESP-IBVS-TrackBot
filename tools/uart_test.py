"""
ESP-IBVS-TrackBot UART test aracı (protokol: PLAN.md §6)

ESP'nin log satırlarını gösterir, $ ile başlayan protokol mesajlarını ayrıştırıp
okunur şekilde yazar ve klavyeden girilen komutları checksum ekleyerek gönderir.
COM portu aynı anda tek programca açılabildiği için test sırasında
`idf.py monitor` yerine bu araç kullanılır.

Kurulum:   pip install pyserial
Kullanım:  python tools/uart_test.py COM5
           python tools/uart_test.py COM5 --baud 115200 --no-log
"""

import argparse
import math
import sys
import threading
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial bulunamadı. Kurmak için: pip install pyserial")


# PLAN.md §5 hata bitmask tablosu
ERROR_BITS = {
    0x01: "WIFI_ERROR",
    0x02: "GOT_IP_ERROR",
    0x04: "SERVER_ERROR",
    0x08: "CAMERA_INIT_ERROR",
    0x10: "UART_INIT_ERROR",
    0x20: "PAN_SERVO_INIT_ERROR",
    0x40: "TILT_SERVO_INIT_ERROR",
}

MODES = {0: "MANUAL", 1: "TRACK", 2: "HOME", 3: "TIMEOUT"}

HELP = """
Komutlar ($ ve checksum otomatik eklenir):
  E <ex> <ey>        hedef hatası gönder, örn: E 0.2 -0.1   (aralık -1..1)
  N                  hedef yok
  A <pan> <tilt>     manuel açı, örn: A 45 120
  H                  başlangıç konumu (90/90)
  T                  takip moduna geç
  S                  durum iste
  p x|y <kp> <ki> <kd>   eksen PID kazançlarını ayarla ve NVS'ye kaydet, örn: p x 40 0 0
  p x|y              eksenin kazançlarını sor
  p d                kayıtlı kazançları sil, Kconfig varsayılanlarına dön
  fake [hz] [sn]     sahte hedef akışı: daire çizen E mesajları (varsayılan 30 Hz, 5 sn)
  stop               sahte akışı durdur
  bad                bilerek yanlış checksum'lı mesaj gönder ($ERR,CHECKSUM beklenir)
  raw <metin>        metni olduğu gibi gönder (checksum eklenmez), örn: raw $E,0.1,0.1
  log on|off         ESP log satırlarını göster / gizle
  help               bu yardım
  q                  çıkış
"""


def checksum(body: str) -> int:
    """$ ile * arasındaki byte'ların XOR'u."""
    cs = 0
    for ch in body.encode("ascii"):
        cs ^= ch
    return cs


def build_message(body: str) -> bytes:
    return f"${body}*{checksum(body):02X}\n".encode("ascii")


def parse_message(line: str):
    """'$BODY*CS' satırını ayrıştırır. (alanlar, checksum_ok) döner."""
    payload = line[1:]
    cs_ok = None
    if "*" in payload:
        payload, cs_str = payload.split("*", 1)
        try:
            cs_ok = int(cs_str, 16) == checksum(payload)
        except ValueError:
            cs_ok = False
    return payload.split(","), cs_ok


def describe_mask(mask: int) -> str:
    if mask == 0:
        return "hata yok"
    return " | ".join(name for bit, name in ERROR_BITS.items() if mask & bit)


class UartTester:
    def __init__(self, port: str, baud: int, show_log: bool):
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = baud
        self.ser.timeout = 0.1
        # Bazı USB-TTL / ESP32-CAM-MB kartlarında DTR/RTS reset ve boot pinlerine bağlı;
        # port açılırken kartın resetlenmemesi ya da download moduna girmemesi için kapalı tutulur.
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()

        self.show_log = show_log
        self.running = True
        self.fake_thread = None
        self.fake_running = False
        self.print_lock = threading.Lock()

    def out(self, text: str):
        with self.print_lock:
            print(text, flush=True)

    # ---------------------------------------------------------------- alma

    def reader_loop(self):
        buf = b""
        while self.running:
            try:
                data = self.ser.read(256)
            except serial.SerialException as exc:
                self.out(f"!! Seri port hatası: {exc}")
                self.running = False
                break
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", errors="replace").rstrip("\r")
                if line:
                    self.handle_line(line)

    def handle_line(self, line: str):
        if not line.startswith("$"):
            if self.show_log:
                self.out(f"   {line}")
            return

        fields, cs_ok = parse_message(line)
        cs_note = "" if cs_ok in (None, True) else "  [CHECKSUM HATALI!]"
        cmd = fields[0]

        if cmd == "ST" and len(fields) == 5:
            try:
                mask = int(fields[1], 16)
                mode = MODES.get(int(fields[2]), f"?({fields[2]})")
                self.out(f"<< ST  mod={mode:<7} pan={fields[3]:>6}  tilt={fields[4]:>6}  "
                         f"hata=0x{mask:02X} ({describe_mask(mask)}){cs_note}")
                return
            except ValueError:
                pass
        elif cmd == "OK":
            self.out(f"<< OK  {','.join(fields[1:])}{cs_note}")
            return
        elif cmd == "ERR":
            self.out(f"<< ERR {','.join(fields[1:])}{cs_note}")
            return
        elif cmd == "PV" and len(fields) == 5:
            axis = {"X": "pan", "Y": "tilt"}.get(fields[1], fields[1])
            self.out(f"<< PV  {axis:<4} kp={fields[2]}  ki={fields[3]}  kd={fields[4]}{cs_note}")
            return

        self.out(f"<< {line}{cs_note}")

    # ---------------------------------------------------------------- gönderme

    def send(self, body: str):
        msg = build_message(body)
        self.ser.write(msg)
        self.out(f">> {msg.decode().strip()}")

    def fake_loop(self, hz: float, duration: float):
        """Daire çizen sahte hedef: ESP'nin E mesajlarını ve timeout'u kamerasız test etmek için."""
        period = 1.0 / hz
        start = time.time()
        count = 0
        while self.fake_running and self.running and (time.time() - start) < duration:
            t = time.time() - start
            ex = 0.5 * math.cos(2 * math.pi * 0.5 * t)
            ey = 0.5 * math.sin(2 * math.pi * 0.5 * t)
            body = f"E,{ex:.3f},{ey:.3f}"
            self.ser.write(build_message(body))
            count += 1
            time.sleep(period)
        self.fake_running = False
        self.out(f"-- sahte akış bitti ({count} mesaj). Timeout süresi sonunda mod TIMEOUT olmalı.")

    def handle_input(self, text: str) -> bool:
        parts = text.strip().split()
        if not parts:
            return True
        cmd = parts[0].lower()
        args = parts[1:]

        try:
            if cmd in ("q", "quit", "exit"):
                return False
            if cmd == "help":
                self.out(HELP)
            elif cmd == "e" and len(args) == 2:
                self.send(f"E,{float(args[0]):.3f},{float(args[1]):.3f}")
            elif cmd == "a" and len(args) == 2:
                self.send(f"A,{float(args[0]):.1f},{float(args[1]):.1f}")
            elif cmd in ("n", "h", "t", "s") and not args:
                self.send(cmd.upper())
            elif cmd == "p" and len(args) == 1 and args[0].lower() in ("x", "y", "d"):
                self.send(f"P,{args[0].upper()}")
            elif cmd == "p" and len(args) == 4 and args[0].lower() in ("x", "y"):
                kp, ki, kd = (float(v) for v in args[1:])
                self.send(f"P,{args[0].upper()},{kp:g},{ki:g},{kd:g}")
            elif cmd == "fake":
                if self.fake_running:
                    self.out("-- sahte akış zaten çalışıyor (durdurmak için: stop)")
                else:
                    hz = float(args[0]) if len(args) > 0 else 30.0
                    duration = float(args[1]) if len(args) > 1 else 5.0
                    self.fake_running = True
                    self.fake_thread = threading.Thread(target=self.fake_loop, args=(hz, duration), daemon=True)
                    self.fake_thread.start()
                    self.out(f"-- sahte akış başladı: {hz:.0f} Hz, {duration:.0f} sn")
            elif cmd == "stop":
                self.fake_running = False
            elif cmd == "bad":
                msg = b"$E,0.100,0.100*00\n"
                self.ser.write(msg)
                self.out(f">> {msg.decode().strip()}   (bilerek yanlış checksum)")
            elif cmd == "raw" and args:
                msg = (text.strip()[4:].strip() + "\n").encode("ascii")
                self.ser.write(msg)
                self.out(f">> {msg.decode().strip()}   (checksum eklenmedi)")
            elif cmd == "log" and args and args[0] in ("on", "off"):
                self.show_log = args[0] == "on"
                self.out(f"-- log satırları {'gösteriliyor' if self.show_log else 'gizlendi'}")
            else:
                self.out("?? Tanınmayan komut ya da eksik parametre. 'help' yazın.")
        except ValueError:
            self.out("?? Sayı bekleniyordu. 'help' yazın.")
        return True

    def run(self):
        reader = threading.Thread(target=self.reader_loop, daemon=True)
        reader.start()
        self.out(f"-- {self.ser.port} açıldı ({self.ser.baudrate} baud). Komutlar için 'help', çıkış için 'q'.")
        try:
            while self.running:
                if not self.handle_input(input()):
                    break
        except (KeyboardInterrupt, EOFError):
            pass
        finally:
            self.running = False
            self.fake_running = False
            time.sleep(0.2)
            self.ser.close()
            print("-- port kapatıldı")


def main():
    parser = argparse.ArgumentParser(description="ESP-IBVS-TrackBot UART test aracı")
    parser.add_argument("port", help="seri port, örn: COM5")
    parser.add_argument("--baud", type=int, default=115200, help="baud hızı (varsayılan 115200)")
    parser.add_argument("--no-log", action="store_true", help="ESP log satırlarını gizle, sadece $ mesajlarını göster")
    args = parser.parse_args()

    try:
        tester = UartTester(args.port, args.baud, show_log=not args.no_log)
    except serial.SerialException as exc:
        sys.exit(f"Port açılamadı: {exc}\n(idf.py monitor ya da başka bir program portu kullanıyor olabilir)")
    tester.run()


if __name__ == "__main__":
    main()
