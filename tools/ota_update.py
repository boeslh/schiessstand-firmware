#!/usr/bin/env python3
"""Firmware-Update (OTA) fuer die Schiessstand-Firmware ab Rev 4.24.0.

Ueberträgt eine firmware.bin ueber die normale Befehlsverbindung:

    OTA BEGIN <groesse> <sha256>  ->  OTA DATA <offset> <base64> ...  ->  OTA END

Danach startet der ESP32 neu; das Skript wartet auf die neue Firmware und
sendet OTA CONFIRM (sonst springt der ESP32 nach 3 Minuten zurueck).

Verbindungswege:
  --listen [PORT]      Rolle des Stand-PCs: der ESP32 verbindet sich per TCP
                       (SET HOST/PORT). Die Stand-Software muss dafuer beendet
                       sein, da sie denselben Port belegt.
  --connect HOST:PORT  Serial-to-Ethernet-Adapter im TCP-Server-Modus
  --serial COMx        USB-Konsole oder Adapter ueber virtuellen COM-Port
                       (--baud, Default 115200; braucht pyserial)

Signatur: --psk <64 Hex> oder Umgebungsvariable SCHIESSSTAND_PSK. Ohne PSK
werden die Befehle unsigniert gesendet - das akzeptiert der ESP32 nur ueber
USB (bzw. wenn auf dem Geraet kein PSK konfiguriert ist).

Beispiele:
  python tools/ota_update.py .pio/build/esp32dev/firmware.bin --listen 9000
  python tools/ota_update.py firmware.bin --connect 192.168.1.50:4001
  python tools/ota_update.py firmware.bin --serial COM5
"""

import argparse
import base64
import hashlib
import hmac
import json
import os
import socket
import sys
import time

CHUNK_DEFAULT = 512
ID_PREFIX = b"~FWID:schiessstand:"


# ---------------------------------------------------------------------------
# Verbindungen: zeilenweise lesen/schreiben
# ---------------------------------------------------------------------------

class SocketLink:
    def __init__(self, sock):
        self.sock = sock
        self.buf = b""

    def write(self, data: bytes):
        self.sock.sendall(data)

    def readline(self, timeout: float):
        deadline = time.monotonic() + timeout
        while b"\n" not in self.buf:
            remain = deadline - time.monotonic()
            if remain <= 0:
                return None
            self.sock.settimeout(remain)
            try:
                d = self.sock.recv(4096)
            except socket.timeout:
                return None
            if not d:
                raise ConnectionError("Verbindung geschlossen")
            self.buf += d
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode("utf-8", "replace").strip("\r")

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


class SerialLink:
    def __init__(self, port, baud):
        import serial  # pyserial
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.buf = b""

    def write(self, data: bytes):
        self.ser.write(data)
        self.ser.flush()

    def readline(self, timeout: float):
        deadline = time.monotonic() + timeout
        while b"\n" not in self.buf:
            if time.monotonic() >= deadline:
                return None
            self.buf += self.ser.read(self.ser.in_waiting or 1)
        line, self.buf = self.buf.split(b"\n", 1)
        return line.decode("utf-8", "replace").strip("\r")

    def close(self):
        self.ser.close()


def accept_esp(server, timeout):
    server.settimeout(timeout)
    conn, addr = server.accept()
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print(f"ESP32 verbunden: {addr[0]}:{addr[1]}")
    return SocketLink(conn)


# ---------------------------------------------------------------------------
# Protokoll
# ---------------------------------------------------------------------------

class Device:
    def __init__(self, link, psk: bytes, verbose=False):
        self.link = link
        self.psk = psk
        self.verbose = verbose

    def send(self, cmd: str):
        line = cmd
        if self.psk:
            tag = hmac.new(self.psk, cmd.encode(), hashlib.sha256).digest()[:8].hex()
            line = f"{tag} {cmd}"
        if self.verbose:
            print(">>", cmd[:100])
        self.link.write((line + "\n").encode())

    def recv_json(self, timeout):
        """Naechstes JSON-Telegramm (Signatur-Praefix wird entfernt)."""
        deadline = time.monotonic() + timeout
        while True:
            remain = deadline - time.monotonic()
            if remain <= 0:
                return None
            line = self.link.readline(remain)
            if line is None:
                return None
            start = line.find("{")
            if start < 0:
                continue  # Konsolenzeile / Echo
            try:
                msg = json.loads(line[start:])
            except ValueError:
                continue
            if self.verbose and msg.get("type") != "ota":
                print("<<", line[start:][:120])
            return msg

    def wait_for(self, pred, timeout):
        deadline = time.monotonic() + timeout
        while True:
            remain = deadline - time.monotonic()
            if remain <= 0:
                return None
            msg = self.recv_json(remain)
            if msg is None:
                return None
            if msg.get("type") == "error":
                return msg
            if pred(msg):
                return msg

    def request(self, cmd, pred, timeout=10.0):
        self.send(cmd)
        return self.wait_for(pred, timeout)


def image_version(data: bytes):
    i = data.find(ID_PREFIX)
    while i >= 0:
        j = i + len(ID_PREFIX)
        k = data.find(b";", j, j + 16)
        ver = data[j:k] if k > 0 else b""
        if ver and all(c in b"0123456789." for c in ver) and ver[:1].isdigit():
            return ver.decode()
        i = data.find(ID_PREFIX, i + 1)
    return None


def upload(dev: Device, data: bytes, chunk: int, window: int):
    sha = hashlib.sha256(data).hexdigest()
    st = dev.request("OTA STATUS", lambda m: m.get("type") == "ota" and "state" in m)
    if not st or st.get("type") == "error":
        raise RuntimeError(f"Keine Antwort auf OTA STATUS: {st}")
    print(f"Geraet: Firmware {st.get('fw')} ({st.get('partition')}), "
          f"Platz {st.get('max_size')} Bytes, Zustand {st.get('state')}")
    if len(data) > int(st.get("max_size", 0)):
        raise RuntimeError("Image ist groesser als die App-Partition")

    r = dev.request(f"OTA BEGIN {len(data)} {sha}",
                    lambda m: m.get("cmd") == "ota_begin")
    if not r or r.get("type") == "error":
        raise RuntimeError(f"OTA BEGIN abgelehnt: {r}")
    chunk = min(chunk, int(r.get("chunk_max", chunk)))

    t0 = time.monotonic()
    acked = 0
    sent = 0
    last_print = 0.0
    while acked < len(data):
        # Fenster auffuellen
        while sent < len(data) and sent - acked < window * chunk:
            piece = data[sent:sent + chunk]
            dev.send(f"OTA DATA {sent} {base64.b64encode(piece).decode()}")
            sent += len(piece)
        msg = dev.wait_for(lambda m: m.get("type") == "ota", 15.0)
        if msg is None:
            # Quittung verloren: ab dem letzten bestaetigten Offset neu senden
            print("\nTimeout - sende ab", acked, "erneut")
            sent = acked
            continue
        if msg.get("type") == "error":
            if msg.get("msg") == "ota offset":
                # Geraet erwartet einen anderen Block: dort fortsetzen
                acked = sent = int(msg["expected"])
                continue
            raise RuntimeError(f"Fehler: {msg}")
        if msg.get("state") == "aborted":
            raise RuntimeError(f"Update abgebrochen: {msg}")
        if "ack" in msg:
            acked = max(acked, int(msg["ack"]))
        now = time.monotonic()
        if now - last_print > 0.5 or acked == len(data):
            rate = acked / max(now - t0, 0.001) / 1024
            print(f"\r{acked}/{len(data)} Bytes ({100 * acked // len(data)} %, "
                  f"{rate:.1f} KB/s)   ", end="", flush=True)
            last_print = now
    print()

    r = dev.request("OTA END", lambda m: m.get("cmd") == "ota_end", timeout=20.0)
    if not r or r.get("type") == "error":
        raise RuntimeError(f"OTA END fehlgeschlagen: {r}")
    print(f"Image geprueft: {r.get('fw_old')} -> {r.get('fw_new')}, ESP32 startet neu")
    return r.get("fw_new")


def confirm(dev: Device, fw_new: str, timeout: float, reconnect=None):
    """Nach dem Neustart: Version pruefen und OTA CONFIRM senden.
    reconnect: baut die Verbindung neu auf, falls sie beim Neustart abreisst."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            st = dev.request("OTA STATUS",
                             lambda m: m.get("type") == "ota" and "state" in m, timeout=3.0)
        except (ConnectionError, OSError):
            if reconnect is None:
                raise
            time.sleep(2)
            try:
                dev.link.close()
                dev.link = reconnect()
            except OSError:
                pass
            continue
        if st and st.get("type") == "ota":
            if st.get("fw") != fw_new:
                raise RuntimeError(f"Geraet meldet Firmware {st.get('fw')} statt {fw_new} "
                                   f"(letztes Ergebnis: {st.get('last')})")
            if st.get("state") != "confirm_pending":
                print(f"Firmware {fw_new} laeuft, Zustand {st.get('state')} - nichts zu bestaetigen")
                return
            r = dev.request("OTA CONFIRM", lambda m: m.get("cmd") == "ota_confirm")
            if r and r.get("type") == "ok":
                print(f"Bestaetigt: Firmware {r.get('fw')} auf {r.get('partition')}")
                return
            raise RuntimeError(f"OTA CONFIRM fehlgeschlagen: {r}")
    raise RuntimeError("Neue Firmware hat sich nicht gemeldet - der ESP32 springt "
                       "ohne Bestaetigung nach 3 Minuten zurueck")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("image", help="firmware.bin")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--listen", type=int, nargs="?", const=9000, metavar="PORT")
    g.add_argument("--connect", metavar="HOST:PORT")
    g.add_argument("--serial", metavar="PORT")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--psk", default=os.environ.get("SCHIESSSTAND_PSK", ""))
    ap.add_argument("--chunk", type=int, default=CHUNK_DEFAULT,
                    help="Bytes je OTA DATA (max. 768, Default 512)")
    ap.add_argument("--window", type=int, default=0,
                    help="Bloecke ohne Quittung unterwegs (Default: TCP 4, seriell 1)")
    ap.add_argument("--no-confirm", action="store_true",
                    help="kein OTA CONFIRM senden (Host bestaetigt selbst)")
    ap.add_argument("--wait", type=float, default=150.0,
                    help="Sekunden, die auf die neue Firmware gewartet wird")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    with open(args.image, "rb") as f:
        data = f.read()
    if not data or data[0] != 0xE9:
        sys.exit("Keine ESP32-App (erstes Byte nicht 0xE9) - firmware.bin verwenden")
    ver = image_version(data)
    if not ver:
        sys.exit("Image enthaelt keine Schiessstand-Kennung (erst ab Rev 4.24.0)")
    print(f"Image: {args.image}, {len(data)} Bytes, Firmware {ver}")

    psk = bytes.fromhex(args.psk) if args.psk else b""
    if psk and len(psk) != 32:
        sys.exit("PSK muss 64 Hex-Zeichen lang sein")

    server = None
    reconnect = None
    if args.listen is not None:
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("", args.listen))
        server.listen(1)
        print(f"Warte auf ESP32 an Port {args.listen} ...")
        link = accept_esp(server, 120)
        window = args.window or 4
    elif args.connect:
        host, port = args.connect.rsplit(":", 1)

        def connect_adapter():
            sock = socket.create_connection((host, int(port)), timeout=10)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return SocketLink(sock)
        reconnect = connect_adapter
        link = connect_adapter()
        window = args.window or 1   # Adapter -> UART: kein Puffer fuer mehrere Bloecke
    else:
        link = SerialLink(args.serial, args.baud)
        window = args.window or 1

    dev = Device(link, psk, args.verbose)
    try:
        fw_new = upload(dev, data, max(16, min(args.chunk, 768)), window)
        if args.no_confirm:
            print("Kein OTA CONFIRM gesendet - der Host muss binnen 3 Minuten bestaetigen")
            return
        if server is not None:
            link.close()
            print("Warte auf Neuverbindung der neuen Firmware ...")
            dev.link = accept_esp(server, args.wait)
        else:
            time.sleep(3)  # Neustart abwarten (Seriell/Adapter bleiben verbunden)
        confirm(dev, fw_new, args.wait, reconnect)
    except (RuntimeError, ConnectionError, OSError) as e:
        sys.exit(f"\nFEHLER: {e}")
    finally:
        dev.link.close()
        if server is not None:
            server.close()


if __name__ == "__main__":
    main()
