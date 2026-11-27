#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
froeling.py – Fröling Lambdatronic S3200 (P3100-Protokoll) über RS232 auslesen

Zielsystem: Raspberry Pi 1B (heizraumpi), Raspberry Pi OS Lite, USB-RS232-Adapter,
läuft als root unter systemd (froeling.service).

Protokoll in Kurzform
---------------------
Telegramm  = CMD (2 Byte, z.B. "M1") + LEN (1 Byte) + DATEN (LEN Byte)
             + BCC (2 Byte, Summe aller vorherigen Bytes, big endian)
Ablauf     : Rz (Reset) -> Ra (Init, Sprache + User-ID -7 = Service-Code)
             -> Steuerung schickt MA/MB/MC/MD/ME/MF/MT/MU/MV/MS ..., jedes wird
                mit "Mx 01 01 BCC" quittiert
             -> "M2" (Uhrzeit) = Init fertig -> Rb senden
             -> danach zyklisch "M1" mit allen Messwerten (16 Bit signed,
                Reihenfolge wie in den MA-Telegrammen)
Timeout    : ca. 15 s ohne Quittung -> Steuerung verstummt, neu mit Ra starten

SD-Karten-schonend: Es wird nur geschrieben, was per Option verlangt wird.
JSON gehört nach /run (RAM), die Setup-Datei wird nur bei Änderung neu
geschrieben, CSV ist optional und hat ein eigenes Intervall.

Beispiele
---------
  froeling.py -v                                   # Tabelle alle 10 s auf der Konsole
  froeling.py -vv                                  # zusätzlich alle Telegramme als Hexdump
  froeling.py -q --mqtt broker.lan --ha-discovery  # Dauerbetrieb Richtung Home Assistant

Umgebungsvariablen (für systemd-EnvironmentFile, Passwort nicht in der Prozessliste):
  FROELING_MQTT_HOST, FROELING_MQTT_USER, FROELING_MQTT_PASS
"""

import argparse
import csv
import json
import logging
import os
import re
import signal
import socket
import sys
import threading
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("pyserial fehlt:  apt install python3-serial")

LOG = logging.getLogger("froeling")

CHARSET = "cp850"        # alter IBM-Zeichensatz der Steuerung (ä=84 ö=94 ü=81 ß=E1 °=F8)
LANGUAGE = 0
USER_ID = 0xFFF9         # -7 = Service-Code (wie in Perl/C)
INIT_WAIT = 2.0          # Pause zwischen Rz und Ra
RX_TIMEOUT = 20.0        # so lange kein Telegramm -> Session neu starten
ERROR_STATUS = {1: "aufgetreten", 2: "quittiert", 4: "behoben"}
PI_TEMP_FILE = "/sys/class/thermal/thermal_zone0/temp"
PI_TEMP_WARN = 75.0      # BCM2835 drosselt ab 85 °C


# --------------------------------------------------------------------------
# Hilfsfunktionen
# --------------------------------------------------------------------------
def checksum(data: bytes) -> bytes:
    s = sum(data) & 0xFFFF
    return bytes((s >> 8, s & 0xFF))


def frame(cmd: bytes, payload: bytes = b"") -> bytes:
    body = cmd + bytes((len(payload),)) + payload
    return body + checksum(body)


def r_cmd(letter: bytes) -> bytes:
    """Ra = Init, Rb = Werte zyklisch senden, Rc = Werte stoppen, Rz = Reset"""
    return frame(b"R" + letter, bytes((LANGUAGE, USER_ID >> 8, USER_ID & 0xFF)))


def ack(cmd: bytes) -> bytes:
    return frame(cmd, b"\x01")


def nak(cmd: bytes) -> bytes:
    return frame(cmd, b"\x00")


def u16(b: bytes, i: int) -> int:
    return int.from_bytes(b[i:i + 2], "big")


def s16(b: bytes, i: int) -> int:
    return int.from_bytes(b[i:i + 2], "big", signed=True)


def text(b: bytes) -> str:
    return b.decode(CHARSET, errors="replace").replace("\n", " ").strip()


def unit_of(byte: int) -> str:
    if byte in (0xF8, 0xB0):
        return "°C"
    return bytes((byte,)).decode(CHARSET, errors="replace").strip()


def slug(name: str) -> str:
    name = name.lower()
    for a, b in (("ä", "ae"), ("ö", "oe"), ("ü", "ue"), ("ß", "ss"), ("°", "")):
        name = name.replace(a, b)
    return re.sub(r"[^a-z0-9]+", "_", name).strip("_")


def bcd(x: int) -> int:
    return (x >> 4) * 10 + (x & 0x0F)


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


def pi_cpu_temp():
    try:
        with open(PI_TEMP_FILE) as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except (OSError, ValueError):
        return None


def write_if_changed(path: str, content: str) -> bool:
    """Schreibt nur, wenn sich der Inhalt geändert hat (schont die SD-Karte), atomar."""
    try:
        with open(path, encoding="utf-8") as f:
            if f.read() == content:
                return False
    except OSError:
        pass
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        f.write(content)
    os.replace(tmp, path)
    return True


# --------------------------------------------------------------------------
# Protokoll
# --------------------------------------------------------------------------
class Froeling:
    def __init__(self, port: str, baud: int, ack_delay: float = 0.02):
        self.port = port
        self.baud = baud
        self.ack_delay = ack_delay
        self.ser = None
        self.reset_state()

    def reset_state(self):
        self.running = False
        self.measurements = []   # Reihenfolge der Werte im M1-Telegramm (aus MA)
        self.formats = {}        # array_id -> {unit, comma, factor}  (aus MC)
        self.strings = {}        # (array_id, string_id) -> Text         (aus MB)
        self.param_names = {}    # param_id -> Menütext                  (aus MD)
        self.params = {}         # param_id -> Rahmendaten               (aus ME)
        self.modes = {}          # Betriebsarten                         (aus MF)
        self.error_texts = {}    # Fehlernummer -> Text                  (aus MT)
        self.errors = []         # Fehlerspeicher                        (aus MU/MV)
        self.sw_version = None
        self.controller_time = None
        self.values = {}

    # ---- Schicht 2: serielle Schnittstelle ------------------------------
    def open(self):
        self.ser = serial.Serial(self.port, self.baud, bytesize=8, parity="N",
                                 stopbits=1, timeout=1.0,
                                 xonxoff=False, rtscts=False, dsrdtr=False)
        self.ser.reset_input_buffer()
        LOG.info("Port %s @ %d 8N1 geöffnet", self.port, self.baud)

    def close(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def stop(self):
        """Wertübertragung beenden (Rc) und Port schließen."""
        if self.ser and self.running:
            try:
                self.send(r_cmd(b"c"))
            except Exception:
                pass
        self.close()

    def send(self, data: bytes):
        LOG.debug("> %s", hexs(data))
        self.ser.write(data)
        self.ser.flush()

    def read_telegram(self):
        """Komplettes, geprüftes Telegramm; b'' bei Prüfsummenfehler; None bei Timeout."""
        while True:
            b = self.ser.read(1)
            if not b:
                return None
            if b in (b"M", b"R"):
                break
            LOG.debug("verworfen: %02X", b[0])
        hdr = b + self.ser.read(2)
        if len(hdr) < 3:
            return None
        n = hdr[2]
        rest = self.ser.read(n + 2)
        if len(rest) < n + 2:
            return None
        tg = hdr + rest
        LOG.debug("< %s", hexs(tg))
        if checksum(tg[:-2]) != tg[-2:]:
            LOG.warning("Prüfsummenfehler bei %s – NAK", tg[:2].decode("ascii", "replace"))
            self.send(nak(tg[:2]))
            return b""
        return tg

    # ---- Schicht 3: Sitzung ---------------------------------------------
    def session(self, on_values, on_ready=None):
        """Init + Betrieb; kehrt zurück, wenn die Steuerung nicht mehr antwortet."""
        self.reset_state()
        self.send(r_cmd(b"z"))
        time.sleep(INIT_WAIT)
        self.send(r_cmd(b"a"))
        LOG.info("Initialisierung läuft (Ra gesendet) ...")
        last_rx = time.monotonic()

        while True:
            tg = self.read_telegram()
            if tg is None:
                if time.monotonic() - last_rx > RX_TIMEOUT:
                    LOG.warning("%.0f s kein Telegramm – Session wird neu gestartet", RX_TIMEOUT)
                    return
                continue
            if not tg:
                continue
            last_rx = time.monotonic()

            if tg[0:1] == b"R":          # Quittung der Steuerung auf unser Rx
                continue

            try:
                self.handle_m(tg, on_values)
            except (IndexError, ValueError) as e:
                LOG.warning("Telegramm %s nicht dekodierbar (%s): %s",
                            tg[:2].decode("ascii", "replace"), e, hexs(tg))

            if self.ack_delay:
                time.sleep(self.ack_delay)
            self.send(ack(tg[:2]))

            if tg[1:2] == b"2" and not self.running:
                self.running = True
                self.send(r_cmd(b"b"))
                LOG.info("Initialisierung fertig: %d Messwerte, %d Texte, %d Parameter, "
                         "%d Fehlertexte – Rb gesendet, Messwerte kommen jetzt zyklisch",
                         len(self.measurements), len(self.strings),
                         len(self.param_names), len(self.error_texts))
                if on_ready:
                    on_ready(self)

    def handle_m(self, tg: bytes, on_values):
        kind = tg[1:2]
        p = tg[3:3 + tg[2]]          # Nutzdaten ohne CMD/LEN/BCC

        if kind == b"1":             # Messwerte
            vals = self.decode_values(p)
            if vals:
                on_values(vals)

        elif kind == b"2":           # Uhrzeit der Steuerung (Format nicht verifiziert)
            self.controller_time = hexs(p)
            LOG.debug("M2 Uhrzeit roh: %s", self.controller_time)

        elif kind == b"A":           # Displaytext / Messwert-Definition
            name = text(p[5:]) or f"Wert {len(self.measurements)}"
            if any(m["name"] == name for m in self.measurements):
                name = f"{name} ({len(self.measurements)})"
            self.measurements.append({
                "index": len(self.measurements), "name": name, "slug": slug(name) or
                f"wert_{len(self.measurements)}",
                "type": chr(p[0]), "array_id": u16(p, 1),
                "perm": p[3], "vis": p[4]})
            LOG.debug("MA %2d %-20s typ=%s aid=%d", len(self.measurements) - 1,
                      name, chr(p[0]), u16(p, 1))

        elif kind == b"B":           # Status-/Modus-Texte
            self.strings[(u16(p, 0), u16(p, 2))] = text(p[4:])

        elif kind == b"C":           # Einheit, Nachkommastellen, Faktor je array_id
            self.formats[u16(p, 0)] = {
                "unit": unit_of(p[2]), "comma": p[3],
                "factor": u16(p, 4) or 1,
                "normscale": p[6] if len(p) > 6 else None}

        elif kind == b"D":           # Menütexte der einstellbaren Parameter
            self.param_names[u16(p, 5)] = text(p[7:])

        elif kind == b"E":           # Rahmendaten der Parameter
            pid = u16(p, 0)
            self.params[pid] = {
                "unit": unit_of(p[2]), "comma": p[3], "scale": u16(p, 4),
                "min": s16(p, 6), "max": s16(p, 8), "default": s16(p, 10),
                "limit": p[12] if len(p) > 12 else None,
                "offset": s16(p, 13) if len(p) > 14 else None,
                "current": s16(p, 15) if len(p) > 16 else None}

        elif kind == b"F":           # Betriebsarten
            self.modes[u16(p, 0)] = text(p[2:])

        elif kind == b"I":           # Parameter wurde an der Heizung geändert
            pid, new = u16(p, 0), s16(p, 2)
            LOG.info("Parameter %d '%s' geändert auf %d", pid,
                     self.param_names.get(pid, "?"), new)
            if pid in self.params:
                self.params[pid]["current"] = new

        elif kind == b"S":           # Software-Version
            self.sw_version = f"{u16(p, 0)} ({p[2]:02d}.{p[3]:02d}.{p[4]:02d})"
            LOG.info("Software-Version: %s, perm=%d", self.sw_version, p[5])

        elif kind == b"T":           # Fehlertexte
            self.error_texts[p[0]] = text(p[1:])

        elif kind in (b"U", b"V"):   # Fehlerspeicher / aktuelle Fehler (Zeit BCD, lt. VB)
            err = {"number": p[0], "coding": p[1], "status": p[2],
                   "status_text": ERROR_STATUS.get(p[2], "unbekannt"),
                   "text": self.error_texts.get(p[0], "?")}
            try:
                err["time"] = "%02d%02d-%02d-%02d %02d:%02d:%02d" % (
                    bcd(p[8]), bcd(p[9]), bcd(p[7]), bcd(p[6]),
                    bcd(p[5]), bcd(p[4]), bcd(p[3]))
            except IndexError:
                err["time"] = hexs(p[3:])
            self.errors.append(err)
            if kind == b"V":
                LOG.warning("Aktueller Fehler: %(number)d %(text)s – %(status_text)s (%(time)s)", err)

        else:                        # MG/MH/MK/ML/MM/MW/MZ ... nur protokollieren
            LOG.debug("M%s (unbehandelt): %s", kind.decode("ascii", "replace"), hexs(p))

    def decode_values(self, p: bytes) -> dict:
        if not self.measurements:
            return {}
        out = {}
        for i, m in enumerate(self.measurements):
            if 2 * i + 1 >= len(p):
                break
            raw = s16(p, 2 * i)
            if m["type"] == "S":
                out[m["name"]] = {"slug": m["slug"], "raw": raw, "unit": "", "numeric": False,
                                  "value": self.strings.get((m["array_id"], raw), str(raw))}
            else:
                f = self.formats.get(m["array_id"], {})
                factor = f.get("factor") or 1
                comma = f.get("comma", 0)
                val = raw / factor
                out[m["name"]] = {"slug": m["slug"], "raw": raw, "unit": f.get("unit", ""),
                                  "numeric": True,
                                  "value": round(val, comma) if comma else int(round(val))}
        self.values = out
        return out

    def setup_dict(self) -> dict:
        return {
            "sw_version": self.sw_version,
            "measurements": self.measurements,
            "formats": {str(k): v for k, v in sorted(self.formats.items())},
            "strings": {f"{a}/{s}": t for (a, s), t in sorted(self.strings.items())},
            "modes": {str(k): v for k, v in sorted(self.modes.items())},
            "parameters": {str(k): {"name": self.param_names.get(k), **v}
                           for k, v in sorted(self.params.items())},
            "parameter_names_only": {str(k): v for k, v in sorted(self.param_names.items())
                                     if k not in self.params},
            "error_texts": {str(k): v for k, v in sorted(self.error_texts.items())},
        }


# --------------------------------------------------------------------------
# MQTT inkl. Home-Assistant-Discovery
# --------------------------------------------------------------------------
class Mqtt:
    """
    Topics (Präfix = --mqtt-topic, Standard "froeling"):
      <t>/bridge     online/offline – Script/Pi läuft (Last Will)
      <t>/status     online/offline – Steuerung liefert Messwerte
      <t>/state      alle Werte als JSON
      <t>/<wert>     Einzelwert, z.B. froeling/kesseltemp
      <t>/raspi_cpu_temp
    """

    def __init__(self, args):
        try:
            import paho.mqtt.client as mqtt
        except ImportError:
            sys.exit("paho-mqtt fehlt:  apt install python3-paho-mqtt")
        self.args = args
        self.t = args.mqtt_topic
        self.host_name = socket.gethostname().split(".")[0]
        self.controller_online = False
        self.discovery_sent = set()
        client_id = f"froeling-{self.host_name}"
        try:                                                 # paho >= 2.0
            self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=client_id)
        except AttributeError:                               # paho 1.x (Bookworm)
            self.client = mqtt.Client(client_id=client_id)
        if args.mqtt_user:
            self.client.username_pw_set(args.mqtt_user, args.mqtt_pass)
        self.client.will_set(f"{self.t}/bridge", "offline", qos=1, retain=True)
        self.client.on_connect = self._on_connect
        self.client.reconnect_delay_set(min_delay=5, max_delay=120)
        host, _, port = args.mqtt.partition(":")
        # connect_async: Broker darf beim Start noch nicht erreichbar sein,
        # paho verbindet sich im Hintergrund selbst (wieder).
        self.client.connect_async(host, int(port or 1883), keepalive=60)
        self.client.loop_start()
        LOG.info("MQTT: %s, Topic %s/, Client-ID %s", args.mqtt, self.t, client_id)

    def _on_connect(self, client, userdata, flags, rc, *props):
        if int(getattr(rc, "value", rc)) != 0:
            LOG.warning("MQTT-Verbindung abgelehnt: %s", rc)
            return
        LOG.info("MQTT verbunden")
        client.publish(f"{self.t}/bridge", "online", qos=1, retain=True)
        client.publish(f"{self.t}/status", "online" if self.controller_online else "offline",
                       qos=1, retain=True)

    def pub(self, topic, payload, retain=True):
        self.client.publish(topic, payload, qos=0, retain=retain)

    def set_controller(self, online: bool):
        if online != self.controller_online:
            self.controller_online = online
            self.client.publish(f"{self.t}/status", "online" if online else "offline",
                                qos=1, retain=True)

    def close(self):
        try:
            self.client.publish(f"{self.t}/status", "offline", qos=1, retain=True)
            self.client.publish(f"{self.t}/bridge", "offline", qos=1, retain=True).wait_for_publish(2)
        except Exception:
            pass
        self.client.loop_stop()
        self.client.disconnect()

    # ---- Home Assistant -------------------------------------------------
    def _pi_device(self):
        return {"identifiers": [f"raspi_{self.host_name}"], "name": self.host_name,
                "manufacturer": "Raspberry Pi", "model": "Raspberry Pi 1 B"}

    def discovery_pi(self):
        if not self.args.ha_discovery or "raspi" in self.discovery_sent:
            return
        cfg = {"name": "CPU-Temperatur", "unique_id": f"{self.host_name}_cpu_temp",
               "state_topic": f"{self.t}/raspi_cpu_temp",
               "availability_topic": f"{self.t}/bridge",
               "unit_of_measurement": "°C", "device_class": "temperature",
               "state_class": "measurement", "entity_category": "diagnostic",
               "device": self._pi_device()}
        self.pub(f"{self.args.ha_prefix}/sensor/{self.host_name}/cpu_temp/config",
                 json.dumps(cfg, ensure_ascii=False))
        self.discovery_sent.add("raspi")

    def discovery_values(self, fr: Froeling, vals: dict):
        if not self.args.ha_discovery:
            return
        dev = {"identifiers": ["froeling_s3200"], "name": "Fröling S3200",
               "manufacturer": "Fröling", "model": "Lambdatronic S3200",
               "via_device": f"raspi_{self.host_name}"}
        if fr.sw_version:
            dev["sw_version"] = fr.sw_version
        sent = 0
        for name, v in vals.items():
            key = (v["slug"], v["unit"], v["numeric"])
            if key in self.discovery_sent:
                continue
            sent += 1
            cfg = {"name": name, "unique_id": f"froeling_{v['slug']}",
                   "state_topic": f"{self.t}/{v['slug']}",
                   "availability": [{"topic": f"{self.t}/bridge"},
                                    {"topic": f"{self.t}/status"}],
                   "availability_mode": "all", "device": dev}
            if v["numeric"]:
                cfg["state_class"] = "measurement"
                if v["unit"]:
                    cfg["unit_of_measurement"] = v["unit"]
                if v["unit"] == "°C":
                    cfg["device_class"] = "temperature"
            else:
                cfg["icon"] = "mdi:fire"
            self.pub(f"{self.args.ha_prefix}/sensor/froeling/{v['slug']}/config",
                     json.dumps(cfg, ensure_ascii=False))
            self.discovery_sent.add(key)
        if sent:
            LOG.info("Home-Assistant-Discovery für %d Sensoren gesendet", sent)


# --------------------------------------------------------------------------
# Ausgabe: Konsole / CSV / JSON / MQTT
# --------------------------------------------------------------------------
class Sink:
    def __init__(self, args):
        self.args = args
        self.fr = None
        self.last = 0.0
        self.last_csv = 0.0
        self.csv_file = None
        self.csv_writer = None
        self.csv_cols = None
        self.pi_warned = False
        self.mqtt = Mqtt(args) if args.mqtt else None
        if self.mqtt:
            self.mqtt.discovery_pi()
            threading.Thread(target=self._pi_loop, daemon=True).start()

    def _pi_loop(self):
        """CPU-Temperatur des Pi unabhängig von der Heizung melden (Heizraum!)."""
        while True:
            t = pi_cpu_temp()
            if t is not None:
                self.mqtt.pub(f"{self.args.mqtt_topic}/raspi_cpu_temp", str(t))
            time.sleep(60)

    def on_ready(self, fr: Froeling):
        self.fr = fr
        if self.args.setup:
            content = json.dumps(fr.setup_dict(), ensure_ascii=False, indent=2)
            if write_if_changed(self.args.setup, content):
                LOG.info("Setup-Daten nach %s geschrieben", self.args.setup)

    def controller_lost(self):
        if self.mqtt:
            self.mqtt.set_controller(False)

    def __call__(self, vals: dict):
        if self.mqtt:
            self.mqtt.set_controller(True)
        now = time.monotonic()
        if self.args.interval and now - self.last < self.args.interval:
            return
        self.last = now
        ts = datetime.now().isoformat(timespec="seconds")
        flat = {v["slug"]: v["value"] for v in vals.values()}
        pi_t = pi_cpu_temp()
        if pi_t is not None:
            flat["raspi_cpu_temp"] = pi_t
            if pi_t >= PI_TEMP_WARN and not self.pi_warned:
                LOG.warning("Raspberry Pi CPU-Temperatur %.1f °C", pi_t)
            self.pi_warned = pi_t >= PI_TEMP_WARN

        if not self.args.quiet:
            width = max(len(k) for k in vals)
            print(f"--- {ts}")
            for k, v in vals.items():
                print(f"  {k:<{width}}  {v['value']!s:>10} {v['unit']}")
            if pi_t is not None:
                print(f"  {'(Pi CPU)':<{width}}  {pi_t!s:>10} °C")
            sys.stdout.flush()

        if self.args.csv and now - self.last_csv >= self.args.csv_interval:
            self.last_csv = now
            self._write_csv(ts, flat)

        if self.args.json:
            tmp = self.args.json + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump({"time": ts, **flat}, f, ensure_ascii=False)
            os.replace(tmp, self.args.json)

        if self.mqtt:
            if self.fr:
                self.mqtt.discovery_values(self.fr, vals)
            t = self.args.mqtt_topic
            self.mqtt.pub(f"{t}/state", json.dumps({"time": ts, **flat}, ensure_ascii=False))
            for k, v in flat.items():
                self.mqtt.pub(f"{t}/{k}", str(v))

    def _write_csv(self, ts, flat):
        cols = ["zeit"] + list(flat)
        if self.csv_writer is None or cols != self.csv_cols:
            if self.csv_file:
                self.csv_file.close()
            new = not os.path.exists(self.args.csv) or os.path.getsize(self.args.csv) == 0
            self.csv_file = open(self.args.csv, "a", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file, delimiter=";")
            self.csv_cols = cols
            if new:
                self.csv_writer.writerow(cols)
        self.csv_writer.writerow([ts] + list(flat.values()))
        self.csv_file.flush()

    def close(self):
        if self.csv_file:
            self.csv_file.close()
        if self.mqtt:
            self.mqtt.close()


# --------------------------------------------------------------------------
def _terminate(signum, frame):
    raise KeyboardInterrupt


def main():
    env = os.environ.get
    ap = argparse.ArgumentParser(description="Fröling S3200 / Lambdatronic über RS232 auslesen")
    ap.add_argument("-p", "--port", default="/dev/ttyUSB0",
                    help="serielle Schnittstelle, besser /dev/serial/by-id/... (Standard /dev/ttyUSB0)")
    ap.add_argument("-b", "--baud", type=int, default=9600,
                    help="Baudrate (Perl-Vorlage: 9600; sonst 57600 probieren)")
    ap.add_argument("-i", "--interval", type=float, default=10,
                    help="Ausgabe-/Publish-Intervall in s, 0 = jedes M1-Telegramm (Standard 10)")
    ap.add_argument("--ack-delay", type=float, default=0.02,
                    help="Pause vor jeder Quittung in s (Standard 0.02)")
    ap.add_argument("--csv", metavar="DATEI", help="Messwerte an CSV-Datei anhängen")
    ap.add_argument("--csv-interval", type=float, default=300,
                    help="CSV-Schreibintervall in s (Standard 300, schont die SD-Karte)")
    ap.add_argument("--json", metavar="DATEI",
                    help="aktuelle Messwerte als JSON (überschrieben – nach /run legen!)")
    ap.add_argument("--setup", metavar="DATEI",
                    help="Messwert-Definitionen, Parameter, Fehlertexte nach Init als JSON "
                         "(wird nur bei Änderung neu geschrieben)")
    ap.add_argument("--mqtt", metavar="HOST[:PORT]", default=env("FROELING_MQTT_HOST"),
                    help="MQTT-Broker (oder FROELING_MQTT_HOST)")
    ap.add_argument("--mqtt-topic", default="froeling")
    ap.add_argument("--mqtt-user", default=env("FROELING_MQTT_USER"))
    ap.add_argument("--mqtt-pass", default=env("FROELING_MQTT_PASS"),
                    help="besser per FROELING_MQTT_PASS (sonst in der Prozessliste sichtbar)")
    ap.add_argument("--ha-discovery", action="store_true",
                    help="Sensoren per MQTT-Discovery in Home Assistant anlegen")
    ap.add_argument("--ha-prefix", default="homeassistant")
    ap.add_argument("-q", "--quiet", action="store_true", help="keine Tabelle auf der Konsole")
    ap.add_argument("-v", "--verbose", action="count", default=0,
                    help="-v Info, -vv alle Telegramme als Hexdump (auf dem Pi 1 nur zum Testen)")
    args = ap.parse_args()

    # Unter systemd setzt journald selbst Zeitstempel und Prioritäten
    fmt = ("%(levelname)s %(message)s" if env("JOURNAL_STREAM")
           else "%(asctime)s %(levelname)s %(message)s")
    logging.basicConfig(
        level=logging.DEBUG if args.verbose >= 2 else logging.INFO if args.verbose else logging.WARNING,
        format=fmt, datefmt="%H:%M:%S")

    signal.signal(signal.SIGTERM, _terminate)        # systemctl stop -> sauber beenden

    sink = Sink(args)
    fr = Froeling(args.port, args.baud, args.ack_delay)
    backoff = 5
    try:
        while True:
            try:
                fr.open()
                fr.session(sink, sink.on_ready)
                backoff = 5
            except serial.SerialException as e:
                LOG.error("Serielle Schnittstelle: %s", e)
                backoff = min(backoff * 2, 120)
            fr.close()       # bei Strg+C/SIGTERM offen lassen -> fr.stop() sendet noch Rc
            sink.controller_lost()
            LOG.info("Neustart in %d s", backoff)
            time.sleep(backoff)
    except KeyboardInterrupt:
        LOG.warning("Beende ...")
    finally:
        fr.stop()
        sink.close()


if __name__ == "__main__":
    main()
