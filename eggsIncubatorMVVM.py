import sys
import os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import random

import serial
import re
import os
from datetime import datetime, timedelta, date
import csv
import time
import queue
import subprocess
from collections import deque
import uuid
import json
import shutil
import math
import threading
import binascii
from flask import Flask, render_template, request, jsonify
from flask_socketio import SocketIO, emit as sio_emit


class _BoundSignal:
    """Un singolo segnale legato a un'istanza: lista di slot + emit sincrono."""
    def __init__(self):
        self._slots = []

    def connect(self, slot):
        self._slots.append(slot)

    def emit(self, *args):
        for slot in list(self._slots):
            slot(*args)


class Signal:
    """
    Sostituto minimale di QtCore.pyqtSignal, usato per comunicare fra i thread
    senza dipendere da PyQt5. Non essendoci più una GUI Qt, non serve un event
    loop che smisti i segnali: ogni .emit() chiama i suoi slot direttamente,
    in modo sincrono, nel thread chiamante.
    """
    def __init__(self, *_types):
        pass  # i tipi non sono verificati, servono solo a documentare l'uso

    def __set_name__(self, owner, name):
        self._attr = f"_signal_{name}"

    def __get__(self, instance, owner):
        if instance is None:
            return self
        bound = instance.__dict__.get(self._attr)
        if bound is None:
            bound = _BoundSignal()
            instance.__dict__[self._attr] = bound
        return bound


'''
    SALVATAGGIO DEI PARAMETRI:
    non prevedo un bottone in GUI, ogni volta che modifico un parametro sensibile questo viene automaticamente salvato nel file di parametri.
    All'avvio, in automatico, se un parametro è salvato allora ok viene usato, altrimenti rimane il default scritto nel codice
'''

'''
    i comandi devono essere quanto più univoci possibile! perhé ho visto che se metto CW e CCW alla domanda indexof() arduino non li sa distinguere
    self.queue_command("ACK", "1") - self.queue_command("ACK", "1")
    self.queue_command("HTR01", self.current_heater_output_control)  # @<HTR01, True># @<HTR01, False>#
    self.queue_command("HUMER01", self.current_humidifier_output_control) # @<HUMER01, True># @<HUMER01, False>#
    self.queue_command("STPR01", "MCCW") # move_counter_clock_wise
    self.queue_command("STPR01", "MCW") # move_clock_wise 
    self.queue_command("STPR01", "STOP") # stop motor   
'''

'''
Siccome ci sono dei thread e si rischia concorrenza fra la chiamata delle funzioni di log, è necessario farne due separate. Un logging per il SerialThread e un logging per
il MainSoftwareThread

1. INFO
Informational messages that highlight the progress of the application at a coarse-grained level. These are useful for tracking the general flow of the application.

2. DEBUG
Detailed information, typically of interest only when diagnosing problems. These messages are useful for developers to understand the internal state of the application.

3. WARNING
Indications that something unexpected happened, or indicative of some problem in the near future (e.g., ‘disk space low’). The software is still working as expected.

4. ERROR
Due to a more serious problem, the software has not been able to perform some function. These messages indicate a failure in the application.

5. CRITICAL
A serious error, indicating that the program itself may be unable to continue running. These messages are used for severe errors that require immediate attention.

6. ALARM
Specific to your application, this could be used to indicate conditions that require immediate attention but are not necessarily errors (e.g., temperature out of range).

7. EXCEPTION
Used to log exceptions that occur in the application. This can include stack traces and other debugging information.

Example of usage:

log_message('INFO', 'This is an informational message.')
log_message('WARNING', 'This is a warning message.')
log_message('ERROR', 'This is an error message.')
'''

# ARDUINO serial communication - setup #
# La stessa scheda ha nomi di porta diversi sui due sistemi: sul PC di sviluppo
# (Windows) è COM9, sul Raspberry che fa girare l'incubatrice è /dev/ttyUSB0.
# Scegliendola qui lo stesso file gira su entrambi senza modifiche a mano — che
# altrimenti si perdono a ogni copia del progetto da una macchina all'altra.
# "/dev/ttyUSB0"
# "/dev/ttyACM0"
#portSetup = "/dev/ttyACM0" if sys.platform.startswith("linux") else "COM9"

def _is_raspberry_pi():
    for path in ("/proc/device-tree/model", "/sys/firmware/devicetree/base/model"):
        try:
            with open(path, "rb") as f:
                if b"raspberry pi" in f.read().lower():
                    return True
        except OSError:
            pass
    return False

def detect_serial_port():
    forced = os.environ.get("INCUBATOR_SERIAL_PORT")
    if forced:
        return forced
    if not sys.platform.startswith("linux"):
        return "COM9"
    candidates = ["/dev/ttyUSB0", "/dev/ttyACM0"] if _is_raspberry_pi() \
        else ["/dev/ttyACM0", "/dev/ttyUSB0"]
    for candidate in candidates:
        if os.path.exists(candidate):
            return candidate
    return candidates[0]

portSetup = detect_serial_port()


baudrateSetup = 115200
timeout = 0.1

# Modalità leggera (?lite=1) del browser aperto in automatico all'avvio.
# None  → scelta storica: lite sul Pi (Linux), piena da PC in rete
# True  → forza sempre la modalità leggera
# False → forza sempre la modalità piena
BROWSER_LITE_MODE = None

"""
	"EXTT" = riguarda il sensore di temperatura esterno.
    "HTP"  = è la temperatura restituita dal sensore di umidità
    "WGT"  = WEIGHT è il valore da una certa cella di carico. La cella di carico 1 misura il peso della vaschetta di acqua
    
    "ELV01" = tag che riguarda il comando alla ELECTRO VALVE 01 = valvola per riempire il contenitore dell'acqua
    "PWM01" = è un valore INTERO da 0 a 255 che è il valore di PWM che Arduino deve impostare in uscita per far funzionare SSR con regolatore PID per la temperatura
    "FAN01" = valore FLOAT da 0.0 a 1.0 (percentuale/100) per il duty cycle PWM delle ventole di ricircolo aria
    "WMIN01" = livello minimo dell'acqua in GRAMMI: sotto questo peso il firmware tiene spento l'umidificatore (pompa)
"""
# Buchi fra frame: sopra FRAME_GAP_LOG_MS si scrive una riga di log (INFO), solo sopra
# FRAME_GAP_ALARM_MS diventa ALARM. Sul Raspberry silenzi di qualche secondo sono noti.
FRAME_GAP_LOG_MS = 3500
FRAME_GAP_ALARM_MS = 10000
identifiers = ["TMP", "HUM", "HTP", "IND", "EXTT", "WGT"]  # Global variable
command_tags = ["HTR01", "HUMER01", "STPR01", "ELV01", "PWM01", "FAN01", "WMIN01", "WMAX01", "SIG01", "VRESET", "MRESET"]

# Classi di messaggio per la torretta luminosa (vedi SIG01 lato Arduino):
# verde = normal operation, arancione = warning, rosso = alarm (attiva anche il buzzer).
MACHINE_SIGNAL_NORMAL = "NORMAL"
MACHINE_SIGNAL_WARNING = "WARNING"
MACHINE_SIGNAL_ALARM = "ALARM"
MACHINE_SIGNAL_VALUES = (MACHINE_SIGNAL_NORMAL, MACHINE_SIGNAL_WARNING, MACHINE_SIGNAL_ALARM)
MAX_MACHINE_MESSAGES_IN_STATE = 100  # storico mandato ai nuovi browser via full_state

# ---------------------------------------------------------------------------
# Accesso robusto ai file
# La cartella del progetto è dentro OneDrive: mentre sincronizza un file lo
# tiene bloccato per qualche decina di ms e open() alza
# PermissionError [Errno 13] / OSError WinError 32. Lo stesso può fare
# l'antivirus. Ogni scrittura viene quindi ritentata e, se proprio fallisce,
# NON deve mai far cadere il thread di controllo (heater/PID/umidificatore).
# ---------------------------------------------------------------------------
FILE_ACCESS_RETRIES = 5
FILE_ACCESS_RETRY_DELAY = 0.02  # s, raddoppiato ad ogni tentativo (~0.6 s totali)


def open_with_retry(file_path, mode, **kwargs):
    """
    Come open(), ma ritenta se il file è temporaneamente bloccato da un altro
    processo (OneDrive, antivirus, editor aperto). Rilancia l'ultima eccezione
    se dopo tutti i tentativi il file è ancora inaccessibile.
    """
    delay = FILE_ACCESS_RETRY_DELAY
    last_error = None
    for attempt in range(FILE_ACCESS_RETRIES):
        try:
            return open(file_path, mode, **kwargs)
        except (PermissionError, OSError) as e:
            # errori "definitivi": inutile ritentare
            if isinstance(e, (FileNotFoundError, IsADirectoryError, NotADirectoryError)):
                raise
            last_error = e
            if attempt < FILE_ACCESS_RETRIES - 1:
                time.sleep(delay)
                delay *= 2
    raise last_error


# Scritture su file ASINCRONE. Prima ogni riga di log/CSV veniva scritta con open() nel thread
# che la produceva (anche il thread di lettura seriale, a ogni frame): sulla scheda SD del
# Raspberry un open() può restare bloccato per secondi (es. mentre Chromium scrive molto sul
# disco), il thread seriale non leggeva più, il buffer si riempiva e si perdevano frame, fino
# a far scattare il failsafe di perdita comunicazione del firmware. Ora i thread mettono il
# testo in una coda e un thread dedicato scrive: l'eventuale attesa del disco ricade solo su di lui.
_file_write_queue = queue.Queue(maxsize=20000)
_file_writer_lock = threading.Lock()
_file_writer_thread = None


def _file_writer_loop():
    while True:
        batch = [_file_write_queue.get()]
        try:
            while len(batch) < 500:
                batch.append(_file_write_queue.get_nowait())
        except queue.Empty:
            pass
        grouped = {}
        for path, text, encoding in batch:
            grouped.setdefault((path, encoding), []).append(text)   # un solo open() per file e per giro
        for (path, encoding), texts in grouped.items():
            try:
                with open_with_retry(path, 'a', encoding=encoding) as file:
                    file.write(''.join(texts))
            except Exception as e:
                # solo terminale: se il file di log non è scrivibile non ha senso loggare su file
                print(f"[LOG-FAIL] Impossibile scrivere su {path}: {e}")
        for _ in batch:
            _file_write_queue.task_done()


def flush_file_writes(timeout_s=3.0):
    """Attende (al massimo timeout_s) che la coda di scrittura si svuoti. Chiamata all'uscita."""
    end = time.monotonic() + timeout_s
    while _file_write_queue.unfinished_tasks and time.monotonic() < end:
        time.sleep(0.05)


def append_text_safe(file_path, text, encoding='utf-8'):
    """
    Appende testo a un file senza mai propagare eccezioni e SENZA aspettare il disco:
    il testo va in coda e lo scrive un thread dedicato (vedi sopra). Ritorna True se
    accodato.
    """
    global _file_writer_thread
    if _file_writer_thread is None:
        with _file_writer_lock:
            if _file_writer_thread is None:
                _file_writer_thread = threading.Thread(target=_file_writer_loop, name="FileWriter", daemon=True)
                _file_writer_thread.start()
                import atexit
                atexit.register(flush_file_writes)
    try:
        _file_write_queue.put_nowait((file_path, text, encoding))
        return True
    except queue.Full:
        print(f"[LOG-FAIL] Coda di scrittura piena, scartato testo per {file_path}")
        return False

# ---------------------------------------------------------------------------
# Web server (Flask + SocketIO) – replaces the PyQt5 MainWindow
# ---------------------------------------------------------------------------
flask_app = Flask(__name__)
flask_app.config['SECRET_KEY'] = 'incubator_secret_key_2024'
flask_app.config['TEMPLATES_AUTO_RELOAD'] = True
socketio = SocketIO(flask_app, async_mode='threading')
web_bridge = None  # assigned in __main__


@flask_app.route('/')
def index():
    return render_template('index.html')


@socketio.on('connect')
def on_connect():
    """Send current state to a newly connected browser."""
    if web_bridge:
        state = dict(web_bridge.current_state)
        if state.get("view"):
            state["view"] = dict(state["view"])
            state["view"]["telemetryAgeMs"] = max(0, int(time.time()*1000)-state["view"].get("telemetryTimestamp",0))
        sio_emit('full_state', state)
        sio_emit('chart_history', list(web_bridge._chart_buf))


@socketio.on('button_click')
def on_button_click(data):
    if web_bridge and isinstance(data, dict):
        web_bridge.button_clicked.emit(data.get('name', ''))


@socketio.on('spinbox_change')
def on_spinbox_change(data):
    if web_bridge and isinstance(data, dict):
        try:
            v = float(data.get('value'))
        except (ValueError, TypeError):
            return
        if math.isfinite(v):
            web_bridge.float_spinBox_value_changed.emit(data.get('name', ''), v)


@socketio.on('radio_toggle')
def on_radio_toggle(data):
    if web_bridge and isinstance(data, dict) and isinstance(data.get('state'), bool):
        web_bridge.radio_button_toggled.emit(data.get('name', ''), data['state'])


@socketio.on('date_change')
def on_date_change(data):
    if web_bridge and isinstance(data, dict):
        try:
            d = date.fromisoformat(data.get('date', ''))
        except (TypeError, ValueError):
            return
        web_bridge.date_changed.emit('incubationStartDate', d)


@flask_app.route('/api/csv_data')
def api_csv_data():
    """Return CSV history data as JSON for the in-browser history charts.

    Query params:
      type  – folder name inside Machine_Statistics (e.g. 'Temperatures')
      mode  – 'today' | 'all' | 'mean'
    """
    import csv as _csv

    ALLOWED = {
        'Temperatures', 'External_Temperature', 'Humidity',
        'Heater', 'Humidifier', 'Water_Weight', 'PID_Duty_Cycle',
    }
    # Values outside these ranges are treated as sensor errors → replaced with None
    VALID_RANGES = {
        'Temperatures':         (-10.0, 80.0),
        'External_Temperature': (-20.0, 60.0),
        'Humidity':             (0.0, 100.0),
        'Water_Weight':         (0.0, 10000.0),
        'PID_Duty_Cycle':       (0.0, 1.0),
        'Heater':               (0.0, 1.0),
        'Humidifier':           (0.0, 1.0),
    }

    # Colonne che non sono misure ma riferimenti di controllo: vanno tracciate
    # con uno stile diverso e non entrano nel calcolo della media.
    REFERENCE_COLUMNS = {'SETPOINT', 'SP_MIN', 'SP_MAX'}

    data_type = request.args.get('type', 'Temperatures')
    mode      = request.args.get('mode', 'today')   # today | all | mean

    if data_type not in ALLOWED:
        return jsonify({'error': 'invalid type'}), 400

    script_dir = os.path.dirname(os.path.abspath(__file__))
    folder = os.path.join(script_dir, 'Machine_Statistics', data_type)

    if not os.path.isdir(folder):
        return jsonify({'series': [], 'title': f'No data for {data_type}'})

    today = datetime.now().strftime('%Y-%m-%d')

    if mode == 'today':
        csv_files = [os.path.join(folder, f'{today}.csv')]
    else:
        csv_files = sorted([
            os.path.join(folder, fn)
            for fn in os.listdir(folder) if fn.endswith('.csv')
        ])

    valid_min, valid_max = VALID_RANGES.get(data_type, (-1e9, 1e9))

    rows = []
    for path in csv_files:
        if not os.path.exists(path):
            continue
        try:
            with open_with_retry(path, 'r', newline='') as f:
                for row in _csv.DictReader(f):
                    try:
                        ts = datetime.strptime(row['Timestamp'], '%Y-%m-%d %H:%M:%S')
                        entry = {'ts': ts}
                        for k, v in row.items():
                            if k == 'Timestamp':
                                continue
                            s = (v or '').strip().lower()
                            if s == 'true':
                                fv = 1.0
                            elif s == 'false':
                                fv = 0.0
                            else:
                                try:
                                    fv = float(s)
                                except ValueError:
                                    # cella vuota o non numerica (es. colonna
                                    # aggiunta dopo): buco nel grafico, ma la
                                    # riga resta valida per le altre colonne
                                    entry[k] = None
                                    continue
                            # Replace sensor error values with None (shows as gap)
                            entry[k] = fv if valid_min <= fv <= valid_max else None
                        rows.append(entry)
                    except Exception:
                        pass
        except Exception:
            pass

    rows.sort(key=lambda r: r['ts'])

    # Collect column names in order of first appearance
    col_names = []
    for r in rows:
        for k in r:
            if k != 'ts' and k not in col_names:
                col_names.append(k)

    ts_strs = [r['ts'].strftime('%Y-%m-%dT%H:%M:%S') for r in rows]

    if mode == 'mean' and col_names:
        # I riferimenti di controllo non sono misure: vanno esclusi dalla media
        # dei sensori, altrimenti la "Mean" verrebbe tirata verso il setpoint.
        measured = [k for k in col_names if k not in REFERENCE_COLUMNS]
        mean_y = []
        for r in rows:
            vals = [r[k] for k in measured if r.get(k) is not None]
            mean_y.append(round(sum(vals) / len(vals), 3) if vals else None)
        series = [{'name': 'Mean', 'x': ts_strs, 'y': mean_y}]
        # ...ma restano utili come riferimento sovrapposto alla media
        series += [
            {'name': k, 'x': ts_strs, 'y': [r.get(k) for r in rows], 'reference': True}
            for k in col_names if k in REFERENCE_COLUMNS
        ]
    else:
        series = [
            {'name': k, 'x': ts_strs, 'y': [r.get(k) for r in rows],
             'reference': k in REFERENCE_COLUMNS}
            for k in col_names
        ]

    label_map = {'today': 'Today', 'all': 'All Days', 'mean': 'Mean – All Days'}
    title = f"{data_type.replace('_', ' ')} – {label_map.get(mode, mode)}"
    return jsonify({'series': series, 'title': title})

# ---------------------------------------------------------------------------


# Protocol revision 2: CRC-16/CCITT-FALSE, strict ACKs, no legacy fallback.
def encode_frame(payload):
    raw = payload.encode("ascii")
    return b"@" + raw + f"*{binascii.crc_hqx(raw, 0xFFFF):04X}#".encode("ascii")


def decode_frame(raw):
    """raw contains only the bytes between @ and #."""
    try:
        payload, crc = raw.rsplit(b"*", 1)
        if not re.fullmatch(rb"[0-9A-Fa-f]{4}", crc):
            return None
        if binascii.crc_hqx(payload, 0xFFFF) != int(crc, 16):
            return None
        text = payload.decode("ascii")
        if not re.fullmatch(r"(?:<[^<>*#@]+>)+", text):
            return None
        return text
    except (ValueError, UnicodeError):
        return None


class SerialThread(threading.Thread):
    data_received = Signal(dict)
    board_reset_detected = Signal()
    comms_loss_detected = Signal(dict)
    connection_lost = Signal()

    def __init__(self, port=portSetup, baudrate=baudrateSetup):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self.running = True
        self.serial_port = None
        self.serial_port_successfully_opened = False
        self.serial_thread_ready_to_go = False
        self.awaiting_ack = None
        self.ack_timeout = 0.8
        self.max_retries = 3
        self._tx_lock = threading.Lock()
        self._pending = {}  # latest value per tag; coalesce obsolete actuator commands
        self._heartbeat = None
        self._heartbeat_sent = False
        self._last_loop_t = None
        self.board_uptime_ms = None
        self.board_free_ram = None
        self.comms_loss_count_seen = None
        self.heater_interlock_active = False
        self.water_interlock_active = False
        self._last_crc_log = 0.0
        self._last_summary = time.monotonic()
        self.last_frame_at = None
        self.counters = dict(tx=0, ack=0, retry=0, failed=0, crc=0, bad_ack=0,
                             duplicate=0, rx=0, board_crc=0)
        self._recent_acked = deque(maxlen=32)
        self.serial_thread_log_folder_path = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "SerialThread_Log")
        os.makedirs(self.serial_thread_log_folder_path, exist_ok=True)

    def serial_thread_log_message(self, error_type, message):
        if error_type != "INFO":
            print(message)
        now = datetime.now()
        path = os.path.join(self.serial_thread_log_folder_path, f"log_{now:%Y-%m-%d}.txt")
        append_text_safe(path, f"[{error_type}] {message} @ {now:%Y-%m-%d %H:%M:%S}\n")

    def add_command(self, cmd, value):
        if cmd == "ALIVE":
            with self._tx_lock:
                self._heartbeat = (encode_frame(f"<ALIVE,{value}>"), time.monotonic())
            return
        if cmd not in command_tags:
            raise ValueError(f"Unknown command: {cmd}")
        uid = uuid.uuid4().hex[:8].upper()
        val = str(value)
        item = dict(cmd=cmd, value=val, id=uid, retry_count=0,
                    formatted=encode_frame(f"<{cmd},{val},{uid}>"))
        with self._tx_lock:
            self._pending[cmd] = item

    def _write(self, data):
        if self.serial_port.write(data) != len(data):
            raise serial.SerialException("short serial write")

    def _try_send_next_command(self):
        now = time.monotonic()
        # Heartbeat from control task, not generated by the serial thread.
        # It never waits behind the ACK queue or sends a stale heartbeat.
        with self._tx_lock:
            hb, self._heartbeat = self._heartbeat, None
        if hb and now - hb[1] < 2.5:
            self._write(hb[0])
            self._heartbeat_sent = True
        if not self._heartbeat_sent:
            return
        if self.awaiting_ack:
            item = self.awaiting_ack["command"]
            # Cancel only an obsolete command; normal OFF refreshes must not
            # discard unrelated commands or their retries.
            with self._tx_lock:
                successor = self._pending.get(item["cmd"])
                newer = successor is not None and successor["value"] != item["value"]
                stop = self._pending.get("STPR01")
                emergency = stop is not None and stop["value"]=="STOP" and item["cmd"]!="STPR01"
                if emergency and not newer and successor is None:
                    self._pending[item["cmd"]] = item
            if newer or emergency:
                self.awaiting_ack = None
            elif now - self.awaiting_ack["timestamp"] >= self.ack_timeout:
                if item["retry_count"] >= self.max_retries:
                    self.counters["failed"] += 1
                    self.serial_thread_log_message("ALARM", f"No ACK: {item['cmd']} {item['id']}")
                    self.awaiting_ack = None
                else:
                    item["retry_count"] += 1
                    self.counters["retry"] += 1
                    self._write(item["formatted"])
                    self.awaiting_ack["timestamp"] = now
            if self.awaiting_ack:
                return
        with self._tx_lock:
            if not self._pending:
                return
            # STOP and all de-energisation commands first, then configuration, then ON.
            def priority(k):
                v = self._pending[k]["value"]
                if k == "STPR01" and v == "STOP":
                    return 0
                if k in ("PWM01","HTR01","HUMER01","ELV01") and v in ("0","0.0","False"):
                    return 1
                if k in ("FAN01","WMIN01","WMAX01","MRESET","VRESET"):
                    return 2
                return 3
            k = min(self._pending, key=priority)
            item = self._pending.pop(k)
        self._write(item["formatted"])
        self.counters["tx"] += 1
        self.awaiting_ack = {"uid": item["id"], "command": item, "timestamp": now}

    def handle_ack(self, tag, value, uid):
        if not self.awaiting_ack or uid != self.awaiting_ack["uid"]:
            if uid in self._recent_acked:
                self.counters["duplicate"] += 1
            return
        expected = self.awaiting_ack["command"]
        if tag != expected["cmd"] or value != expected["value"]:
            self.counters["bad_ack"] += 1
            self.serial_thread_log_message("WARNING",
                f"ACK mismatch uid={uid}: expected {expected['cmd']},{expected['value']}; got {tag},{value}")
            return
        self._recent_acked.append(uid)
        self.counters["ack"] += 1
        self.awaiting_ack = None

    def _reset_protocol(self):
        with self._tx_lock:
            self._pending.clear()
            self._heartbeat = None
        self.awaiting_ack = None
        self._heartbeat_sent = False
        self.board_uptime_ms = None
        self.comms_loss_count_seen = None

    def _handle_frame(self, raw):
        payload = decode_frame(raw)
        if payload is None:
            self.counters["crc"] += 1
            if time.monotonic() - self._last_crc_log > 10:
                self._last_crc_log = time.monotonic()
                self.serial_thread_log_message("WARNING", "Frame rejected (CRC or syntax)")
            return
        data = {}
        for msg in re.findall(r"<([^<>]+)>", payload):
            parts = [x.strip() for x in msg.split(",")]
            if len(parts) == 3:
                self.handle_ack(*parts)
            elif len(parts) == 2:
                tag, raw_value = parts
                if tag == "BOOT":
                    self._reset_protocol()
                    self.serial_thread_log_message("INFO", "Arduino boot / protocol v2")
                    self.board_reset_detected.emit()
                    return
                try:
                    value = float(raw_value)
                    data[tag] = value if math.isfinite(value) else None
                except ValueError:
                    data[tag] = None
        if not data:
            return
        # A partial data frame never counts as fresh sensor telemetry.
        required = {"TMP01","TMP02","TMP03","TMP04","HUM01","HTP01","EXTT","WGT01",
                    "WOK","WAGE","UPT","TINT","HINT","WINT","VFLT","MFLT","UOUT",
                    "FOUT","HOUT","HUMOUT","VOUT","MST","ILCW","ILCCW","CRCERR"}
        flags = ("WOK","TINT","HINT","WINT","VFLT","MFLT","HOUT","HUMOUT","VOUT","ILCW","ILCCW")
        valid_meta = (all(data.get(k) in (0,1) for k in flags) and
                      data.get("MST") in (0,1,2) and
                      all(data.get(k) is not None and 0<=data[k]<=1000 for k in ("FOUT","UOUT")) and
                      all(data.get(k) is not None and data[k]>=0 for k in ("WAGE","UPT","CRCERR")))
        if not required.issubset(data) or not valid_meta:
            self.counters["crc"] += 1
            return
        self.counters["rx"] += 1
        now = time.monotonic()
        self.last_frame_at = now
        uptime = data.get("UPT")
        if uptime is not None:
            previous = self.board_uptime_ms
            # millis() wraps after ~49.7 d; distinguish it from a reboot.
            if previous is not None and uptime < previous and not (previous > 4e9 and uptime < 1e8):
                self._reset_protocol()
                self.board_reset_detected.emit()
            elif previous is not None and uptime - previous > FRAME_GAP_LOG_MS:
                self.serial_thread_log_message("WARNING", f"Frame gap: {uptime-previous:.0f} ms")
            self.board_uptime_ms = uptime
        self.board_free_ram = data.get("MEM")
        self.heater_interlock_active = data.get("HINT") == 1
        self.water_interlock_active = data.get("WINT") == 1
        count = data.get("CLOSS")
        if count is not None:
            if self.comms_loss_count_seen is not None and count > self.comms_loss_count_seen:
                self.comms_loss_detected.emit({"count": int(count-self.comms_loss_count_seen),
                                              "duration_ms": data.get("CLDUR") or 0})
            self.comms_loss_count_seen = count
        self.counters["board_crc"] = int(data.get("CRCERR") or 0)
        data["_received_at"] = now
        data["_serial_counters"] = dict(self.counters)
        self.data_received.emit(data)

    def run(self):
        while self.running:
            try:
                # USB adapters can reappear with a different Linux device name.
                port = detect_serial_port() if self.port == portSetup else self.port
                self.serial_port = serial.Serial(port, self.baudrate, timeout=0, write_timeout=0.5)
                self.serial_port_successfully_opened = True
                self.serial_thread_ready_to_go = True
                self._reset_protocol()
                self.serial_thread_log_message("INFO", f"Serial opened: {port}; CRC protocol v2")
                self.board_reset_detected.emit()
                buf = bytearray()
                active = False
                last_byte = time.monotonic()
                while self.running:
                    self._last_loop_t = time.monotonic()
                    chunk = self.serial_port.read(min(self.serial_port.in_waiting, 4096) or 1)
                    if active and self._last_loop_t - last_byte > 1:
                        active = False
                        buf.clear()
                        self.counters["crc"] += 1
                    for c in chunk:
                        last_byte = self._last_loop_t
                        if c == 64:  # @
                            buf.clear()
                            active = True
                        elif active and c == 35:  # #
                            active = False
                            self._handle_frame(bytes(buf))
                            buf.clear()
                        elif active:
                            if len(buf) >= 2048:
                                active = False
                                buf.clear()
                                self.counters["crc"] += 1
                            else:
                                buf.append(c)
                    self._try_send_next_command()
                    if self._last_loop_t - self._last_summary >= 60:
                        self._last_summary = self._last_loop_t
                        self.serial_thread_log_message("INFO", f"Serial summary (cumulative): {self.counters}")
                    time.sleep(0.02)
            except (serial.SerialException, OSError) as exc:
                self.serial_thread_log_message("WARNING", f"Serial unavailable: {exc}; retrying")
            except Exception as exc:
                self.serial_thread_log_message("ERROR", f"Serial processing failure: {exc!r}; retrying")
            finally:
                self.serial_port_successfully_opened = False
                self.serial_thread_ready_to_go = False
                self._reset_protocol()
                self.close_serial_port()
                self.connection_lost.emit()
            if self.running:
                time.sleep(2)

    def close_serial_port(self):
        if self.serial_port is not None:
            try:
                self.serial_port.close()
            except Exception:
                pass
            self.serial_port = None

    def stop(self):
        self.running = False
        if self.is_alive():
            self.join(timeout=4)


class MainSoftwareThread(threading.Thread):
    update_view = Signal(list)  # Signal to update the view (MainWindow)
    update_statistics = Signal(list) # Signal to update the Statistics View Window
    update_days_statistics = Signal(list) # Signal to update the Statistics View Window
    update_spinbox_value = Signal(str, float)  # Signal to update spinbox (name, value)
    update_int_spinbox_value = Signal(str, int)  # Signal to update spinbox (name, value)
    update_motor = Signal(list) # Signal to update the motor view
    update_date_edit = Signal(str, object)
    update_radio_button_exclusive = Signal(str, bool) #Se i radio button fanno parte dello stesso gruppo (stesso layout o QButtonGroup), la exclusività va gestita a mano: selezionare uno deve deselezionare gli altri del gruppo.
    update_machine_message = Signal(dict)  # messaggio testuale associato a un comando SIG01, per la sezione "Machine Messages" della dashboard

    def __init__(self):
        super().__init__()
        self.initialization_from_GUI_completed = False
        self.running = True
        self._events = queue.Queue(maxsize=256)
        self._storage = queue.Queue(maxsize=256)
        self._storage_worker = threading.Thread(target=self._storage_loop, name="StatisticsWriter", daemon=True)
        self._parameters_dirty_at = None
        self._last_telemetry = None
        self._last_state_refresh = 0.0
        self._last_pid_diagnostic = 0.0
        self._last_health = {}
        self._last_telemetry_values = {}
        self._last_stale_log = False
        self._motor_reset_requested = False
        self.serial_thread = SerialThread()
        self.serial_thread.data_received.connect(lambda data: self.post_event(self.process_serial_data, data))
        self.serial_thread.board_reset_detected.connect(lambda: self.post_event(self.handle_board_reset))
        self.serial_thread.comms_loss_detected.connect(lambda info: self.post_event(self.handle_comms_loss, info))
        self.serial_thread.connection_lost.connect(lambda: self.post_event(self.handle_connection_lost))
        self.current_data = []  # Holds the most recent data received from SerialThread
        
        self._last_today = date.today()
        
        self.alive_to_arduino_state = False
        self.alive_to_arduino_time_interval_sec = 2 # invio un ack ad arduino 2 secondi
        self.last_alive_to_arduino_time = time.time()
        
        self.saving_interval = 1 # default: every minute
        self.last_saving_time = datetime.now()

        self.saving_interval_generalPurposeSaving = 1 # default: every second
        self.last_saving_time_generalPurposeSaving = datetime.now()
        self.arduino_readings_timestamp  = time.time() # per ricordarmi l'istante di tempo in cui arduino manda i dati
        
        # Outgoing commands are coalesced in SerialThread.
        
        # Incubation Days statistics
        self.incubation_start_date = None 
        self.incubation_start_date_previous = None 
        # print(self.incubation_start_date)      # 2025-12-27
        # type(self.incubation_start_date)       # <class 'datetime.date'>
        self.incubation_duration_days = 0
        self.incubation_duration_days_previous = 0
        self.days_passed = 0
        self.days_passed_previous = 0
        self.days_left = 0
        self.days_left_previous = 0
        self.incubation_end_date = None
        self.incubation_end_date_previous = None

        # === PID Controller with Automatic Timing === #
        # SYSTEM PARAMETERS

        '''
        CHAT GPT
        self.pid_temperature = self.PIDController()
        self.pid_temperature.set_output_limits(0, 100)  # PID outputs 0–100%
        self.pid_temperature.set_reference_value(37.8) 
        '''

        # COPILOT       
        self.multiplier = 3
        self.Kp = 11.28
        self.Ki = 0.000995    # [1/s]
        self.Kd = 0.0         # non usiamo il derivativo
        self.Ts = 1.0         # [s] ciclo PID
        self.K_process = 271.62  # °C per unità (u in [0..1]) dal fit - lavorare su questo per il ff
        self.Tamb = 12.7         # °C (aggiornalo se lo misuri)

        self.pid_temperature = self.PIDController(kp=self.Kp, ki=self.Ki, kd=self.Kd,
                            reference=37.8,
                            output_min=0.0, output_max=1.0)

        # Abilita il feedforward termico
        self.pid_temperature.set_feedforward_params(K_process=self.K_process, ambient_value=self.Tamb, enable=True)



        self.pid_temperature_is_activated = False # by default hysteresis controller is active!
        self.pwm = 0 #value to store output for arduino

        # Ventole ricircolo aria: percentuale 0-100 impostata dall'utente (non calcolata,
        # a differenza del duty PID), inviata ad Arduino come FAN01 (0.0-1.0).
        self.fan_speed_percent = 0.0

        # Ultimo duty inviato ad Arduino + istante di invio. Il comando PWM01 viene
        # ripetuto periodicamente anche a valore invariato: vedi process_serial_data.
        self.last_pwm_sent = 0.0
        self._last_pwm_sent_time = 0.0   # 0.0 -> il primo invio parte subito
        self.PWM_RESEND_INTERVAL_SEC = 10.0
        self.PWM_MIN_SEND_INTERVAL_SEC = 5.0
        self.PWM_DELTA_THRESHOLD = 0.03
        self.STATE_RESEND_INTERVAL_SEC = 30.0
        self.TELEMETRY_TIMEOUT_SEC = 5.0
        self.PID_DIAGNOSTIC_INTERVAL_SEC = 10.0
        self._last_fan_refresh_time = 0.0
        # Livello acqua sotto il minimo: l'umidificatore viene comandato OFF (il firmware
        # lo impone comunque; qui si tiene allineato quello che il PC crede di aver acceso).
        self._water_lockout = True
        self.WATER_LOCKOUT_RESUME_MARGIN_KG = 0.1

        # Riallineamento dopo un riavvio della scheda: vedi handle_board_reset
        self._last_board_resync_time = 0.0
        self._board_reset_window_start = 0.0
        self._board_reset_count = 0
        self.BOARD_RESYNC_MIN_INTERVAL_SEC = 5.0
        self.BOARD_RESET_WINDOW_SEC = 30.0
        self.BOARD_RESET_LOOP_THRESHOLD = 3

        
        # State variables to handle inputs from MainWindow
        self.current_button = None # notifica del pulsante premuto
        self.spinbox_values = {} # notifica dello spinbox cambiato
        
        # TEMPERATURE CONTROLLER
        # Constants
        self.configured_heater_power = 0.158; # WATT
        self.INVALID_VALUES = [-127.0, 85.0]  # Known error values
        self.THRESHOLD = 0.5  # Acceptable variation from the valid range
        self.VALID_RANGE_TEMPERATURE = (5.0, 80.0)  # Expected temperature range
        self.VALID_RANGE_HUMIDITY = (0.0, 100.0) # Expected humidity range
        self.VALID_RANGE_WATER_LEVEL = (0.0, 5.0) # Expected water level range

        # ANTI-DEBOUNCE for thc temperature hysteresis controller
        self._last_output_change_time_thc = None
        self._last_output_state_thc = None
        self._debounced_heater_output_thc = None  # Stato effettivamente inviato
        
        # ANTI-DEBOUNCE for thc humidity hysteresis controller
        self._last_output_change_time_hhc = None
        self._last_output_state_hhc = None
        self._debounced_heater_output_hhc = None  # Stato effettivamente inviato
        
        # ANTI-DEBOUNCE for thc water level control hysteresis controller
        self._last_output_change_time_whc = None
        self._last_output_state_whc = None
        self._debounced_heater_output_whc = None  # Stato effettivamente inviato
        
        self._debounce_duration = 1.0  # secondi
        
        
        
        # Error tracking
        self.ERROR_TIME_LIMIT = 10  # Tempo in secondi oltre il quale generare un warning
        # Stato del sistema
        self.error_counter = 0  # Conta tutti gli errori mai verificati
        self.error_timestamps = {}  # Memorizza il primo timestamp di errore per ogni sensore
        self.warned_sensors = set()  # Tiene traccia dei sensori già segnalati con un warning

        self.thc = self.HysteresisController(lower_limit = 37.5, upper_limit = 37.8) # temperature hysteresis controller
        self.current_heater_output_control = False # variabile che mi ricorda lo stato attuale dell'heater
        
        self.hhc = self.HysteresisController(lower_limit = 20.0, upper_limit = 50.0) # humidity hysteresis controller
        self.current_humidifier_output_control = False # variabile che mi ricorda lo stato attuale dell'elettrovalvola pneumatica

        # HUMIDITY LOW ALARM: scatta se l'umidità scende sotto
        # (limite inferiore - limite inferiore * deviation%) e ci resta per più di time_minutes.
        self.humidity_alarm_deviation_percent = 20.0  # es. 20% con limite inferiore 25 -> soglia = 25 * 0.8 = 20
        self.humidity_alarm_time_minutes = 20         # minuti di permanenza sotto soglia prima dell'allarme
        self._humidity_below_threshold_since = None   # istante in cui l'umidità è scesa sotto soglia, None se sopra
        self._humidity_low_alarm_active = False       # True fra l'invio dell'allarme e il rientro (>= limite inferiore)

        self.whc = self.HysteresisController(lower_limit = 1.0, upper_limit = 4.0) # water hysteresis controller
        self.current_waterLevel_output_control = False # variabile che mi ricorda lo stato attuale dell'elettrovalvola per l'acqua
        
        self.eggTurnerMotor = self.StepperMotor("Egg_Turner_Stepper_Motor")
        self.last_turnsCounter = 0 # serve per ricordarmi il numero di turns counter
        
		
		# PLOT
        self.remove_erroneous_values_from_T_plot = True
        self.remove_erroneous_values_from_H_plot = True
        
        #--- Create Machine_Statistic folder ---#
        script_dir = os.path.dirname(os.path.abspath(__file__))
        machine_statistics_folder_path = os.path.join(script_dir, "Machine_Statistics") 
        if not os.path.exists(machine_statistics_folder_path):
                os.makedirs(machine_statistics_folder_path)

        # --- Create Statistics folder ---#
        external_temperature_folder_path = os.path.join(machine_statistics_folder_path, 'External_Temperature')
        if not os.path.exists(external_temperature_folder_path):
            os.makedirs(external_temperature_folder_path)
            
        temperatures_folder_path = os.path.join(machine_statistics_folder_path, 'Temperatures')
        if not os.path.exists(temperatures_folder_path):
            os.makedirs(temperatures_folder_path)

        humidity_folder_path = os.path.join(machine_statistics_folder_path, 'Humidity')
        if not os.path.exists(humidity_folder_path):
            os.makedirs(humidity_folder_path)
            
        heater_actuator_folder_path = os.path.join(machine_statistics_folder_path, 'Heater')
        if not os.path.exists(heater_actuator_folder_path):
            os.makedirs(heater_actuator_folder_path)

        humidifier_actuator_folder_path = os.path.join(machine_statistics_folder_path, 'Humidifier')
        if not os.path.exists(humidifier_actuator_folder_path):
            os.makedirs(humidifier_actuator_folder_path)
            
        water_weight_actuator_folder_path = os.path.join(machine_statistics_folder_path, 'Water_Weight')
        if not os.path.exists(water_weight_actuator_folder_path):
            os.makedirs(water_weight_actuator_folder_path)
            
        PID_Duty_Cycle_folder_path = os.path.join(machine_statistics_folder_path, 'PID_Duty_Cycle')
        if not os.path.exists(PID_Duty_Cycle_folder_path):
            os.makedirs(PID_Duty_Cycle_folder_path)

        general_purpose_folder_path = os.path.join(machine_statistics_folder_path, 'General_Purpose')
        if not os.path.exists(general_purpose_folder_path):
            os.makedirs(general_purpose_folder_path)
            
        # Create a Log folder if it doesn't exist
        self.main_software_thread_log_folder_path = os.path.join(script_dir, 'MainSoftwareThread_Log')
        if not os.path.exists(self.main_software_thread_log_folder_path):
            os.makedirs(self.main_software_thread_log_folder_path)

        #--- Create Parameters folder + file ---#
        script_dir = os.path.dirname(os.path.abspath(__file__))
        parameters_folder_path = os.path.join(script_dir, "Parameters") 
        if not os.path.exists(parameters_folder_path):
                os.makedirs(parameters_folder_path)

        self.parameters_file_path = os.path.join(parameters_folder_path, "parameters.json") # file where parameters are saved
        self.parameters = {} # dictionary storing all parameters in program memory
        self._load_all_parameters() # loading already existing parameters in the file

    def post_event(self, fn, *args):
        try:
            self._events.put_nowait((fn, args))
        except queue.Full:
            # Drop telemetry/requests rather than block the serial thread.
            # The local firmware independently times out and enforces safety.
            self.main_software_thread_log_message("WARNING", "Control event queue full", True)

    def _storage_loop(self):
        while True:
            fn, args = self._storage.get()
            try:
                fn(*args)
            except Exception as exc:
                self.main_software_thread_log_message("ERROR", f"Storage error: {exc!r}")
            finally:
                self._storage.task_done()

    def _submit_storage(self, fn, *args):
        try:
            self._storage.put_nowait((fn, args))
            return True
        except queue.Full:
            self.main_software_thread_log_message("WARNING", "Storage queue full; sample skipped")
            return False

    def run(self):
        self.write_log_section_header()
        self._storage_worker.start()
        self.parameters_initialization_from_file()
        self.backup_parameters_file()
        self.serial_thread.start()
        self.signal_normal_operation("Control task initialized; waiting for valid Arduino telemetry.")
        self._resend_states(force_safe=True)
        next_alive = 0.0
        while self.running:
            # One owner of control state. Serial and WebBridge only post events.
            for _ in range(64):
                try:
                    fn, args = self._events.get_nowait()
                except queue.Empty:
                    break
                try:
                    fn(*args)
                except Exception as exc:
                    self.main_software_thread_log_message("ERROR", f"Control event: {exc!r}")
                    self._safe_outputs()
                finally:
                    self._events.task_done()
            now = time.monotonic()
            stale = self._last_telemetry is None or now-self._last_telemetry > self.TELEMETRY_TIMEOUT_SEC
            if stale and not self._last_stale_log:
                self._last_stale_log = True
                self._safe_outputs()
                self.main_software_thread_log_message("WARNING", "Telemetry missing/stale: outputs OFF")
            elif not stale and self._last_stale_log:
                self._last_stale_log = False
                self.main_software_thread_log_message("INFO", "Telemetry restored")
                self._last_state_refresh = 0
            if now >= next_alive:
                next_alive = now + 1.5
                self.alive_to_arduino_state = not self.alive_to_arduino_state
                self.queue_command("ALIVE", self.alive_to_arduino_state)
            if now-self._last_state_refresh >= self.STATE_RESEND_INTERVAL_SEC:
                self._resend_states(force_safe=stale)
            if self._parameters_dirty_at is not None and now-self._parameters_dirty_at >= 2.0:
                if self._save_all_parameters():
                    self._parameters_dirty_at = None
            # parte che gira periodica, quindi ci metto la gestione del motore siccome deve funzionare periodicamente per il timer.
            # No automatic motion when feedback is stale or firmware reports a fault.
            if self._last_telemetry is not None and not stale and not self._last_health.get("MFLT"):
                self.eggTurnerMotor.update()
            
            if not stale and self.eggTurnerMotor.getNewCommand() is not None: # checking if there's a command
                self.main_software_thread_log_message('INFO', f"Processing command: {self.eggTurnerMotor.getNewCommand()}")
                
                if (self.eggTurnerMotor.getNewCommand() == "automatic_CCW_rotation_direction"
                    or
                    self.eggTurnerMotor.getNewCommand() == "manual_CCW_rotation_direction"):
                    self.queue_command("STPR01", "MCCW") # move_counter_clock_wise
                    
                if (self.eggTurnerMotor.getNewCommand() == "automatic_CW_rotation_direction"
                    or
                    self.eggTurnerMotor.getNewCommand() == "manual_CW_rotation_direction"):
                    self.queue_command("STPR01", "MCW") # move_clock_wise           
                    
                if self.eggTurnerMotor.getNewCommand() == "stop":
                    self.queue_command("STPR01", "STOP") # stop motor 
                
                self.eggTurnerMotor.resetNewCommand()
            
            if self.eggTurnerMotor.getUpdateMotorData():
                all_values = []
                # [timePassed timeToNextTurn turnsCounter]
                all_values = [self.eggTurnerMotor.getTimeSinceLastRotation()] + \
                                [self.eggTurnerMotor.getTimeUntilNextRotation()] + \
                                [self.eggTurnerMotor.getTurnsCounter()] + \
                                [self.eggTurnerMotor.main_state] + \
                                [self.eggTurnerMotor.manual_state] + \
                                [self.eggTurnerMotor.rotation_state]
                self.update_motor.emit(all_values)

                if self.eggTurnerMotor.getTurnsCounter() != self.last_turnsCounter:
                    self.last_turnsCounter = self.eggTurnerMotor.getTurnsCounter() # salvo il numero nuovo di turns counter
                    self.save_parameter('TURNS_COUNTER', self.eggTurnerMotor.getTurnsCounter())
                
                self.eggTurnerMotor.resetUpdateMotorData()
            
            # statistiche giorni di incubata - controllo dei giorni passati
            # if time or cambia start date or cambia duration
            today = date.today()
            if ( 
                self.incubation_start_date_previous != self.incubation_start_date
                or self.incubation_duration_days_previous != self.incubation_duration_days
                or today != self._last_today
                ):
                # se cambio manualmente la data di inzio o la durata di incubata si aggiorna la visualizzazione. Oppure appena passa la mezzanotte, ovvero cambia il giorno.
                self.incubation_start_date_previous = self.incubation_start_date
                self.incubation_duration_days_previous = self.incubation_duration_days
                self._last_today = today                    
                self.update_incubation_state()
              
            time.sleep(0.05)
        # One final snapshot, then bounded drain.
        self._safe_outputs()
        if self._parameters_dirty_at is not None:
            self._save_all_parameters()
        deadline = time.monotonic()+3
        while self._storage.unfinished_tasks and time.monotonic()<deadline:
            time.sleep(0.05)

    def _safe_outputs(self):
        self.pid_temperature.reset_after_fault()
        self.pwm = 0.0
        self.last_pwm_sent = 0.0
        self._last_pwm_sent_time = 0.0
        self._debounced_heater_output_thc = False
        self._debounced_heater_output_hhc = False
        self._debounced_heater_output_whc = False
        for name in ("thc","hhc","whc"):
            setattr(self,"_last_output_state_"+name,None)
            setattr(self,"_last_output_change_time_"+name,None)
        self.eggTurnerMotor.new_command = None
        self.eggTurnerMotor.main_state = "INITIALIZATION"
        self.eggTurnerMotor.rotation_state = "not_defined"
        self.eggTurnerMotor.acknowledge_from_external = None
        self.eggTurnerMotor.force_change_rotation_flag = False
        self.eggTurnerMotor.stop_command = False
        self.eggTurnerMotor.manual_state = "WAITING_FOR_COMMAND"
        for key in self.eggTurnerMotor.buttons: self.eggTurnerMotor.buttons[key] = False
        for tag, v in (("PWM01",0.0),("HTR01",False),("HUMER01",False),("ELV01",False),("STPR01","STOP")):
            self.queue_command(tag, v)

    def _resend_states(self, force_safe=False):
        self._last_state_refresh = time.monotonic()
        self.queue_command("FAN01", round(self.fan_speed_percent/100.0,3))
        self.queue_command("WMIN01", int(round(self.whc.get_lower_limit()*1000)))
        self.queue_command("WMAX01", int(round(self.whc.get_upper_limit()*1000)))
        if force_safe:
            self._safe_outputs()
        else:
            if not self.pid_temperature_is_activated:
                self.queue_command("HTR01", bool(self._debounced_heater_output_thc))
            self.queue_command("HUMER01", bool(self._debounced_heater_output_hhc))
            self.queue_command("ELV01", bool(self._debounced_heater_output_whc))
            # PWM has its own 10 s refresh / 30 s firmware lease.

    def handle_connection_lost(self):
        self._last_telemetry = None
        self._last_health = {}
        self._safe_outputs()
        self._last_state_refresh = 0

    def update_incubation_state(self, today=None):  # type: (date) -> None
        """
        Aggiorna:
        - days_passed
        - days_left
        - incubation_end_date
        """

        # sicurezza: dati non pronti
        if self.incubation_start_date is None or self.incubation_duration_days <= 0:
            self.days_passed = 0
            self.days_left = 0
            self.incubation_end_date = None
            return

        if today is None:
            today = date.today()

        # data finale
        self.incubation_end_date = (
            self.incubation_start_date + timedelta(days=self.incubation_duration_days)
        )

        # giorni passati
        self.days_passed = max(
            0,
            (today - self.incubation_start_date).days
        )

        # giorni rimanenti
        self.days_left = max(
            0,
            (self.incubation_end_date - today).days
        )
        
        if self.incubation_end_date_previous != self.incubation_end_date or self.incubation_end_date_previous is None:
            self.update_date_edit.emit("endDate_dateTimeBox", self.incubation_end_date)
        
        if (self.days_passed_previous != self.days_passed) or (self.days_left_previous != self.days_left):
            all_values = []
            all_values.append(self.days_passed)
            all_values.append(self.days_left)            
            self.update_days_statistics.emit(all_values)
            
        self.incubation_end_date_previous = self.incubation_end_date
        self.days_passed_previous = self.days_passed
        self.days_left_previous = self.days_left
        
            
        
            
    def check_errors(self,sensor_data):
        """Verifica errori, aggiorna il contatore e traccia il tempo degli errori persistenti."""

        current_time = time.time()
        new_errors = []  # Sensori che entrano in errore ora
        resolved_errors = []  # Sensori che sono tornati normali

        # Analizza il dizionario ricevuto
        #print(sensor_data)
        for sensor, value in sensor_data.items():
            # Verifica se il valore è un errore
            if value is None or not math.isfinite(value) or any(abs(value - iv) < self.THRESHOLD for iv in self.INVALID_VALUES) or not (self.VALID_RANGE_TEMPERATURE[0] <= value <= self.VALID_RANGE_TEMPERATURE[1]):
                # Se è un nuovo errore, aggiorna il contatore e salva il timestamp
                if sensor not in self.error_timestamps:
                    self.error_timestamps[sensor] = current_time
                    self.error_counter += 1
                    new_errors.append(sensor)  # Sensore appena entrato in errore
            else:
                # Se il sensore era in errore ma ora non lo è più, lo rimuoviamo dal tracking
                if sensor in self.error_timestamps:
                    del self.error_timestamps[sensor]
                    self.warned_sensors.discard(sensor)  # Resetta anche il warning
                    resolved_errors.append(sensor)

        # Stampa solo se ci sono nuovi errori o warning per errori persistenti
        if new_errors:
            self.main_software_thread_log_message('ALARM', f"⚠ ERRORE: Sensori appena entrati in errore: {new_errors}")
            self.main_software_thread_log_message('INFO', f"Totale errori rilevati finora: {self.error_counter}")

        for sensor, start_time in self.error_timestamps.items():
            if current_time - start_time > self.ERROR_TIME_LIMIT and sensor not in self.warned_sensors:
                self.main_software_thread_log_message('WARNING', f"⚠ WARNING: Il sensore '{sensor}' è in errore da più di {self.ERROR_TIME_LIMIT} secondi!")
                self.warned_sensors.add(sensor)  # Segnala il warning solo una volta
            
    def filter_temperatures(self, temperatures):
        """
        La funzione prende in ingresso temperatures (lista di valori) e restituisce una nuova lista contenente solo i 
        valori di temperatura che passano due controlli: 
        - non sono vicini a valori di errore conosciuti 
        - e rientrano nell'intervallo 
        di temperatura valido. Ecco il comportamento passo-passo.
        Remove outliers and keep only valid temperature values.
        """

        return [
            temp for temp in temperatures
            if temp is not None and math.isfinite(temp) and not any(abs(temp - iv) < self.THRESHOLD for iv in self.INVALID_VALUES)
            and self.VALID_RANGE_TEMPERATURE[0] <= temp <= self.VALID_RANGE_TEMPERATURE[1]
        ]

    def saturate_values(self, values, valid_range):
        """
        Applica una saturazione (clamping) ai valori della lista.
        - Se un valore è dentro valid_range → viene mantenuto.
        - Se è fuori → viene sostituito col valore limite più vicino.
        
        Args:
            values: lista di valori numerici
            valid_range: tupla (min_val, max_val)

        Returns:
            Lista con i valori saturati.
        """
        min_val, max_val = valid_range

        return [
            min(max(val, min_val), max_val)
            for val in values
        ]
            
    def queue_command(self, cmd, value):
        self.serial_thread.add_command(cmd, value)

    def send_machine_signal(self, signal_type):
        """
        Invia ad Arduino la classe di messaggio per la torretta luminosa
        (SIG01): NORMAL -> verde, WARNING -> arancione, ALARM -> rosso +
        buzzer. Il comando è in command_tags, quindi viene accodato con un
        uid e SerialThread ne attende l'ACK (con retry automatico).
        """
        if signal_type not in MACHINE_SIGNAL_VALUES:
            raise ValueError(f"Invalid machine signal type: {signal_type}")
        self.queue_command("SIG01", signal_type)

    def signal_normal_operation(self, testo=None):
        self.send_machine_signal(MACHINE_SIGNAL_NORMAL)
        self._emit_machine_message(MACHINE_SIGNAL_NORMAL, testo)

    def signal_warning(self, testo=None):
        self.send_machine_signal(MACHINE_SIGNAL_WARNING)
        self._emit_machine_message(MACHINE_SIGNAL_WARNING, testo)

    def signal_alarm(self, testo=None):
        self.send_machine_signal(MACHINE_SIGNAL_ALARM)
        self._emit_machine_message(MACHINE_SIGNAL_ALARM, testo)

    def _emit_machine_message(self, signal_type, testo):
        """
        Se è specificato un testo, lo invia alla dashboard (sezione "Machine
        Messages") insieme alla classe di segnalazione, per colorare la riga
        dello stesso colore della luce. Il comando verso Arduino (SIG01) è
        già stato accodato da send_machine_signal() sopra, a prescindere dal
        testo: qui non si tocca quella parte.
        """
        if not testo:
            return
        self.update_machine_message.emit({
            'id': uuid.uuid4().hex[:8],
            'text': testo,
            'signal_type': signal_type,
            'timestamp': datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
        })

    def handle_comms_loss(self, info):
        """
        Il firmware ha messo la macchina in sicurezza perché Python non gli scriveva più
        (luce rossa, uscite e ventole spente) ed è poi ripartito da solo. Python non lo sa
        mentre succede, e a collegamento ripristinato la torretta torna verde: questo
        messaggio lascia traccia in Machine Messages. Non si invia SIG01: la torretta è già
        tornata a posto, qui si scrive solo il messaggio.
        """
        n = info.get('count', 1)
        dur_s = info.get('duration_ms', 0) / 1000.0
        since = datetime.fromtimestamp(time.time() - dur_s).strftime('%H:%M:%S')
        testo = (f"Comunicazione Raspberry-Arduino persa per circa {dur_s:.1f} s (dalle {since})"
                 + (f", {n} volte" if n > 1 else "")
                 + ": la scheda è andata in sicurezza (luce rossa, uscite e ventole spente) ed è poi "
                   "ripartita. Possibile blocco temporaneo del Raspberry.")
        self.main_software_thread_log_message('ALARM', testo)
        self._emit_machine_message(MACHINE_SIGNAL_ALARM, testo)
        self._last_state_refresh=0.0
        self._last_pwm_sent_time=0.0

    def handle_board_reset(self):
        self._last_telemetry = None
        self._last_health = {}
        self._safe_outputs()
        # Preserve live configuration, never blindly restore heat/motor commands.
        self._resend_states(force_safe=False)
        self._last_state_refresh = 0.0
        self.eggTurnerMotor.main_state = "INITIALIZATION"
        self.eggTurnerMotor.acknowledge_from_external = None
        self.main_software_thread_log_message("INFO", "Board connected/restarted; safe resync")

    def stop(self):
        self.running = False
        if self.is_alive() and threading.current_thread() is not self:
            self.join(timeout=5)
        self.serial_thread.stop()
        flush_file_writes()

    def handle_button_click(self, button_name):
        self.main_software_thread_log_message('INFO', f"[MainSoftwareThread] Processing button {button_name}")
        self.current_button = button_name
        if button_name == "resetMotorFault_btn":
            self.queue_command("STPR01", "STOP")
            self.queue_command("MRESET", True)
            self.eggTurnerMotor.main_state = "INITIALIZATION"
            self.eggTurnerMotor.rotation_state = "not_defined"
            self.eggTurnerMotor.alarm_triggered = False
            self.eggTurnerMotor.new_command = None
            self.eggTurnerMotor.stop_command = False
            for key in self.eggTurnerMotor.buttons:
                self.eggTurnerMotor.buttons[key] = False
            return
        
        if button_name == "resetValveFault_btn":
            self.whc.set_control_mode("forceOFF")
            self.queue_command("ELV01", False)
            self.queue_command("VRESET", True)
            self._debounced_heater_output_whc=False
            self.update_radio_button_exclusive.emit("evalveOFF_radioBtn", True)
            return

        if self.current_button == "forceEggsTurn_motor_btn":
            self.eggTurnerMotor.forceEggsRotation()
        
        if self.current_button == "move_CW_motor_btn":
            self.eggTurnerMotor.pressButton("move_CW_motor_btn") # ogni volta in cui lo premo, il metodo farà opportunamente il toggle dello stato
            
        if self.current_button == "move_CCW_motor_btn":
            self.eggTurnerMotor.pressButton("move_CCW_motor_btn") # ogni volta in cui lo premo, il metodo farà opportunamente il toggle dello stato
				
        if self.current_button == "reset_statistics_T_btn":
            self.thc.reset_all_values()
        
        if self.current_button == "plotMeanTemperature_btn":
            script_dir = os.path.dirname(os.path.abspath(__file__))
            python_executable = self.get_python_executable()
            plot_script = os.path.join(script_dir, "appInteractivePlots.py")          
            command = [
                python_executable,
                plot_script,
                "PLOT_ALL_DAYS_DATA_MEAN_TEMPERATURE",
                str(self.VALID_RANGE_TEMPERATURE[0]),
                str(self.VALID_RANGE_TEMPERATURE[1]),
                str(True),
            ]
            self.main_software_thread_log_message('INFO', f"Command to plot data: {command}")
            process = subprocess.Popen(command)
            #print("Subprocess started and main program continues...")
            
        if self.current_button == "plotExternalTemperature_btn":
            script_dir = os.path.dirname(os.path.abspath(__file__))
            python_executable = self.get_python_executable()
            plot_script = os.path.join(script_dir, "appInteractivePlots.py")          
            command = [
                python_executable,
                plot_script,
                "PLOT_ALL_DAYS_DATA_EXTERNAL_TEMPERATURE",
                str(self.VALID_RANGE_TEMPERATURE[0]),
                str(self.VALID_RANGE_TEMPERATURE[1]),
                str(True),
            ]
            self.main_software_thread_log_message('INFO', f"Command to plot data: {command}")
            process = subprocess.Popen(command)
            #print("Subprocess started and main program continues...")
            
        if self.current_button == "plotAllDays_temp_T_btn":
            script_dir = os.path.dirname(os.path.abspath(__file__))
            python_executable = self.get_python_executable()
            plot_script = os.path.join(script_dir, "appInteractivePlots.py")          
            command = [
                python_executable,
                plot_script,
                "PLOT_ALL_DAYS_DATA_TEMPERATURES",
                str(self.VALID_RANGE_TEMPERATURE[0]),
                str(self.VALID_RANGE_TEMPERATURE[1]),
                str(self.remove_erroneous_values_from_T_plot),
            ]
            self.main_software_thread_log_message('INFO', f"Command to plot data: {command}")
            process = subprocess.Popen(command)
            #print("Subprocess started and main program continues...")
            
        if self.current_button == "plotToday_temp_T_btn":
            script_dir = os.path.dirname(os.path.abspath(__file__))
            python_executable = self.get_python_executable()
            plot_script = os.path.join(script_dir, "appInteractivePlots.py") 
            command = [
                python_executable,
                plot_script,
                "PLOT_CURRENT_DAY_DATA_TEMPERATURES",
                str(self.VALID_RANGE_TEMPERATURE[0]),
                str(self.VALID_RANGE_TEMPERATURE[1]),
                str(self.remove_erroneous_values_from_T_plot),
            ]
            self.main_software_thread_log_message('INFO', f"Command to plot data: {command}")
            process = subprocess.Popen(command)
            #print("Subprocess started and main program continues...")
            
        if self.current_button == "plotAllDays_humidity_H_btn":
            script_dir = os.path.dirname(os.path.abspath(__file__))
            python_executable = self.get_python_executable()
            plot_script = os.path.join(script_dir, "appInteractivePlots.py") 
            command = [
                python_executable,
                plot_script,
                "PLOT_ALL_DAYS_DATA_HUMIDITY",
                str(self.VALID_RANGE_HUMIDITY[0]),
                str(self.VALID_RANGE_HUMIDITY[1]),
                str(self.remove_erroneous_values_from_H_plot),
            ]
            self.main_software_thread_log_message('INFO', f"Command to plot data: {command}")
            process = subprocess.Popen(command)
            #print("Subprocess started and main program continues...")
            
        if self.current_button == "plotToday_humidity_H_btn":
            script_dir = os.path.dirname(os.path.abspath(__file__))
            python_executable = self.get_python_executable()
            plot_script = os.path.join(script_dir, "appInteractivePlots.py") 
            command = [
                python_executable,
                plot_script,
                "PLOT_CURRENT_DAY_DATA_HUMIDITY",
                str(self.VALID_RANGE_HUMIDITY[0]),
                str(self.VALID_RANGE_HUMIDITY[1]),
                str(self.remove_erroneous_values_from_T_plot),
            ]
            self.main_software_thread_log_message('INFO', f"Command to plot data: {command}")
            process = subprocess.Popen(command)
            #print("Subprocess started and main program continues...")
            
        if self.current_button == "plotAllDays_cnt_H_btn":
            script_dir = os.path.dirname(os.path.abspath(__file__))
            python_executable = self.get_python_executable()
            plot_script = os.path.join(script_dir, "appInteractivePlots.py") 
            command = [
                python_executable,
                plot_script,
                "PLOT_ALL_DAYS_DATA_HUMIDIFIER",
                str(0),
                str(1),
                str(False),
            ]
            self.main_software_thread_log_message('INFO', f"Command to plot data: {command}")
            process = subprocess.Popen(command)
            #print("Subprocess started and main program continues...")
            
        if self.current_button == "plotToday_cnt_H_btn":
            script_dir = os.path.dirname(os.path.abspath(__file__))
            python_executable = self.get_python_executable()
            plot_script = os.path.join(script_dir, "appInteractivePlots.py") 
            command = [
                python_executable,
                plot_script,
                "PLOT_CURRENT_DAY_DATA_HUMIDIFIER",
                str(0),
                str(1),
                str(False),
            ]
            self.main_software_thread_log_message('INFO', f"Command to plot data: {command}")
            process = subprocess.Popen(command)
            #print("Subprocess started and main program continues...")
            
    def get_python_executable(self):
        """
        Searches the current script directory for a folder containing 'venv'
        (including hidden ones like '.venv') and returns the path to its python3 executable if found.
        Otherwise, returns sys.executable to preserve the current interpreter.
        """
        import os, sys

        script_dir = os.path.dirname(os.path.abspath(__file__))
        venv_dir = None

        for entry in os.listdir(script_dir):
            full_path = os.path.join(script_dir, entry)
            if os.path.isdir(full_path) and "venv" in entry:
                venv_dir = full_path
                break

        if venv_dir:
            python_path = os.path.join(venv_dir, "bin", "python3")
            if os.path.exists(python_path):
                return python_path

        # Fallback: use the currently running Python (which might already be in a venv)
        return sys.executable
        
    def handle_float_spinBox_value(self, spinbox_name, value):
        if not isinstance(spinbox_name, str) or not math.isfinite(value):
            return
        if spinbox_name in ("setPointTemperature_PID_spinBox","maxHysteresisValue_temperature_spinBox",
                            "minHysteresisValue_temperature_spinBox"):
            value = max(5.0, min(40.0, value))
        elif "waterLevelControl_spinBox" in spinbox_name:
            value = max(0.0, min(5.0, value))
        elif "HysteresisValue_humidity_spinBox" in spinbox_name:
            value = max(0.0, min(100.0, value))
        elif spinbox_name == "rotation_interval_spinBox":
            value = max(1.0, min(1440.0, value))
        elif spinbox_name in ("Kp_spinBox","Ki_spinBox","Kd_spinBox"):
            value = max(0.0, min(10000.0, value))
        rounded_value = round(value, 1)
        self.main_software_thread_log_message('INFO', f"[MainSoftwareThread] Processing spinbox {spinbox_name} of value: {rounded_value} ({type(rounded_value)})")
        self.spinbox_values[spinbox_name] = rounded_value       
        
        if spinbox_name == "rotation_interval_spinBox":
            self.eggTurnerMotor.setFunctionInterval(rounded_value * 60) # Set the rotation interval
            self.save_parameter('ROTATION_INTERVAL', rounded_value)

        elif spinbox_name == "maxHysteresisValue_temperature_spinBox":
            if rounded_value <= self.thc.get_lower_limit():
                self.thc.set_upper_limit(rounded_value)
                self.save_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)

                self.thc.set_lower_limit(rounded_value)
                self.save_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
                self.update_spinbox_value.emit("minHysteresisValue_temperature_spinBox", rounded_value)
            else:
                self.thc.set_upper_limit(rounded_value)
                self.save_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)
                
        elif spinbox_name == "minHysteresisValue_temperature_spinBox":
            if rounded_value >= self.thc.get_upper_limit():
                self.thc.set_upper_limit(rounded_value)
                self.save_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)

                self.thc.set_lower_limit(rounded_value)
                self.save_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
                self.update_spinbox_value.emit("maxHysteresisValue_temperature_spinBox", rounded_value)
            else:
                self.thc.set_lower_limit(rounded_value)
                self.save_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
                
        elif spinbox_name == "maxHysteresisValue_humidity_spinBox":
            if rounded_value <= self.hhc.get_lower_limit():
                self.hhc.set_upper_limit(rounded_value)
                self.save_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)

                self.hhc.set_lower_limit(rounded_value)
                self.save_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
                self.update_spinbox_value.emit("minHysteresisValue_humidity_spinBox", rounded_value)
            else:
                self.hhc.set_upper_limit(rounded_value)
                self.save_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)
            # eco alla vista: allinea le due pagine, il gauge e lo stato ricordato
            self.update_spinbox_value.emit(spinbox_name, rounded_value)

        elif spinbox_name == "minHysteresisValue_humidity_spinBox":
            if rounded_value >= self.hhc.get_upper_limit():
                self.hhc.set_upper_limit(rounded_value)
                self.save_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)

                self.hhc.set_lower_limit(rounded_value)
                self.save_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
                self.update_spinbox_value.emit("maxHysteresisValue_humidity_spinBox", rounded_value)
            else:
                self.hhc.set_lower_limit(rounded_value)
                self.save_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
            # eco alla vista: allinea le due pagine, il gauge e lo stato ricordato
            self.update_spinbox_value.emit(spinbox_name, rounded_value)

        elif spinbox_name == "humidityAlarmDeviationPercent_spinBox":
            clamped_value = min(max(rounded_value, 0.0), 100.0)
            self.humidity_alarm_deviation_percent = clamped_value
            self.save_parameter('HUMIDITY_ALARM_DEVIATION_PERCENT', clamped_value)
            self.update_spinbox_value.emit("humidityAlarmDeviationPercent_spinBox", clamped_value)

        elif spinbox_name == "humidityAlarmTimeMinutes_spinBox":
            clamped_value = max(1, int(rounded_value))
            self.humidity_alarm_time_minutes = clamped_value
            self.save_parameter('HUMIDITY_ALARM_TIME_MINUTES', clamped_value)
            self.update_int_spinbox_value.emit("humidityAlarmTimeMinutes_spinBox", clamped_value)

        elif spinbox_name == "maxHysteresisValue_waterLevelControl_spinBox":
            if rounded_value <= self.whc.get_lower_limit():
                self.whc.set_upper_limit(rounded_value)
                self.save_parameter('WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)

                self.whc.set_lower_limit(rounded_value)
                self.save_parameter('WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
                self.update_spinbox_value.emit("minHysteresisValue_waterLevelControl_spinBox", rounded_value)
            else:
                self.whc.set_upper_limit(rounded_value)
                self.save_parameter('WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)
            # Eco verso la view: senza questo le linee dei limiti sul disegno del
            # serbatoio (e lo stato inviato a un browser che si ricollega) restano
            # ferme al valore caricato all'avvio da parameters.json.
            self.update_spinbox_value.emit("maxHysteresisValue_waterLevelControl_spinBox", rounded_value)
            self.queue_command("WMAX01", int(round(self.whc.get_upper_limit()*1000)))
            self.queue_command("WMIN01", int(round(self.whc.get_lower_limit()*1000)))

        elif spinbox_name == "minHysteresisValue_waterLevelControl_spinBox":
            if rounded_value >= self.whc.get_upper_limit():
                self.whc.set_upper_limit(rounded_value)
                self.save_parameter('WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_UPPER_LIMIT', rounded_value)

                self.whc.set_lower_limit(rounded_value)
                self.save_parameter('WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
                self.update_spinbox_value.emit("maxHysteresisValue_waterLevelControl_spinBox", rounded_value)
            else:
                self.whc.set_lower_limit(rounded_value)
                self.save_parameter('WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_LOWER_LIMIT', rounded_value)
            # Eco verso la view (vedi nota sul limite massimo qui sopra)
            self.update_spinbox_value.emit("minHysteresisValue_waterLevelControl_spinBox", rounded_value)
            self.queue_command("WMIN01", int(round(self.whc.get_lower_limit()*1000)))
            self.queue_command("WMAX01", int(round(self.whc.get_upper_limit()*1000)))

        elif spinbox_name == "setPointTemperature_PID_spinBox":
            self.pid_temperature.set_reference_value(rounded_value)
            self.save_parameter('TEMPERATURE_PID_SET_POINT', rounded_value)
            # Eco verso la view: senza questo il browser non sa che il setpoint è
            # cambiato e continua a calcolare il "Δ from setpoint" sul valore
            # caricato all'avvio da parameters.json.
            self.update_spinbox_value.emit("setPointTemperature_PID_spinBox", rounded_value)
        elif spinbox_name == "Kp_spinBox":
            self.pid_temperature.set_gain_Kp(rounded_value)
            self.save_parameter('TEMPERATURE_PID_KP_GAIN', rounded_value)
        elif spinbox_name == "Ki_spinBox":
            computed_value = rounded_value * (10 ** (-self.multiplier))
            self.pid_temperature.set_gain_Ki(computed_value)
            self.save_parameter('TEMPERATURE_PID_KI_GAIN', rounded_value) 
            # NOTA: il valore salvato è in unità normali, tipo 9 o 10. Ma il valore settato in PID è *1e-3! perché per il sistema termico ci vogliono valori molto più piccoli
        elif spinbox_name == "Kd_spinBox":
            self.pid_temperature.set_gain_Kd(rounded_value)
            self.save_parameter('TEMPERATURE_PID_KD_GAIN', rounded_value)
        elif spinbox_name == "days_duration_spinBox":
            self.incubation_duration_days = int(value)
            self.save_parameter('INCUBATION_DURATION_DAYS', int(value))
            self.update_incubation_state()

        elif spinbox_name == "webRefreshInterval_spinBox":
            # Solo per il browser: quanto spesso la pagina ridisegna i dati.
            # Arduino e MainSoftwareThread continuano a girare alla stessa
            # velocità di sempre, non c'è nessun controllore da aggiornare qui.
            clamped_value = int(max(250, min(10000, value)))
            self.save_parameter('WEB_REFRESH_INTERVAL_MS', clamped_value)
            self.update_spinbox_value.emit("webRefreshInterval_spinBox", clamped_value)

        elif spinbox_name == "fanSpeed_spinBox":
            clamped_value = max(0.0, min(100.0, rounded_value))
            self.fan_speed_percent = clamped_value
            self.save_parameter('FAN_SPEED_PERCENT', clamped_value)
            self.queue_command("FAN01", round(clamped_value / 100.0, 3))
            # Eco verso la view: senza questo un secondo browser collegato non
            # vede il valore aggiornato finché non ricarica la pagina.
            self.update_spinbox_value.emit("fanSpeed_spinBox", clamped_value)

    def check_humidity_low_alarm(self, current_humidity):
        """
        Allarme umidità bassa persistente, riferito al limite inferiore
        dell'isteresi dell'umidificatore (Min Value). Soglia = limite inferiore -
        limite inferiore * (humidity_alarm_deviation_percent / 100): es. limite
        inferiore 40% e deviazione 20% -> soglia 32%.

        Il messaggio di allarme viene inviato una sola volta, al superamento
        della permanenza sotto soglia (humidity_alarm_time_minutes, default
        20 min) - non ripetutamente finché la condizione persiste. Rientra
        (si "riarma" per un eventuale evento successivo) solo quando
        l'umidità torna >= limite inferiore, non appena risale sopra la soglia:
        una isteresi volutamente più larga, per non rimandare un "tutto ok"
        mentre l'umidità sta ancora oscillando poco sopra la soglia di allarme.
        """
        lower_limit = self.hhc.get_lower_limit()
        threshold = lower_limit - lower_limit * (self.humidity_alarm_deviation_percent / 100.0)

        if current_humidity < threshold:
            if self._humidity_below_threshold_since is None:
                self._humidity_below_threshold_since = time.time()
            elif (
                not self._humidity_low_alarm_active
                and (time.time() - self._humidity_below_threshold_since) >= self.humidity_alarm_time_minutes * 60.0
            ):
                self._humidity_low_alarm_active = True
                self.signal_alarm("Humidity level < lower limit for too much time! check water level!")
        else:
            self._humidity_below_threshold_since = None
            if current_humidity >= lower_limit and self._humidity_low_alarm_active:
                self._humidity_low_alarm_active = False
                self.signal_normal_operation("Humidity level back above lower limit: alarm cleared.")

    def handle_intialization_step(self, value_name, value):
        rounded_value = round(value, 1)
        if value_name == "maxHysteresisValue_temperature_spinBox":
            self.thc.set_upper_limit(rounded_value)
        elif value_name == "minHysteresisValue_temperature_spinBox":
            self.thc.set_lower_limit(rounded_value)
        elif value_name == "maxHysteresisValue_humidity_spinBox":
            self.hhc.set_upper_limit(rounded_value)
        elif value_name == "minHysteresisValue_humidity_spinBox":
            self.hhc.set_lower_limit(rounded_value)
        elif value_name == "humidityAlarmDeviationPercent_spinBox":
            self.humidity_alarm_deviation_percent = rounded_value
        elif value_name == "humidityAlarmTimeMinutes_spinBox":
            self.humidity_alarm_time_minutes = max(1, int(rounded_value))
        elif value_name == "maxHysteresisValue_waterLevelControl_spinBox":
            self.whc.set_upper_limit(rounded_value)
        elif value_name == "minHysteresisValue_waterLevelControl_spinBox":
            self.whc.set_lower_limit(rounded_value)
        elif value_name == "setPointTemperature_PID_spinBox":
            self.pid_temperature.set_reference_value(rounded_value)
        elif value_name == "Kp_spinBox":
            self.pid_temperature.set_gain_Kp(rounded_value)
        elif value_name == "Ki_spinBox":
            computed_value = rounded_value * (10 ** (-self.multiplier))
            self.pid_temperature.set_gain_Ki(computed_value)
        elif value_name == "Kd_spinBox":
            self.pid_temperature.set_gain_Kd(rounded_value)
        elif value_name == "days_duration_spinBox":
            self.incubation_duration_days = value
    
    def handle_initialization_done(self, parameter, value):
        # funzione che viene chiamata da MainWindow quando ha completato l'emit di tutti i parametri da default di GUI
        self.initialization_from_GUI_completed = True
        
    def on_date_received(self, name, value):
        if name == "incubationStartDate":
            self.incubation_start_date = value
            self.save_parameter('INCUBATION_START_DATE', self.incubation_start_date.isoformat())
            """
                Questo è come viene salvato: "INCUBATION_START_DATE": "2025-12-26"
            """
            # devo anche aggiornare la visualizzazione della start date!
            self.update_date_edit.emit("startDate_dateTimeBox", self.incubation_start_date)
            self.update_incubation_state()
            
    def handle_radio_button_toggle(self, value_name, value):
        if value_name.endswith("_radioBtn") and not value:
            return
        if value_name == "heaterOFF_radioBtn":
            self.pid_temperature.set_control_mode("forceOFF")
            self.pwm=0.0
            self.queue_command("PWM01",0.0)
            self.queue_command("HTR01",False)
            self._debounced_heater_output_thc=False
            self.last_pwm_sent=0.0
            self._last_pwm_sent_time=time.monotonic()
            self.thc.set_control_mode("forceOFF")
        if value_name == "heaterAUTO_radioBtn":
            self.thc.set_control_mode("AUTO")
            self.pid_temperature.set_control_mode("AUTO")
        if value_name == "heaterON_radioBtn":
            self.thc.set_control_mode("forceON")
            self.pid_temperature.set_control_mode("forceON")
            
        if value_name == "humidifierOFF_radioBtn":
            self.hhc.set_control_mode("forceOFF")
            self.queue_command("HUMER01",False)
            self._debounced_heater_output_hhc=False
        if value_name == "humidifierAUTO_radioBtn":
            self.hhc.set_control_mode("AUTO")
        if value_name == "humidifierON_radioBtn":
            self.hhc.set_control_mode("forceON")
            
        if value_name == "evalveOFF_radioBtn":
            self.whc.set_control_mode("forceOFF")
            self.queue_command("ELV01",False)
            self._debounced_heater_output_whc=False
        if value_name == "evalveAUTO_radioBtn":
            self.whc.set_control_mode("AUTO")
        if value_name == "evalveON_radioBtn":
            self.whc.set_control_mode("forceON")
            
        if value_name == "removeErrors_from_T_plots":
            self.remove_erroneous_values_from_T_plot = value
            self.main_software_thread_log_message('INFO', f"{value_name} + {value}")
            
        if value_name == "removeErrors_from_H_plots":
            self.remove_erroneous_values_from_H_plot = value
            self.main_software_thread_log_message('INFO', f"{value_name} + {value}")
            
        if value_name == "hysteresisActive_radioBtn":
            self.pid_temperature_is_activated = False
            self.queue_command("PWM01",0.0)
            self.pwm=0.0
            self.pid_temperature.reset_after_fault()
            self.save_parameter('PID_HEATING_MODE_IS_SELECTED', self.pid_temperature_is_activated)
            # Il relè torna a seguire il controllore: dimentico lo stato "già inviato"
            # e sblocco il debounce, così il prossimo ciclo riallinea l'attuatore.
            self._debounced_heater_output_thc = None
            self._last_output_change_time_thc = 0.0

        if value_name == "PIDActive_radioBtn":
            self.pid_temperature_is_activated = True
            self.pid_temperature.reset_after_fault()
            self._last_pwm_sent_time=0.0
            self.save_parameter('PID_HEATING_MODE_IS_SELECTED', self.pid_temperature_is_activated)
            # Da qui in poi HTR01 non viene più inviato (vedi process_serial_data):
            # spengo il relè una volta sola, altrimenti resterebbe acceso all'infinito.
            self.queue_command("HTR01", False)
            self._debounced_heater_output_thc = False
            
            
    def _set_output_request(self, tag, request, short_name, now):
        """OFF immediate; ON after at least one second of stable demand."""
        attr="_debounced_heater_output_"+short_name
        state="_last_output_state_"+short_name
        changed="_last_output_change_time_"+short_name
        request=bool(request)
        if request != getattr(self,state):
            setattr(self,state,request)
            setattr(self,changed,now)
        if request and now-(getattr(self,changed) or now)<self._debounce_duration:
            return
        if request != getattr(self,attr):
            setattr(self,attr,request)
            self.queue_command(tag,request)
            self.main_software_thread_log_message("INFO",f"{tag} request: {request}",True)

    def process_serial_data(self, data):
        # Full, CRC-validated telemetry. No stale queued samples may drive outputs.
        now = time.monotonic()
        if now-data.get("_received_at",0)>self.TELEMETRY_TIMEOUT_SEC:
            return
        self._last_telemetry = data["_received_at"]
        self._last_telemetry_values = data
        temps = {f"TMP{i:02}": data.get(f"TMP{i:02}") for i in range(1,5)}
        filtered = self.filter_temperatures(list(temps.values()))
        self.check_errors(temps)
        def finite_in(v, low, high):
            return v is not None and math.isfinite(v) and low<=v<=high
        hum = data.get("HUM01")
        ext = data.get("EXTT")
        htp = data.get("HTP01")
        weight_g = data.get("WGT01")
        weight_valid = data.get("WOK")==1 and finite_in(weight_g,0,5500) and finite_in(data.get("WAGE"),0,75)
        weight = weight_g/1000 if weight_valid else None
        self._water_lockout = data.get("WINT")!=0 or not weight_valid
        thermal_ok = len(filtered)>=2 and data.get("TINT")==0
        heat_allowed = thermal_ok and data.get("HINT")==0 and (data.get("FOUT") or 0)>=500
        # Local Arduino interlocks independently enforce the same immediate OFF.
        if filtered:
            self.thc.update(filtered)
        else:
            self.thc.update([])
        if self.pid_temperature_is_activated:
            if heat_allowed:
                if finite_in(ext, -40, 80):
                    self.pid_temperature.update_ambient(ext)
                self.pid_temperature.update(sum(filtered)/len(filtered), self.Ts*0.85)
                self.pwm = self.pid_temperature.get_normalized_output()
            else:
                self.pid_temperature.reset_after_fault()
                self.pwm = 0.0
            elapsed = now-self._last_pwm_sent_time
            immediate_off = self.pwm==0 and self.last_pwm_sent!=0
            if (immediate_off or elapsed>=self.PWM_RESEND_INTERVAL_SEC or
                (elapsed>=self.PWM_MIN_SEND_INTERVAL_SEC and abs(self.pwm-self.last_pwm_sent)>=self.PWM_DELTA_THRESHOLD)):
                self.queue_command("PWM01", self.pwm)
                self.last_pwm_sent = self.pwm
                self._last_pwm_sent_time = now
        # Hysteresis heat is only enabled when PID is NOT selected; no relay excitation in PID.
        if not self.pid_temperature_is_activated:
            requested = self.thc.get_output_control() and heat_allowed
            self._set_output_request("HTR01", requested, "thc", now)
        # Humidity and water: invalid/stale data means OFF, including manual modes.
        humidity_valid = finite_in(hum,0,100)
        self.hhc.update([hum] if humidity_valid else [])
        if humidity_valid:
            self.check_humidity_low_alarm(hum)
        else:
            self._humidity_below_threshold_since=None
        self.whc.update([weight] if weight_valid else [])
        # Use cached HX711 value only while validity/age are good.
        humidity_request = bool(humidity_valid and not self._water_lockout and self.hhc.get_output_control())
        valve_request = bool(weight_valid and self.whc.get_output_control() and not data.get("VFLT") and
                             weight < self.whc.get_upper_limit() and
                             self.whc.get_lower_limit()<self.whc.get_upper_limit())
        # Firmware timeout latch is cleared only by a dedicated operator command.
        self._set_output_request("HUMER01",humidity_request,"hhc",now)
        self._set_output_request("ELV01",valve_request,"whc",now)

        # Fault transitions instead of a log line for every frame.
        for key, message in (("TINT","Temperature protection"),("HINT","Fan/heater interlock"),
                             ("WINT","Water/humidifier interlock"),("VFLT","Fill timeout"),
                             ("MFLT","Motor timeout or conflicting limits")):
            active=bool(data.get(key))
            if self._last_health.get(key)!=active:
                self._last_health[key]=active
                msg=f"{message}: {'ACTIVE' if active else 'clear'}"
                self.main_software_thread_log_message("WARNING" if active else "INFO",msg)
                self._emit_machine_message(MACHINE_SIGNAL_ALARM if active else MACHINE_SIGNAL_NORMAL,msg)
        # Position feedback is periodic as well as edge-triggered, so a dropped edge
        # cannot leave the PC waiting forever. Count only completed automatic turns.
        m=self.eggTurnerMotor
        if data.get("MFLT"):
            m.alarm_triggered=True
            m.new_command=None
            m.main_state="STOPPED"
        elif not m.alarm_triggered:
            if data.get("ILCCW")==1 and data.get("ILCW")!=1:
                if m.main_state=="INITIALIZATION" or m.rotation_state=="CCW_rotation_direction":
                    m.acknowledgeFromExternal("IND_CCW")
            elif data.get("ILCW")==1 and data.get("ILCCW")!=1:
                if m.main_state=="INITIALIZATION" or m.rotation_state=="CW_rotation_direction":
                    m.acknowledgeFromExternal("IND_CW")

        refs=self.get_temperature_references()
        extra=dict(
            pidRequested=self.pwm if self.pid_temperature_is_activated else 0.0,
            pidDutyApplied=(data.get("UOUT") or 0)/1000,
            fanDutyApplied=(data.get("FOUT") or 0)/1000,
            tempInterlock=bool(data.get("TINT")), fanInterlock=bool(data.get("HINT")),
            waterInterlock=bool(data.get("WINT")), waterValid=weight_valid,
            waterAge=data.get("WAGE"), valveFault=bool(data.get("VFLT")),
            motorFault=bool(data.get("MFLT")), motorActual=data.get("MST"),
            motorLimitCW=bool(data.get("ILCW")),motorLimitCCW=bool(data.get("ILCCW")),
            telemetryTimestamp=int(time.time()*1000), serialCounters=data.get("_serial_counters",{}), boardUptime=data.get("UPT"),
            boardRAM=data.get("MEM"), maxLoopUs=data.get("LOOPUS"))
        # Explicit field ordering, with None for a failed measurement.
        view=[v if v in filtered else None for v in temps.values()]+[
            hum if humidity_valid else None, htp if finite_in(htp,-40,80) else None,
            self.thc.get_mean_value() if filtered else None,
            self.hhc.get_mean_value() if humidity_valid else None,
            bool(data.get("HOUT")),bool(data.get("HUMOUT")),
            ext if finite_in(ext,-40,80) else None, weight, weight,
            bool(data.get("VOUT")),
            self.pid_temperature.get_current_value() if thermal_ok else None,
            self.pwm if self.pid_temperature_is_activated else 0.0,
            refs["SETPOINT"],refs["SP_MIN"],refs["SP_MAX"],extra]
        self.update_view.emit(view)
        self.update_statistics.emit([
            self.thc.get_min_value(),self.thc.get_mean_value(),self.thc.get_max_value(),
            self.thc.get_on_count(), self.thc.get_off_count(),self.thc.get_time_on(),self.thc.get_time_off(),
            self.hhc.get_min_value(),self.hhc.get_mean_value(),self.hhc.get_max_value(),
            self.hhc.get_on_count(),self.hhc.get_off_count(),self.hhc.get_time_on(),self.hhc.get_time_off()])
        if datetime.now()-self.last_saving_time>=timedelta(minutes=self.saving_interval):
            ts=datetime.now()
            self.last_saving_time=ts
            self.save_data_to_files("Temperatures", {**temps,**refs}, ts)
            self.save_data_to_files("External_Temperature",{"EXTT":ext},ts)
            self.save_data_to_files("Humidity",{"HUM01":hum},ts)
            self.save_data_to_files("Water_Weight",{"WGT01":weight_g if weight_valid else None},ts)
            self.save_data_to_files("Heater",{"Heater_Status":bool(data.get("HOUT"))},ts)
            self.save_data_to_files("Humidifier",{"Humidifier_status":bool(data.get("HUMOUT"))},ts)
            self.save_data_to_files("PID_Duty_Cycle",{"PID_Duty_Cycle":self.last_pwm_sent,
                                                      "Applied":extra["pidDutyApplied"]},ts)
            if not self.pid_temperature_is_activated:
                self.save_parameter("TEMPERATURE_HYSTERESIS_CONTROLLER_TIME_ON",self.thc.get_time_on())
                self.save_parameter("TEMPERATURE_HYSTERESIS_CONTROLLER_TIME_OFF",self.thc.get_time_off())
            self.main_software_thread_log_message("INFO","Statistics sample queued",True)
        if self.pid_temperature_is_activated and now-self._last_pid_diagnostic>=self.PID_DIAGNOSTIC_INTERVAL_SEC:
            self._last_pid_diagnostic=now
            pid=self.pid_temperature
            self.save_data_to_files("General_Purpose",{
                "SP":refs["SETPOINT"],"Tmean":sum(filtered)/len(filtered) if filtered else None,
                "Tfiltered":pid.current_value if thermal_ok else None, "Tamb":ext,
                "Error":pid.prev_error,"P":pid.p_term,"I":pid.ki*pid.integral,
                "D":pid.d_term,"FF":pid.ff,"Trim":pid.u_trim,"Requested":self.pwm,
                "Applied":extra["pidDutyApplied"],"Interlocked":not heat_allowed})

    def write_log_section_header(self):
        """
        Writes a section header in the existing daily log file to mark the start of a new thread run.
        """
        current_date = datetime.now().strftime('%Y-%m-%d')
        timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        log_file = os.path.join(self.main_software_thread_log_folder_path, f"log_{current_date}.txt")

        append_text_safe(
            log_file,
            "\n"
            "=====================================\n"
            f" New Run - {timestamp}\n"
            "=====================================\n"
        )

    def main_software_thread_log_message(self, error_type, message, suppress_terminal_print = False):
        """
        Logs a message to a log file named with the current date inside the Log folder.
        Format: [ERROR_TYPE] Message @ Timestamp

        Args:
            error_type (str): The type of error (e.g., 'INFO', 'WARNING', 'ERROR').
            message (str): The message to log.
        """
        if not suppress_terminal_print:
            print(message)
        
        current_date = datetime.now().strftime('%Y-%m-%d')
        log_file = os.path.join(self.main_software_thread_log_folder_path, f"log_{current_date}.txt")
        
        timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')

        append_text_safe(log_file, f"[{error_type}] {message} @ {timestamp}\n")
        '''
        OLD VERSION FOR JSON FORMAT

        """
        Logs a message to a log file named with the current date inside the Log folder in plain text format with sections.

        Args:
            error_type (str): The type of error (e.g., 'INFO', 'WARNING', 'ERROR').
            message (str): The message to log.
        """
        print(message)
        current_date = datetime.now().strftime('%Y-%m-%d')
        log_file = os.path.join(self.main_software_thread_log_folder_path, f"log_{current_date}.txt")
        
        timestamp = datetime.now().strftime('%Y-%m-%d %H:%M:%S')
        
        with open(log_file, 'a') as file:
            file.write(f"--- Log Entry ---\n")
            file.write(f"Timestamp: {timestamp}\n")
            file.write(f"Error Type: {error_type}\n")
            file.write(f"Message: {message}\n")
            file.write(f"-----------------\n\n")
        '''
    
    def _ensure_csv_header(self, file_path, wanted_header):
        """
        Allinea l'header del CSV alle colonne che stiamo per scrivere e
        restituisce l'header effettivamente presente nel file.

        Le colonne vengono SOLO aggiunte, mai rimosse: se un campione arriva
        incompleto (es. un pacchetto seriale senza temperature) le sue colonne
        mancanti restano vuote, ma quelle già nel file non vengono perse.
        Le righe preesistenti sono conservate, con celle vuote sulle colonne
        nuove (nei grafici appaiono come buchi).
        """
        with open_with_retry(file_path, 'r', newline='') as file:
            current_header = next(csv.reader(file), None)

        # File presente ma vuoto (es. creato e mai scritto)
        if current_header is None:
            with open_with_retry(file_path, 'w', newline='') as file:
                csv.writer(file).writerow(wanted_header)
            return list(wanted_header)

        merged_header = list(current_header) + [
            column for column in wanted_header if column not in current_header
        ]
        if merged_header == current_header:
            return current_header

        with open_with_retry(file_path, 'r', newline='') as file:
            old_rows = list(csv.DictReader(file))

        temp_path=file_path+".tmp"
        with open_with_retry(temp_path, 'w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(merged_header)
            for row in old_rows:
                writer.writerow([row.get(column) or '' for column in merged_header])
            file.flush()
            os.fsync(file.fileno())
        os.replace(temp_path,file_path)

        self.main_software_thread_log_message(
            'INFO',
            f"CSV header aggiornato in {os.path.basename(file_path)}: "
            f"{current_header} -> {merged_header} ({len(old_rows)} righe mantenute)"
        )
        return merged_header

    def get_temperature_references(self):
        """
        Riferimenti di controllo della temperatura, nell'ordine in cui finiscono
        nel CSV e nei grafici:
          SETPOINT → setpoint del PID
          SP_MIN   → limite inferiore del controllore a isteresi
          SP_MAX   → limite superiore del controllore a isteresi
        Vengono restituiti sempre entrambi i riferimenti, indipendentemente da
        quale dei due controllori è attivo: quello attivo si legge da
        self.pid_temperature_is_activated.
        """
        def _num(value):
            try:
                return round(float(value), 2)
            except (TypeError, ValueError):
                return None

        return {
            'SETPOINT': _num(self.pid_temperature.get_reference_value()),
            'SP_MIN':   _num(self.thc.get_lower_limit()),
            'SP_MAX':   _num(self.thc.get_upper_limit()),
        }

    def save_data_to_files(self, data_type, data_dictionary, sample_time=None):
        self._submit_storage(self._write_data_to_files, data_type, dict(data_dictionary), sample_time or datetime.now())

    def _write_data_to_files(self, data_type, data_dictionary, sample_time):
        now = sample_time
        current_date = now.strftime('%Y-%m-%d')
        
        script_dir = os.path.dirname(os.path.abspath(__file__))
        machine_statistics_folder_path = os.path.join(script_dir, "Machine_Statistics") 
        # faccio selezione del folder da cui pescare i dati.
        if data_type == 'External_Temperature':
            folder_path = os.path.join(machine_statistics_folder_path, 'External_Temperature')        
        elif data_type == 'Temperatures':
            folder_path = os.path.join(machine_statistics_folder_path, 'Temperatures')
        elif data_type == 'Humidity':
            folder_path = os.path.join(machine_statistics_folder_path, 'Humidity')
        elif data_type == 'Heater':
            folder_path = os.path.join(machine_statistics_folder_path, 'Heater')
        elif data_type == 'Humidifier':
            folder_path = os.path.join(machine_statistics_folder_path, 'Humidifier')
        elif data_type == 'Water_Weight':
            folder_path = os.path.join(machine_statistics_folder_path, 'Water_Weight')
        elif data_type == 'PID_Duty_Cycle':
            folder_path = os.path.join(machine_statistics_folder_path, 'PID_Duty_Cycle')
        elif data_type == 'General_Purpose':
            folder_path = os.path.join(machine_statistics_folder_path, 'General_Purpose')
        else:
            raise ValueError("Invalid path configuration")	
            
        file_path = os.path.join(folder_path, f"{current_date}.csv")

        timestamp = now.strftime('%Y-%m-%d %H:%M:%S')

        # Colonne che questo campione vorrebbe scrivere ('Timestamp' sempre per prima)
        wanted_header = ['Timestamp'] + list(data_dictionary.keys())

        # Il file è dentro OneDrive: una scrittura può fallire temporaneamente.
        # Perdere un campione è accettabile, far cadere il thread di controllo no.
        try:
            # Initialize the CSV file with headers if it doesn't exist
            if not os.path.exists(file_path):
                header = list(wanted_header)
                with open_with_retry(file_path, 'w', newline='') as file: # write mode
                    csv.writer(file).writerow(header)
            else:
                # Il file di oggi può essere stato creato da una versione del
                # software con colonne diverse (es. prima dell'aggiunta di
                # SETPOINT/SP_MIN/SP_MAX): in quel caso va riscritto l'header,
                # altrimenti le righe nuove risulterebbero disallineate.
                header = self._ensure_csv_header(file_path, wanted_header)

            # La riga viene composta seguendo l'header del file, non l'ordine del
            # dizionario: un campione con chiavi mancanti lascia celle vuote
            # invece di sfalsare le colonne.
            row = dict(data_dictionary)
            row['Timestamp'] = timestamp

            with open_with_retry(file_path, 'a', newline='') as file: # append mode
                csv.writer(file).writerow(
                    [row.get(column, '') if row.get(column) is not None else ''
                     for column in header]
                )
        except Exception as e:
            print(f"[SAVE-FAIL] {data_type}: impossibile scrivere {file_path}: {e}")

    # === GESTIONE PARAMETRI === #
    def parameters_initialization_from_file(self):
        '''
            TEMPERATURE_HYSTERESIS_CONTROLLER_UPPER_LIMIT
            TEMPERATURE_HYSTERESIS_CONTROLLER_LOWER_LIMIT
            HUMIDITY_HYSTERESIS_CONTROLLER_UPPER_LIMIT
            HUMIDITY_HYSTERESIS_CONTROLLER_LOWER_LIMIT
            WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_UPPER_LIMIT
            WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_LOWER_LIMIT
            TEMPERATURE_HYSTERESIS_CONTROLLER_TIME_ON
            TEMPERATURE_HYSTERESIS_CONTROLLER_TIME_OFF
            HUMIDITY_HYSTERESIS_CONTROLLER_TIME_ON
            HUMIDITY_HYSTERESIS_CONTROLLER_TIME_OFF
            TURNS_COUNTER
            ROTATION_INTERVAL
            TEMPERATURE_PID_SET_POINT
            TEMPERATURE_PID_KP_GAIN
            TEMPERATURE_PID_KI_GAIN
            TEMPERATURE_PID_KD_GAIN
            INCUBATION_START_DATE - isoformat d/M/yy
            INCUBATION_DURATION_DAYS - days
            PID_HEATING_MODE_IS_SELECTED - bool True/False
        '''
        # TEMPERATURE SPINBOX MIN/MAX
        thc_upper_limit = self.load_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_UPPER_LIMIT')
        thc_lower_limit = self.load_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_LOWER_LIMIT')

        if (thc_upper_limit is None) or (thc_lower_limit is None):
            # do nothing, leave default values
            pass        
        elif (thc_upper_limit < thc_lower_limit):
            # check for errors in parameters
            pass
        else:
            # set SW
            self.thc.set_upper_limit(thc_upper_limit)
            self.thc.set_lower_limit(thc_lower_limit)
            # set GUI
            self.update_spinbox_value.emit("maxHysteresisValue_temperature_spinBox", thc_upper_limit)
            self.update_spinbox_value.emit("minHysteresisValue_temperature_spinBox", thc_lower_limit)

        # HUMIDITY SPINBOX MIN/MAX
        hhc_upper_limit = self.load_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_UPPER_LIMIT')
        hhc_lower_limit = self.load_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_LOWER_LIMIT')

        if (hhc_upper_limit is None) or (hhc_lower_limit is None):
            # do nothing, leave default values
            pass        
        elif (hhc_upper_limit < hhc_lower_limit):
            # check for errors in parameters
            pass
        else:
            # set SW
            self.hhc.set_upper_limit(hhc_upper_limit)
            self.hhc.set_lower_limit(hhc_lower_limit)
            # set GUI
            self.update_spinbox_value.emit("maxHysteresisValue_humidity_spinBox", hhc_upper_limit)
            self.update_spinbox_value.emit("minHysteresisValue_humidity_spinBox", hhc_lower_limit)

        # HUMIDITY LOW ALARM (scostamento % dal limite inferiore + minuti di persistenza)
        humidity_alarm_deviation_percent = self.load_parameter('HUMIDITY_ALARM_DEVIATION_PERCENT')
        if humidity_alarm_deviation_percent is not None:
            self.humidity_alarm_deviation_percent = humidity_alarm_deviation_percent
            self.update_spinbox_value.emit("humidityAlarmDeviationPercent_spinBox", humidity_alarm_deviation_percent)

        humidity_alarm_time_minutes = self.load_parameter('HUMIDITY_ALARM_TIME_MINUTES')
        if humidity_alarm_time_minutes is not None:
            self.humidity_alarm_time_minutes = humidity_alarm_time_minutes
            self.update_int_spinbox_value.emit("humidityAlarmTimeMinutes_spinBox", humidity_alarm_time_minutes)

        # WATER LEVEL CONTROL SPINBOX MIN/MAX
        whc_upper_limit = self.load_parameter('WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_UPPER_LIMIT')
        whc_lower_limit = self.load_parameter('WATER_LEVEL_CONTROL_HYSTERESIS_CONTROLLER_LOWER_LIMIT')

        if (whc_upper_limit is None) or (whc_lower_limit is None):
            # do nothing, leave default values
            pass        
        elif (whc_upper_limit < whc_lower_limit):
            # check for errors in parameters
            pass
        else:
            # set SW
            self.whc.set_upper_limit(whc_upper_limit)
            self.whc.set_lower_limit(whc_lower_limit)
            # set GUI
            self.update_spinbox_value.emit("maxHysteresisValue_waterLevelControl_spinBox", whc_upper_limit)
            self.update_spinbox_value.emit("minHysteresisValue_waterLevelControl_spinBox", whc_lower_limit)

        # TEMPERATURE TIMINGS
        thc_time_on = self.load_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_TIME_ON')
        thc_time_off = self.load_parameter('TEMPERATURE_HYSTERESIS_CONTROLLER_TIME_OFF')
        if (thc_time_on is None) or (thc_time_off is None):
            pass
        else:
            # la visualizzazione si aggiornerà da sola periodicamente
            self.thc.set_time_on(thc_time_on) 
            self.thc.set_time_off(thc_time_off)             

        # HUMIDITY TIMINGS
        hhc_time_on = self.load_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_TIME_ON')
        hhc_time_off = self.load_parameter('HUMIDITY_HYSTERESIS_CONTROLLER_TIME_OFF')
        if (hhc_time_on is None) or (hhc_time_off is None):
            pass
        else:
            # la visualizzazione si aggiornerà da sola periodicamente
            self.hhc.set_time_on(hhc_time_on) 
            self.hhc.set_time_off(hhc_time_off)     

        # EGG TURNS COUNTER
        turns_counter = self.load_parameter('TURNS_COUNTER')
        if turns_counter is not None:
            self.eggTurnerMotor.setTurnsCounter(turns_counter) # la visualizzazione si aggiornerà da sola periodicamente

        # ROTATION INTERVAL
        rotation_interval = self.load_parameter('ROTATION_INTERVAL')
        if rotation_interval is not None:
            self.eggTurnerMotor.setFunctionInterval(rotation_interval * 60) # Set the rotation interval
            self.update_spinbox_value.emit("rotation_interval_spinBox", rotation_interval) # aggiorno la visualizzazione
            
        # PID control
        temperature_PID_setPoint = self.load_parameter('TEMPERATURE_PID_SET_POINT')
        if temperature_PID_setPoint is not None:
            self.pid_temperature.set_reference_value(temperature_PID_setPoint)
            self.update_spinbox_value.emit("setPointTemperature_PID_spinBox", temperature_PID_setPoint) # aggiorno la visualizzazione
            
        # PID control
        temperature_PID_Kp_gain = self.load_parameter('TEMPERATURE_PID_KP_GAIN')
        if temperature_PID_Kp_gain is not None:
            self.pid_temperature.set_gain_Kp(temperature_PID_Kp_gain)
            self.update_spinbox_value.emit("Kp_spinBox", temperature_PID_Kp_gain) # aggiorno la visualizzazione
            
        # PID control
        temperature_PID_Ki_gain = self.load_parameter('TEMPERATURE_PID_KI_GAIN')
        if temperature_PID_Ki_gain is not None:
            self.pid_temperature.set_gain_Ki(temperature_PID_Ki_gain * (10 ** (-self.multiplier)))
            self.update_spinbox_value.emit("Ki_spinBox", temperature_PID_Ki_gain) # aggiorno la visualizzazione
            
        # PID control
        temperature_PID_Kd_gain = self.load_parameter('TEMPERATURE_PID_KD_GAIN')
        if temperature_PID_Kd_gain is not None:
            self.pid_temperature.set_gain_Kd(temperature_PID_Kd_gain)
            self.update_spinbox_value.emit("Kd_spinBox", temperature_PID_Kd_gain) # aggiorno la visualizzazione
            
        # data for incubation DAYS statistics
        incubation_start_date = self.load_parameter('INCUBATION_START_DATE')
        if incubation_start_date is not None:
            self.incubation_start_date = date.fromisoformat(incubation_start_date) 
            """
                print(f"self.incubation_start_date {self.incubation_start_date}  incubation_start_date {incubation_start_date}")
                self.incubation_start_date 2025-12-27  incubation_start_date 2025-12-27
            """
            self.update_date_edit.emit("startDate_dateTimeBox", date.fromisoformat(incubation_start_date))
            
        incubation_duration_days = self.load_parameter('INCUBATION_DURATION_DAYS') # type(incubation_duration_days) = int, viene caricato come intero
        if incubation_duration_days is not None:
            self.incubation_duration_days = incubation_duration_days
            self.update_int_spinbox_value.emit("days_duration_spinBox", incubation_duration_days)
            
        # Refresh rate della pagina web (solo display, nessun controllore da avvisare)
        web_refresh_interval_ms = self.load_parameter('WEB_REFRESH_INTERVAL_MS')
        if web_refresh_interval_ms is not None:
            self.update_spinbox_value.emit("webRefreshInterval_spinBox", web_refresh_interval_ms)

        # Velocità ventole ricircolo aria (0-100%): va rimandata subito ad Arduino,
        # altrimenti dopo un riavvio del programma le ventole restano ferme finché
        # l'utente non tocca di nuovo lo spinbox. Se il parametro non è ancora mai
        # stato salvato (prima esecuzione, parameters.json senza questa chiave), si
        # usa 100% come default e lo si invia comunque ad Arduino e alla dashboard,
        # invece di lasciare fan_speed_percent/gauge non inizializzati.
        fan_speed_percent = self.load_parameter('FAN_SPEED_PERCENT')
        if fan_speed_percent is None:
            fan_speed_percent = 100.0
        self.fan_speed_percent = fan_speed_percent
        self.queue_command("FAN01", round(fan_speed_percent / 100.0, 3))
        self.update_spinbox_value.emit("fanSpeed_spinBox", fan_speed_percent)

        pid_heating_mode_is_selected = self.load_parameter('PID_HEATING_MODE_IS_SELECTED')
        if pid_heating_mode_is_selected is not None:
            # persistenza nella modalità di riscaldamento scelta
            self.pid_temperature_is_activated = pid_heating_mode_is_selected
            self.update_radio_button_exclusive.emit('PIDActive_radioBtn', self.pid_temperature_is_activated)

        # Heater/Humidifier/Valve: forceON e forceOFF sono False di default in HysteresisController,
        # cioè il controllore parte già in AUTO. Sincronizzo il radio button della pagina web con
        # questo stato reale, altrimenti all'apertura nessun radio button risulta selezionato.
        self.update_radio_button_exclusive.emit('heaterAUTO_radioBtn', True)
        self.update_radio_button_exclusive.emit('humidifierAUTO_radioBtn', True)
        self.update_radio_button_exclusive.emit('evalveAUTO_radioBtn', True)
            
            
    def _load_all_parameters(self):
        # Se il caricamento fallisce mentre il file esiste, NON si deve
        # sovrascrivere il file con un dizionario vuoto/parziale.
        self.parameters_load_failed = False
        if os.path.exists(self.parameters_file_path):
            try:
                with open_with_retry(self.parameters_file_path, "r") as f:
                    self.parameters = json.load(f)
            except Exception as e:
                print(f"Errore nel caricamento dei parametri: {e}")
                self.parameters = {}
                self._load_from_backup()
                if not self.parameters:
                    self.parameters_load_failed = True
                    print("ATTENZIONE: parametri non caricati, il salvataggio su file è disabilitato "
                          "per non perdere parameters.json. Usare i valori di default e riavviare.")
        else:
            self.parameters = {}

    def _save_all_parameters(self):
        if getattr(self,"parameters_load_failed",False):
            return True
        return self._submit_storage(self._write_parameters_snapshot,dict(self.parameters))

    def _write_parameters_snapshot(self, snapshot):
        path=self.parameters_file_path
        tmp=path+".tmp"
        with open_with_retry(tmp,"w",encoding="utf-8") as file:
            json.dump(snapshot,file,indent=4,allow_nan=False)
            file.flush()
            os.fsync(file.fileno())
        # Keep last known-good parameters; do not copy corrupted input over backup.
        if os.path.exists(path):
            try:
                with open_with_retry(path,"r",encoding="utf-8") as file:
                    json.load(file)
                shutil.copy2(path,path+".bak.tmp")
                os.replace(path+".bak.tmp",path+".bak")
            except (OSError,ValueError):
                pass
        os.replace(tmp,path)

    def load_parameter(self, key):
        """Restituisce il valore del parametro, o None se non esiste."""
        return self.parameters.get(key, None)

    def save_parameter(self, key, value):
        """Salva o aggiorna un parametro e lo scrive su file."""
        if self.parameters.get(key)!=value:
            self.parameters[key]=value
            self._parameters_dirty_at=time.monotonic()
            self.main_software_thread_log_message("INFO",f"Parameter changed: {key}: {value}",True)

    def _load_from_backup(self):
        backup_path = self.parameters_file_path + ".bak"
        if os.path.exists(backup_path):
            try:
                with open_with_retry(backup_path, "r") as f:
                    self.parameters = json.load(f)
                print("Parametri caricati dal backup.")
            except Exception as e:
                print(f"Errore nel caricamento del backup: {e}")

    def backup_parameters_file(self):
        """Crea una copia di backup di parameters.json con data e ora nel nome, estensione .bak."""
        if not os.path.exists(self.parameters_file_path):
            print("Nessun file di parametri da salvare.")
            return

        # Estrai nome base e cartella
        dir_path = os.path.dirname(self.parameters_file_path)
        base_name = os.path.splitext(os.path.basename(self.parameters_file_path))[0]

        # Costruisci nome con timestamp
        ts = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        backup_filename = f"{base_name}_{ts}.json.bak"
        backup_path = os.path.join(dir_path, backup_filename)

        try:
            shutil.copy2(self.parameters_file_path, backup_path)
            print(f"Backup creato: {backup_filename}")
        except Exception as e:
            print(f"Errore durante il backup: {e}")

    # === PID Controller with Automatic Timing === #
    ''' CHAT GPT
    class PIDController:
        def __init__(self, kp=0.0, ki=0.0, kd=0.0,
                    reference=0.0,
                    output_min=float("-inf"),
                    output_max=float("inf")):
            
            # Current value - valore che viene dal feedback
            self.current_value = 0.0

            # Gains
            self.kp = kp
            self.ki = ki
            self.kd = kd

            # Setpoint
            self.reference = reference

            # Output limits
            self.output_min = output_min
            self.output_max = output_max

            # Internal state
            self.integral = 0.0
            self.prev_error = None
            self.output = 0.0

            # Time tracking
            self.last_time = None

            self.forceON = False
            self.forceOFF = False

        # --------------------------
        # Configuration methods
        # --------------------------
        def set_gains(self, kp, ki, kd):
            self.kp = kp
            self.ki = ki
            self.kd = kd
            
        def set_gain_Kp(self, value):
            self.kp = value
            
        def set_gain_Ki(self, value):
            self.ki = value
            
        def set_gain_Kd(self, value):
            self.kd = value

        def set_reference_value(self, ref_value):
            self.reference = ref_value

        def get_reference_value(self):
            return self.reference

        def set_output_limits(self, min_value, max_value):
            self.output_min = min_value
            self.output_max = max_value

        def set_control_mode(self, control_mode):
            if control_mode == "forceON":
                self.forceON = True
                self.forceOFF = False
            if control_mode == "forceOFF":
                self.forceON = False
                self.forceOFF = True
            if control_mode == "AUTO":
                self.forceON = False
                self.forceOFF = False

        # --------------------------
        # Update cycle
        # --------------------------
        def update(self, current_value_loc, dt_threshold):
            """
            Compute PID output with automatic dt measurement,
            clamping, and anti-windup.

            dt_threshold = SECONDS → PID updates only if at least 1s have passed since last update.
            """

            now = time.time()

            # ---- Calculate dt automatically ----
            if self.last_time is None:
                self.last_time = now
                dt = 0.0  # first call; no action possible
            else:
                dt = now - self.last_time

            # Only proceed if enough time has passed
            if dt < dt_threshold:
                # Not enough time elapsed; return previous output
                return False

            self.last_time = now

            if self.forceON: 
                self.output = self.output_max  
                return True            
            elif self.forceOFF:  
                self.output = self.output_min      
                return True         
            else: # AUTO  
                pass 

            self.current_value = current_value_loc
            error = self.reference - self.current_value

            # ----- Derivative term -----
            if self.prev_error is None or dt == 0:
                derivative = 0.0
            else:
                derivative = (error - self.prev_error) / dt

            # ----- Integral term (pre-windup) -----
            if dt > 0:
                self.integral += error * dt

            # Raw output before clamping
            raw_output = (
                self.kp * error +
                self.ki * self.integral +
                self.kd * derivative
            )

            # ----- Output clamping -----
            clamped_output = max(self.output_min, min(raw_output, self.output_max))

            # ----- Anti-windup -----
            if raw_output != clamped_output and dt > 0:
                # Undo integrator accumulation
                self.integral -= error * dt

            self.output = clamped_output
            self.prev_error = error

            return True

        def get_current_value(self):
            return self.current_value    
        
        def get_output(self):
            return self.output 

        def get_output_for_arduino(self):
            """
            Adding a dedicated method that converts the PID output to an Arduino-friendly 8-bit PWM value (0–255). 
            This is just a linear mapping from your existing output_min/output_max range to [0, 255].

            Convert the PID output to an integer 0–255 for Arduino PWM.
            Assumes self.output_min and self.output_max define the PID output range.
            """
            # Clip output to expected range just in case
            output_clamped = max(self.output_min, min(self.output, self.output_max))

            # Map output to 0–255
            pwm_value = int((output_clamped - self.output_min) / 
                            (self.output_max - self.output_min) * 255)

            # Clip again to ensure it stays within 0–255
            pwm_value = max(0, min(pwm_value, 255))

            return pwm_value    

    '''
    # COPILOT PID CONTROLLER #
    
    class PIDController:
        """PI/PID, normalized command 0..1. K_process and gains preserved."""
        def __init__(self,kp=0.0,ki=0.0,kd=0.0,reference=0.0,output_min=0.0,output_max=1.0):
            self.kp,self.ki,self.kd=kp,ki,kd
            self.reference=reference
            self.output_min,self.output_max=output_min,output_max
            self.integral=0.0
            self.output=0.0
            self.current_value=0.0
            self.prev_error=None
            self._prev_y=None
            self._y_filt=None
            self.last_time=None
            self.forceON=False
            self.forceOFF=False
            self.ff_enabled=False
            self.ff=0.0
            self.K_process=1.0
            self.ambient_value=0.0
            self.u_trim=0.0  # adaptive trim disabled until model re-identification
            self.meas_alpha=0.2
            self.int_deadband=0.08
            self.p_term=0.0
            self.d_term=0.0

        def set_gains(self,kp,ki,kd):
            self.kp,self.ki,self.kd=kp,ki,kd
        def set_gain_Kp(self,v): self.kp=v
        def set_gain_Ki(self,v):
            old_i=self.ki*self.integral
            self.ki=v
            self.integral=old_i/v if v>0 else 0.0
        def set_gain_Kd(self,v): self.kd=v
        def set_reference_value(self,v): self.reference=v
        def get_reference_value(self): return self.reference
        def set_output_limits(self,min_value,max_value):
            self.output_min,self.output_max=min_value,max_value
        def set_control_mode(self,mode):
            if mode=="forceON":
                self.forceON,self.forceOFF=True,False
            elif mode=="forceOFF":
                self.forceON,self.forceOFF=False,True
                self.output=self.output_min
            elif mode=="AUTO":
                was_manual=self.forceON or self.forceOFF
                self.forceON=self.forceOFF=False
                # Only on the manual->AUTO edge, never at every sensor frame.
                if was_manual and self.prev_error is not None and self.ki>0:
                    i=self.output-self._compute_feedforward()-self.u_trim-self.kp*self.prev_error
                    self.integral=max(-1.0,min(1.0,i))/self.ki
                self._prev_y=None if was_manual else self._prev_y

        def reset_after_fault(self):
            # A safety trip is NOT a manual/auto transition; clear stored energy.
            self.output=self.output_min
            self.integral=0.0
            self.prev_error=None
            self._prev_y=None
            self._y_filt=None
            self.last_time=None
            self.p_term=self.d_term=0.0

        def set_feedforward_params(self,K_process,ambient_value,enable=True):
            self.K_process=float(K_process)
            self.ambient_value=float(ambient_value)
            self.ff_enabled=bool(enable)
        def update_ambient(self,ambient_value):
            if math.isfinite(ambient_value):
                self.ambient_value=float(ambient_value)

        def _compute_feedforward(self):
            if not self.ff_enabled or self.K_process<=0:
                return 0.0
            return max(0.0,min(1.0,(self.reference-self.ambient_value)/self.K_process))

        def update(self,current_value_loc,dt_threshold):
            now=time.monotonic()
            if not math.isfinite(current_value_loc):
                self.reset_after_fault()
                return True
            if self.last_time is not None and now-self.last_time<dt_threshold:
                return False
            dt=dt_threshold if self.last_time is None else min(now-self.last_time,5.0)
            self.last_time=now
            y=float(current_value_loc)
            self._y_filt=y if self._y_filt is None else self.meas_alpha*y+(1-self.meas_alpha)*self._y_filt
            self.current_value=self._y_filt
            e=self.reference-self.current_value
            self.p_term=self.kp*e
            # Derivative on measurement; avoids derivative kick on SP changes.
            self.d_term=0.0 if self._prev_y is None or dt<=0 else -self.kd*(self.current_value-self._prev_y)/dt
            self._prev_y=self.current_value
            self.prev_error=e
            self.ff=self._compute_feedforward()
            base=self.ff+self.u_trim+self.p_term+self.d_term
            if self.forceON or self.forceOFF:
                self.output=self.output_max if self.forceON else self.output_min
                return True
            # Conditional integration, with smooth attenuation around zero error.
            # A single integral state is expressed in error*s (Ki multiplies it).
            if self.ki>0 and dt>0:
                factor=0.2+0.8*min(1.0,abs(e)/self.int_deadband)
                old_i=self.ki*self.integral
                raw=base+old_i
                if ((self.output_min<=raw<=self.output_max) or
                    (raw>self.output_max and e<0) or (raw<self.output_min and e>0)):
                    i_new=max(-1.0,min(1.0,old_i+self.ki*factor*e*dt))
                    # Prevent a new increment crossing a saturation boundary.
                    if raw<=self.output_max and base+i_new>self.output_max:
                        i_new=self.output_max-base
                    if raw>=self.output_min and base+i_new<self.output_min:
                        i_new=self.output_min-base
                    self.integral=max(-1.0,min(1.0,i_new))/self.ki
            self.output=max(self.output_min,min(self.output_max,base+self.ki*self.integral))
            return True

        def get_current_value(self): return self.current_value
        def get_output(self): return self.output
        def get_normalized_output(self): return round(max(self.output_min,min(self.output,self.output_max)),3)
        def get_output_for_arduino(self): return int(round(self.get_normalized_output()*255))

    class HysteresisController:
        def __init__(self, lower_limit, upper_limit):            
            self.lower_limit = lower_limit
            self.upper_limit = upper_limit
            self._min_value = float('inf')  # Track the minimum value observed
            self._max_value = float('-inf') # Track the maximum value observed
            self._mean_value = None         # Mean value of the monitored inputs
            self._output_control = False    # False = OFF, True = ON
            
            # Statistics tracking
            self.on_count = 0
            self.off_count = 0
            
            self.reset_timer_to_do = True
            self.measuring_time_interval_sec = 1 # ogni n secondi aggiorno i conteggi di tempo on/off dell'attuatore
            self.last_measuring_time = time.time() # si ricorda appena ho preso il campione precedente
            self.effective_time_difference = 0.0
            # questi sono i contatori di timer
            self.time_on = 0.0
            self.time_off = 0.0
            
            self._last_switch_time = time.time()
            
            self.forceON = False
            self.forceOFF = False

        def set_time_on(self, time_on):
            self.time_on = time_on

        def set_time_off(self, time_off):
            self.time_off = time_off

        # Method to set the lower limit
        def set_lower_limit(self, lower_limit):
            self.lower_limit = lower_limit
            if self.lower_limit == self.upper_limit:
                self._output_control = False  # Safety enforcement
        
        # Method to get the lower limit
        def get_lower_limit(self):
            return self.lower_limit
        
        # Method to set the upper limit
        def set_upper_limit(self, upper_limit):
            self.upper_limit = upper_limit
            if self.lower_limit == self.upper_limit:
                self._output_control = False  # Safety enforcement
                
        def set_control_mode(self, control_mode):
            if control_mode == "forceON":
                self.forceON = True
                self.forceOFF = False
            if control_mode == "forceOFF":
                self.forceON = False
                self.forceOFF = True
            if control_mode == "AUTO":
                self.forceON = False
                self.forceOFF = False
        
        # Method to get the upper limit
        def get_upper_limit(self):
            return self.upper_limit

        # Update method to process input values and apply hysteresis logic
        def update(self, values):
            # reset timers all'avvio
            if self.reset_timer_to_do:
                self.last_measuring_time = time.time()
                self.reset_timer_to_do = False
                
            '''
            # Safety check: If limits are equal, force OFF state
            if self.lower_limit == self.upper_limit:
                self._output_control = False
                return
            '''
        
            # Ensure values is a list for consistency
            if not isinstance(values, list):
                values = [values]
            
            
            new_output = self._output_control
            
            if not values:
                new_output = False # FOR SAFETY!! no values in input, means no good temperatures are passed, then OFF the actuator
            else:            
                # Calculate the mean of the values
                self._mean_value = sum(values) / len(values)
                            
                # Update the max and min values reached
                for value in values:
                    self._max_value = max(self._max_value, value)
                    self._min_value = min(self._min_value, value)                
                
                # Check if output state changes
                if self.lower_limit >= self.upper_limit:
                    new_output = False
                elif self.forceON: 
                    new_output = True               
                elif self.forceOFF:  
                    new_output = False              
                else: # AUTO                
                    if self._mean_value >= self.upper_limit:
                        new_output = False  # Turn OFF if mean is above upper limit
                    elif self._mean_value <= self.lower_limit:
                        new_output = True   # Turn ON if mean is below lower limit
                
            # update time tracking (continuous)
            elapsed_time = time.time() - self.last_measuring_time
            if elapsed_time >= self.measuring_time_interval_sec:
                if self._output_control:
                    self.time_on += elapsed_time
                else:
                    self.time_off += elapsed_time
                self.last_measuring_time = time.time()
                
            # If state changed, update count transitions
            if new_output != self._output_control:
                elapsed_time = time.time() - self.last_measuring_time
                if self._output_control:
                    self.time_on += elapsed_time
                    self.off_count += 1
                else:
                    self.time_off += elapsed_time
                    self.on_count += 1  
                self.last_measuring_time = time.time()                
                
            self._output_control = new_output
            
                
        
        # Method to get the output control (True or False)
        def get_output_control(self):
            return self._output_control
        
        # Method to get the maximum value reached
        def get_max_value(self):
            return self._max_value if math.isfinite(self._max_value) else None
        
        # Method to get the minimum value reached
        def get_min_value(self):
            return self._min_value if math.isfinite(self._min_value) else None

        # Method to get the mean value of the last monitored inputs
        def get_mean_value(self):
            return self._mean_value

        # Method to reset min/max values
        def reset_max_value(self):
            self._max_value = float('-inf')
        
        def reset_min_value(self):
            self._min_value = float('inf')

        def reset_all_values(self):
            self._min_value = float('inf')
            self._max_value = float('-inf')

        # Method to get the number of ON/OFF transitions
        def get_on_count(self):
            return self.on_count

        def get_off_count(self):
            return self.off_count

        # Method to get the total time spent ON/OFF
        def get_time_on(self):
            return round(self.time_on, 0)

        def get_time_off(self):
            return round(self.time_off, 0)

        # Method to reset statistics
        def reset_time_statistics(self):
            self.on_count = 0
            self.off_count = 0
            self.time_on = 0.0
            self.time_off = 0.0
            self._last_switch_time = time.time()
        
        def reset_absolute_temperatures_statistics(self):
            self._max_value = float('-inf')
            self._min_value = float('inf')
            
    class StepperMotor:
        def __init__(self, name="Stepper1"):
            self.name = name
            self.running = False
            
            """
                self.main_state:
                1 = INITIALIZATION
                10 MANUAL   _MODE
                30 AUTOMATIC_MODE
            
            """
            self.main_state = "INITIALIZATION"
            
            self.manual_state = "WAITING_FOR_COMMAND"
            
            '''
                Vogio gestire tutto con una variabile...anziché avere direzione e movimento, ne ho una sola
                Il tribolo è lo stop. Not moving, ma in che direzione? allora faccio due valori della variabile, che sono loro che si ricordano
                da dove mi stavo fermando
                stopped_from_CCW_rotation_direction
                stopped_from_CW_rotation_direction
                
                self.rotation_state 
                not_defined
                CCW_reached
                CW_reached
                CCW_rotation_direction
                CW_rotation_direction
                laying_horizontal_position
                
            '''
            self.rotation_state = "not_defined"
            
            # BUTTON: these are two internal buttons I'll use for manual movements CW and CCW            
            self.buttons = {
                "move_CW_motor_btn":  False, # = not pressed
                "move_CCW_motor_btn": False, # = not pressed
            }
            
            
            self.last_execution_time = time.time()
            self.auto_function_interval_sec = 3600  # Default to 1 hour
            self.last_ack_time = None
            self.alarm_triggered = False
            self.turnsCounter = 0
            
            self.stop_command = False
            
            self.new_command = None
            self.update_motor_data = False
            self.acknowledge_from_external = None            
            
            self.force_change_rotation_flag = False
            
            self.rotation_in_progress_timeout_sec = 120 # 2min timeout
            
            # TIMING
            self.last_motor_data_update_sec = time.time()
            self.motor_data_update_interval_sec = 15 # indica ogni quanti secondi viene fatto l'update dei dati relativi al motore

            # Variabili che uso per il salvataggio dei dati: mi servono per: 
            # 1) fare la foto allo stato stabile di rotazione che raggiungo
            # 2) fare la foto all'istante (datetime) in cui questa cosa succede

            self.last_time_stable_position_is_reached = None
            self.last_stable_position = None
            
        def pressButton(self, button_name: str):
            if button_name not in self.buttons:
                raise ValueError(f"Button '{button_name}' not valid. Use: {list(self.buttons.keys())}")

            self.buttons[button_name] = not self.buttons[button_name]
            state = self.buttons[button_name]
            print(f"{self.name}: {button_name} button -> {'PRESSED' if state else 'RELEASED'}")
            
            if state: # Premuto
                if button_name == "move_CW_motor_btn":
                    self.moveCWContinuous()
                elif button_name == "move_CCW_motor_btn":
                    self.moveCCWContinuous()
            else: #Rilasciato
                self.stop()
            

        def setTurnsCounter(self, value):
            self.turnsCounter = value

        def moveCWContinuous(self):
            self.main_state = "MANUAL_MODE"
            self.manual_state = "MOVING_CW_CONTINUOUSLY"
            print(f"{self.name}: Moving cw continuously.")

        def moveCCWContinuous(self):
            self.main_state = "MANUAL_MODE"
            self.manual_state = "MOVING_CCW_CONTINUOUSLY"
            print(f"{self.name}: Moving ccw continuously.")

        def stop(self):
            self.stop_command = True
            print(f"{self.name}: Stopping motor.")
        
        def setFunction1(self): # ?? non la usa nessuno
            self.main_state = "AUTOMATIC_MODE"
            self.last_ack_time = time.time()
            self.alarm_triggered = False
            print(f"{self.name}: Automatic function 1 enabled.")
        
        def stopFunction1(self): # ?? non la usa nessuno
            self.main_state = "STOPPED"
            print(f"{self.name}: Stopping automatic function 1.")
        
        def setFunctionInterval(self, interval):
            self.auto_function_interval_sec = interval
            print(f"{self.name}: Automatic function interval set to {interval} seconds.")
        
        def acknowledgeFromExternal(self, ack):
            self.last_ack_time = time.time()
            self.acknowledge_from_external = ack  
            # Feedback handled by the control task.          
            
        def resetNewCommand(self):
            self.new_command = None
            
        def resetUpdateMotorData(self):
            self.update_motor_data = None
        
        def getRotationDirection(self):
            return self.rotation_direction
        
        def getTimeSinceLastRotation(self):
            time_result = round(time.time() - self.last_execution_time, 0) # in seconds
            return time_result
        
        def getTimeUntilNextRotation(self):
            time_result = round(max(0, self.auto_function_interval_sec - (time.time() - self.last_execution_time)), 0) # in seconds
            #print(f"Time until next rotation:{time_result} seconds")  
            return time_result
        
        def getTurnsCounter(self):
            return self.turnsCounter
        
        def getUpdateMotorData(self):
            return self.update_motor_data
        
        def getNewCommand(self):
            return self.new_command
        
        def forceEggsRotation(self):
            self.force_change_rotation_flag = True
            self.main_state = "AUTOMATIC_MODE" # go back in automatic, if you were in manual
        
        def update(self):
            current_time = time.time()
            previous_rotation_state = self.rotation_state
            
            if self.main_state == "INITIALIZATION":
                if self.acknowledge_from_external is not None:                    
                    if self.acknowledge_from_external == "IND_CCW": 
                        self.rotation_state = "CCW_reached"
                        print("Homing done. Reached the Counter Clock Wise limit switch")
                        self.acknowledge_from_external = None # reset
                        
                    if self.acknowledge_from_external == "IND_CW":
                        self.rotation_state = "CW_reached"
                        print("Homing done. Reached the Clock Wise limit switch")                        
                        self.acknowledge_from_external = None # reset
                        
                    self.last_execution_time = current_time # salvo il tempo, perché così la prossima FULL TURN avviene contando il tempo da quando ho finito l'homing
                    self.main_state = "AUTOMATIC_MODE"
                else:
                    pass
                
            elif self.main_state == "MANUAL_MODE":                    
                    if self.manual_state == "WAITING_FOR_COMMAND": #waiting for command
                        pass
                        
                    if self.manual_state == "MOVING_CW_CONTINUOUSLY": # CW continuous moving
                        self.rotation_state = "CW_rotation_direction"
                        self.new_command = "manual_" + self.rotation_state
                        self.manual_state = "ROTATION_IN_PROGRESS" 
                        
                    if self.manual_state == "MOVING_CCW_CONTINUOUSLY": # CCW continuous moving
                        self.rotation_state = "CCW_rotation_direction"
                        self.new_command = "manual_" + self.rotation_state
                        self.manual_state = "ROTATION_IN_PROGRESS" 
                        
                    if self.manual_state == "ROTATION_IN_PROGRESS": # rotation in progress
                        # IF ack from limit switch --> comunica che è arrivato ack, ma di fatto si ferma da solo per Arduino
                        if self.acknowledge_from_external is not None:         
                            if self.acknowledge_from_external == "IND_CCW" and self.rotation_state == "CCW_rotation_direction":
                                self.rotation_state = "CCW_reached"
                                print("Reached the IND_CCW limit switch")
                                self.acknowledge_from_external = None # reset
                                self.manual_state = "WAITING_FOR_COMMAND"
                                self.buttons["move_CCW_motor_btn"] = False # Devo azzerare lo stato, altrimenti si imbanana (rimane 'premuto' nonostante sia arrivato da solo al finecorsa)
                                
                            if self.acknowledge_from_external == "IND_CW" and self.rotation_state == "CW_rotation_direction":
                                self.rotation_state = "CW_reached"
                                print("Reached the IND_CW limit switch")
                                self.acknowledge_from_external = None # reset
                                self.manual_state = "WAITING_FOR_COMMAND"
                                self.buttons["move_CW_motor_btn"] = False
                        
                    if self.manual_state == "STOPPED":
                        self.new_command = "stop"
                        
                        if self.rotation_state == "CCW_rotation_direction":
                            self.rotation_state = "stopped_from_CCW_rotation_direction"
                            
                        if self.rotation_state == "CW_rotation_direction":
                            self.rotation_state = "stopped_from_CW_rotation_direction"
                            
                        self.manual_state = "WAITING_FOR_COMMAND"
                        
                    # IF stop command, then stop
                    if self.stop_command:
                        self.manual_state = "STOPPED"
                        self.stop_command = False
                        
            if ((time.time() - self.last_motor_data_update_sec) >= self.motor_data_update_interval_sec # update periodico
                or
                (self.new_command is not None and "manual_" in self.new_command) # forzatura dell'update se non è scaduto il tempo ma se è scattato un comando di RUN manuale
                or
                (self.new_command is not None and "stop" in self.new_command) # forzatura dell'update se non è scaduto il tempo ma se è scattato un comando di stop
                or
                (previous_rotation_state == "CCW_rotation_direction" and self.rotation_state == "CCW_reached") # forzatura update della visu se non è scaduto il tempo ma ho raggiunto il finecorsa
                or
                (previous_rotation_state == "CW_rotation_direction" and self.rotation_state == "CW_reached")
                ):
                self.update_motor_data = True
                self.last_motor_data_update_sec = time.time()
            
            if self.main_state == "AUTOMATIC_MODE":
                if (not self.alarm_triggered and self.rotation_state in ("CCW_reached","CW_reached","stopped_from_CCW_rotation_direction","stopped_from_CW_rotation_direction") and
                    (current_time - self.last_execution_time >= self.auto_function_interval_sec or self.force_change_rotation_flag)):
                    
                    if self.rotation_state == "CCW_reached" or self.rotation_state == "CCW_rotation_direction" or self.rotation_state == "stopped_from_CCW_rotation_direction":
                        self.rotation_state = "CW_rotation_direction"
                        
                    elif self.rotation_state == "CW_reached" or self.rotation_state == "CW_rotation_direction" or self.rotation_state == "stopped_from_CW_rotation_direction":
                        self.rotation_state = "CCW_rotation_direction"
                        
                    print(f"{self.name}: Changing rotation direction to {self.rotation_state}.")                    
                    self.last_execution_time = current_time
                    self.new_command = "automatic_" + self.rotation_state
                    print(f"{'Activating' if (self.rotation_state == 'CW_rotation_direction' or self.rotation_state == 'CCW_rotation_direction') else 'Deactivating'} diagnostics")                    
                    
                if self.force_change_rotation_flag:
                    self.force_change_rotation_flag = False # resetting
                    
                    
                if (self.rotation_state == "CCW_rotation_direction" or self.rotation_state == "CW_rotation_direction"):
                    # diagnostic: attesa del feedback
                    if (time.time() - self.last_execution_time) >= self.rotation_in_progress_timeout_sec:
                        # manda comando di STOP
                        self.new_command = "stop"
                        self.alarm_triggered = True
                        self.main_state = "STOPPED"
                        
                    if self.acknowledge_from_external is not None:         
                        if self.acknowledge_from_external == "IND_CCW" and self.rotation_state == "CCW_rotation_direction":
                            self.rotation_state = "CCW_reached"
                            self.turnsCounter += 1
                            self.last_stable_position = self.rotation_state
                            self.last_time_stable_position_is_reached = datetime.now()
                            print(f"{'Activating' if (self.rotation_state == 'CW_rotation_direction' or self.rotation_state == 'CCW_rotation_direction') else 'Deactivating'} diagnostics")
                            print("Reached the IND_CCW limit switch")
                            self.acknowledge_from_external = None # reset
                            
                        if self.acknowledge_from_external == "IND_CW" and self.rotation_state == "CW_rotation_direction":
                            self.rotation_state = "CW_reached"
                            self.turnsCounter += 1
                            self.last_stable_position = self.rotation_state
                            self.last_time_stable_position_is_reached = datetime.now()
                            print(f"{'Activating' if (self.rotation_state == 'CW_rotation_direction' or self.rotation_state == 'CCW_rotation_direction') else 'Deactivating'} diagnostics")
                            print("Reached the IND_CW limit switch")
                            self.acknowledge_from_external = None # reset
                            
                else:
                    pass
					
		# ogni tot diciamo che è passato il tempo per fare un update dei dati del motore: il programma, da fuori, riceve il segnale e prende i dati
                #print(time.time() - self.last_motor_data_update_sec)
            if ((time.time() - self.last_motor_data_update_sec) >= self.motor_data_update_interval_sec # update periodico
                or 
                self.force_change_rotation_flag # forzatura dell'update quando forzo un giro a mano
                or
                (self.new_command is not None and "automatic_" in self.new_command) # forzatura dell'update se non è scaduto il tempo ma se è scattato il comando di turn
                or
                (previous_rotation_state == "CCW_rotation_direction" and self.rotation_state == "CCW_reached") # forzatura update della visu se non è scaduto il tempo ma ho raggiunto il finecorsa
                or
                (previous_rotation_state == "CW_rotation_direction" and self.rotation_state == "CW_reached")
                ):
                self.update_motor_data = True
                self.last_motor_data_update_sec = time.time()
                
            #print(f"{self.main_state} {self.manual_state} {self.rotation_state} {self.new_command}")
                            
                        
                    
                
                
            '''
            if self.last_ack_time and (current_time - self.last_ack_time > 180):  # 3 minutes timeout
                if not self.alarm_triggered:
                    self.stop()
                    print(f"{self.name}: ERROR! No acknowledgment received for 2 minutes. Stopping motor and raising alarm!")
                    self.alarm_triggered = True
            '''
            
            if self.acknowledge_from_external is not None:   
                '''
                    I feedback degli induttori sono msi asincroni dal process serial data dentro qusta variabile. Se arriva per qualche motivo mentre
                    sono in uno stato dove non me lo aspetto, allora non viene resettato, rimane in variabile e dopo apena entro in modalità automatica
                    la variabile l'ha ancora in pancia e quindi dà una falsa lettura. Allora, alla fine del ciclo, se non l'ho usato, lo resetto.
                '''                  
                self.acknowledge_from_external = None # reset 

class WebBridge:
    """
    Replaces MainWindow. Bridges MainSoftwareThread (Signal-based) with the
    web front-end (Flask-SocketIO). Signals are delivered synchronously, in
    whichever thread calls .emit() — there's no Qt event loop involved.
    """

    # Signals sent TO MainSoftwareThread (same interface as MainWindow)
    button_clicked               = Signal(str)
    float_spinBox_value_changed  = Signal(str, float)
    initialization_step          = Signal(str, float)
    initialization_done          = Signal(str, bool)
    radio_button_toggled         = Signal(str, bool)
    date_changed                 = Signal(str, object)

    def __init__(self, main_software_thread):
        self.current_state = {}   # cache – sent to new browsers on connect
        self._chart_buf       = deque(maxlen=1440)   # 4 h × 1 sample/10 s
        self._chart_last_ts   = 0.0
        self._chart_interval  = 10.0                 # seconds between chart samples

        # MainSoftwareThread → WebBridge
        main_software_thread.update_view.connect(self.on_update_view)
        main_software_thread.update_statistics.connect(self.on_update_statistics)
        main_software_thread.update_days_statistics.connect(self.on_update_days_statistics)
        main_software_thread.update_motor.connect(self.on_update_motor)
        main_software_thread.update_spinbox_value.connect(self.on_update_spinbox)
        main_software_thread.update_int_spinbox_value.connect(self.on_update_int_spinbox)
        main_software_thread.update_date_edit.connect(self.on_update_date_edit)
        main_software_thread.update_radio_button_exclusive.connect(self.on_update_radio_button)
        main_software_thread.update_machine_message.connect(self.on_update_machine_message)

        # WebBridge → MainSoftwareThread
        self.button_clicked.connect(lambda *args: main_software_thread.post_event(main_software_thread.handle_button_click, *args))
        self.float_spinBox_value_changed.connect(lambda *args: main_software_thread.post_event(main_software_thread.handle_float_spinBox_value, *args))
        self.initialization_step.connect(main_software_thread.handle_intialization_step)
        self.initialization_done.connect(main_software_thread.handle_initialization_done)
        self.radio_button_toggled.connect(lambda *args: main_software_thread.post_event(main_software_thread.handle_radio_button_toggle, *args))
        self.date_changed.connect(lambda *args: main_software_thread.post_event(main_software_thread.on_date_received, *args))

        # Send default values (mirrors what MainWindow.__init__ emitted from .ui defaults)
        self._send_init_defaults()
        self._load_chart_history_from_csv()

    def _send_init_defaults(self):
        defaults = [
            ("maxHysteresisValue_temperature_spinBox",      37.8),
            ("minHysteresisValue_temperature_spinBox",      37.5),
            ("maxHysteresisValue_humidity_spinBox",         45.0),
            ("minHysteresisValue_humidity_spinBox",         25.0),
            ("humidityAlarmDeviationPercent_spinBox",       20.0),
            ("humidityAlarmTimeMinutes_spinBox",            20.0),
            ("maxHysteresisValue_waterLevelControl_spinBox", 4.0),
            ("minHysteresisValue_waterLevelControl_spinBox", 1.0),
            ("setPointTemperature_PID_spinBox",             37.8),
            ("Kp_spinBox",  0.0),
            ("Ki_spinBox",  0.0),
            ("Kd_spinBox",  0.0),
            ("days_duration_spinBox", 0.0),
            ("webRefreshInterval_spinBox", 1000.0),
        ]
        sb = {}
        for name, val in defaults:
            self.initialization_step.emit(name, val)
            sb[name] = val
        self.current_state['spinboxes'] = sb
        self.initialization_done.emit("GUI_initialization_procedure", True)

    @staticmethod
    def _fmt(secs):
        s = int(secs)
        if s < 60:
            return f"{s} sec"
        if s < 3600:
            m, r = divmod(s, 60)
            return f"{m} min {r} sec" if r else f"{m} min"
        h, rem = divmod(s, 3600)
        m = rem // 60
        return f"{h} h {m} min" if m else f"{h} h"

    @staticmethod
    def _safe_temp(v):
        """Return v if it's a plausible temperature, else None (Plotly gap)."""
        try:
            f = float(v)
        except (TypeError, ValueError):
            return None
        if f in (-127.0, 85.0) or not (5.0 <= f <= 80.0):
            return None
        return round(f, 2)

    def _load_chart_history_from_csv(self):
        """Pre-populate _chart_buf from the last 4 h of saved CSV files."""
        script_dir = os.path.dirname(os.path.abspath(__file__))
        temp_dir   = os.path.join(script_dir, 'Machine_Statistics', 'Temperatures')
        ext_dir    = os.path.join(script_dir, 'Machine_Statistics', 'External_Temperature')

        cutoff = datetime.now() - timedelta(hours=4)
        # build list of dates that might contain rows in the window (spans midnight)
        dates = []
        d = cutoff.date()
        while d <= datetime.now().date():
            dates.append(d.strftime('%Y-%m-%d'))
            d += timedelta(days=1)

        rows = {}   # ts_str → point dict

        for date_str in dates:
            fp = os.path.join(temp_dir, f"{date_str}.csv")
            if not os.path.exists(fp):
                continue
            try:
                with open_with_retry(fp, 'r', newline='') as f:
                    for row in csv.DictReader(f):
                        ts_str = row.get('Timestamp', '')
                        try:
                            ts = datetime.strptime(ts_str, '%Y-%m-%d %H:%M:%S')
                        except ValueError:
                            continue
                        if ts < cutoff:
                            continue
                        rows[ts_str] = {
                            'ts': ts.strftime('%Y-%m-%dT%H:%M:%S'),
                            'T1': self._safe_temp(row.get('TMP01')),
                            'T2': self._safe_temp(row.get('TMP02')),
                            'T3': self._safe_temp(row.get('TMP03')),
                            'T4': self._safe_temp(row.get('TMP04')),
                            'Te': None,
                            # assente nei CSV scritti prima dell'aggiunta della colonna
                            'SP': self._safe_temp(row.get('SETPOINT')),
                        }
            except Exception:
                pass

        for date_str in dates:
            fp = os.path.join(ext_dir, f"{date_str}.csv")
            if not os.path.exists(fp):
                continue
            try:
                with open_with_retry(fp, 'r', newline='') as f:
                    for row in csv.DictReader(f):
                        ts_str = row.get('Timestamp', '')
                        try:
                            ts = datetime.strptime(ts_str, '%Y-%m-%d %H:%M:%S')
                        except ValueError:
                            continue
                        if ts < cutoff:
                            continue
                        if ts_str in rows:
                            rows[ts_str]['Te'] = self._safe_temp(row.get('EXTT'))
                        else:
                            rows[ts_str] = {
                                'ts': ts.strftime('%Y-%m-%dT%H:%M:%S'),
                                'T1': None, 'T2': None, 'T3': None, 'T4': None,
                                'Te': self._safe_temp(row.get('EXTT')),
                                'SP': None,
                            }
            except Exception:
                pass

        for ts_str in sorted(rows):
            self._chart_buf.append(rows[ts_str])

    # ---- Slots: data FROM MainSoftwareThread → push to browsers ----

    def on_update_view(self, all_data):
        if len(all_data) < 16:
            return
        d = {
            'temp1': all_data[0],  'temp2': all_data[1],
            'temp3': all_data[2],  'temp4': all_data[3],
            'humidity1': all_data[4], 'tempFromHumidity': all_data[5],
            'heatCtrlVal': all_data[6], 'humCtrlVal': all_data[7],
            'heaterStatus': all_data[8], 'humidifierStatus': all_data[9],
            'externalTemp': all_data[10], 'waterWeight': all_data[11],
            'waterCtrlVal': all_data[12], 'evalveStatus': all_data[13],
            'pidCurrentValue': all_data[14], 'pidDutyCycle': all_data[15],
        }
        # Riferimenti di controllo (aggiunti in coda ad all_values: restano
        # opzionali così una view più vecchia non si rompe).
        if len(all_data) >= 19:
            d['setpoint'] = all_data[16]
            d['spMin']    = all_data[17]
            d['spMax']    = all_data[18]
        if len(all_data)>=20 and isinstance(all_data[19],dict):
            d.update(all_data[19])
        self.current_state['view'] = d
        socketio.emit('update_view', d)

        # ---- chart sampling (every _chart_interval seconds) ----
        now = time.time()
        if now - self._chart_last_ts >= self._chart_interval:
            self._chart_last_ts = now
            point = {
                'ts': datetime.now().strftime('%Y-%m-%dT%H:%M:%S'),
                'T1': self._safe_temp(all_data[0]),
                'T2': self._safe_temp(all_data[1]),
                'T3': self._safe_temp(all_data[2]),
                'T4': self._safe_temp(all_data[3]),
                'Te': self._safe_temp(all_data[10]),
                'SP': d.get('setpoint'),
            }
            self._chart_buf.append(point)
            socketio.emit('update_chart', point)

    def on_update_statistics(self, all_data):
        if len(all_data) < 14:
            return
        d = {
            'minTemp':  all_data[0], 'meanTemp': all_data[1], 'maxTemp': all_data[2],
            'onCountT': all_data[3], 'offCountT': all_data[4],
            'timeOnT':  self._fmt(all_data[5]), 'timeOffT': self._fmt(all_data[6]),
            'minHum':   all_data[7], 'meanHum':  all_data[8], 'maxHum':  all_data[9],
            'onCountH': all_data[10], 'offCountH': all_data[11],
            'timeOnH':  self._fmt(all_data[12]), 'timeOffH': self._fmt(all_data[13]),
        }
        self.current_state['statistics'] = d
        socketio.emit('update_statistics', d)

    def on_update_days_statistics(self, all_data):
        if len(all_data) < 2:
            return
        d = {'daysPassed': all_data[0], 'daysLeft': all_data[1]}
        self.current_state['days_statistics'] = d
        socketio.emit('update_days_statistics', d)

    def on_update_motor(self, all_data):
        if len(all_data) < 6:
            return
        d = {
            'timePassed':    self._fmt(all_data[0]),
            'timeToNextTurn': self._fmt(all_data[1]),
            'turnsCounter':  all_data[2],
            'mainState':     all_data[3],
            'manualState':   all_data[4],
            'rotationState': all_data[5],
        }
        self.current_state['motor'] = d
        socketio.emit('update_motor', d)

    def _set_spinbox(self, name, value):
        if 'spinboxes' not in self.current_state:
            self.current_state['spinboxes'] = {}
        self.current_state['spinboxes'][name] = value

    def on_update_spinbox(self, name, value):
        self._set_spinbox(name, value)
        socketio.emit('update_spinbox', {'name': name, 'value': value})

    def on_update_int_spinbox(self, name, value):
        self._set_spinbox(name, value)
        socketio.emit('update_spinbox', {'name': name, 'value': value})

    def on_update_date_edit(self, name, date_val):
        if 'dates' not in self.current_state:
            self.current_state['dates'] = {}
        self.current_state['dates'][name] = date_val.isoformat()
        socketio.emit('update_date', {'name': name, 'date': date_val.isoformat()})

    def on_update_radio_button(self, name, value):
        if 'radio_buttons' not in self.current_state:
            self.current_state['radio_buttons'] = {}
        groups = (
            ("heaterOFF_radioBtn","heaterAUTO_radioBtn","heaterON_radioBtn"),
            ("humidifierOFF_radioBtn","humidifierAUTO_radioBtn","humidifierON_radioBtn"),
            ("evalveOFF_radioBtn","evalveAUTO_radioBtn","evalveON_radioBtn"),
            ("PIDActive_radioBtn","hysteresisActive_radioBtn"))
        if value:
            for group in groups:
                if name in group:
                    for other in group:
                        self.current_state['radio_buttons'][other] = other==name
        self.current_state['radio_buttons'][name] = value
        socketio.emit('update_radio', {'name': name, 'checked': value})

    def on_update_machine_message(self, message):
        if 'messages' not in self.current_state:
            self.current_state['messages'] = []
        self.current_state['messages'].append(message)
        # Limita lo storico condiviso con i nuovi browser che si collegano: la
        # "X" e il "Reset all" lato HTML agiscono solo sulla visualizzazione
        # del browser corrente, non su questo storico.
        self.current_state['messages'] = self.current_state['messages'][-MAX_MACHINE_MESSAGES_IN_STATE:]
        socketio.emit('machine_message', message)


class StallMonitor(threading.Thread):
    """
    Diagnostica dei blocchi del programma (Linux/Raspberry). Si sveglia ogni 0.25 s:
    - se si sveglia IN RITARDO (> LATE_S) è fermo tutto il processo o l'intera macchina:
      scrive una riga con CPU (user/sys/iowait/steal), swap, memoria, pressione PSI,
      temperatura, throttling/sotto-tensione (vcgencmd) e i processi più attivi nel
      periodo del blocco. Distingue CPU saturata, I/O della SD, swap, alimentazione.
    - se è puntuale ma il thread seriale non gira da > SERIAL_STALE_S, stampa lo stack
      del thread seriale: dice in quale riga è bloccato.
    Il resoconto va nel terminale, nel log dell'applicazione e in stall_diagnostics.log.
    """
    TICK_S = 0.25
    LATE_S = 1.0
    SERIAL_STALE_S = 2.5

    def __init__(self, main_thread):
        super().__init__(daemon=True, name="StallMonitor")
        self.main_thread = main_thread
        self._log_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stall_diagnostics.log")
        self._last_dump_t = 0.0
        self._hz = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100

    @staticmethod
    def _read(path):
        try:
            with open(path, "r") as f:
                return f.read()
        except OSError:
            return ""

    def _proc_ticks(self):
        out = {}
        for d in os.listdir("/proc"):
            if not d.isdigit():
                continue
            try:
                with open(f"/proc/{d}/stat", "rb") as f:
                    raw = f.read().decode("utf-8", "replace")
                rp = raw.rindex(")")
                comm = raw[raw.index("(") + 1:rp]
                fields = raw[rp + 2:].split()
                out[int(d)] = (comm, int(fields[11]) + int(fields[12]))   # utime + stime
            except (OSError, ValueError, IndexError):
                pass
        return out

    def _snapshot(self):
        snap = {"t": time.monotonic()}
        first = self._read("/proc/stat").split("\n", 1)[0].split()[1:9]
        snap["cpu"] = [int(x) for x in first] if len(first) == 8 else [0] * 8
        vm = {}
        for line in self._read("/proc/vmstat").splitlines():
            k, _, v = line.partition(" ")
            if k in ("pswpin", "pswpout", "pgmajfault"):
                vm[k] = int(v)
        snap["vm"] = vm
        snap["procs"] = self._proc_ticks()
        return snap

    def _psi(self, name):
        for line in self._read(f"/proc/pressure/{name}").splitlines():
            if line.startswith("some"):
                for part in line.split():
                    if part.startswith("avg10="):
                        return part[6:]
        return "n/d"

    def _throttled(self):
        import shutil, subprocess
        exe = shutil.which("vcgencmd")
        if not exe:
            return "n/d"
        try:
            out = subprocess.run([exe, "get_throttled"], capture_output=True, text=True, timeout=2).stdout.strip()
            val = int(out.split("=")[1], 16)
        except Exception:
            return "n/d"
        names = {0: "SOTTO-TENSIONE ora", 1: "freq. limitata ora", 2: "THROTTLING ora", 3: "limite temp. ora",
                 16: "sotto-tensione da boot", 17: "freq. limitata da boot", 18: "throttling da boot", 19: "limite temp. da boot"}
        flags = [n for b, n in names.items() if val & (1 << b)]
        return f"{out.split('=')[1]} [{', '.join(flags) if flags else 'ok'}]"

    def _log(self, level, text):
        line = f"[{level}] {text} @ {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}"
        print(line, flush=True)
        try:
            with open(self._log_path, "a", encoding="utf-8") as f:
                f.write(line + "\n")
        except OSError:
            pass
        try:
            self.main_thread.main_software_thread_log_message(level, text, True)   # già stampato sopra
        except Exception:
            pass

    def _report(self, late_s, pre, now):
        dt = max(now["t"] - pre["t"], 0.001)
        d = [b - a for a, b in zip(pre["cpu"], now["cpu"])]
        tot = sum(d) or 1
        pc = lambda *idx: 100.0 * sum(d[i] for i in idx) / tot
        cpu_txt = (f"CPU user {pc(0, 1):.0f}% sys {pc(2, 5, 6):.0f}% IOWAIT {pc(4):.0f}% "
                   f"steal {pc(7):.0f}% idle {pc(3):.0f}%")
        swap_in = now["vm"].get("pswpin", 0) - pre["vm"].get("pswpin", 0)
        swap_out = now["vm"].get("pswpout", 0) - pre["vm"].get("pswpout", 0)
        majf = now["vm"].get("pgmajfault", 0) - pre["vm"].get("pgmajfault", 0)
        mem = {}
        for line in self._read("/proc/meminfo").splitlines():
            k, _, v = line.partition(":")
            if k in ("MemAvailable", "MemTotal", "SwapTotal", "SwapFree"):
                mem[k] = int(v.split()[0]) // 1024
        swap_used = mem.get("SwapTotal", 0) - mem.get("SwapFree", 0)
        agg = {}
        for pid, (comm, ticks) in now["procs"].items():
            before = pre["procs"].get(pid)
            if before and before[1] <= ticks:
                agg[comm] = agg.get(comm, 0) + (ticks - before[1])
        top = sorted(agg.items(), key=lambda kv: -kv[1])[:4]
        top_txt = ", ".join(f"{c} {100.0 * t / self._hz / dt:.0f}%" for c, t in top if t > 0) or "n/d"
        temp = self._read("/sys/class/thermal/thermal_zone0/temp").strip()
        temp_txt = f"{int(temp) / 1000:.0f}°C" if temp.isdigit() else "n/d"
        load = self._read("/proc/loadavg").split()[:3]
        self._log("WARNING",
                  f"BLOCCO DI SISTEMA: il programma è rimasto fermo ~{late_s * 1000:.0f} ms | {cpu_txt} | "
                  f"swap in/out {swap_in}/{swap_out} pag, page-fault maggiori {majf}, swap usata {swap_used} MB, "
                  f"RAM disponibile {mem.get('MemAvailable', 0)}/{mem.get('MemTotal', 0)} MB | "
                  f"load {'/'.join(load)} | pressione PSI cpu {self._psi('cpu')} io {self._psi('io')} mem {self._psi('memory')} | "
                  f"temp {temp_txt} | alimentazione/throttling {self._throttled()} | processi più attivi: {top_txt}")

    def _check_serial_thread(self, now_t):
        import traceback
        st = getattr(self.main_thread, "serial_thread", None)
        if st is None or not getattr(st, "running", False) or getattr(st, "serial_port", None) is None:
            return
        last = getattr(st, "_last_loop_t", None)
        if last is None:
            return
        age = now_t - last
        if age > self.SERIAL_STALE_S and (now_t - self._last_dump_t) > 20:
            self._last_dump_t = now_t
            frame = sys._current_frames().get(st.ident)
            stack = "".join(traceback.format_stack(frame)[-5:]) if frame else "n/d"
            self._log("WARNING", f"THREAD SERIALE FERMO da {age * 1000:.0f} ms mentre il resto del programma gira. "
                                 f"Sta aspettando qui:\n{stack}")

    def run(self):
        pre = self._snapshot()
        next_snap = time.monotonic() + 1.0
        while True:
            t0 = time.monotonic()
            time.sleep(self.TICK_S)
            now_t = time.monotonic()
            late = now_t - t0 - self.TICK_S
            if late > self.LATE_S:
                self._report(late, pre, self._snapshot())
                pre = self._snapshot()
                next_snap = time.monotonic() + 1.0
                continue
            self._check_serial_thread(now_t)
            if now_t >= next_snap:
                pre = self._snapshot()
                next_snap = now_t + 1.0


if __name__ == "__main__":
    main_software_thread = MainSoftwareThread()

    # WebBridge replaces MainWindow: connects threads to the web front-end
    web_bridge = WebBridge(main_software_thread)

    # Flask-SocketIO runs in a daemon thread
    flask_thread = threading.Thread(
        target=lambda: socketio.run(
            flask_app, host='0.0.0.0', port=5000,
            debug=False, use_reloader=False
        ),
        daemon=True,
    )
    flask_thread.start()

    def _open_browser():
        import time, subprocess, shutil, webbrowser
        time.sleep(5)  # wait for Flask to bind port 5000
        # Sul Raspberry la pagina viene disegnata dalla macchina che fa anche il
        # controllo, e su un Pi 3 Chromium rasterizza in software: si parte in
        # modalità leggera (niente animazioni continue, grafici semplificati,
        # Plotly caricato solo se si apre una pagina con grafici). Da un PC in
        # rete si usa http://<ip-del-pi>:5000 e si ha la versione completa.
        # La scelta resta memorizzata nel browser: per tornare indietro basta
        # aprire una volta l'indirizzo con ?lite=0
        lite = BROWSER_LITE_MODE if BROWSER_LITE_MODE is not None else sys.platform.startswith('linux')
        url = 'http://localhost:5000/?lite=1' if lite else 'http://localhost:5000'

        # Try Chrome/Chromium with explicit paths (Linux + Windows)
        chrome_candidates = [
            shutil.which('chromium-browser'),
            shutil.which('chromium'),
            shutil.which('google-chrome'),
            r'C:\Program Files\Google\Chrome\Application\chrome.exe',
            r'C:\Program Files (x86)\Google\Chrome\Application\chrome.exe',
        ]
        browser = next((p for p in chrome_candidates if p and shutil.os.path.exists(p)), None)

        if browser:
            args = [
                browser,
                '--new-window',
                '--noerrdialogs',
                '--disable-session-crashed-bubble',
                # Evita il popup "Choose password for new keyring": senza questi flag
                # Chromium tenta di usare gnome-keyring/kwallet e resta bloccato in attesa
                '--password-store=basic',
                '--use-mock-keychain',
            ]
            popen_kwargs = {}
            if _is_raspberry_pi():
                # Sul Raspberry Chromium non riesce a creare il contesto GL (errori
                # "eglCreateContext ... ES 3.0" nel terminale) e ricade da solo sul
                # rendering software: lo si dice subito, e si zittiscono i messaggi
                # del processo GPU che altrimenti finiscono nel terminale del programma.
                # Per rivederli (debug): commentare la riga stderr.
                args.append('--disable-gpu')
                popen_kwargs['stderr'] = subprocess.DEVNULL
            cmd = args + [url]
            if _is_raspberry_pi() and shutil.which('nice'):
                # priorità bassa a Chromium (e ai suoi processi figli): il controllo
                # dell'incubatrice deve avere la CPU prima del browser
                cmd = ['nice', '-n', '10'] + cmd
            subprocess.Popen(cmd, **popen_kwargs)
        else:
            # Fallback: use the system default browser (works on Windows, Linux, macOS)
            webbrowser.open(url)

    browser_thread = threading.Thread(target=_open_browser, daemon=True)
    browser_thread.start()

    main_software_thread.start()
    if sys.platform.startswith("linux"):
        StallMonitor(main_software_thread).start()

    print("Incubator web server started → http://localhost:5000")
    print("Da un altro PC in rete: http://<ip-di-questa-macchina>:5000")

    try:
        main_software_thread.join()
    except KeyboardInterrupt:
        main_software_thread.stop()
