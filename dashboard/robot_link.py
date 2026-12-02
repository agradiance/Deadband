"""
Background TCP link to the robot.

* Connects to the robot's WiFi server (default 192.168.4.1:80) and reconnects if
  the connection drops.
* Every line received is appended to a session CSV in data/ the moment it
  arrives, so nothing is lost if the browser or the app crashes.
* Keeps the live state (current test, stage, PWM, trial, waiting / flip / done)
  and the data needed by the dashboard, behind a lock.

Only one RobotLink runs per process: use get_link().
"""

import os
import socket
import threading
import time
from collections import deque, OrderedDict
from datetime import datetime
from pathlib import Path

from analysis import parse_row, summarise_trial, COLUMNS

HERE = Path(__file__).resolve().parent
DATA_DIR = HERE.parent / "data"

_link = None
_link_lock = threading.Lock()


def get_link():
    """Returns the single RobotLink, starting it on first use.

    The robot address comes from the ROBOT_HOST / ROBOT_PORT environment variables
    (set by main.py from its command-line options).
    """
    global _link
    with _link_lock:
        if _link is None:
            host = os.environ.get("ROBOT_HOST", "192.168.4.1")
            port = int(os.environ.get("ROBOT_PORT", "80"))
            _link = RobotLink(host, port)
            _link.start()
        return _link


class RobotLink:
    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.lock = threading.Lock()
        self.enabled = True              # connect / disconnect from the dashboard
        self._sock = None
        self._thread = None

        # connection status
        self.connected = False
        self.last_error = ""
        self.last_rx = None              # time.time() of the last received line
        self.connect_count = 0
        self.drop_count = 0

        # session file (one per app run; reconnects append to it)
        DATA_DIR.mkdir(parents=True, exist_ok=True)
        self.session_path = DATA_DIR / datetime.now().strftime("session_%Y%m%d_%H%M%S.csv")
        self._file = None

        # data
        self.n_rows = 0
        self.header_line = ",".join(COLUMNS)
        self.settings_lines = []                       # "# deadband experiment: ..." lines
        self.messages = deque(maxlen=400)              # (timestamp str, text) for '#' lines
        self.recent = deque(maxlen=60)                 # recent raw data lines
        self.lines_by_test = {}                        # test -> list of raw data lines
        self.trials = OrderedDict()                    # trial_key -> list[Row]
        self.last_row = None

        # experiment state (from '#' lines and data rows)
        self.total_tests = None
        self.phase = "idle"          # idle | waiting | running | done
        self.flip = False
        self.next_label = ""
        self.tests_done = 0
        self.onboard = {}            # test -> list of on-board coarse/fine messages

    # ------------------------------------------------------------------ thread
    def start(self):
        self._thread = threading.Thread(target=self._run, name="robot-link", daemon=True)
        self._thread.start()

    def set_enabled(self, on: bool):
        with self.lock:
            self.enabled = on
        if not on:
            self._close_socket()

    def _close_socket(self):
        s = self._sock
        self._sock = None
        if s is not None:
            try:
                s.close()
            except OSError:
                pass

    def _run(self):
        buf = b""
        while True:
            if not self.enabled:
                with self.lock:
                    self.connected = False
                time.sleep(0.3)
                continue
            if self._sock is None:
                try:
                    s = socket.create_connection((self.host, self.port), timeout=3)
                    s.settimeout(0.5)
                    self._sock = s
                    buf = b""
                    with self.lock:
                        self.connected = True
                        self.last_error = ""
                        self.connect_count += 1
                    self._note(f"# dashboard: connected to {self.host}:{self.port}")
                except OSError as e:
                    with self.lock:
                        self.connected = False
                        self.last_error = str(e)
                    time.sleep(2)
                    continue
            s = self._sock
            if s is None:
                continue
            try:
                chunk = s.recv(4096)
                if not chunk:
                    raise ConnectionError("robot closed the connection")
            except socket.timeout:
                continue
            except OSError as e:
                was_enabled = self.enabled
                self._close_socket()
                with self.lock:
                    self.connected = False
                    self.last_error = str(e)
                    self.drop_count += 1
                if was_enabled:
                    self._note("# dashboard: connection lost; data sent during the gap is lost")
                continue

            buf += chunk
            *lines, buf = buf.split(b"\n")
            for raw in lines:
                line = raw.decode("ascii", errors="replace").rstrip("\r")
                if line:
                    self._handle_line(line)

    # --------------------------------------------------------------- handling
    def _write(self, line: str):
        if self._file is None:
            self._file = open(self.session_path, "a", newline="")
        self._file.write(line + "\n")
        self._file.flush()

    def _note(self, text: str):
        """A dashboard-generated message: saved to the session file and the log."""
        with self.lock:
            self._write(text)
            self.messages.append((datetime.now().strftime("%H:%M:%S"), text))

    def feed(self, line: str):
        """Processes one line as if it came from the robot (used for replay/tests)."""
        self._handle_line(line)

    def _handle_line(self, line: str):
        with self.lock:
            self.last_rx = time.time()
            self._write(line)
            if line.startswith("#"):
                self._handle_message(line)
                return
            if line.startswith("tag,"):
                self.header_line = line
                return
            row = parse_row(line)
            if row is None:
                self.messages.append((datetime.now().strftime("%H:%M:%S"), f"(unrecognised) {line}"))
                return
            self.n_rows += 1
            self.recent.append(line)
            self.lines_by_test.setdefault(row.test, []).append(line)
            self.trials.setdefault(row.trial_key, []).append(row)
            self.last_row = row
            self.phase = "running"
            self.flip = False

    def _handle_message(self, line: str):
        self.messages.append((datetime.now().strftime("%H:%M:%S"), line))
        text = line[1:].strip()
        if text.startswith("deadband experiment:") or text.startswith("coarse "):
            self.settings_lines.append(line)
            for part in text.split():
                if part.startswith("tests="):
                    try:
                        self.total_tests = int(part.split("=", 1)[1])
                    except ValueError:
                        pass
        elif text.startswith("next:"):
            self.phase = "waiting"
            self.next_label = text[len("next:"):].strip().replace(" Press button.", "")
        elif text.startswith("FLIP THE ROBOT"):
            self.flip = True
            self.phase = "waiting"
        elif text.startswith("start:"):
            self.phase = "running"
            self.flip = False
        elif text.startswith("end:"):
            try:
                self.tests_done = int(text.split("test", 1)[1].split("/")[0])
            except (IndexError, ValueError):
                self.tests_done += 1
        elif text.startswith("deadband experiment complete"):
            self.phase = "done"
            self.flip = False
        elif text.startswith("test ") and (":" in text):
            try:
                t = int(text.split()[1])
                self.onboard.setdefault(t, []).append(text)
            except (IndexError, ValueError):
                pass

    # -------------------------------------------------------------- snapshots
    def status(self) -> dict:
        with self.lock:
            return dict(
                host=self.host, port=self.port, enabled=self.enabled,
                connected=self.connected, last_error=self.last_error,
                age=None if self.last_rx is None else time.time() - self.last_rx,
                n_rows=self.n_rows, drops=self.drop_count,
                session=str(self.session_path), phase=self.phase, flip=self.flip,
                next_label=self.next_label, total_tests=self.total_tests,
                tests_done=self.tests_done, last_row=self.last_row,
                settings=list(self.settings_lines),
            )

    def current_trial(self):
        """Rows of the most recent trial."""
        with self.lock:
            if not self.trials:
                return []
            key = next(reversed(self.trials))
            return list(self.trials[key])

    def trial_summaries(self, test=None):
        """TrialSummary for every trial (optionally of one test). The newest trial is
        marked incomplete until another trial starts or it reaches 100 samples."""
        with self.lock:
            items = [(k, list(v)) for k, v in self.trials.items() if test is None or k[0] == test]
            newest = next(reversed(self.trials)) if self.trials else None
        out = []
        for k, rows in items:
            complete = (k != newest) or max(r.sample for r in rows) >= 100
            out.append(summarise_trial(rows, complete))
        return out

    def tests_seen(self):
        with self.lock:
            return sorted(self.lines_by_test)

    def messages_list(self, n=80):
        with self.lock:
            return list(self.messages)[-n:]

    def recent_lines(self, n=30):
        with self.lock:
            return list(self.recent)[-n:]

    def test_csv(self, test: int) -> str:
        with self.lock:
            lines = list(self.lines_by_test.get(test, []))
            header = self.header_line
        return header + "\n" + "\n".join(lines) + ("\n" if lines else "")
