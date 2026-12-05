"""Bench UART connection: newline JSON, one pending request, no automatic retries.
Reads and writes return immediately; the window calls poll() regularly.
This file carries messages only. Calibration decisions stay on the ESP32.
"""
import json
import time

BAUD_RATE = 115200  # Matches BENCH_UART_BAUD in bench_settings.h.
REPLY_TIMEOUT_S = 5.0  # Communication timeout; independent of capture's preview timeout.
MAX_LINE_BYTES = 16384


def list_ports():
    from serial.tools import list_ports as ports
    return [port.device for port in ports.comports()]


class SerialLink:
    def __init__(self, module="calibration"):
        self.module = module  # Existing calibration callers keep their original protocol.
        self.port = None
        self.rx = bytearray()
        self.tx = bytearray()
        self.pending = None
        self.next_id = 1
        self.discard_line = False

    @property
    def connected(self):
        return self.port is not None

    def connect(self, name):
        import serial
        self.close()
        self.port = serial.Serial(name, BAUD_RATE, timeout=0, write_timeout=0)
        self.port.reset_input_buffer()

    def close(self):
        if self.port is not None:
            self.port.close()
        self.port = None
        self.rx.clear()
        self.tx.clear()
        self.pending = None
        self.discard_line = False

    def request(self, command, params=None):
        if not self.connected:
            raise RuntimeError("Connect to the ESP32 first.")
        if self.pending is not None:
            raise RuntimeError("Waiting for the previous reply.")
        request_id = self.next_id
        self.next_id = 1 if request_id >= 2147483647 else request_id + 1
        message = dict(version=1, type="request", id=request_id,
                       module=self.module, command=command, params=params or {})
        self.tx.extend((json.dumps(message, separators=(",", ":"), allow_nan=False) + "\n").encode("utf-8"))
        self.pending = (request_id, command, time.monotonic())
        return request_id

    def feed(self, data):
        """Keep partial lines between polls and ignore ESP32 startup text."""
        messages = []
        for value in data:
            if value == 10:
                raw = bytes(self.rx)
                self.rx.clear()
                if self.discard_line:
                    self.discard_line = False
                    continue
                try:
                    message = json.loads(raw)
                except (ValueError, UnicodeDecodeError):
                    continue
                if not isinstance(message, dict) or message.get("module") != self.module:
                    continue
                if message.get("version") != 1:
                    raise ValueError("Unsupported bench protocol version. Use matching firmware and Python files.")
                if message.get("type") not in ("reply", "status"):
                    continue
                if not isinstance(message.get("status"), dict):
                    raise ValueError("Bench message has no status record.")
                if message["type"] == "reply":
                    if self.pending is None or message.get("id") != self.pending[0]:
                        continue  # A late reply must not complete a newer request.
                    message["request_command"] = self.pending[1]
                    self.pending = None
                messages.append(message)
            elif not self.discard_line:
                self.rx.append(value)
                if len(self.rx) > MAX_LINE_BYTES:
                    self.rx.clear()
                    self.discard_line = True
        return messages

    def poll(self):
        if not self.connected:
            return []
        if self.tx:
            written = self.port.write(self.tx)
            del self.tx[:written]
        messages = self.feed(self.port.read(min(self.port.in_waiting, 8192)))
        if self.pending and time.monotonic() - self.pending[2] > REPLY_TIMEOUT_S:
            command = self.pending[1]
            self.pending = None
            self.tx.clear()
            raise TimeoutError(f"No reply to {command}. Reconnect to read the saved state; the command was not retried.")
        return messages
