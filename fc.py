"""LattePanda FC serial protocol (little endian, CRC-16/CCITT with seed zero)."""
import binascii
import csv
from collections import Counter
from contextlib import ExitStack
from datetime import datetime
import struct
import threading
import time

TRIGGER = b"RADAR_TRIGGER_SET"
SYNC = b"\xa5\xa5"

# One format per message ID in SerialPacket.cs. Keep the original units and CSV names.
SCHEMAS = [
    ("GLOB_POS_INT", "<I4i3hH", "time_boot_ms lat lon alt relative_alt vx vy vz hdg"),
    ("GPS_GLOB_ORIG", "<IIiii", "uTime latitude longitude altitude"),
    ("SYSTEM_TIME", "<III", "uTime time_boot_ms"),
    ("GPS_RAW_INT", "<IIBiiiHHH", "uTime fixType lat lon alt vel eph epv"),
    ("MON_DATA", "<BffBB", "localSyncFlag leadHeight folHeight leadFixType folFixType"),
    ("IMU_Data", "<I6fI6fB", "timeICM accICM[0] accICM[1] accICM[2] gyroICM[0] gyroICM[1] gyroICM[2] timeBMI accBMI[0] accBMI[1] accBMI[2] gyroBMI[0] gyroBMI[1] gyroBMI[2] trigFlag"),
    ("GNSS_Data", "<I6i2I4i2I3i2Ii2I6f", "timeZED ecefPos[0] ecefPos[1] ecefPos[2] ecefVel[0] ecefVel[1] ecefVel[2] ecefPosUncertainty ecefVelUncertainty lon lat height msl horzAcc vertAcc nedVel[0] nedVel[1] nedVel[2] speed3D gSpeed2D heading nedVelUncertainty nedHeadingUncertainty relPosN relPosE relPosD relAccN relAccE relAccD"),
    ("INS_Data", "<I10f", "imuTime posNED[0] posNED[1] posNED[2] velNED[0] velNED[1] velNED[2] quat[0] quat[1] quat[2] quat[3]"),
    ("RADAR_TIME", "<II", "record_number trigger_count trigger_time_s"),
]
FORMATS = [struct.Struct(fmt) for _, fmt, _ in SCHEMAS]


def messages(buf):
    """Consume complete messages in place; keep a partial binary packet or ASCII token."""
    while buf:
        if buf.startswith(SYNC):
            if len(buf) < 4:
                return
            n, ident = buf[2], buf[3]
            if n < 1 or (ident < len(FORMATS) and n != 1 + FORMATS[ident].size):
                del buf[:1]
                yield "bad_length", None
                continue
            if len(buf) < n + 5:
                return
            if binascii.crc_hqx(buf[:3 + n], 0) != int.from_bytes(buf[3 + n:5 + n], "little"):
                del buf[:1]
                yield "bad_crc", None
                continue
            data = bytes(buf[3:3 + n])
            del buf[:5 + n]
            yield "packet", data
        elif buf.startswith(TRIGGER):
            del buf[:len(TRIGGER)]
            yield "trigger", None
        elif SYNC.startswith(buf) or TRIGGER.startswith(buf):
            return
        else:
            # Skip text/noise in chunks; retain possible starts across read boundaries.
            next_start = min((i for b in (SYNC[:1], TRIGGER[:1]) if (i := buf.find(b, 1)) >= 0),
                             default=len(buf))
            del buf[:next_start]


def decode(data, record=0):
    ident = data[0]
    if ident >= len(FORMATS):
        return None
    values = list(FORMATS[ident].unpack(data[1:]))
    if ident in (1, 2, 3):
        values[:2] = [(values[0] << 32) | values[1]]
    elif ident == 8:
        values = [record, values[1], values[0] * 1e-6]
    elif ident in (5, 6, 7):
        values[0] *= 1e-6
        if ident == 5:
            values[7] *= 1e-6
    return ident, values


class FcLog:
    def __init__(self, cfg, directory, hardware_mode):
        self.cfg, self.directory = cfg, directory
        self.allow_ack = hardware_mode and cfg["ack_when_hardware_ready"]
        self.ready, self.stop = threading.Event(), threading.Event()
        self.counts, self.error = Counter(), None
        self.triggers = self.rx_bytes = 0
        self.out, self.notice = threading.Lock(), None
        self.stack = ExitStack()

    def __enter__(self):
        if not self.cfg["enabled"]:
            return self
        try:
            from linuxserial import Port
            self.port = Port(self.cfg["port"], self.cfg["baud"])
            self.stack.callback(self.port.close)
            def table(name, columns):
                f = self.stack.enter_context((self.directory / (name + ".csv")).open(
                    "x", newline="", encoding="utf-8", buffering=1))
                writer = csv.writer(f)
                writer.writerow(columns.split())
                return writer
            self.writers = [table(name, cols) for name, _, cols in SCHEMAS]
            self.heartbeat = table("HEARTBEAT", "heartbeat localTime elapsed_us")
            self.events = table("RADAR_TRIGGER_EVENT", "localTime elapsed_us event rxCount newTrigger recordNumber")
            self.raw = self.stack.enter_context((self.directory / "fc_rx.bin").open("xb"))
            self.origin = time.monotonic_ns()
            self.thread = threading.Thread(target=self._run, name="fc-serial")
            self.thread.start()
        except BaseException:
            self.stack.close()
            raise
        return self

    def __exit__(self, *exc):
        self.ready.clear()
        self.stop.set()
        if hasattr(self, "thread"):
            self.thread.join()
        self.stack.close()

    def stamp(self):
        return datetime.now().astimezone().isoformat(timespec="microseconds"), (time.monotonic_ns() - self.origin) // 1000

    def _run(self):
        buf = bytearray()
        last_new, next_beat, pending_until = float("-inf"), 0.0, 0.0
        beats = 0
        try:
            while not self.stop.is_set():
                chunk = self.port.read(8192)
                if chunk:
                    self.raw.write(chunk)
                    self.rx_bytes += len(chunk)
                    buf.extend(chunk)
                for kind, data in messages(buf):
                    if kind == "trigger":
                        now = time.monotonic()
                        self.triggers += 1
                        new = now - last_new >= 1.0
                        if new:
                            last_new = now
                            self.announce(f"FC trigger #{self.triggers}")
                        self.events.writerow([*self.stamp(), "SERIAL_RX", self.triggers, int(new), 0])
                        # Hold the ACK across sensor start. That start runs only after this message.
                        pending_until = now + 5.0 if self.allow_ack else 0.0
                        if self.allow_ack and self.ready.is_set():
                            self.port.write(b"ACK")
                            self.events.writerow([*self.stamp(), "ACK_TX", self.triggers, int(new), 0])
                            pending_until = 0.0
                    elif kind == "packet":
                        rec = decode(data)
                        if rec is None:
                            self.counts["unknown_id"] += 1
                        else:
                            ident, row = rec
                            self.writers[ident].writerow(row)
                            self.counts[SCHEMAS[ident][0]] += 1
                    else:
                        self.counts[kind] += 1
                if time.monotonic() < pending_until and self.ready.is_set():
                    self.port.write(b"ACK")
                    self.events.writerow([*self.stamp(), "ACK_TX", self.triggers, 1, 0])
                    pending_until = 0.0
                if time.monotonic() >= next_beat:
                    beats += 1
                    self.heartbeat.writerow([beats, *self.stamp()])
                    next_beat = time.monotonic() + 1.0
        except Exception as exc:
            self.error = exc

    def announce(self, text):
        with self.out:
            if self.notice is None:
                print(text, flush=True)
            else:
                self.notice(text)

    def check(self):
        if self.error:
            raise RuntimeError(f"FC serial logging failed: {self.error}") from self.error

    def stats(self):
        return {"enabled": self.cfg["enabled"], "rx_bytes": self.rx_bytes, "trigger_requests": self.triggers,
                "messages": dict(self.counts), "error": str(self.error) if self.error else None}
