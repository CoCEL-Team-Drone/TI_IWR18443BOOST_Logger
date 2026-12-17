"""Console acquisition for Linux, xWR1642 or XWR1843, and DCA1000."""
import argparse
import atexit
from contextlib import ExitStack, closing
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import signal
import sys
from tempfile import TemporaryDirectory
import threading
from uuid import uuid4
import time

from dca import AdcFile, Dca
from devpack import DevPack
from fc import FcLog
from linuxserial import Port
from lvds import CQ_BYTES, CpCqLayout
from radar_boot import boot_uart, firmware_sections, identify, load_firmware
from radar_link import RadarLink, configuration
from settings import frame_bytes, load

HERE = Path(__file__).resolve().parent
_staging_run = None


def _arm_staging(path):
    global _staging_run
    _staging_run = path


def _release_staging(path, *, delete):
    """Forget a staging run. Delete it when the caller is discarding RAM data."""
    global _staging_run
    if not delete:
        if _staging_run == path:
            _staging_run = None
        return None
    if path is None:
        return None
    try:
        shutil.rmtree(path)
    except FileNotFoundError:
        pass
    except OSError as exc:
        return exc
    if _staging_run == path:
        _staging_run = None
    return None


def _discard_staging(path):
    err = _release_staging(path, delete=True)
    print("Stopped. Staging data removed from RAM.", file=sys.stderr)
    if err:
        print(f"Could not remove staging data at {path}: {err}", file=sys.stderr)


def _clear_staging_at_exit():
    if _staging_run is not None:
        _discard_staging(_staging_run)


def _stop_for_signal(signum, _frame):
    raise KeyboardInterrupt


class StatusLine:
    """One console line for TRIGGER_SET, NO PPS!, and recording progress."""

    def __init__(self):
        self._lock = threading.Lock()
        self._drawn = False
        self._closed = False
        self._tty = sys.stdout.isatty()
        self._label = ""
        self._mode = "slide"
        self._fraction = 0.0
        self._left_s = 0.0
        self._origin = time.monotonic()
        self._static = None

    def slide(self, label):
        with self._lock:
            if self._label != label or self._mode != "slide":
                self._label = label
                self._mode = "slide"
                self._origin = time.monotonic()
            self._closed = False

    def progress(self, fraction, left_s):
        with self._lock:
            self._label = "recording..."
            self._mode = "progress"
            self._fraction = min(1.0, max(0.0, fraction))
            self._left_s = max(0.0, left_s)
            self._closed = False

    def show(self):
        with self._lock:
            if self._closed or not self._label:
                return
            if not self._tty:
                key = (self._label, int(self._fraction * 20) if self._mode == "progress" else None)
                if key != self._static:
                    print(self._compose(), flush=True)
                    self._static = key
                return
            sys.stdout.write(f"\r{self._compose()}\033[K")
            sys.stdout.flush()
            self._drawn = True

    def note(self, text):
        with self._lock:
            if self._drawn:
                sys.stdout.write("\r\033[2K")
                sys.stdout.flush()
                self._drawn = False
            print(text, flush=True)

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            if self._drawn:
                sys.stdout.write("\n")
                sys.stdout.flush()
                self._drawn = False

    def _compose(self):
        suffix = ""
        if self._mode == "progress":
            suffix = f" {self._fraction * 100:5.1f}%  {self._left_s:4.0f}s left"
        width = self._bar_width(suffix)
        if self._mode == "progress":
            filled = round(self._fraction * width)
            bar = "█" * filled + "░" * (width - filled)
        else:
            bar = self._slider(width)
        return f"{self._label} [{bar}]{suffix}"

    def _bar_width(self, suffix):
        cols = shutil.get_terminal_size(fallback=(80, 24)).columns if self._tty else 80
        room = cols - len(self._label) - len(suffix) - 3
        return max(8, min(32, room))

    def _slider(self, width):
        span = max(2, min(4, width // 3))
        travel = max(1, width - span)
        pos = int((time.monotonic() - self._origin) * 10) % (travel * 2)
        if pos > travel:
            pos = travel * 2 - pos
        return "░" * pos + "█" * span + "░" * (width - span - pos)


def describe_radar(info):
    name = {"xwr1642": "xWR1642", "xwr1843": "XWR1843"}[info["family"]]
    return f"{name} | 0x{info['silicon_id'].upper()}, 리비전 {info['revision']}, ES{info['silicon_es']}"


def check_connections(cfg, resources, event, fc=None):
    """Check all four connections before configuring or starting a capture."""
    radar_cfg, fc_cfg, dca_cfg = cfg["radar"], cfg["fc"], cfg["dca"]
    failures = []

    def status(label, state, target, error=None):
        print(f"[{state}] {label} | {target}" + (f" | {error}" if error else ""), flush=True)
        event("connection_check", component=label, status=state, target=target, error=error)

    def check(label, target, operation):
        try:
            result = operation()
        except (OSError, RuntimeError, ValueError) as exc:
            detail = str(exc) or type(exc).__name__
            status(label, "FAIL", target, detail)
            failures.append(f"{label} | {detail}")
            return None
        status(label, "OK", target)
        return result

    def open_devpack():
        bus = resources.enter_context(DevPack(radar_cfg["ftdi_serial"]))
        event("devpack_open", serial=bus.serial)
        return bus

    def open_uart(path, baud):
        with closing(Port(path, baud)):
            return True

    def open_fc():
        if fc is not None:
            return resources.enter_context(fc)
        return open_uart(fc_cfg["port"], fc_cfg["baud"])

    def open_lan():
        board = resources.enter_context(Dca(dca_cfg, event))
        return board, board.probe()

    print("녹화 전 연결 확인", flush=True)
    bus = check("USB", "AR-DevPack 0451:fd03", open_devpack)
    uart = check("레이더", f"XDS110 UART {radar_cfg['serial_port']}",
                 lambda: open_uart(radar_cfg["serial_port"], 115200))
    if fc_cfg["enabled"]:
        check("FC", fc_cfg["port"], open_fc)
    else:
        status("FC", "SKIP", "설정에서 비활성화됨")
    lan = check("유선 LAN", f"{dca_cfg['host_ip']} → DCA1000 {dca_cfg['board_ip']} "
                f"(UDP {dca_cfg['control_port']}/{dca_cfg['data_port']})", open_lan)
    if lan is not None:
        print(f"     DCA1000 FPGA 응답 0x{lan[1]:04X}", flush=True)

    if fc is None:
        if bus is not None and uart:
            def read_identity():
                with boot_uart(bus, radar_cfg["serial_port"]) as boot:
                    return identify(boot)

            info = check("레이더 칩", "실리콘 식별", read_identity)
            if info is not None:
                print(f"     {describe_radar(info)}", flush=True)
        else:
            status("레이더 칩", "SKIP", "AR-DevPack과 XDS110 UART 연결 필요")

    if failures:
        raise RuntimeError("연결 확인 실패 | " + " / ".join(failures))
    board, version = lan
    return bus, board, version


def configure_sensor(bus, serial_port, images, cfg, event):
    for attempt in range(2):
        try:
            identity = load_firmware(bus, serial_port, images, event)
            bus.open_spi()
            radar = RadarLink(bus, event)
            radar.wait(0x5000, 5)
            break
        except TimeoutError as err:
            if attempt:
                raise
            event("radar_boot_retry", error=str(err))
    # Read device identification, enable RF, then wait for its own ready event.
    for reg in (0xE268, 0xE214, 0xE210, 0xE214):
        radar.command(0x41A0, (reg, 0xFFFF))
    radar.command(0x4000)
    radar.wait(0x5001, 8)
    radar.command(0x02E9)  # RF boot status
    commands = list(configuration(cfg, identity["family"]))
    for block, words in commands:
        radar.command(block, words)
        if block == 0x00C0:
            result = radar.wait(0x1004, 20)
            if len(result) != 20 or not (int.from_bytes(result[:2], "big") & 2):
                raise RuntimeError(f"RF calibration failed: {result.hex()}")
    event("radar_configured", family=identity["family"])
    return radar, commands


def await_fc_trigger(radar, fc, event, status):
    """Stay configured until a new FC trigger. Recording has not started, so the DCA idle timer is idle."""
    seen = fc.triggers
    event("trigger_wait")
    status.slide("Waiting Trigger...")
    with fc.out:
        fc.notice = status.note
    try:
        while fc.triggers == seen:
            fc.check()
            radar.poll()
            status.show()
            time.sleep(0.05)
        event("fc_trigger", requests=fc.triggers)
        status.slide("NO PPS!")
        status.show()
    finally:
        with fc.out:
            if fc.notice == status.note:
                fc.notice = None


def _recording_left(adc, started):
    total = adc.expected or 1
    got = min(adc.unique_bytes, total)
    fraction = got / total
    elapsed = time.monotonic() - started
    if got > 0 and elapsed >= 0.2:
        left = elapsed * (total - got) / got
    else:
        left = 0.0
    return fraction, left


def collect(board, adc, radar, fc, cfg, report, event, status):
    c = cfg["capture"]
    hardware = c["trigger"] == "hardware"
    if hardware:
        status.slide("NO PPS!")
    else:
        duration = (c["frames"] + c["flush_frames"]) * c["frame_period_ms"] / 1000
        status.progress(0.0, duration)
    status.show()
    radar.command(0x0140, (1, 0))
    event("radar_started")
    now = time.monotonic()
    duration = (c["frames"] + c["flush_frames"]) * c["frame_period_ms"] / 1000
    # Hardware SYNC_IN follows the FC ACK. Software capture follows the frame schedule.
    deadline = None if hardware else now + duration + 12
    next_check, end_time = now, None
    ready = False
    stop_time = None
    record_started = None
    with fc.out:
        fc.notice = status.note
    try:
        while True:
            now = time.monotonic()
            if now >= next_check:
                fc.check()
                board.poll_status()
                radar.poll()
                if not ready and 0x100B in radar.events:
                    ready = True
                    event("radar_trigger_ready")
                    if hardware and 0x100F not in radar.events:
                        fc.ready.set()
                if end_time is None and 0x100F in radar.events:
                    end_time = now
                    fc.ready.clear()
                    report["rf_frame_end"] = True
                    event("radar_ended")
                if end_time is not None:
                    # Keep receiving the diagnostic tail after RF end. It can take about
                    # two seconds for the DCA to send its final short packet.
                    if adc.complete and c["flush_frames"] and now - end_time >= c["drain_timeout_s"]:
                        return
                    if adc.complete and not c["flush_frames"] and now >= end_time + 0.15:
                        return
                    if stop_time is None and now - end_time >= c["drain_timeout_s"]:
                        board.command(6)
                        report["record_stop_ack"] = True
                        stop_time = time.monotonic()
                    if stop_time is not None and now - stop_time >= 0.5:
                        # A short frame is recorded by the caller. The link is still up.
                        return
                elif deadline is not None and now >= deadline:
                    raise TimeoutError(f"No RF frame-end event (0x100F); received {adc.unique_bytes:,} ADC bytes")
                if hardware and adc.received == 0:
                    status.show()
                else:
                    if record_started is None:
                        record_started = now
                    fraction, left = _recording_left(adc, record_started)
                    if adc.received == 0:
                        left = duration
                    status.progress(fraction, left)
                    status.show()
                next_check = now + 0.05
            try:
                raw, peer = board.data.recvfrom(65535)
            except TimeoutError:
                continue
            if peer[0] == board.peer[0]:
                first = adc.received == 0
                adc.put(raw)
                if first:
                    record_started = time.monotonic()
                    status.progress(0.0, duration)
                    status.show()
                    event("first_adc", sequence=int.from_bytes(raw[:4], "little"))
    finally:
        with fc.out:
            fc.notice = None


def prepare_radar(cfg):
    return firmware_sections(HERE / cfg["radar"].get("firmware_dir", "firmware"))


def trailer_layout(cfg, adc_bytes):
    if cfg["radar"].get("lvds_cp_cq", False):
        chirps = len(cfg["radar"]["chirp_tx_masks"]) * cfg["capture"]["loops_per_frame"]
        return CpCqLayout(adc_bytes // chirps, chirps)
    return None


def sync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def persist_run(run, output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)
    destination = output_dir.resolve() / run.name
    if destination.exists():
        raise FileExistsError(destination)
    with TemporaryDirectory(prefix=".radar-copy-", dir=output_dir) as temp:
        copied = Path(temp) / run.name
        shutil.copytree(run, copied)
        for path in copied.iterdir():
            with path.open("r+b") as stream:
                os.fsync(stream.fileno())
        sync_directory(copied)
        copied.rename(destination)
        sync_directory(destination.parent)
    return destination


def _truncated(exc):
    """True when samples arrived but the ADC stream stopped early."""
    text = str(exc)
    if isinstance(exc, TimeoutError) and "ADC bytes" in text:
        return True
    if isinstance(exc, RuntimeError) and (
        text.startswith("DCA async status") or text.startswith("Final ADC coverage")
        or text.startswith("ADC size after CP/CQ")
    ):
        return True
    return isinstance(exc, ValueError) and "ADC/CP/CQ layout failed" in text


def rearm_sensor(radar, commands):
    """Load another finite frame count. The RF profile from the first setup stays in place."""
    radar.events.clear()
    for block, words in commands:
        if block in (0x0102, 0x40C0):
            radar.command(block, words)
    radar.events.clear()


def _capture_run(config_path, cfg, output_dir, devices, relay, bus, board, radar, images, commands,
                 *, start_at=None, repeat=False):
    c = cfg["capture"]
    expected_one = frame_bytes(cfg)
    expected = expected_one * c["frames"]
    layout = trailer_layout(cfg, expected_one)
    wire_target = layout.required_bytes(c["frames"]) if layout else expected
    wire_extra = layout.wire_bytes_per_frame * c["flush_frames"] + CQ_BYTES if layout else expected_one * c["flush_frames"]
    staging = c["staging_dir"]
    work_dir = Path(staging) if staging else output_dir
    if staging:
        peak_bytes = wire_target + expected if layout else expected
        available = shutil.disk_usage(work_dir).free
        if available < peak_bytes:
            raise OSError(f"Staging space at {work_dir}: {available:,} bytes free; need {peak_bytes:,} bytes for capture data")
    run = (work_dir / (datetime.now().strftime("%Y%m%d-%H%M%S-") + uuid4().hex[:12])).resolve()
    run.mkdir()
    if staging:
        _arm_staging(run)
    print(f"Run: {run}\n{c['trigger']}, {c['frames']} saved frame(s) + {c['flush_frames']} flush frame(s), target {expected:,} bytes", flush=True)
    shutil.copyfile(config_path, run / "settings.toml")
    report = {"status": "failed", "radar_control": "xds110_uart_ftdi_spi", "trigger": c["trigger"], "frames": c["frames"],
              "sensor_frames": c["frames"] + c["flush_frames"], "flush_frames": c["flush_frames"],
              "bytes_per_frame": expected_one, "expected_bytes": expected, "rf_frame_end": False}
    if start_at is not None:
        report.update(start_mode="repeat" if repeat else "timer", timer_delay_s=c["timer_delay_s"])
        if repeat:
            report["repeat_pause_s"] = c["repeat_pause_s"]
    start_ns = time.monotonic_ns()
    adc = None
    aborted = False
    continuous = c["trigger"] == "hardware" and cfg["fc"]["enabled"] and start_at is None
    fc = FcLog(cfg["fc"], run, c["trigger"] == "hardware")
    partial = run / "adc.partial.bin"
    staged = run / "lvds.partial.bin" if layout else partial
    if layout:
        report.update(lvds_format="adc_then_cp_cq", lvds_bytes_per_frame=layout.wire_bytes_per_frame,
                      lvds_bytes_required=wire_target)
    try:
        with (run / "events.jsonl").open("x", encoding="utf-8", buffering=1) as timeline:
            def event(name, **info):
                timeline.write(json.dumps(dict(time=datetime.now().astimezone().isoformat(timespec="microseconds"),
                                               elapsed_us=(time.monotonic_ns() - start_ns) // 1000,
                                               event=name, **info)) + "\n")
                if name == "radar_identified":
                    report["radar_family"] = info["family"]
                    print(f"[OK] 레이더 칩 | {describe_radar(info)}", flush=True)
            def session_event(name, **info):
                relay["fn"](name, **info)
            relay["fn"] = event
            try:
                with ExitStack() as local:
                    if bus is None:
                        bus, board, version = check_connections(cfg, devices, session_event, fc=None)
                        report["fpga_version_raw"] = relay["version"] = version
                        board.configure(version=version)
                        print("DCA ready. Configuring radar...", flush=True)
                    else:
                        report["fpga_version_raw"] = relay["version"]
                        radar.events.clear()
                        board.drain()
                    local.enter_context(fc)
                    if radar is None:
                        try:
                            radar, commands = configure_sensor(
                                bus, cfg["radar"]["serial_port"], images, cfg, session_event)
                        except (OSError, RuntimeError, ValueError) as exc:
                            print(f"[FAIL] 레이더 초기화 | {exc}", flush=True)
                            raise
                    fc.check()
                    stream = local.enter_context(staged.open("x+b", buffering=1024 * 1024))
                    adc = AdcFile(stream, wire_target, extra_bytes=wire_extra)
                    if start_at is not None:
                        remaining = max(0, start_at - time.monotonic())
                        event("timer_wait", remaining_s=remaining)
                        if remaining:
                            print(f"Timer armed. Recording starts in {remaining:.1f} s.", flush=True)
                            time.sleep(remaining)
                        fc.check()
                        event("timer_elapsed")
                    status = StatusLine()
                    try:
                        if c["trigger"] == "hardware" and cfg["fc"]["enabled"]:
                            await_fc_trigger(radar, fc, event, status)
                        board.command(5)
                        report["record_start_ack"] = True
                        collect(board, adc, radar, fc, cfg, report, event, status)
                    finally:
                        status.close()
                        primary_failed = sys.exc_info()[0] is not None
                        fc.ready.clear()
                        if report.get("record_start_ack") and not report["rf_frame_end"]:
                            try:
                                radar.command(0x0140, (0, 0))
                                radar.wait(0x100F, 2)
                            except Exception as stop_error:
                                event("sensor_stop_failed", error=str(stop_error))
                                try:
                                    radar.bus.boot_mode()  # release an armed sensor if SPI stop failed
                                except Exception as reset_error:
                                    event("sensor_reset_failed", error=str(reset_error))
                        try:
                            if not report.get("record_stop_ack"):
                                board.command(6)
                                report["record_stop_ack"] = True
                        except Exception as stop_error:
                            report["stop_error"] = str(stop_error)
                            if not primary_failed:
                                raise
                    stream.flush()
                    os.fsync(stream.fileno())
                fc.check()
                wire_short = not adc.complete or staged.stat().st_size != wire_target
                if wire_short or not report.get("record_stop_ack"):
                    if continuous and adc.received and report.get("record_stop_ack") and wire_short:
                        report["status"] = "partial"
                        report["error"] = f"Received {adc.unique_bytes:,} of {adc.expected:,} bytes"
                        report["adc_file"] = staged.name
                    else:
                        raise RuntimeError("Final ADC coverage, file size or board stop acknowledgement failed")
                elif layout:
                    with staged.open("rb") as src, partial.open("xb") as dst:
                        layout.extract(src, dst, c["frames"])
                        dst.flush()
                        os.fsync(dst.fileno())
                    if partial.stat().st_size != expected:
                        raise RuntimeError("ADC size after CP/CQ removal does not match the configuration")
                if report["status"] != "partial":
                    with partial.open("rb") as data:
                        report["sha256"] = hashlib.file_digest(data, "sha256").hexdigest()
                    partial.rename(run / "adc.bin")
                    report["adc_file"] = "adc.bin"
                    report["status"] = "complete"
                    if layout:
                        try:
                            staged.unlink()
                        except OSError as exc:
                            report["lvds_cleanup_error"] = str(exc)
            finally:
                relay["fn"] = lambda *args, **kwargs: None
    except (Exception, KeyboardInterrupt) as exc:
        aborted = isinstance(exc, KeyboardInterrupt)
        report["error"] = str(exc) or type(exc).__name__
        if not aborted and continuous and adc is not None and adc.received and _truncated(exc):
            report["status"] = "partial"
        if partial.is_file():
            report["adc_file"] = partial.name
    finally:
        if adc:
            if layout:
                report["lvds"] = adc.stats()
                if staged.is_file():
                    report["lvds_file"] = staged.name
                if report["status"] == "complete":
                    report["adc"] = {"received_bytes": expected, "expected_bytes": expected,
                                     "missing_byte_ranges": [], "complete_coverage": True}
            else:
                report["adc"] = adc.stats()
        report["fc"] = fc.stats()
        tmp = run / "summary.json.tmp"
        tmp.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        tmp.replace(run / "summary.json")
    if aborted:
        if staging:
            _discard_staging(run)
        return 130, bus, board, radar, commands
    if staging:
        print(f"Acquisition ended. Saving run to {output_dir.resolve()}...", flush=True)
        try:
            destination = persist_run(run, output_dir)
        except KeyboardInterrupt:
            _discard_staging(run)
            return 130, bus, board, radar, commands
        except OSError as exc:
            _release_staging(run, delete=False)
            print(f"FAILED to save to {output_dir}: {exc or type(exc).__name__}. Run retained at {run}", file=sys.stderr)
            return 1, bus, board, radar, commands
        print(f"Saved: {destination}", flush=True)
        if err := _release_staging(run, delete=True):
            print(f"Could not remove staging data at {run}: {err}", file=sys.stderr)
    if report["status"] == "partial":
        got = adc.unique_bytes if adc is not None else 0
        total = adc.expected if adc is not None else expected
        print(f"PARTIAL: {got:,} of {total:,} bytes saved.", flush=True)
        return 0, bus, board, radar, commands
    if report["status"] != "complete":
        print("FAILED:", report["error"], file=sys.stderr)
        return 1, bus, board, radar, commands
    print(f"COMPLETE: {expected:,} bytes; SHA-256 {report['sha256']}")
    return 0, bus, board, radar, commands


def acquire(config_path, cfg, output_dir, *, start_at=None, repeat=False):
    images = prepare_radar(cfg)
    commands = None
    c = cfg["capture"]
    staging = c["staging_dir"]
    work_dir = Path(staging) if staging else output_dir
    if staging and work_dir.resolve() == output_dir.resolve():
        raise ValueError("capture.staging_dir and the final output directory must differ")
    work_dir.mkdir(parents=True, exist_ok=True)
    # Hardware captures stay connected and wait for each following FC trigger.
    continuous = c["trigger"] == "hardware" and cfg["fc"]["enabled"] and start_at is None
    relay = {"fn": lambda *args, **kwargs: None}
    bus = board = radar = None
    with ExitStack() as devices:
        while True:
            code, bus, board, radar, commands = _capture_run(
                config_path, cfg, output_dir, devices, relay, bus, board, radar, images, commands,
                start_at=start_at, repeat=repeat)
            if code != 0 or not continuous:
                return code
            try:
                rearm_sensor(radar, commands)
            except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
                print(f"FAILED to arm the next capture: {exc}", file=sys.stderr)
                return 1
            print("Ready for the next trigger. Ctrl+C stops.", flush=True)


def main():
    signal.signal(signal.SIGTERM, _stop_for_signal)
    atexit.register(_clear_staging_at_exit)
    launched_at = time.monotonic()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=HERE / "radar.toml")
    parser.add_argument("--output", type=Path, help="override the capture output directory")
    trigger = parser.add_mutually_exclusive_group()
    trigger.add_argument("--timer", action="store_true", help="start a software-triggered capture after capture.timer_delay_s")
    trigger.add_argument("--repeat", action="store_true", help="start on the timer and repeat after capture.repeat_pause_s")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="validate settings and show expected sizes without opening devices")
    mode.add_argument("--preflight", action="store_true", help="check device connections and radar identity without starting a capture")
    opt = parser.parse_args()
    if (opt.timer or opt.repeat) and opt.preflight:
        parser.error("--timer and --repeat cannot be combined with --preflight")
    cfg = load(opt.config)
    start_at = None
    if opt.timer or opt.repeat:
        c = cfg["capture"]
        c["trigger"] = "software"
        start_at = launched_at + c["timer_delay_s"]
        print(f"Timer mode: software trigger {c['timer_delay_s']:g} s after launch.", flush=True)
        if opt.repeat:
            print(f"Repeat mode: {c['repeat_pause_s']:g} s between saving and the next capture. Ctrl+C stops.", flush=True)
    target = frame_bytes(cfg) * cfg["capture"]["frames"]
    if opt.check:
        prepare_radar(cfg)
        for family in ("xwr1642", "xwr1843"):
            list(configuration(cfg, family))
        print(f"{cfg['capture']['trigger']}: {frame_bytes(cfg):,} bytes/frame, {target:,} bytes total, "
              f"{cfg['capture']['frames']} saved + {cfg['capture']['flush_frames']} flush frame(s)")
        print("Shared firmware hashes verified for xWR1642 and XWR1843. "
              "Sensor control: XDS110 UART + AR-DevPack SPI.")
        if layout := trailer_layout(cfg, frame_bytes(cfg)):
            print(f"ADC/CP/CQ LVDS framing: {layout.wire_bytes_per_frame:,} wire bytes/frame, "
                  f"{layout.required_bytes(cfg['capture']['frames']):,} bytes required through the final CP tag")
        return 0
    if opt.preflight:
        try:
            with ExitStack() as resources:
                check_connections(cfg, resources, lambda *_args, **_fields: None)
        except RuntimeError as exc:
            print(str(exc), file=sys.stderr)
            return 1
        return 0
    config_path = opt.config.resolve()
    out = opt.output or (config_path.parent / cfg["capture"]["output_dir"])
    while True:
        result = acquire(config_path, cfg, out, start_at=start_at, repeat=opt.repeat)
        if result or not opt.repeat:
            return result
        pause = cfg["capture"]["repeat_pause_s"]
        start_at = time.monotonic() + pause
        print(f"Next capture in {pause:g} s. Preparing radar...", flush=True)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except (OSError, ValueError, KeyError, TypeError) as err:
        sys.exit(str(err))
