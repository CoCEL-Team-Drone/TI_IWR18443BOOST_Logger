"""Validate the editable configuration before opening hardware."""
import ipaddress
import math
import posixpath
from pathlib import Path
import tomllib


def load(path):
    with Path(path).open("rb") as stream:
        cfg = tomllib.load(stream)
    c, r, d, f = (cfg[k] for k in ("capture", "radar", "dca", "fc"))

    def integer(section, key, low, high):
        v = section[key]
        if type(v) is not int or not low <= v <= high:
            raise ValueError(f"{key} must be an integer from {low} to {high}")

    def number(section, key, positive=False):
        v = section[key]
        if type(v) not in (float, int) or not math.isfinite(v) or (positive and v <= 0):
            raise ValueError(f"Invalid {key}: {v!r}")

    def serial_device(section, key, label):
        name = section.get(key)
        if not isinstance(name, str) or not name.startswith("/") or "\0" in name:
            raise ValueError(f"{label} must be an absolute Linux serial device path")
        return posixpath.normpath(name)

    if c["trigger"] not in ("software", "hardware"):
        raise ValueError("capture.trigger must be software or hardware")
    c.setdefault("timer_delay_s", 90)
    number(c, "timer_delay_s")
    if c["timer_delay_s"] < 0:
        raise ValueError("capture.timer_delay_s must be nonnegative")
    c.setdefault("repeat_pause_s", 30)
    number(c, "repeat_pause_s")
    if c["repeat_pause_s"] < 0:
        raise ValueError("capture.repeat_pause_s must be nonnegative")
    c.setdefault("staging_dir", "")
    if not isinstance(c["staging_dir"], str) or "\0" in c["staging_dir"] or (
        c["staging_dir"] and not posixpath.isabs(c["staging_dir"])
    ):
        raise ValueError("capture.staging_dir must be empty or an absolute Linux path")
    integer(c, "frames", 1, 65535)
    c.setdefault("flush_frames", 0)
    integer(c, "flush_frames", 0, 1)
    if c["frames"] + c["flush_frames"] > 65535:
        raise ValueError("The total number of sensor frames must be at most 65535")
    integer(c, "loops_per_frame", 1, 255)
    for key in ("frame_period_ms", "drain_timeout_s"):
        number(c, key, True)
    xds_port = serial_device(r, "serial_port", "radar.serial_port")
    r.setdefault("firmware_dir", "firmware")
    r.setdefault("ftdi_serial", "")
    if not isinstance(r["firmware_dir"], str) or not r["firmware_dir"].strip():
        raise ValueError("radar.firmware_dir must name the directory containing the shared radar firmware pair")
    if not isinstance(r["ftdi_serial"], str):
        raise ValueError("radar.ftdi_serial must be a string")
    integer(r, "rx_mask", 1, 15)
    r.setdefault("lvds_cp_cq", False)
    if type(r["lvds_cp_cq"]) is not bool or (r["lvds_cp_cq"] and r["rx_mask"] != 15):
        raise ValueError("radar.lvds_cp_cq must be a boolean; this CP/CQ layout requires all four RX channels")
    integer(r, "tx_mask", 1, 7)
    masks = r["chirp_tx_masks"]
    if not isinstance(masks, list) or not 1 <= len(masks) <= 512 or any(
        type(m) is not int or not 1 <= m <= 7 or m & ~r["tx_mask"] for m in masks
    ):
        raise ValueError("chirp_tx_masks must select enabled transmitters for each chirp")
    integer(r, "samples", 2, 65535)
    integer(r, "sample_rate_ksps", 1, 65535)
    integer(r, "rx_gain_db", 0, 255)
    for key in ("start_ghz", "slope_mhz_us", "idle_us", "adc_start_us", "ramp_end_us", "tx_start_us"):
        number(r, key)
    window_end = r["adc_start_us"] + r["samples"] * 1000 / r["sample_rate_ksps"]
    if min(r["idle_us"], r["adc_start_us"]) < 0 or window_end > r["ramp_end_us"] + 1e-9:
        raise ValueError("ADC sampling window must fit inside the ramp")
    active_ms = len(masks) * c["loops_per_frame"] * (r["idle_us"] + r["ramp_end_us"]) / 1000
    if c["frame_period_ms"] <= active_ms:
        raise ValueError(f"frame_period_ms must exceed the active chirps ({active_ms:g} ms)")
    for key in ("host_ip", "board_ip"):
        ipaddress.IPv4Address(d[key])
    for key in ("control_port", "data_port"):
        integer(d, key, 1, 65535)
    if d["control_port"] == d["data_port"] or d["host_ip"] == d["board_ip"]:
        raise ValueError("DCA host/board addresses and control/data ports must be distinct")
    integer(d, "packet_delay_us", 5, 500)
    integer(d, "receive_buffer_mib", 1, 512)
    d.setdefault("no_lvds_timeout_s", 0)
    integer(d, "no_lvds_timeout_s", 0, 255)
    integer(f, "baud", 1, 4000000)
    for key in ("enabled", "ack_when_hardware_ready"):
        if type(f[key]) is not bool:
            raise ValueError(f"fc.{key} must be true or false")
    if f["enabled"]:
        fc_port = serial_device(f, "port", "fc.port")
        if posixpath.realpath(fc_port) == posixpath.realpath(xds_port):
            raise ValueError("FC and XDS110 must use different serial ports")
    return cfg


def frame_bytes(cfg):
    r, c = cfg["radar"], cfg["capture"]
    return r["samples"] * r["rx_mask"].bit_count() * 4 * len(r["chirp_tx_masks"]) * c["loops_per_frame"]
