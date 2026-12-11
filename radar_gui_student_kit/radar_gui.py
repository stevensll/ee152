#!/usr/bin/env python3
"""
Feather Radar ADC Streamer GUI
==============================

Live plot, start/stop, sample-rate control, channel selection (A0 / A1 /
Both), and CSV logging for the Feather M4 ADC streamer firmware.

Requires:
    pip install pyserial pyqt6 pyqtgraph numpy

Usage:
    python radar_gui.py
"""

from __future__ import annotations

import csv
import datetime
import os
import socket
import struct
import sys
import time
from collections import deque
from dataclasses import dataclass
from threading import Event, Lock, Thread
from typing import Optional

import numpy as np
import pyqtgraph as pg
import serial
import serial.tools.list_ports
from PyQt6 import QtCore, QtGui, QtWidgets

try:
    import sounddevice as sd     # noqa: F401 - optional; enables Test Signal
    _HAVE_SOUNDDEVICE = True
except Exception:
    _HAVE_SOUNDDEVICE = False

try:
    import pyvisa                # noqa: F401 - optional; enables FieldFox SA tab
    _HAVE_PYVISA = True
except Exception:
    _HAVE_PYVISA = False

try:
    import hid                   # noqa: F401 - optional; enables PWR-8FS tab
    _HAVE_HID = True
except Exception:
    _HAVE_HID = False


# ----- Protocol constants (must match firmware) -----
SYNC0 = 0xAA
SYNC1 = 0x55
FRAME_LEN = 7                      # sync(2) + seq(2) + chan(1) + sample(2)
ADC_FULLSCALE = 4095               # 12-bit
ADC_VREF_V = 3.3                   # SAMD51 default reference

PLOT_SECONDS = 5.0                 # rolling window length
MAX_PLOT_POINTS = 20_000           # decimate display if buffer exceeds this
POST_RUN_VIEW_SAMPLES = 200        # fixed x-window shown after Stop
HIST_BINS = 128                    # histogram bin count (0..VREF)
FFT_MAX_PLOT_POINTS = 8_000        # decimate spectrum display above this
FFT_DB_FLOOR = -120.0              # avoid log(0); clamp very small mags

# Streaming FFT / waterfall parameters (user-adjustable on the tab).  Frame
# size + overlap drive the waterfall STFT; the window applies both to the
# waterfall frames and to the full-series FFT drawn at Stop (which always
# transforms the ENTIRE run, regardless of the frame size).
FFT_SIZES           = [256, 512, 1024, 2048, 4096, 8192, 16384, 32768, 65536]
FFT_DEFAULT_SIZE    = 4096
FFT_DEFAULT_OVERLAP = 50           # percent frame overlap in the waterfall
WF_DEFAULT_ROWS     = 200          # waterfall history depth (frames)


def _win_flattop(n: int) -> np.ndarray:
    """5-term flat-top window (Matlab flattopwin coefficients): ~0.02 dB
    scalloping loss - the right choice when reading tone amplitudes."""
    if n <= 1:
        return np.ones(max(n, 1))
    a = (0.21557895, 0.41663158, 0.277263158, 0.083578947, 0.006947368)
    k = np.arange(n) * (2.0 * np.pi / (n - 1))
    return sum(((-1.0) ** i) * ai * np.cos(i * k) for i, ai in enumerate(a))


FFT_WINDOWS = {
    "Hann":        np.hanning,
    "Hamming":     np.hamming,
    "Blackman":    np.blackman,
    "Flat-top":    _win_flattop,
    "Rectangular": np.ones,
}

CHAN_A0 = 0
CHAN_A1 = 1
CHAN_NAMES = {CHAN_A0: "A0", CHAN_A1: "A1"}
CHAN_COLORS = {CHAN_A0: "#4ec9b0", CHAN_A1: "#e5c07b"}

MODE_A0 = "A0"
MODE_A1 = "A1"
MODE_BOTH = "BOTH"

# Which channels are active in each mode
MODE_CHANS = {
    MODE_A0:   (CHAN_A0,),
    MODE_A1:   (CHAN_A1,),
    MODE_BOTH: (CHAN_A0, CHAN_A1),
}

# ----- Shield / I2C constants (must match firmware) -----
# MCP4728 DAC: 12-bit code, Vref = VDD, gain = 1x -> full-scale = VDD.
# On the Feather M4 Express the DAC's VDD is the board's 3.3 V regulated
# rail, so full-scale output is nominally 3.3 V.
# (If you switch the firmware to Vref = internal + gain = 2x, this becomes
# exactly 4.096 V and you can precision-calibrate against the internal ref.)
DAC_MAX_CODE = 4095
DAC_VMAX     = 3.3
# ADS1015 ADC: gain=1 -> full-scale ±4.096 V, displayed 0..VMAX for
# single-ended readings.
ADS_FULLSCALE_V = 4.096
NUM_DAC_CHANS   = 4
NUM_ADS_CHANS   = 4

# Feather M4 onboard ADC (SAMD51 via analogRead).  We expose A2..A5 because
# A0/A1 are used by the streaming ISR and can't be safely single-shot read.
M4_ADC_CHANS    = (2, 3, 4, 5)
M4_ADC_VREF_V   = 3.3        # VDDANA on Feather M4 Express


def _volts_to_dac_code(volts: float) -> int:
    v = max(0.0, min(DAC_VMAX, float(volts)))
    return int(round(v / DAC_VMAX * DAC_MAX_CODE))


# ============================================================================
# Radar-readout board channel map (from gui/adc_dac_map.md)
# ============================================================================
# Each "channel" is one MCP4728 source + INA181 current sensor + load path.
# The DAC voltage drives one end of the shunt; the ADS1015 reads the *load*
# side of the shunt (V_out); the INA181A3 (gain=100) amplifies the shunt
# voltage and drives an M4 Feather analog pin (I_load).
#
# I_load(A) = V_INA_out / (R_shunt * INA_GAIN)
# I_mA      = V_INA_out(mV) / (R_shunt * INA_GAIN)
INA_GAIN = 100.0            # INA181A3 output gain [V/V]


@dataclass(frozen=True)
class RadarChannel:
    idx:     int             # GUI channel index 0..3
    label:   str             # e.g. "Channel 0 — Pin 2 J17"
    dac_ch:  int             # MCP4728 VOUT<n>  (0..3)
    ads_ch:  int             # ADS1015 AIN<n>   (0..3)
    m4_ch:   int             # Feather A<n>     (2..5)
    r_shunt: float           # ohms

    @property
    def i_max_ma(self) -> float:
        # Max current the INA can report before its output saturates at
        # ~VDDANA (3.3 V).  Used to scale the current progress bar.
        return M4_ADC_VREF_V * 1000.0 / (self.r_shunt * INA_GAIN)


# All channels default to the 1 Ω (current-sensing) shunt; use the per-
# channel Sense-R checkbox on the ADC/DAC tab for boards fitted with 100 Ω.
RADAR_CHANNELS: tuple[RadarChannel, ...] = (
    RadarChannel(0, "Channel 0 — Pin 2 J17", dac_ch=0, ads_ch=2, m4_ch=2, r_shunt=1.0),
    RadarChannel(1, "Channel 1 — Pin 3 J17", dac_ch=1, ads_ch=3, m4_ch=3, r_shunt=1.0),
    RadarChannel(2, "Channel 2 — Pin 2 J18", dac_ch=2, ads_ch=0, m4_ch=4, r_shunt=1.0),
    RadarChannel(3, "Channel 3 — Pin 3 J18", dac_ch=3, ads_ch=1, m4_ch=5, r_shunt=1.0),
)
# Reverse lookups used when routing device responses back to a GUI channel.
ADS_CH_TO_IDX = {c.ads_ch: c.idx for c in RADAR_CHANNELS}
M4_CH_TO_IDX  = {c.m4_ch:  c.idx for c in RADAR_CHANNELS}


# ============================================================================
# Serial reader thread
# ============================================================================
@dataclass
class Sample:
    seq: int
    chan: int
    value: int
    t: float                       # host wall-clock timestamp (s)
    # Unwrapped per-channel sample index, reconstructed from the firmware's
    # 16-bit seq.  Serial data arrives in USB bursts, so t is useless as a
    # per-sample time axis (hundreds of samples share one arrival time);
    # idx / sample_rate gives the true uniform sample spacing, and because
    # it advances by the seq delta it stays correct across dropped frames.
    idx: int = 0


class SerialReader(Thread):
    """Background thread: reads bytes, parses 7-byte binary frames, pushes
    Samples onto a deque.  Status lines (ASCII, ending in \\n) are forwarded
    to a Qt signal via the controller."""

    def __init__(self, port: serial.Serial, sample_q: deque,
                 status_cb, dropped_cb):
        super().__init__(daemon=True)
        self.port = port
        self.sample_q = sample_q
        self.status_cb = status_cb     # callable(str)
        self.dropped_cb = dropped_cb   # callable(chan:int, n:int)
        self.stop_evt = Event()
        self._last_seq: dict[int, Optional[int]] = {CHAN_A0: None, CHAN_A1: None}
        self._idx: dict[int, int] = {CHAN_A0: 0, CHAN_A1: 0}

    def run(self):
        buf = bytearray()
        ascii_buf = bytearray()
        while not self.stop_evt.is_set():
            try:
                chunk = self.port.read(4096)
            except (serial.SerialException, OSError) as e:
                self.status_cb(f"serial error: {e}")
                return
            if not chunk:
                continue

            buf.extend(chunk)

            # Parse frames; anything that isn't a frame is probably an ASCII
            # status line.  We scan for the sync pattern and treat bytes
            # before it as ASCII.
            i = 0
            while i < len(buf):
                if (i + FRAME_LEN <= len(buf)
                        and buf[i] == SYNC0 and buf[i + 1] == SYNC1):
                    if ascii_buf:
                        self._flush_ascii(ascii_buf)
                        ascii_buf.clear()
                    seq, chan, val = struct.unpack_from("<HBH", buf, i + 2)
                    self._handle_sample(seq, chan, val)
                    i += FRAME_LEN
                else:
                    ascii_buf.append(buf[i])
                    if buf[i] == 0x0A:           # newline -> deliver line
                        self._flush_ascii(ascii_buf)
                        ascii_buf.clear()
                    i += 1
            del buf[:i]

    def reset_seq(self):
        self._last_seq[CHAN_A0] = None
        self._last_seq[CHAN_A1] = None
        self._idx[CHAN_A0] = 0
        self._idx[CHAN_A1] = 0

    def _flush_ascii(self, b: bytearray):
        try:
            text = b.decode("utf-8", errors="replace").strip()
        except Exception:
            return
        if text:
            self.status_cb(text)

    def _handle_sample(self, seq: int, chan: int, val: int):
        if chan not in (CHAN_A0, CHAN_A1):
            return                       # ignore unknown channels
        last = self._last_seq[chan]
        if last is None:
            self._idx[chan] = 0
        else:
            delta = (seq - last) & 0xFFFF
            if delta == 0 or delta >= 0x8000:
                delta = 1              # duplicate/retrograde seq: treat as next
            elif delta > 1:
                self.dropped_cb(chan, delta - 1)
            self._idx[chan] += delta
        self._last_seq[chan] = seq
        self.sample_q.append(Sample(seq=seq, chan=chan, value=val,
                                    t=time.monotonic(),
                                    idx=self._idx[chan]))

    def stop(self):
        self.stop_evt.set()


# ============================================================================
# Per-channel plot data
# ============================================================================
class ChannelBuffers:
    def __init__(self):
        self.t: deque[float] = deque(maxlen=200_000)
        self.v: deque[float] = deque(maxlen=200_000)
        # Full raw-value log for the current run - fuels the histogram.  The
        # rolling t/v deques above only hold PLOT_SECONDS of data.
        self.all_raws: list[int] = []
        self.total_received: int = 0
        self.dropped: int = 0
        self.last_v: Optional[float] = None
        self.last_raw: Optional[int] = None

    def clear(self):
        self.t.clear()
        self.v.clear()
        self.all_raws = []
        self.total_received = 0
        self.dropped = 0
        self.last_v = None
        self.last_raw = None


# ============================================================================
# FieldFox N9917A Spectrum Analyzer (SA mode)
# ============================================================================
# Mirrors the standalone gui/fieldfox_sa_gui.py; kept local so radar_gui stays
# a single-file drop-in.  Only the tkinter-free bits (SCPI wrapper + helpers)
# are duplicated - the Qt panel wrapping them lives in MainWindow.
FF_DEFAULT_IP        = "192.168.0.194"
FF_SCPI_PORT         = 5025
FF_DEFAULT_START_HZ  = 5.725e9   # ISM lower edge - project radar band
FF_DEFAULT_STOP_HZ   = 5.875e9   # ISM upper edge
FF_DEFAULT_RBW_HZ    = 30e3
FF_DEFAULT_VBW_HZ    = 30e3
FF_DEFAULT_POINTS    = 401
FF_DEFAULT_SWEEP_INT = 5.0       # seconds between continuous sweeps
FF_DEFAULT_DIR       = os.path.abspath("./sa_csv")

FF_BW_PRESETS_HZ = [
    1, 3, 10, 30, 100, 300,
    1_000, 3_000, 10_000, 30_000, 100_000, 300_000,
    1_000_000, 3_000_000,
]
FF_SWEEP_POINTS  = [101, 201, 401, 801, 1601, 4001, 10001]


def _ff_fmt_bw(hz: float) -> str:
    if hz >= 1e6:
        return f"{hz / 1e6:g} MHz"
    if hz >= 1e3:
        return f"{hz / 1e3:g} kHz"
    return f"{hz:g} Hz"


def _ff_parse_bw(text: str) -> float:
    """Accepts '30k', '30 kHz', '1M', '100', etc."""
    s = text.strip().replace(" ", "").lower()
    if not s:
        raise ValueError("empty bandwidth")
    if s.endswith("hz"):
        s = s[:-2]
    mult = 1.0
    if s.endswith("k"):
        mult, s = 1e3, s[:-1]
    elif s.endswith("m"):
        mult, s = 1e6, s[:-1]
    elif s.endswith("g"):
        mult, s = 1e9, s[:-1]
    return float(s) * mult


class FieldFoxSA:
    """Thin SCPI wrapper for the Keysight N9917A FieldFox in SA mode over raw
    socket (port 5025).  All public methods are guarded by an internal Lock -
    PyVISA resources are not thread-safe and the Qt UI thread and sweep worker
    would otherwise interleave on the same socket."""

    # Measured on an N9917A (fw A.08.19): a triggered full 2-port NA cycle
    # costs ~5 ms/point of instrument overhead on top of the IFBW dwell.
    NA_OVERHEAD_S_PER_PT = 0.005

    def __init__(self, ip: str, port: int = FF_SCPI_PORT, timeout_ms: int = 20000):
        self._ip = ip
        self._port = port
        self._timeout_ms = timeout_ms
        self.inst = self._open()
        self._lock = Lock()

    def _open(self):
        rm = pyvisa.ResourceManager("@py")
        inst = rm.open_resource(f"TCPIP0::{self._ip}::{self._port}::SOCKET")
        inst.read_termination  = "\n"
        inst.write_termination = "\n"
        inst.timeout = self._timeout_ms
        return inst

    def _reopen(self) -> None:
        """Resynchronise after a timeout.  Once a query times out, the
        instrument's late reply is still in the stream and every later
        query returns the PREVIOUS answer (off-by-one), which shows up as
        nonsense errors or stale/short trace reads.  On a raw socket the
        only reliable recovery is a fresh connection.  Caller must hold
        self._lock."""
        try: self.inst.close()
        except Exception: pass
        self.inst = self._open()

    def _triggered_sweep(self, est_s: float) -> None:
        """INIT:IMM + *OPC? with the socket timeout scaled to the expected
        sweep duration; on timeout, resync and raise a clear error.
        Caller must hold self._lock."""
        old_ms = self.inst.timeout
        self.inst.timeout = max(old_ms, int(est_s * 1000))
        try:
            for _attempt in range(5):
                self.inst.write("INIT:IMM")
                # A back-to-back trigger is occasionally refused with
                # -213 "Init ignored" while the previous measurement's
                # post-processing is still draining (seen on fw A.08.19
                # during repeated sweeps, and possible when a free-running
                # sweep was just stopped).  Without this check the stale
                # -213 surfaces on a later command and the sweep data
                # would be the PREVIOUS sweep's.  Re-arm after a pause.
                resp = self.inst.query("SYST:ERR?").strip()
                if resp.startswith("-213"):
                    self._drain_errors()
                    time.sleep(0.6)
                    continue
                self.inst.query("*OPC?")
                break
            else:
                raise RuntimeError(
                    "sweep trigger refused five times (-213 Init ignored) "
                    "— is another controller or the front panel driving "
                    "the instrument?")
        except pyvisa.errors.VisaIOError:
            self._reopen()
            raise RuntimeError(
                f"sweep did not finish within {max(old_ms / 1000, est_s):.0f} s "
                "— connection re-synchronised; sweep again (or widen the "
                "IFBW / reduce points)")
        finally:
            self.inst.timeout = old_ms

    def resume_continuous(self) -> None:
        """Let the instrument free-run again (front panel live).  Used
        after a GUI single sweep has collected its data; the next GUI
        sweep's select_XX_mode() puts it back in triggered hold."""
        with self._lock:
            self.inst.write("INIT:CONT ON")
            self.inst.query("*OPC?")

    def restore_front_panel(self) -> None:
        """Hand the instrument back to front-panel use: continuous sweep
        on, and (in NA mode) the full four-trace layout.  Called at
        disconnect so a GUI session doesn't leave the display frozen in
        hold or showing only the trace subset of the last sweep."""
        with self._lock:
            mode = self.inst.query("INST:SEL?").strip().strip('"').upper()
            if mode == "NA":
                self.inst.write("CALC:PAR:COUN 4")
                for i, s in enumerate(("S11", "S21", "S12", "S22"), start=1):
                    self.inst.write(f"CALC:PAR{i}:DEF {s}")
            self.inst.write("INIT:CONT ON")
            self.inst.query("*OPC?")

    def close(self) -> None:
        with self._lock:
            try: self.inst.close()
            except Exception: pass

    def _drain_errors(self) -> None:
        for _ in range(16):
            resp = self.inst.query("SYST:ERR?").strip()
            if resp.startswith("+0") or resp.startswith("0,"):
                return

    def _write_checked(self, cmd: str) -> None:
        """Write SCPI and verify the error queue is clean.  Localises
        -102 / -113 to the exact command that tripped them rather than
        surfacing them on a much later query."""
        self.inst.write(cmd)
        resp = self.inst.query("SYST:ERR?").strip()
        code_str = resp.split(",", 1)[0].strip()
        try:
            code = int(code_str)
        except ValueError:
            code = 0
        if code != 0:
            raise RuntimeError(f"SCPI error {resp} while sending: {cmd!r}")

    def idn(self) -> str:
        with self._lock:
            return self.inst.query("*IDN?").strip()

    def select_sa_mode(self) -> None:
        with self._lock:
            self._drain_errors()
            current = self.inst.query("INST:SEL?").strip().strip('"').upper()
            if current != "SA":
                self._write_checked('INST:SEL "SA"')
                self.inst.query("*OPC?")
            self._write_checked("INIT:CONT OFF")   # we drive each sweep

    def configure(self, start_hz: float, stop_hz: float,
                  rbw_hz: Optional[float], vbw_hz: Optional[float],
                  points: int) -> None:
        with self._lock:
            self._drain_errors()
            # Scientific notation dodges a FieldFox parser quirk that rejects
            # long integer forms like 5875000000.000000 with error -102.
            self._write_checked(f"SENS:FREQ:STAR {start_hz:.6e}")
            self._write_checked(f"SENS:FREQ:STOP {stop_hz:.6e}")
            self._write_checked(f"SENS:SWE:POIN {int(points)}")
            if rbw_hz is None:
                self._write_checked("SENS:BAND:RES:AUTO ON")
            else:
                self._write_checked("SENS:BAND:RES:AUTO OFF")
                self._write_checked(f"SENS:BAND:RES {rbw_hz:.6e}")
            if vbw_hz is None:
                self._write_checked("SENS:BAND:VID:AUTO ON")
            else:
                self._write_checked("SENS:BAND:VID:AUTO OFF")
                self._write_checked(f"SENS:BAND:VID {vbw_hz:.6e}")
            self.inst.query("*OPC?")

    def read_actual(self) -> dict:
        with self._lock:
            return {
                "start_hz": float(self.inst.query("SENS:FREQ:STAR?")),
                "stop_hz":  float(self.inst.query("SENS:FREQ:STOP?")),
                "rbw_hz":   float(self.inst.query("SENS:BAND:RES?")),
                "vbw_hz":   float(self.inst.query("SENS:BAND:VID?")),
                "points":   int(float(self.inst.query("SENS:SWE:POIN?"))),
            }

    def sweep_once(self) -> tuple[np.ndarray, np.ndarray]:
        """Trigger one sweep and return (freq_Hz, amplitude_dBm).  Uses
        TRAC1:DATA? (trace index embedded in the header) - the
        space-separated TRACE:DATA? 1 form trips -102 on some FieldFox
        firmware."""
        with self._lock:
            start = float(self.inst.query("SENS:FREQ:STAR?"))
            stop  = float(self.inst.query("SENS:FREQ:STOP?"))
            n     = int(float(self.inst.query("SENS:SWE:POIN?")))
            try:
                rbw = float(self.inst.query("SENS:BAND:RES?"))
            except Exception:
                rbw = 30e3
            try:
                vbw = float(self.inst.query("SENS:BAND:VID?"))
            except Exception:
                vbw = rbw
            # SA sweep time scales with span/(RBW*VBW) - a narrow-RBW
            # sweep over a wide span runs a LONG time, and the old
            # points/RBW estimate cut those off mid-sweep with a timeout.
            # SENS:SWE:TIME? is no help: measured on an N9918A (A.08.19)
            # it reports 2 ms while the sweep actually takes 10+ s (the
            # FFT-mode acquisition time isn't in it).  So take the LARGER
            # of the instrument's report and swept-analyzer physics with
            # a generous factor - the estimate is only a timeout ceiling,
            # and the FieldFox's FFT mode finishing early costs nothing.
            try:
                t_query = float(self.inst.query("SENS:SWE:TIME?"))
            except Exception:
                t_query = 0.0
            span = max(stop - start, 1.0)
            t_formula = (3.0 * span
                         / (max(rbw, 1.0) * max(min(vbw, rbw), 1.0))
                         + n * 1e-3)
            t_sweep = max(t_query, t_formula)
            # Double plus slack, capped at 30 min so absurd settings fail
            # with a clear message instead of hanging for hours.
            est_s = min(2.0 * t_sweep + 15.0, 1800.0)
            self._triggered_sweep(est_s)
            raw = self.inst.query_ascii_values("TRAC1:DATA?")
        amp = np.asarray(raw, dtype=float)
        if amp.size != n:
            n = amp.size
        return np.linspace(start, stop, n), amp

    # ---- NA mode ---------------------------------------------------------
    # The FieldFox holds one instrument mode at a time (SA / NA / CAT / …),
    # so SA and NA tabs share this single class instance and each worker
    # calls the corresponding select_XX_mode() before configuring.
    def select_na_mode(self) -> None:
        with self._lock:
            self._drain_errors()
            current = self.inst.query("INST:SEL?").strip().strip('"').upper()
            if current != "NA":
                self._write_checked('INST:SEL "NA"')
                self.inst.query("*OPC?")
            self._write_checked("INIT:CONT OFF")

    def _user_cal_on(self) -> bool:
        """NA user-calibration state.  Caller must hold self._lock."""
        return self.inst.query("SENS:CORR:USER?").strip() in ("1", "+1")

    def configure_na(self, start_hz: float, stop_hz: float,
                     ifbw_hz: Optional[float], points: int,
                     traces: tuple[str, ...]) -> None:
        """Configure NA sweep. `traces` is any subset of ('S11','S21','S12',
        'S22') in the order they'll appear as CALC:PAR1..N.

        User-cal guard (verified on an N9917A, fw A.08.19): a stimulus
        outside the calibrated span flips SENS:CORR:USER to OFF, and the
        FieldFox does NOT turn it back on when the range returns inside
        the span - so one over-wide sweep would silently uncalibrate every
        sweep after it.  Once a user cal has been seen ON, this method
        re-asserts it after configuring, and refuses the configuration if
        the cal cannot be re-enabled (i.e. the requested range really is
        outside the calibrated span)."""
        with self._lock:
            self._drain_errors()
            if not getattr(self, "_want_user_cal", False):
                self._want_user_cal = self._user_cal_on()
            # Snapshot the stimulus so a refused configuration can be
            # rolled back - the FieldFox applies the new value BEFORE
            # queueing error 28, so without this the instrument would be
            # left half-configured with the cal off.
            prev = {
                "SENS:FREQ:STAR": self.inst.query("SENS:FREQ:STAR?").strip(),
                "SENS:FREQ:STOP": self.inst.query("SENS:FREQ:STOP?").strip(),
                "SENS:SWE:POIN":  self.inst.query("SENS:SWE:POIN?").strip(),
                "SENS:BWID":      self.inst.query("SENS:BWID?").strip(),
            }
            try:
                self._write_checked(f"SENS:FREQ:STAR {start_hz:.6e}")
                self._write_checked(f"SENS:FREQ:STOP {stop_hz:.6e}")
                self._write_checked(f"SENS:SWE:POIN {int(points)}")
                if ifbw_hz is not None:
                    # NA IF bandwidth is SENS:BWID (BandWIDth) - the
                    # SA-style SENS:BAND is a partial node in NA mode and
                    # returns -113.
                    self._write_checked(f"SENS:BWID {ifbw_hz:.6e}")
            except RuntimeError as e:
                if "calibrated range" not in str(e).lower():
                    raise
                # Error 28: the requested stimulus left the calibrated
                # span and the instrument disabled its user cal.  Put
                # everything back and re-enable the cal before failing.
                for cmd, val in prev.items():
                    self.inst.write(f"{cmd} {val}")
                self.inst.query("*OPC?")
                self._drain_errors()
                if self._want_user_cal:
                    self.inst.write("SENS:CORR:USER 1")
                    self.inst.query("*OPC?")
                    self._drain_errors()
                raise RuntimeError(
                    f"the requested sweep "
                    f"({start_hz / 1e9:.4f}-{stop_hz / 1e9:.4f} GHz) is "
                    "outside the FieldFox's user-calibrated span. The "
                    "previous settings and the calibration were restored; "
                    "nothing was swept. Keep start/stop inside the "
                    "calibrated range, or recalibrate the FieldFox for "
                    "this span.")
            n = max(1, min(4, len(traces)))
            self._write_checked(f"CALC:PAR:COUN {n}")
            for i, s in enumerate(traces[:n], start=1):
                self._write_checked(f'CALC:PAR{i}:DEF {s}')
            self.inst.query("*OPC?")
            if getattr(self, "_want_user_cal", False) \
                    and not self._user_cal_on():
                self.inst.write("SENS:CORR:USER 1")
                self.inst.query("*OPC?")
                self._drain_errors()
                if not self._user_cal_on():
                    raise RuntimeError(
                        f"the requested sweep "
                        f"({start_hz / 1e9:.4f}-{stop_hz / 1e9:.4f} GHz) is "
                        "outside the FieldFox's user-calibrated span, so "
                        "the instrument switched its user calibration OFF. "
                        "Keep start/stop inside the calibrated range, or "
                        "recalibrate the FieldFox for this span. (Nothing "
                        "was swept; fix the range and try again.)")

    def read_na_actual(self) -> dict:
        with self._lock:
            return {
                "start_hz": float(self.inst.query("SENS:FREQ:STAR?")),
                "stop_hz":  float(self.inst.query("SENS:FREQ:STOP?")),
                "ifbw_hz":  float(self.inst.query("SENS:BWID?")),
                "points":   int(float(self.inst.query("SENS:SWE:POIN?"))),
                "cal_on":   self._user_cal_on(),
            }

    def sweep_na_all(self, traces: tuple[str, ...]
                     ) -> tuple[np.ndarray, dict[str, np.ndarray]]:
        """Trigger one NA sweep and return (freq_Hz, {S-param: complex128
        array}) for each requested trace.  Uses CALC:DATA:SDATA? which
        returns interleaved Re,Im pairs for the currently selected trace.

        The *OPC? wait is given a timeout scaled to the configured sweep
        (a fixed 20 s cut off long sweeps mid-flight and desynchronised
        the socket, which came back as empty / stale traces), and a trace
        read that returns the wrong number of values now raises instead
        of being silently zero-padded into an 'empty' S-parameter."""
        raw_by_trace: dict[str, list[float]] = {}
        with self._lock:
            start = float(self.inst.query("SENS:FREQ:STAR?"))
            stop  = float(self.inst.query("SENS:FREQ:STOP?"))
            n     = int(float(self.inst.query("SENS:SWE:POIN?")))
            try:
                ifbw = float(self.inst.query("SENS:BWID?"))
            except Exception:
                ifbw = 10e3
            # Forward + reverse directions for a full 2-port, IFBW dwell
            # plus per-point overhead, plus slack.  Generous on purpose: a
            # late timeout costs one error; an early one costs the socket.
            est_s = 2.0 * n * (1.0 / max(ifbw, 1.0)
                               + self.NA_OVERHEAD_S_PER_PT) + 10.0
            self._triggered_sweep(est_s)
            for i, name in enumerate(traces, start=1):
                self._write_checked(f"CALC:PAR{i}:SEL")
                raw_by_trace[name] = self.inst.query_ascii_values(
                    "CALC:DATA:SDATA?")
        freq = np.linspace(start, stop, n)
        data: dict[str, np.ndarray] = {}
        for name, raw in raw_by_trace.items():
            arr = np.asarray(raw, dtype=float)
            if arr.size != 2 * n:
                raise RuntimeError(
                    f"{name}: incomplete trace read ({arr.size} values, "
                    f"expected {2 * n}) — sweep again")
            data[name] = (arr[0::2] + 1j * arr[1::2]).astype(np.complex128)
        return freq, data


# ----- Windfreak SynthUSB3 constants (API Guide v1.0a, HW v1 / FW v1) -----
SYNTH_FREQ_MIN_MHZ       = 12.5
SYNTH_FREQ_MAX_MHZ       = 6400.0
SYNTH_POW_MIN_DBM        = -50.0
SYNTH_POW_MAX_DBM        = 10.0
SYNTH_STEP_TIME_MIN_MS   = 0.25
SYNTH_STEP_TIME_MAX_MS   = 60000.0
SYNTH_REF_MIN_MHZ        = 10.0
SYNTH_REF_MAX_MHZ        = 100.0


class SynthUSB3:
    """Windfreak SynthUSB3 signal generator (12.5-6400 MHz) on USB CDC.

    Protocol (per the SynthUSB3 API Guide v1.0a):
      * Commands are case-sensitive ASCII sent WITHOUT any terminator;
        command + data must go in one write ("f1000.0", "W-10.00").
      * SET commands produce NO reply.  Queries are the command letter
        plus '?' ("f?", "W?", "E?"), or a bare letter for the read-only
        ones ('p' lock, 'V' cal ok, 'z' temperature, '+' model,
        '-' serial).  Replies are terminated with '\\n'.
      * Baud rate / framing are don't-cares (full-speed USB CDC).
      * Multiple commands may be chained in one packet ("l100u200s1").

    All access is serialised with a lock; methods raise RuntimeError on a
    missing reply so the GUI can treat it as a lost device."""

    def __init__(self, port: Optional[str], timeout_s: float = 1.0,
                 ser: Optional[object] = None):
        # `ser` injection lets tests run the driver against a fake port.
        if ser is not None:
            self._ser = ser
        else:
            self._ser = serial.Serial(port, baudrate=115200,
                                      timeout=timeout_s)
        self._lock = Lock()

    def close(self) -> None:
        with self._lock:
            try: self._ser.close()
            except Exception: pass

    # -- low level ---------------------------------------------------------
    def send(self, cmd: str) -> None:
        """Write a SET command (no reply expected, no terminator)."""
        with self._lock:
            self._ser.reset_input_buffer()
            self._ser.write(cmd.encode("ascii"))

    def query(self, cmd: str) -> str:
        with self._lock:
            self._ser.reset_input_buffer()
            self._ser.write(cmd.encode("ascii"))
            raw = self._ser.read_until(b"\n")
        if not raw:
            raise RuntimeError(f"SynthUSB3: no reply to {cmd!r}")
        return raw.decode("ascii", errors="replace").strip()

    def _qfloat(self, cmd: str) -> float:
        text = self.query(cmd)
        try:
            return float(text)
        except ValueError:
            raise RuntimeError(f"SynthUSB3: unparseable reply to {cmd!r}: {text!r}")

    # -- identity ----------------------------------------------------------
    def idn(self) -> str:
        model = self.query("+")            # "SynthUSB3"
        sn = self.query("-")
        parts = [model, f"SN{sn}"]
        for label, q in (("FW", "v0"), ("HW", "v1")):
            try:
                parts.append(f"{label} {self.query(q)}")
            except RuntimeError:
                pass                        # version query optional
        return ", ".join(parts)

    # -- CW output ---------------------------------------------------------
    def get_freq_mhz(self) -> float:
        return self._qfloat("f?")

    def set_freq_mhz(self, mhz: float) -> float:
        if not (SYNTH_FREQ_MIN_MHZ <= mhz <= SYNTH_FREQ_MAX_MHZ):
            raise ValueError(
                f"{mhz:g} MHz outside {SYNTH_FREQ_MIN_MHZ:g}"
                f"-{SYNTH_FREQ_MAX_MHZ:g} MHz")
        self.send(f"f{mhz:.7f}")           # 0.1 Hz setting resolution
        return self.get_freq_mhz()

    def get_power_dbm(self) -> float:
        return self._qfloat("W?")

    def set_power_dbm(self, dbm: float) -> float:
        if not (SYNTH_POW_MIN_DBM <= dbm <= SYNTH_POW_MAX_DBM):
            raise ValueError(
                f"{dbm:g} dBm outside {SYNTH_POW_MIN_DBM:g}"
                f"..{SYNTH_POW_MAX_DBM:g} dBm")
        self.send(f"W{dbm:.2f}")
        return self.get_power_dbm()

    def get_rf(self) -> bool:
        """E = PLL/VCO/reference power; E0 is the clean 'output off'."""
        return self.query("E?").strip() == "1"

    def set_rf(self, on: bool) -> bool:
        self.send("E1" if on else "E0")    # takes ~20 ms to boot on E1
        return self.get_rf()

    # -- status ------------------------------------------------------------
    def lock_ok(self) -> bool:
        return self.query("p").strip() == "1"

    def cal_ok(self) -> bool:
        """1 after a freq/power set means the output was leveled."""
        return self.query("V").strip() == "1"

    def temperature_c(self) -> Optional[float]:
        try:
            return self._qfloat("z")
        except RuntimeError:
            return None                    # not present on all firmware

    # -- reference ---------------------------------------------------------
    def set_reference(self, internal: bool,
                      ext_mhz: Optional[float] = None) -> None:
        if internal:
            self.send("x1")
            return
        if ext_mhz is None:
            raise ValueError("external reference needs a frequency")
        if not (SYNTH_REF_MIN_MHZ <= ext_mhz <= SYNTH_REF_MAX_MHZ):
            raise ValueError(
                f"ref {ext_mhz:g} MHz outside {SYNTH_REF_MIN_MHZ:g}"
                f"-{SYNTH_REF_MAX_MHZ:g} MHz")
        self.send(f"x0*{ext_mhz:.3f}")

    # -- device-side linear sweep -----------------------------------------
    def sweep_configure(self, lower_mhz: float, upper_mhz: float,
                        step_mhz: float, step_time_ms: float,
                        pow_low_dbm: float, pow_high_dbm: float,
                        upward: bool = True) -> None:
        if not (SYNTH_FREQ_MIN_MHZ <= lower_mhz < upper_mhz
                <= SYNTH_FREQ_MAX_MHZ):
            raise ValueError("sweep range must satisfy "
                             f"{SYNTH_FREQ_MIN_MHZ:g} <= lower < upper <= "
                             f"{SYNTH_FREQ_MAX_MHZ:g} MHz")
        if not (0 < step_mhz <= (upper_mhz - lower_mhz)):
            raise ValueError("step size must be > 0 and <= the sweep span")
        if not (SYNTH_STEP_TIME_MIN_MS <= step_time_ms
                <= SYNTH_STEP_TIME_MAX_MS):
            raise ValueError(f"step time outside {SYNTH_STEP_TIME_MIN_MS:g}"
                             f"-{SYNTH_STEP_TIME_MAX_MS:g} ms")
        for p in (pow_low_dbm, pow_high_dbm):
            if not (SYNTH_POW_MIN_DBM <= p <= SYNTH_POW_MAX_DBM):
                raise ValueError(f"sweep power {p:g} dBm out of range")
        # One packet: lower, upper, step, step time, power low/high,
        # direction, linear type.
        self.send(f"l{lower_mhz:.7f}u{upper_mhz:.7f}s{step_mhz:.7f}"
                  f"t{step_time_ms:.3f}[{pow_low_dbm:.2f}]{pow_high_dbm:.2f}"
                  f"^{1 if upward else 0}X0")

    def sweep_run(self, on: bool, continuous: bool = False) -> None:
        if on:
            self.send(f"c{1 if continuous else 0}g1")
        else:
            self.send("g0c0")


# ----- Mini-Circuits PWR-8FS USB power sensor -----
MCL_VID          = 0x20CE
MCL_PWR_PID      = 0x0011        # Mini-Circuits HID power sensor family
PWR_HID_LEN      = 64
PWR_CMD_POWER    = 102           # [102, freq_hi, freq_lo] -> ASCII dBm
PWR_CMD_TEMP     = 103
PWR_CMD_MODEL    = 104
PWR_CMD_SERIAL   = 105
PWR_FREQ_MIN_MHZ = 1             # PWR-8FS: 1 MHz - 8 GHz
PWR_FREQ_MAX_MHZ = 8000
PWR_POLL_MS      = 250           # readout update period


def list_pwr_sensors() -> list[dict]:
    """Mini-Circuits power sensors on USB: [{'path', 'product', 'serial'}].
    Empty if hidapi is missing or nothing is plugged in."""
    if not _HAVE_HID:
        return []
    out = []
    for d in hid.enumerate(MCL_VID, MCL_PWR_PID):
        out.append({
            "path": d.get("path"),
            "product": d.get("product_string") or "Mini-Circuits power sensor",
            "serial": d.get("serial_number") or "",
        })
    return out


class MclPowerSensor:
    """Mini-Circuits PWR-series USB power sensor (PWR-8FS: 1 MHz-8 GHz).

    Protocol (per Mini-Circuits Programming Manual 4 and its example
    code): 64-byte HID interrupt reports, byte 0 = command code; the
    reply echoes the code in byte 0.  Reading power sends
    [102, freq_MHz >> 8, freq_MHz & 0xFF] - the frequency rides along
    with every read so the sensor applies its cal factor - and the reply
    carries the power as NUL-terminated ASCII dBm in bytes 1..N.
    Model name / serial are codes 104 / 105.

    All access is serialised with a lock.  `dev` injection lets tests run
    the driver against a fake HID device."""

    def __init__(self, path: Optional[bytes] = None, timeout_ms: int = 1000,
                 dev: Optional[object] = None):
        self.timeout_ms = timeout_ms
        self._lock = Lock()
        if dev is not None:
            self._h = dev
        else:
            if not _HAVE_HID:
                raise RuntimeError(
                    "hidapi is not installed - run `pip install hidapi` "
                    "to enable the power sensor.")
            self._h = hid.device()
            if path is not None:
                self._h.open_path(path)
            else:
                self._h.open(MCL_VID, MCL_PWR_PID)
            self._h.set_nonblocking(False)

    def close(self) -> None:
        with self._lock:
            try:
                self._h.close()
            except Exception:
                pass

    def _query(self, code: int, payload: bytes = b"") -> bytes:
        """One interrupt transaction; returns the 63 data bytes after the
        echoed command code."""
        body = bytes([code]) + payload
        # hidapi wants report-id 0 first, then the 64 data bytes.
        frame = b"\x00" + body + b"\x00" * (PWR_HID_LEN - len(body))
        with self._lock:
            self._h.write(frame)
            reply = bytes(self._h.read(PWR_HID_LEN + 1, self.timeout_ms))
        if len(reply) == PWR_HID_LEN + 1 and reply[0] == 0:
            reply = reply[1:]            # some backends prepend report id
        if not reply:
            raise RuntimeError(f"power sensor: no reply to code {code}")
        if reply[0] != code:
            raise RuntimeError(
                f"power sensor: reply code {reply[0]} != {code}")
        return reply[1:]

    @staticmethod
    def _ascii(data: bytes) -> str:
        nul = data.find(b"\x00")
        if nul >= 0:
            data = data[:nul]
        return data.decode("ascii", errors="replace").strip()

    def model(self) -> str:
        return self._ascii(self._query(PWR_CMD_MODEL))

    def serial(self) -> str:
        return self._ascii(self._query(PWR_CMD_SERIAL))

    def idn(self) -> str:
        return f"{self.model()}, SN {self.serial()}"

    def read_power_dbm(self, freq_mhz: float) -> float:
        """One power reading with the sensor's cal factor applied at
        `freq_mhz` (clamped to the sensor's 1-8000 MHz range)."""
        f = int(round(min(max(freq_mhz, PWR_FREQ_MIN_MHZ),
                          PWR_FREQ_MAX_MHZ)))
        data = self._query(PWR_CMD_POWER, bytes([f >> 8, f & 0xFF]))
        text = self._ascii(data)
        try:
            return float(text)
        except ValueError:
            raise RuntimeError(
                f"power sensor: unparseable power reply {text!r}")

    def temperature_c(self) -> Optional[float]:
        """Sensor-head temperature; None if the firmware doesn't support
        the query or replies in an unexpected format."""
        try:
            return float(self._ascii(self._query(PWR_CMD_TEMP)))
        except (RuntimeError, ValueError):
            return None


def _ff_write_csv(path: str, freq_hz: np.ndarray, amp_dbm: np.ndarray,
                  settings: dict) -> str:
    n = len(freq_hz)
    peak_idx = int(np.argmax(amp_dbm)) if n else 0
    peak_f = float(freq_hz[peak_idx]) if n else 0.0
    peak_a = float(amp_dbm[peak_idx]) if n else 0.0
    with open(path, "w", encoding="utf-8", newline="") as f:
        f.write("# FieldFox N9917A spectrum capture\n")
        f.write(f"# Generated: {datetime.datetime.now().isoformat(timespec='seconds')}\n")
        f.write(f"# Start_Hz: {settings.get('start_hz', 0):.6f}\n")
        f.write(f"# Stop_Hz:  {settings.get('stop_hz', 0):.6f}\n")
        f.write(f"# RBW_Hz:   {settings.get('rbw_hz', 0):.6f}\n")
        f.write(f"# VBW_Hz:   {settings.get('vbw_hz', 0):.6f}\n")
        f.write(f"# Points:   {settings.get('points', n)}\n")
        f.write(f"# Peak:     {peak_a:.3f} dBm at {peak_f:.3f} Hz\n")
        f.write("frequency_Hz,amplitude_dBm\n")
        for i in range(n):
            f.write(f"{freq_hz[i]:.6f},{amp_dbm[i]:.4f}\n")
    return path


# ============================================================================
# DRO bias-tune constants
# ============================================================================
DRO_DEFAULT_TARGET_GHZ = 5.8
DRO_DEFAULT_TOL_MHZ    = 20.0
DRO_DEFAULT_STEPS      = 11
DRO_DEFAULT_SETTLE_MS  = 50
DRO_DEFAULT_FIXED_V    = 1.65    # mid-rail (safe default for the un-swept DAC)
DRO_MISSING_DBM        = -200.0  # "not measured yet" fill value for the heatmap


# ============================================================================
# FieldFox N9917A Network Analyzer (NA mode) constants
# ============================================================================
NA_DEFAULT_START_HZ  = 1.0e9     # covers full radar-readout DUT sweep
NA_DEFAULT_STOP_HZ   = 10.0e9
NA_DEFAULT_IFBW_HZ   = 10_000
NA_DEFAULT_POINTS    = 1601
NA_DEFAULT_SWEEP_INT = 2.0
NA_TRACES_ALL        = ("S11", "S21", "S12", "S22")
NA_IFBW_PRESETS_HZ   = [
    10, 30, 100, 300, 1_000, 3_000, 10_000, 30_000, 100_000,
]
NA_POINT_PRESETS     = [11, 51, 101, 201, 401, 801, 1601, 4001, 10001]
NA_TRACE_COLORS      = {
    "S11": "#4ec9b0",   # teal
    "S21": "#e5c07b",   # amber
    "S12": "#c586c0",   # magenta
    "S22": "#61afef",   # blue
}
# RADAR_CHANNELS indices whose DAC we expose on the NA tab for in-place
# bias tuning during S-parameter sweeps.  All channels default to 1 Ohm
# shunts (current sensing); the ADC/DAC tab's Sense-R checkbox switches
# any channel to 100 Ohm if that's what's physically fitted.
NA_BIAS_CHANNELS     = (0, 1, 2, 3)
NA_DAC_SETTLE_MS     = 50   # delay between DACW and the ADC read-back


# ============================================================================
# FieldFox Y-factor noise measurement constants
# ============================================================================
NOISE_DEFAULT_START_HZ = 1.0e9    # ENR cal table lower edge
NOISE_DEFAULT_STOP_HZ  = 10.0e9   # ENR cal table upper edge
NOISE_DEFAULT_RBW_HZ   = 1e6      # wide RBW: more noise power per point
NOISE_DEFAULT_VBW_HZ   = 1e3      # narrow VBW: video-average the trace
NOISE_DEFAULT_POINTS   = 401
NOISE_T0_K             = 290.0    # IEEE reference temperature T0
NOISE_DEFAULT_TCOLD_K  = 290.0    # noise-source physical temp, diode OFF
# Bench noise diode ENR calibration table: (freq_Hz, ENR_dB).  Shown on the
# noise tab as an editable table so a different diode's cal data can be
# typed in without touching code.
NOISE_DEFAULT_ENR = (
    (1e9, 5.43), (2e9, 5.35), (3e9, 5.32), (4e9, 5.25), (5e9, 5.21),
    (6e9, 5.15), (7e9, 5.06), (8e9, 5.18), (9e9, 5.29), (10e9, 5.22),
)


# ============================================================================
# Main window
# ============================================================================
class MainWindow(QtWidgets.QMainWindow):
    # FieldFox worker -> UI-thread signals.  Emitted from sweep worker threads
    # so all Qt widget updates happen on the main thread.
    ff_sweep_ready       = QtCore.pyqtSignal(object, object, dict, bool)  # freq, amp, actual, is_continuous
    ff_status_signal     = QtCore.pyqtSignal(str)
    ff_error_signal      = QtCore.pyqtSignal(str, str)                    # title, body
    ff_worker_finished   = QtCore.pyqtSignal(bool)                        # was_continuous

    # DRO bias-optimize worker -> UI-thread signals.
    dro_progress_signal  = QtCore.pyqtSignal(int, int)                    # done, total
    dro_point_signal     = QtCore.pyqtSignal(dict)                        # per-bias-point result
    dro_finished_signal  = QtCore.pyqtSignal(dict)                        # summary
    dro_error_signal     = QtCore.pyqtSignal(str, str)                    # title, body

    # FieldFox NA worker -> UI-thread signals.
    na_sweep_ready       = QtCore.pyqtSignal(object, object, dict, bool)  # freq, data_dict, actual, is_continuous
    na_status_signal     = QtCore.pyqtSignal(str)
    na_worker_finished   = QtCore.pyqtSignal(bool)                        # was_continuous

    # FieldFox noise (Y-factor) worker -> UI-thread signals.
    noise_sweep_ready     = QtCore.pyqtSignal(object, object, dict, bool)  # freq, amp, actual, is_hot
    noise_status_signal   = QtCore.pyqtSignal(str)
    noise_worker_finished = QtCore.pyqtSignal()

    # Connect-attempt workers -> UI thread.  First arg is the opened device
    # (None on failure); second is the IDN/payload on success or the error
    # message on failure.  Connecting off-thread keeps a wrong IP or a
    # wrong COM port from freezing the GUI for the duration of a timeout.
    ff_connect_done      = QtCore.pyqtSignal(object, object)
    synth_connect_done   = QtCore.pyqtSignal(object, object)
    pwr_connect_done     = QtCore.pyqtSignal(object, object)

    # Power-sensor reader thread -> UI: (t_monotonic, dBm, temp_C|None)
    pwr_reading          = QtCore.pyqtSignal(float, float, object)
    pwr_lost             = QtCore.pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("Feather Radar ADC")
        self.resize(1150, 720)

        # State
        self.ser: Optional[serial.Serial] = None
        self._ser_write_lock = Lock()   # serialises _send() across threads
        self.reader: Optional[SerialReader] = None
        self.sample_q: deque[Sample] = deque(maxlen=400_000)
        self.channels: dict[int, ChannelBuffers] = {
            CHAN_A0: ChannelBuffers(),
            CHAN_A1: ChannelBuffers(),
        }
        self.csv_writer: Optional[csv.writer] = None
        self.csv_file = None
        self.csv_path: Optional[str] = None
        self.t0: Optional[float] = None
        self.t_last: Optional[float] = None   # updated each drain; used by FFT rate estimate
        self.streaming = False
        self.mode: str = MODE_A0

        # Streaming waterfall (STFT) state.  _wf_pos indexes the next frame
        # start in all_raws; _wf_sig fingerprints (size, overlap, rows,
        # window, mode) so any parameter change rebuilds the waterfall from
        # the stored run instead of mixing frame geometries.
        self._wf_frames: deque[np.ndarray] = deque(maxlen=WF_DEFAULT_ROWS)
        self._wf_pos = 0
        self._wf_sig: Optional[tuple] = None

        # Shield-side chip presence flags, populated from the firmware boot
        # INFO line: "... bus=<0|1> ads=<0|1> dac=<0|1> skip=<0|1>".  Until we
        # hear from the device, assume nothing is present so the shield tab
        # doesn't offer controls that would just return "ERR no adc/dac".
        self.shield_bus     = False
        self.shield_ads_ok  = False
        self.shield_dac_ok  = False
        self.shield_skipped = False

        # Effective sense-resistor value per channel.  Defaults from the
        # board map (RADAR_CHANNELS) but overridable at runtime for each
        # channel via the 1 Ω/100 Ω checkbox on the ADC/DAC tab - lets a
        # student swap physical shunts on any channel without editing code.
        self.effective_r_shunt: dict[int, float] = {
            c.idx: c.r_shunt for c in RADAR_CHANNELS
        }

        # PC-sound-card IQ test signal state
        self._test_signal_active = False

        # FieldFox SA state
        self.ff: Optional[FieldFoxSA] = None
        self.ff_last_freq: Optional[np.ndarray] = None
        self.ff_last_amp: Optional[np.ndarray] = None
        self.ff_last_settings: dict = {}
        self.ff_peak_powers: list[float] = []
        self.ff_peak_freqs: list[float] = []
        self._ff_stop_event = Event()
        self._ff_worker: Optional[Thread] = None
        self._ff_continuous_worker: Optional[Thread] = None

        # DRO bias-optimize state
        self.dro_v0_arr: Optional[np.ndarray] = None
        self.dro_v1_arr: Optional[np.ndarray] = None
        self.dro_power_grid: Optional[np.ndarray] = None
        self.dro_freq_grid: Optional[np.ndarray] = None
        self.dro_last_summary: Optional[dict] = None
        self._dro_stop_event = Event()
        self._dro_worker: Optional[Thread] = None

        # FieldFox NA state (shares self.ff with the SA tab)
        self.na_last_freq: Optional[np.ndarray] = None
        self.na_last_data: Optional[dict] = None
        self.na_last_settings: dict = {}
        self._na_stop_event = Event()
        self._na_worker: Optional[Thread] = None
        self._na_continuous_worker: Optional[Thread] = None

        # FieldFox Y-factor noise state (shares self.ff with the SA/NA tabs)
        self.noise_cold_freq: Optional[np.ndarray] = None
        self.noise_cold_amp:  Optional[np.ndarray] = None
        self.noise_hot_freq:  Optional[np.ndarray] = None
        self.noise_hot_amp:   Optional[np.ndarray] = None
        self.noise_last_settings: dict = {}
        self._noise_worker: Optional[Thread] = None

        # Windfreak SynthUSB3 state
        self.synth: Optional[SynthUSB3] = None
        self._synth_sweeping = False

        # Connect-attempt state
        self._ff_conn_worker: Optional[Thread] = None
        self._synth_conn_worker: Optional[Thread] = None
        self._feather_verified = False

        # PWR-8FS power sensor state
        self.pwr: Optional[MclPowerSensor] = None
        self._pwr_conn_worker: Optional[Thread] = None
        self._pwr_reader: Optional[Thread] = None
        self._pwr_stop = Event()
        self._pwr_freq_mhz = 5800.0          # cal-comp freq, set from the tab
        self._pwr_t0: Optional[float] = None
        self._pwr_hist_t: deque[float] = deque(maxlen=4000)
        self._pwr_hist_dbm: deque[float] = deque(maxlen=4000)
        self._pwr_max_dbm: Optional[float] = None

        self._apply_dark_theme()
        self._build_ui()
        self.ff_sweep_ready.connect(self._ff_on_sweep_ready)
        self.ff_status_signal.connect(self._ff_set_status)
        self.ff_error_signal.connect(self._ff_show_error)
        self.ff_worker_finished.connect(self._ff_on_worker_finished)
        self.dro_progress_signal.connect(self._dro_on_progress)
        self.dro_point_signal.connect(self._dro_on_point)
        self.dro_finished_signal.connect(self._dro_on_finished)
        self.dro_error_signal.connect(self._ff_show_error)
        self.na_sweep_ready.connect(self._na_on_sweep_ready)
        self.na_status_signal.connect(self._na_set_status)
        self.na_worker_finished.connect(self._na_on_worker_finished)
        self.noise_sweep_ready.connect(self._noise_on_sweep_ready)
        self.noise_status_signal.connect(self._noise_set_status)
        self.noise_worker_finished.connect(self._noise_on_worker_finished)
        self.ff_connect_done.connect(self._on_ff_connect_done)
        self.synth_connect_done.connect(self._on_synth_connect_done)
        self.pwr_connect_done.connect(self._on_pwr_connect_done)
        self.pwr_reading.connect(self._on_pwr_reading)
        self.pwr_lost.connect(self._on_pwr_lost)
        self._refresh_ports()
        self._apply_mode_to_ui()

        # Plot update timer (30 Hz is plenty for visual)
        self.plot_timer = QtCore.QTimer(self)
        self.plot_timer.setInterval(33)
        self.plot_timer.timeout.connect(self._drain_and_update)
        self.plot_timer.start()

        # SynthUSB3 status poll timer (started on connect)
        self.synth_poll_timer = QtCore.QTimer(self)
        self.synth_poll_timer.setInterval(1000)
        self.synth_poll_timer.timeout.connect(self._synth_poll)

        # DAC live-apply: slider / spinbox edits are debounced into one
        # DACW burst (plus the automatic ADC read-back) once the user
        # pauses, so dragging a slider doesn't flood the serial link.
        self._dac_send_timer = QtCore.QTimer(self)
        self._dac_send_timer.setSingleShot(True)
        self._dac_send_timer.setInterval(200)
        self._dac_send_timer.timeout.connect(self._dac_autosend)

        # Feather connect verification: the port opening proves nothing
        # (any COM device opens); the firmware must answer PING within
        # this window or the connection is dropped with an explanation.
        self._feather_probe_timer = QtCore.QTimer(self)
        self._feather_probe_timer.setSingleShot(True)
        self._feather_probe_timer.setInterval(2500)
        self._feather_probe_timer.timeout.connect(self._feather_probe_timeout)

        # Stats timer
        self.stats_timer = QtCore.QTimer(self)
        self.stats_timer.setInterval(500)
        self.stats_timer.timeout.connect(self._update_stats)
        self.stats_timer.start()
        self._counts_at_last_stats: dict[int, int] = {CHAN_A0: 0, CHAN_A1: 0}
        self._last_stats_time = time.monotonic()

    # ---------------- UI ----------------
    def _apply_dark_theme(self):
        pg.setConfigOption("background", "#0f1419")
        pg.setConfigOption("foreground", "#c8d3df")
        pg.setConfigOption("antialias", True)
        QtWidgets.QApplication.instance().setStyle("Fusion")
        palette = QtGui.QPalette()
        palette.setColor(QtGui.QPalette.ColorRole.Window, QtGui.QColor("#0f1419"))
        palette.setColor(QtGui.QPalette.ColorRole.WindowText, QtGui.QColor("#d8e0ea"))
        palette.setColor(QtGui.QPalette.ColorRole.Base, QtGui.QColor("#161c24"))
        palette.setColor(QtGui.QPalette.ColorRole.AlternateBase, QtGui.QColor("#1a2129"))
        palette.setColor(QtGui.QPalette.ColorRole.Text, QtGui.QColor("#d8e0ea"))
        palette.setColor(QtGui.QPalette.ColorRole.Button, QtGui.QColor("#1a2129"))
        palette.setColor(QtGui.QPalette.ColorRole.ButtonText, QtGui.QColor("#d8e0ea"))
        palette.setColor(QtGui.QPalette.ColorRole.Highlight, QtGui.QColor("#4ec9b0"))
        palette.setColor(QtGui.QPalette.ColorRole.HighlightedText, QtGui.QColor("#0f1419"))
        QtWidgets.QApplication.instance().setPalette(palette)
        self.setStyleSheet("""
            QGroupBox {
                border: 1px solid #2a333d; border-radius: 4px;
                margin-top: 10px; padding-top: 14px;
                font-weight: 600; color: #8fa2b8;
            }
            QGroupBox::title { left: 10px; padding: 0 6px; }
            QPushButton {
                background: #1f2731; border: 1px solid #2f3a47;
                padding: 6px 12px; border-radius: 3px; color: #d8e0ea;
            }
            QPushButton:hover { background: #283340; border-color: #4ec9b0; }
            QPushButton:pressed { background: #4ec9b0; color: #0f1419; }
            QPushButton:disabled { color: #4a5562; border-color: #1f2731; }
            QPushButton#startBtn { color: #4ec9b0; border-color: #4ec9b0; }
            QPushButton#stopBtn  { color: #e06c75; border-color: #e06c75; }
            QLineEdit, QComboBox, QSpinBox {
                background: #161c24; border: 1px solid #2a333d;
                padding: 4px 6px; border-radius: 3px; color: #d8e0ea;
            }
            QLineEdit:focus, QComboBox:focus, QSpinBox:focus {
                border-color: #4ec9b0;
            }
            QRadioButton { color: #d8e0ea; padding: 2px 4px; }
            QRadioButton::indicator { width: 13px; height: 13px; }
            QPushButton#synthRfBtn { font-size: 12pt; font-weight: 700; padding: 10px; }
            QPushButton#synthRfBtn:checked {
                background: #7a1f28; border-color: #e06c75; color: #ffdede;
            }
            QStatusBar { background: #0a0e12; color: #8fa2b8; }
            QPlainTextEdit {
                background: #0a0e12; border: 1px solid #1f2731;
                color: #8fa2b8; font-family: "Menlo","Consolas",monospace;
            }
        """)

    def _build_ui(self):
        tabs = QtWidgets.QTabWidget()
        self.setCentralWidget(tabs)

        comm_tab = QtWidgets.QWidget()
        self._build_comm_tab(comm_tab)
        tabs.addTab(comm_tab, "Comm")

        stream_tab = QtWidgets.QWidget()
        self._build_streaming_tab(stream_tab)
        tabs.addTab(stream_tab, "Streaming")

        shield_tab = QtWidgets.QWidget()
        self._build_shield_tab(shield_tab)
        tabs.addTab(shield_tab, "ADC/DAC")

        fieldfox_tab = QtWidgets.QWidget()
        self._build_fieldfox_tab(fieldfox_tab)
        tabs.addTab(fieldfox_tab, "FieldFox SA")

        na_tab = QtWidgets.QWidget()
        self._build_na_tab(na_tab)
        tabs.addTab(na_tab, "FieldFox NA")

        noise_tab = QtWidgets.QWidget()
        self._build_noise_tab(noise_tab)
        tabs.addTab(noise_tab, "FF Noise")

        dro_tab = QtWidgets.QWidget()
        self._build_dro_tab(dro_tab)
        tabs.addTab(dro_tab, "DRO Tune")

        synth_tab = QtWidgets.QWidget()
        self._build_synth_tab(synth_tab)
        tabs.addTab(synth_tab, "SynthUSB3")

        pwr_tab = QtWidgets.QWidget()
        self._build_pwr_tab(pwr_tab)
        tabs.addTab(pwr_tab, "Power Sensor")

        self.statusBar().showMessage("Ready")
        self._set_streaming_ui(False, connected=False)
        self._set_shield_ui(connected=False)
        self._apply_shield_status(connected=False)

    def _build_comm_tab(self, parent: QtWidgets.QWidget):
        root = QtWidgets.QVBoxLayout(parent)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)
        mono = "font-family: 'Menlo','Consolas',monospace;"

        # Feather Connection group
        feather_conn = QtWidgets.QGroupBox("Feather Connection")
        fcl = QtWidgets.QGridLayout(feather_conn)
        self.port_combo = QtWidgets.QComboBox()
        self.port_combo.setMinimumWidth(220)
        refresh_btn = QtWidgets.QPushButton("↻")
        refresh_btn.setMaximumWidth(32)
        refresh_btn.clicked.connect(self._refresh_ports)
        self.connect_btn = QtWidgets.QPushButton("Connect")
        self.connect_btn.clicked.connect(self._toggle_connection)
        fcl.addWidget(QtWidgets.QLabel("Port:"), 0, 0)
        fcl.addWidget(self.port_combo,           0, 1)
        fcl.addWidget(refresh_btn,               0, 2)
        fcl.addWidget(self.connect_btn,          1, 0, 1, 3)
        root.addWidget(feather_conn)

        # FieldFox Connection group.  The IP/Connect/IDN widgets used to live
        # on the FieldFox SA tab; they were hoisted here so both instrument
        # connections are managed from one place.  Note we do NOT force the
        # instrument mode on connect - the SA and NA tabs each call
        # select_sa_mode() / select_na_mode() before their configure, so
        # whatever mode the FieldFox was in is preserved until the user acts
        # on a specific tab.
        ff_conn = QtWidgets.QGroupBox("FieldFox Connection")
        ffl = QtWidgets.QGridLayout(ff_conn)
        if _HAVE_PYVISA:
            self.ff_ip_edit = QtWidgets.QLineEdit(FF_DEFAULT_IP)
            self.ff_ip_edit.setMinimumWidth(180)
            self.ff_connect_btn = QtWidgets.QPushButton("Connect")
            self.ff_connect_btn.clicked.connect(self._ff_toggle_connect)
            self.ff_idn_lbl = QtWidgets.QLabel("(not connected)")
            self.ff_idn_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
            self.ff_idn_lbl.setWordWrap(True)
            ffl.addWidget(QtWidgets.QLabel("IP:"), 0, 0)
            ffl.addWidget(self.ff_ip_edit,         0, 1)
            ffl.addWidget(self.ff_connect_btn,     1, 0, 1, 2)
            ffl.addWidget(self.ff_idn_lbl,         2, 0, 1, 2)
        else:
            self.ff_ip_edit = None
            note = QtWidgets.QLabel(
                "pyvisa / pyvisa-py not installed.\n"
                "Run  `pip install pyvisa pyvisa-py`  to enable "
                "FieldFox connection.")
            note.setStyleSheet("color:#e06c75;")
            note.setWordWrap(True)
            ffl.addWidget(note, 0, 0)
        root.addWidget(ff_conn)

        # SynthUSB3 Connection group.  The synth enumerates as a USB CDC
        # serial port (often described as "Teensy" or "USB Serial Device");
        # the port list is shared with the Feather's and refreshed together.
        sy_conn = QtWidgets.QGroupBox("SynthUSB3 Connection")
        syl = QtWidgets.QGridLayout(sy_conn)
        self.synth_port_combo = QtWidgets.QComboBox()
        self.synth_port_combo.setMinimumWidth(220)
        sy_refresh_btn = QtWidgets.QPushButton("↻")
        sy_refresh_btn.setMaximumWidth(32)
        sy_refresh_btn.clicked.connect(self._refresh_ports)
        self.synth_connect_btn = QtWidgets.QPushButton("Connect")
        self.synth_connect_btn.clicked.connect(self._synth_toggle_connect)
        self.synth_idn_lbl = QtWidgets.QLabel("(not connected)")
        self.synth_idn_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.synth_idn_lbl.setWordWrap(True)
        syl.addWidget(QtWidgets.QLabel("Port:"), 0, 0)
        syl.addWidget(self.synth_port_combo,     0, 1)
        syl.addWidget(sy_refresh_btn,            0, 2)
        syl.addWidget(self.synth_connect_btn,    1, 0, 1, 3)
        syl.addWidget(self.synth_idn_lbl,        2, 0, 1, 3)
        root.addWidget(sy_conn)

        # PWR-8FS Power Sensor group.  Mini-Circuits sensors are USB HID
        # devices (like the RCDAT attenuators), not serial ports, so they
        # get their own enumerated list.
        pw_conn = QtWidgets.QGroupBox("PWR-8FS Power Sensor Connection")
        pwl = QtWidgets.QGridLayout(pw_conn)
        if _HAVE_HID:
            self.pwr_combo = QtWidgets.QComboBox()
            self.pwr_combo.setMinimumWidth(220)
            pw_refresh_btn = QtWidgets.QPushButton("↻")
            pw_refresh_btn.setMaximumWidth(32)
            pw_refresh_btn.clicked.connect(self._refresh_pwr_sensors)
            self.pwr_connect_btn = QtWidgets.QPushButton("Connect")
            self.pwr_connect_btn.clicked.connect(self._pwr_toggle_connect)
            self.pwr_idn_lbl = QtWidgets.QLabel("(not connected)")
            self.pwr_idn_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
            self.pwr_idn_lbl.setWordWrap(True)
            pwl.addWidget(QtWidgets.QLabel("Sensor:"), 0, 0)
            pwl.addWidget(self.pwr_combo,              0, 1)
            pwl.addWidget(pw_refresh_btn,              0, 2)
            pwl.addWidget(self.pwr_connect_btn,        1, 0, 1, 3)
            pwl.addWidget(self.pwr_idn_lbl,            2, 0, 1, 3)
        else:
            self.pwr_combo = None
            note = QtWidgets.QLabel(
                "hidapi not installed.\n"
                "Run  `pip install hidapi`  to enable the power sensor.")
            note.setStyleSheet("color:#e06c75;")
            note.setWordWrap(True)
            pwl.addWidget(note, 0, 0)
        root.addWidget(pw_conn)

        # Device messages console
        console_box = QtWidgets.QGroupBox("Device messages")
        cv = QtWidgets.QVBoxLayout(console_box)
        self.console = QtWidgets.QPlainTextEdit()
        self.console.setReadOnly(True)
        self.console.setMaximumBlockCount(500)
        cv.addWidget(self.console)
        root.addWidget(console_box, 1)

    def _build_streaming_tab(self, parent: QtWidgets.QWidget):
        root = QtWidgets.QHBoxLayout(parent)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        # -------- Left column: controls --------
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(10)
        root.addLayout(left, 0)

        # Channel group
        chan = QtWidgets.QGroupBox("Channel")
        chl = QtWidgets.QHBoxLayout(chan)
        self.rb_a0 = QtWidgets.QRadioButton("A0")
        self.rb_a1 = QtWidgets.QRadioButton("A1")
        self.rb_both = QtWidgets.QRadioButton("Both (I/Q)")
        self.rb_a0.setChecked(True)
        self.chan_group = QtWidgets.QButtonGroup(self)
        self.chan_group.addButton(self.rb_a0)
        self.chan_group.addButton(self.rb_a1)
        self.chan_group.addButton(self.rb_both)
        self.rb_a0.toggled.connect(lambda ok: ok and self._on_mode_selected(MODE_A0))
        self.rb_a1.toggled.connect(lambda ok: ok and self._on_mode_selected(MODE_A1))
        self.rb_both.toggled.connect(lambda ok: ok and self._on_mode_selected(MODE_BOTH))
        chl.addWidget(self.rb_a0)
        chl.addWidget(self.rb_a1)
        chl.addWidget(self.rb_both)
        chl.addStretch(1)
        left.addWidget(chan)

        # Acquisition group
        acq = QtWidgets.QGroupBox("Acquisition")
        al = QtWidgets.QGridLayout(acq)
        self.rate_spin = QtWidgets.QSpinBox()
        self.rate_spin.setRange(10, 50_000)
        self.rate_spin.setSingleStep(100)
        self.rate_spin.setValue(2000)
        self.rate_spin.setSuffix(" Hz")
        apply_rate_btn = QtWidgets.QPushButton("Apply")
        apply_rate_btn.clicked.connect(self._apply_rate)
        self.start_btn = QtWidgets.QPushButton("● Start")
        self.start_btn.setObjectName("startBtn")
        self.start_btn.clicked.connect(self._start_stream)
        self.stop_btn = QtWidgets.QPushButton("■ Stop")
        self.stop_btn.setObjectName("stopBtn")
        self.stop_btn.clicked.connect(self._stop_stream)
        al.addWidget(QtWidgets.QLabel("Sample rate:"), 0, 0)
        al.addWidget(self.rate_spin, 0, 1)
        al.addWidget(apply_rate_btn, 0, 2)
        al.addWidget(self.start_btn, 1, 0, 1, 3)
        al.addWidget(self.stop_btn, 2, 0, 1, 3)
        left.addWidget(acq)

        # FFT / waterfall parameters.  Frame size + overlap set the STFT
        # geometry of the waterfall pane; the window also shapes the
        # full-series FFT computed at Stop.  Changing any of them rebuilds
        # the waterfall from the stored run, so they can be tuned after a
        # capture as well as before one.
        fftg = QtWidgets.QGroupBox("FFT / Waterfall")
        fl = QtWidgets.QGridLayout(fftg)
        self.fft_size_combo = QtWidgets.QComboBox()
        for s in FFT_SIZES:
            self.fft_size_combo.addItem(f"{s:,}", s)
        self.fft_size_combo.setCurrentIndex(FFT_SIZES.index(FFT_DEFAULT_SIZE))
        self.fft_size_combo.setToolTip(
            "Samples per waterfall FFT frame.  The bottom FFT pane always "
            "transforms the entire time series, whatever is set here.")
        self.fft_window_combo = QtWidgets.QComboBox()
        self.fft_window_combo.addItems(list(FFT_WINDOWS))
        self.fft_window_combo.setCurrentText("Hann")
        self.fft_window_combo.setToolTip(
            "Window applied to the waterfall frames and the full-series "
            "FFT.  Flat-top for amplitude accuracy, Hann for general use.")
        self.fft_overlap_spin = QtWidgets.QSpinBox()
        self.fft_overlap_spin.setRange(0, 90)
        self.fft_overlap_spin.setValue(FFT_DEFAULT_OVERLAP)
        self.fft_overlap_spin.setSuffix(" %")
        self.fft_overlap_spin.setToolTip("Waterfall frame overlap.")
        self.wf_rows_spin = QtWidgets.QSpinBox()
        self.wf_rows_spin.setRange(50, 2000)
        self.wf_rows_spin.setValue(WF_DEFAULT_ROWS)
        self.wf_rows_spin.setToolTip("Waterfall history depth in frames.")
        fl.addWidget(QtWidgets.QLabel("Frame size:"), 0, 0)
        fl.addWidget(self.fft_size_combo,             0, 1)
        fl.addWidget(QtWidgets.QLabel("Window:"),     1, 0)
        fl.addWidget(self.fft_window_combo,           1, 1)
        fl.addWidget(QtWidgets.QLabel("Overlap:"),    2, 0)
        fl.addWidget(self.fft_overlap_spin,           2, 1)
        fl.addWidget(QtWidgets.QLabel("History:"),    3, 0)
        fl.addWidget(self.wf_rows_spin,               3, 1)
        self.fft_size_combo.currentIndexChanged.connect(self._wf_params_changed)
        self.fft_window_combo.currentIndexChanged.connect(self._wf_params_changed)
        self.fft_overlap_spin.valueChanged.connect(self._wf_params_changed)
        self.wf_rows_spin.valueChanged.connect(self._wf_params_changed)
        left.addWidget(fftg)

        # Test Signal group - drives an IQ pair out the PC sound card
        # (cos on Left, sin on Right) so A0/A1 can be validated end-to-end
        # via an external loopback path.  Forces BOTH mode and auto-stops
        # after the configured duration.
        test = QtWidgets.QGroupBox("IQ Test Signal (PC sound card)")
        tl = QtWidgets.QGridLayout(test)
        self.test_freq_spin = QtWidgets.QDoubleSpinBox()
        self.test_freq_spin.setRange(20.0, 20000.0)
        self.test_freq_spin.setDecimals(1)
        self.test_freq_spin.setValue(500.0)
        self.test_freq_spin.setSuffix(" Hz")
        self.test_dur_spin = QtWidgets.QDoubleSpinBox()
        self.test_dur_spin.setRange(0.5, 60.0)
        self.test_dur_spin.setDecimals(1)
        self.test_dur_spin.setSingleStep(0.5)
        self.test_dur_spin.setValue(10.0)
        self.test_dur_spin.setSuffix(" s")
        self.test_amp_spin = QtWidgets.QDoubleSpinBox()
        self.test_amp_spin.setRange(0.0, 1.0)
        self.test_amp_spin.setDecimals(2)
        self.test_amp_spin.setSingleStep(0.05)
        self.test_amp_spin.setValue(0.30)
        self.test_run_btn = QtWidgets.QPushButton("▶  Run IQ Test")
        self.test_run_btn.clicked.connect(self._run_iq_test)
        if not _HAVE_SOUNDDEVICE:
            self.test_run_btn.setEnabled(False)
            self.test_run_btn.setToolTip(
                "sounddevice not installed — run "
                "`pip install sounddevice` in this venv")
        tl.addWidget(QtWidgets.QLabel("Freq:"),      0, 0)
        tl.addWidget(self.test_freq_spin,            0, 1)
        tl.addWidget(QtWidgets.QLabel("Duration:"),  1, 0)
        tl.addWidget(self.test_dur_spin,             1, 1)
        tl.addWidget(QtWidgets.QLabel("Amplitude:"), 2, 0)
        tl.addWidget(self.test_amp_spin,             2, 1)
        tl.addWidget(self.test_run_btn,              3, 0, 1, 2)
        left.addWidget(test)

        # Logging group
        log = QtWidgets.QGroupBox("CSV Logging")
        ll = QtWidgets.QGridLayout(log)
        self.log_check = QtWidgets.QCheckBox("Log to CSV while streaming")
        self.log_path_edit = QtWidgets.QLineEdit()
        self.log_path_edit.setPlaceholderText("(no file selected)")
        self.log_path_edit.setReadOnly(True)
        browse_btn = QtWidgets.QPushButton("…")
        browse_btn.setMaximumWidth(32)
        browse_btn.clicked.connect(self._browse_csv)
        ll.addWidget(self.log_check, 0, 0, 1, 2)
        ll.addWidget(self.log_path_edit, 1, 0)
        ll.addWidget(browse_btn, 1, 1)
        left.addWidget(log)

        # Stats group - per-channel grid
        stats = QtWidgets.QGroupBox("Statistics")
        sg = QtWidgets.QGridLayout(stats)
        sg.setHorizontalSpacing(14)
        mono = "font-family: 'Menlo','Consolas',monospace;"

        hdr_a0 = QtWidgets.QLabel("A0")
        hdr_a1 = QtWidgets.QLabel("A1")
        hdr_a0.setStyleSheet(f"color:{CHAN_COLORS[CHAN_A0]}; font-weight:600;")
        hdr_a1.setStyleSheet(f"color:{CHAN_COLORS[CHAN_A1]}; font-weight:600;")
        sg.addWidget(QtWidgets.QLabel(""),   0, 0)
        sg.addWidget(hdr_a0,                 0, 1, alignment=QtCore.Qt.AlignmentFlag.AlignRight)
        sg.addWidget(hdr_a1,                 0, 2, alignment=QtCore.Qt.AlignmentFlag.AlignRight)

        self.lbl_rate    = {CHAN_A0: QtWidgets.QLabel("—"), CHAN_A1: QtWidgets.QLabel("—")}
        self.lbl_count   = {CHAN_A0: QtWidgets.QLabel("0"), CHAN_A1: QtWidgets.QLabel("0")}
        self.lbl_dropped = {CHAN_A0: QtWidgets.QLabel("0"), CHAN_A1: QtWidgets.QLabel("0")}
        self.lbl_last    = {CHAN_A0: QtWidgets.QLabel("—"), CHAN_A1: QtWidgets.QLabel("—")}

        rows = [
            ("Throughput:", self.lbl_rate),
            ("Samples:",    self.lbl_count),
            ("Dropped:",    self.lbl_dropped),
            ("Latest:",     self.lbl_last),
        ]
        for r, (label_text, labels) in enumerate(rows, start=1):
            sg.addWidget(QtWidgets.QLabel(label_text), r, 0)
            for c, chan in enumerate((CHAN_A0, CHAN_A1), start=1):
                lbl = labels[chan]
                lbl.setStyleSheet(f"color:{CHAN_COLORS[chan]}; {mono}")
                lbl.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight
                                 | QtCore.Qt.AlignmentFlag.AlignVCenter)
                sg.addWidget(lbl, r, c)
        sg.setColumnStretch(1, 1)
        sg.setColumnStretch(2, 1)
        left.addWidget(stats)

        left.addStretch(1)

        # -------- Right: plot --------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(0)
        root.addLayout(right, 1)

        title_row = QtWidgets.QHBoxLayout()
        self.title_lbl = QtWidgets.QLabel("ADC  ·  A0  ·  12-bit")
        self.title_lbl.setStyleSheet("color:#4ec9b0; font-size:14pt; font-weight:600; "
                                     "letter-spacing:1px;")
        subtitle = QtWidgets.QLabel("Live")
        subtitle.setStyleSheet("color:#5a6877; font-size:10pt; letter-spacing:2px;")
        title_row.addWidget(self.title_lbl)
        title_row.addStretch(1)
        title_row.addWidget(subtitle)
        right.addLayout(title_row)

        self.plot_widget = pg.PlotWidget()
        self.plot_widget.setLabel("left", "Voltage", units="V")
        self.plot_widget.setLabel("bottom", "Time", units="s")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.2)
        self.plot_widget.setYRange(0, ADC_VREF_V)
        self.plot_widget.setMouseEnabled(x=True, y=False)
        self.plot_widget.addLegend(offset=(-10, 10),
                                   labelTextColor="#c8d3df")
        # Samples drawn as individual points (no connecting line): with a
        # noisy or aliased input a line plot manufactures structure that
        # isn't in the data.
        self.curves = {
            CHAN_A0: self.plot_widget.plot(
                pen=None, symbol='o', symbolSize=3, symbolPen=None,
                symbolBrush=CHAN_COLORS[CHAN_A0],
                name="A0"),
            CHAN_A1: self.plot_widget.plot(
                pen=None, symbol='o', symbolSize=3, symbolPen=None,
                symbolBrush=CHAN_COLORS[CHAN_A1],
                name="A1"),
        }

        # Histogram pane - hidden until first Stop with data
        self.hist_widget = pg.PlotWidget()
        self.hist_widget.setLabel("left", "Count")
        self.hist_widget.setLabel("bottom", "Voltage", units="V")
        self.hist_widget.showGrid(x=True, y=True, alpha=0.2)
        self.hist_widget.setXRange(0, ADC_VREF_V)
        self.hist_widget.addLegend(offset=(-10, 10),
                                   labelTextColor="#c8d3df")
        self.hist_curves = {
            CHAN_A0: self.hist_widget.plot(
                pen=pg.mkPen(color=CHAN_COLORS[CHAN_A0], width=1.4),
                fillLevel=0,
                brush=pg.mkBrush(CHAN_COLORS[CHAN_A0] + "40"),
                name="A0"),
            CHAN_A1: self.hist_widget.plot(
                pen=pg.mkPen(color=CHAN_COLORS[CHAN_A1], width=1.4),
                fillLevel=0,
                brush=pg.mkBrush(CHAN_COLORS[CHAN_A1] + "40"),
                name="A1"),
        }
        self.hist_widget.setVisible(False)

        # FFT pane - also hidden until first Stop with data.  Lives beside
        # the histogram in a horizontal sub-splitter so both post-run views
        # share the bottom half of the plot area.
        self.fft_widget = pg.PlotWidget()
        self.fft_widget.setLabel("left", "Magnitude", units="dBV")
        self.fft_widget.setLabel("bottom", "Frequency", units="Hz")
        self.fft_widget.showGrid(x=True, y=True, alpha=0.2)
        self.fft_widget.addLegend(offset=(-10, 10),
                                  labelTextColor="#c8d3df")
        self.fft_curves = {
            CHAN_A0: self.fft_widget.plot(
                pen=pg.mkPen(color=CHAN_COLORS[CHAN_A0], width=1.2),
                name="A0"),
            CHAN_A1: self.fft_widget.plot(
                pen=pg.mkPen(color=CHAN_COLORS[CHAN_A1], width=1.2),
                name="A1"),
        }
        self.fft_widget.setVisible(False)

        analysis_splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        analysis_splitter.addWidget(self.hist_widget)
        analysis_splitter.addWidget(self.fft_widget)
        analysis_splitter.setSizes([400, 400])
        analysis_splitter.setChildrenCollapsible(False)

        # Waterfall page: live STFT of the stream, oldest retained frame at
        # the bottom, newest at the top.  Single-channel modes show a real
        # FFT (0..fs/2); BOTH mode shows the complex I/Q FFT (±fs/2), so a
        # Doppler shift's sign is visible.
        self.wf_plot = pg.PlotWidget()
        self.wf_plot.setLabel("bottom", "Frequency", units="Hz")
        self.wf_plot.setLabel("left", "Time (retained history)", units="s")
        self.wf_img = pg.ImageItem(axisOrder='row-major')
        try:
            self.wf_img.setColorMap(pg.colormap.get("viridis"))
        except Exception:
            pass    # Older pyqtgraph: fall back to default LUT.
        self.wf_plot.addItem(self.wf_img)

        self.analysis_tabs = QtWidgets.QTabWidget()
        self.analysis_tabs.addTab(analysis_splitter, "Histogram / FFT")
        self.analysis_tabs.addTab(self.wf_plot, "Waterfall")

        splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        splitter.addWidget(self.plot_widget)
        splitter.addWidget(self.analysis_tabs)
        splitter.setSizes([400, 400])      # equal top/bottom split
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 1)
        splitter.setChildrenCollapsible(False)
        right.addWidget(splitter, 1)

    # ---------------- Shield tab ----------------
    def _r_shunt(self, idx: int) -> float:
        """Current effective sense resistor for channel `idx` (ohms)."""
        return self.effective_r_shunt[idx]

    def _i_max_ma(self, idx: int) -> float:
        """Full-scale INA current for channel `idx` at the current R_shunt.
        Mirrors RadarChannel.i_max_ma but uses the live (mutable) value."""
        r = self._r_shunt(idx)
        return M4_ADC_VREF_V * 1000.0 / (r * INA_GAIN) if r > 0 else 0.0

    def _channel_title(self, idx: int) -> str:
        c = RADAR_CHANNELS[idx]
        r = self._r_shunt(idx)
        r_str = f"{int(r)}" if float(r).is_integer() else f"{r:g}"
        return (f"{c.label}   "
                f"[R_shunt = {r_str} Ω,   "
                f"I_max ≈ {self._i_max_ma(idx):.3f} mA]")

    def _refresh_channel_title(self, idx: int):
        box = self.chan_boxes.get(idx)
        if box is not None:
            box.setTitle(self._channel_title(idx))

    def _on_shunt_changed(self, idx: int, checked: bool):
        """Checkbox handler: checked → 1 Ω, unchecked → 100 Ω."""
        self.effective_r_shunt[idx] = 1.0 if checked else 100.0
        self._refresh_channel_title(idx)
        self._refresh_na_dac_row_label(idx)

    def _refresh_na_dac_row_label(self, idx: int):
        """Refresh the NA-tab DAC row label to show the current shunt value.
        No-op if the NA tab hasn't been built yet, or the channel isn't
        exposed on the NA tab's bias grid."""
        lbl = getattr(self, "na_dac_row_labels", {}).get(idx)
        if lbl is None:
            return
        c = RADAR_CHANNELS[idx]
        r = self._r_shunt(idx)
        r_str = f"{int(r)}" if float(r).is_integer() else f"{r:g}"
        lbl.setText(f"DAC{c.dac_ch} ({r_str} Ω):")

    def _build_shield_tab(self, parent: QtWidgets.QWidget):
        outer = QtWidgets.QHBoxLayout(parent)
        outer.setContentsMargins(10, 10, 10, 10)
        outer.setSpacing(10)
        left = QtWidgets.QWidget()
        root = QtWidgets.QVBoxLayout(left)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(10)
        outer.addWidget(left, 1)

        # -- Board reference image (upper right) --
        # Annotated board render so students can see which DAC nets land on
        # which PCB terminals: J18 pins 1-4 = GND, DAC2, DAC3, GND and
        # J17 pins 1-4 = GND, DAC0, DAC1, GND.
        img_box = QtWidgets.QGroupBox("Board DAC Terminals")
        ibl = QtWidgets.QVBoxLayout(img_box)
        board_lbl = QtWidgets.QLabel()
        here = os.path.dirname(os.path.abspath(__file__))
        for cand in (os.path.join(here, "radar_board.png"),
                     os.path.join(os.path.dirname(here), "radar_board.png")):
            pm = QtGui.QPixmap(cand)
            if not pm.isNull():
                # Rotate 90° CCW so the wide board render fills the tall
                # right-hand column (and the pin net labels read upright).
                pm = pm.transformed(
                    QtGui.QTransform().rotate(-90),
                    QtCore.Qt.TransformationMode.SmoothTransformation)
                board_lbl.setPixmap(pm.scaledToWidth(
                    420, QtCore.Qt.TransformationMode.SmoothTransformation))
                break
        else:
            board_lbl.setText("radar_board.png not found")
            board_lbl.setStyleSheet("color:#8fa2b8;")
        board_lbl.setToolTip(
            "J18 pins 1-4 (left to right): GND, DAC2, DAC3, GND\n"
            "J17 pins 1-4 (left to right): GND, DAC0, DAC1, GND")
        ibl.addWidget(board_lbl)
        img_col = QtWidgets.QVBoxLayout()
        img_col.addStretch(1)
        img_col.addWidget(img_box)
        img_col.addStretch(1)
        outer.addLayout(img_col)
        mono = "font-family: 'Menlo','Consolas',monospace;"

        # -- Chip presence banner --
        # Populated from the firmware boot INFO line; each pill turns
        # green/red based on the detected state.  Streaming is unaffected
        # either way - the pane only gates I2C-dependent controls.
        status_box = QtWidgets.QGroupBox("Shield Status")
        stl = QtWidgets.QHBoxLayout(status_box)
        self.shield_status_msg = QtWidgets.QLabel(
            "Waiting for device boot info…")
        self.shield_status_msg.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.shield_bus_pill = QtWidgets.QLabel("BUS")
        self.shield_ads_pill = QtWidgets.QLabel("ADS1015")
        self.shield_dac_pill = QtWidgets.QLabel("MCP4728")
        for pill in (self.shield_bus_pill,
                     self.shield_ads_pill,
                     self.shield_dac_pill):
            pill.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            pill.setMinimumWidth(90)
        stl.addWidget(self.shield_bus_pill)
        stl.addWidget(self.shield_ads_pill)
        stl.addWidget(self.shield_dac_pill)
        stl.addSpacing(12)
        stl.addWidget(self.shield_status_msg, 1)
        root.addWidget(status_box)

        # -- I2C Scan --
        scan_box = QtWidgets.QGroupBox("I2C Bus Scan")
        sl = QtWidgets.QVBoxLayout(scan_box)
        self.scan_btn = QtWidgets.QPushButton("Scan I2C Bus")
        self.scan_btn.clicked.connect(self._scan_i2c)
        self.scan_output = QtWidgets.QPlainTextEdit()
        self.scan_output.setReadOnly(True)
        self.scan_output.setMaximumBlockCount(50)
        self.scan_output.setFixedHeight(80)
        sl.addWidget(self.scan_btn)
        sl.addWidget(self.scan_output)
        root.addWidget(scan_box)

        # -- Per-channel groups (Channel 0..3, wired to the board map) --
        # Widget storage keyed by GUI channel index (0..3), not by chip pin.
        self.dac_sliders: dict[int, QtWidgets.QDoubleSpinBox]   = {}
        self.dac_scales:  dict[int, QtWidgets.QSlider]          = {}
        self.dac_labels:  dict[int, QtWidgets.QLabel]           = {}
        self.ads_bars:    dict[int, QtWidgets.QProgressBar]     = {}
        self.ads_labels:  dict[int, QtWidgets.QLabel]           = {}
        self.m4_bars:     dict[int, QtWidgets.QProgressBar]     = {}
        self.m4_labels:   dict[int, QtWidgets.QLabel]           = {}
        # Group-box + shunt-selector widgets, needed so we can retitle the
        # box when the user toggles the 1 Ω / 100 Ω selector on Ch 0/1.
        self.chan_boxes:   dict[int, QtWidgets.QGroupBox]       = {}
        self.shunt_checks: dict[int, QtWidgets.QCheckBox]       = {}

        # Which channels expose the runtime shunt selector on the UI.  All
        # four channels have identical INA181 + shunt topology and a
        # student may swap the physical shunt on any of them between 1 Ω
        # (current sensing) and 100 Ω (voltage sensing), so all four are
        # switchable.
        SHUNT_SELECTABLE_CHANNELS = (0, 1, 2, 3)

        for c in RADAR_CHANNELS:
            box = QtWidgets.QGroupBox(self._channel_title(c.idx))
            self.chan_boxes[c.idx] = box
            g   = QtWidgets.QGridLayout(box)
            g.setHorizontalSpacing(10)

            # Row 0: DAC set (slider + spinbox + code readout)
            g.addWidget(QtWidgets.QLabel(f"Set (DAC {c.dac_ch}):"), 0, 0)
            slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
            slider.setRange(0, DAC_MAX_CODE)
            slider.setValue(0)
            slider.setMinimumWidth(240)
            spin = QtWidgets.QDoubleSpinBox()
            spin.setRange(0.0, DAC_VMAX)
            spin.setDecimals(3)
            spin.setSingleStep(0.010)
            spin.setSuffix(" V")
            spin.setValue(0.0)
            code_lbl = QtWidgets.QLabel("code 0")
            code_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
            slider.valueChanged.connect(
                lambda code, sp=spin, cl=code_lbl, i=c.idx:
                    self._on_dac_slider_changed(code, sp, cl, i))
            spin.valueChanged.connect(
                lambda v, sl=slider, i=c.idx:
                    self._on_dac_spin_changed(v, sl, i))
            g.addWidget(slider,   0, 1)
            g.addWidget(spin,     0, 2)
            g.addWidget(code_lbl, 0, 3)

            # Row 1: V_out (ADS1015)
            g.addWidget(QtWidgets.QLabel(f"V_out (ADS {c.ads_ch}):"), 1, 0)
            v_bar = QtWidgets.QProgressBar()
            v_bar.setRange(0, int(ADS_FULLSCALE_V * 1000))       # 0..4096 mV
            v_bar.setValue(0)
            v_bar.setTextVisible(False)
            v_bar.setMinimumWidth(240)
            v_lbl = QtWidgets.QLabel("— V")
            v_lbl.setStyleSheet(f"color:#4ec9b0; {mono}")
            v_lbl.setMinimumWidth(100)
            g.addWidget(v_bar, 1, 1, 1, 2)
            g.addWidget(v_lbl, 1, 3)

            # Row 2: I_load (INA181 -> Feather M4 ADC), displayed in mA
            g.addWidget(QtWidgets.QLabel(f"I_load (M4 A{c.m4_ch}):"), 2, 0)
            i_bar = QtWidgets.QProgressBar()
            i_bar.setRange(0, 1000)                              # 0..100.0 % of I_max
            i_bar.setValue(0)
            i_bar.setTextVisible(False)
            i_bar.setMinimumWidth(240)
            i_lbl = QtWidgets.QLabel("— mA")
            i_lbl.setStyleSheet(f"color:#e5c07b; {mono}")
            i_lbl.setMinimumWidth(100)
            g.addWidget(i_bar, 2, 1, 1, 2)
            g.addWidget(i_lbl, 2, 3)

            # Row 3 (Ch 0 and Ch 1 only): sense-resistor selector.  A
            # QCheckBox toggles the effective R_shunt between the two
            # populated values on this board (1 Ω and 100 Ω).  Checked = 1 Ω;
            # unchecked = 100 Ω.  Initial state tracks the board-map default
            # so the current-mA readout is unchanged for a student who never
            # touches the checkbox.
            if c.idx in SHUNT_SELECTABLE_CHANNELS:
                g.addWidget(QtWidgets.QLabel("Sense R:"), 3, 0)
                shunt_cb = QtWidgets.QCheckBox("1 Ω (unchecked = 100 Ω)")
                shunt_cb.setChecked(self.effective_r_shunt[c.idx] == 1.0)
                shunt_cb.setToolTip(
                    "Match this to the physical shunt fitted on the board.\n"
                    "Wrong value scales I_load by 100× in either direction.")
                shunt_cb.toggled.connect(
                    lambda checked, idx=c.idx:
                        self._on_shunt_changed(idx, checked))
                g.addWidget(shunt_cb, 3, 1, 1, 3)
                self.shunt_checks[c.idx] = shunt_cb

            self.dac_sliders[c.idx] = spin
            self.dac_scales[c.idx]  = slider
            self.dac_labels[c.idx]  = code_lbl
            self.ads_bars[c.idx]    = v_bar
            self.ads_labels[c.idx]  = v_lbl
            self.m4_bars[c.idx]     = i_bar
            self.m4_labels[c.idx]   = i_lbl

            root.addWidget(box)

        # -- Shared actions across all four channels --
        actions = QtWidgets.QGroupBox("Actions")
        ah = QtWidgets.QHBoxLayout(actions)
        self.dac_write_btn = QtWidgets.QPushButton("Write All DACs")
        self.dac_write_btn.clicked.connect(self._write_dac)
        self.dac_zero_btn = QtWidgets.QPushButton("Zero All")
        self.dac_zero_btn.clicked.connect(self._zero_dac)
        self.adc_read_btn = QtWidgets.QPushButton("Read All ADCs")
        self.adc_read_btn.clicked.connect(self._read_all_adcs)
        self.auto_read_check = QtWidgets.QCheckBox("Auto-read (1 s)")
        self.auto_read_check.toggled.connect(self._toggle_auto_read)
        ah.addWidget(self.dac_write_btn)
        ah.addWidget(self.dac_zero_btn)
        ah.addSpacing(20)
        ah.addWidget(self.adc_read_btn)
        ah.addWidget(self.auto_read_check)
        ah.addStretch(1)
        root.addWidget(actions)

        # Alias kept for backward compat; the M4 read is now part of Read All.
        self.m4_read_btn = self.adc_read_btn

        root.addStretch(1)

        # Auto-read timer (created but not started)
        self.auto_read_timer = QtCore.QTimer(self)
        self.auto_read_timer.setInterval(1000)
        self.auto_read_timer.timeout.connect(self._read_all_adcs)

    def _on_dac_slider_changed(self, code: int,
                               spin: QtWidgets.QDoubleSpinBox,
                               code_lbl: QtWidgets.QLabel, idx: int):
        volts = code * (DAC_VMAX / DAC_MAX_CODE)
        # Block spin's signal to avoid re-triggering the slider.
        spin.blockSignals(True)
        spin.setValue(volts)
        spin.blockSignals(False)
        code_lbl.setText(f"code {code}")
        self._sync_na_dac_from_shield(idx)
        self._dac_send_timer.start()       # live-apply once the drag pauses

    def _on_dac_spin_changed(self, volts: float, slider: QtWidgets.QSlider,
                             idx: int):
        slider.setValue(_volts_to_dac_code(volts))
        # A sub-LSB spin edit doesn't move the slider (so no slider signal);
        # arm the live-apply and NA mirror here too.
        self._sync_na_dac_from_shield(idx)
        self._dac_send_timer.start()

    def _sync_na_dac_from_shield(self, idx: int):
        """Mirror a shield-tab DAC value into the NA tab's bias spin.
        Signals are blocked - the NA spin is a view here, not a source."""
        na_spin = getattr(self, "na_dac_spins", {}).get(idx)
        if na_spin is None:
            return                          # NA tab not built yet
        na_spin.blockSignals(True)
        na_spin.setValue(self.dac_sliders[idx].value())
        na_spin.blockSignals(False)

    def _on_na_dac_changed(self, idx: int, volts: float):
        """An NA-tab bias spin was edited: route it through the shield
        tab's spin so the whole live-apply chain runs (slider sync,
        debounced DACW burst, automatic ADC read-back) and both tabs
        stay in agreement."""
        self.dac_sliders[idx].setValue(volts)

    def _dac_autosend(self):
        # Same gate as the Write-All button: connected, DAC detected, not
        # streaming.  Writes all channels and triggers the ADC read-back.
        if self.dac_write_btn.isEnabled():
            self._write_dac()

    def _set_shield_ui(self, connected: bool):
        # Base rule: shield commands return ERR busy while streaming, so lock
        # the whole tab in that case.  When idle, gate each chip's controls on
        # whether the firmware boot flags said the chip was detected.
        base = connected and not self.streaming
        bus_ok = base and self.shield_bus and not self.shield_skipped
        dac_ok = base and self.shield_dac_ok
        ads_ok = base and self.shield_ads_ok

        self.scan_btn.setEnabled(bus_ok)
        self.dac_write_btn.setEnabled(dac_ok)
        self.dac_zero_btn.setEnabled(dac_ok)
        for w in list(self.dac_sliders.values()) + list(self.dac_scales.values()):
            w.setEnabled(dac_ok)
        # Read All fires ADCR (needs ADS) + MADCR (only needs M4).  Enable it
        # when the connection can service at least one of those - streaming
        # aside.  Same for Auto-read.
        any_adc = base and (self.shield_ads_ok or True)   # M4 always present
        self.adc_read_btn.setEnabled(any_adc)
        self.auto_read_check.setEnabled(any_adc)
        if not any_adc and self.auto_read_check.isChecked():
            self.auto_read_check.setChecked(False)

    _PILL_OK   = "background:#1e3a2b; color:#9adfaf; border:1px solid #2f6c47;"
    _PILL_BAD  = "background:#3a1e21; color:#e69ea3; border:1px solid #6c2f35;"
    _PILL_IDLE = "background:#1a2129; color:#5a6877; border:1px solid #2a333d;"

    def _apply_shield_status(self, connected: bool):
        radius = "padding:3px 8px; border-radius:10px; font-weight:600;"
        pills = [
            (self.shield_bus_pill, "BUS OK" if self.shield_bus else "BUS FAIL",
             self.shield_bus and not self.shield_skipped),
            (self.shield_ads_pill,
             "ADS1015" if self.shield_ads_ok else "ADS ---",
             self.shield_ads_ok),
            (self.shield_dac_pill,
             "MCP4728" if self.shield_dac_ok else "DAC ---",
             self.shield_dac_ok),
        ]
        for pill, text, ok in pills:
            pill.setText(text)
            if not connected:
                pill.setStyleSheet(self._PILL_IDLE + radius)
            else:
                pill.setStyleSheet((self._PILL_OK if ok else self._PILL_BAD)
                                   + radius)

        # Short human summary next to the pills.
        if not connected:
            msg = "Waiting for device boot info…"
        elif self.shield_skipped:
            msg = ("Firmware skipped I2C init (previous boot hung). "
                   "Unplug + replug the Feather after fixing the shield.")
        elif not self.shield_bus:
            msg = "I2C bus pre-flight failed — SDA/SCL stuck low. Shield disabled."
        elif not self.shield_ads_ok and not self.shield_dac_ok:
            msg = "Neither ADS1015 nor MCP4728 acked on the bus."
        elif not self.shield_ads_ok:
            msg = "ADS1015 not detected — ADC read disabled. DAC still available."
        elif not self.shield_dac_ok:
            msg = "MCP4728 not detected — DAC write disabled. ADC still available."
        else:
            msg = "Shield healthy."
        self.shield_status_msg.setText(msg)

    # -- Shield actions --
    def _scan_i2c(self):
        if not self.ser:
            return
        self.scan_output.setPlainText("Scanning…")
        self._send("I2CSCAN")

    def _write_dac(self):
        if not self.ser:
            return
        for c in RADAR_CHANNELS:
            code = _volts_to_dac_code(self.dac_sliders[c.idx].value())
            self._send(f"DACW {c.dac_ch} {code}")
        # Every DAC set is followed by an automatic ADC read-back (after a
        # short settle), so the displayed V_out / I_load always reflect
        # what was just written.
        QtCore.QTimer.singleShot(NA_DAC_SETTLE_MS, self._read_all_adcs)

    def _zero_dac(self):
        for spin in self.dac_sliders.values():
            spin.setValue(0.0)
        self._write_dac()
        # The setValue() calls above armed the live-apply debounce; the
        # zeros were just written explicitly, so cancel the duplicate.
        self._dac_send_timer.stop()

    def _read_all_adcs(self):
        # One shot across all channels for both the ADS1015 (V_out) and the
        # Feather M4 onboard ADC (I_load).  Responses land asynchronously and
        # route back to the correct GUI channel via ADS_CH_TO_IDX / M4_CH_TO_IDX.
        if not self.ser:
            return
        for c in RADAR_CHANNELS:
            self._send(f"ADCR {c.ads_ch}")
            self._send(f"MADCR {c.m4_ch}")

    def _toggle_auto_read(self, on: bool):
        if on:
            if self.ser and not self.streaming:
                self._read_all_adcs()             # kick off immediately
                self.auto_read_timer.start()
            else:
                self.auto_read_check.setChecked(False)
        else:
            self.auto_read_timer.stop()

    # -- Response parsing (called from _on_status) --
    def _handle_scan_response(self, line: str):
        # "SCAN"  or  "SCAN 48 60"
        parts = line.split()[1:]
        if not parts:
            text = "No I2C devices found."
        else:
            lines = [f"Found {len(parts)} device(s):"]
            for hex_addr in parts:
                try:
                    a = int(hex_addr, 16)
                    lines.append(f"  0x{a:02X} ({a})")
                except ValueError:
                    pass
            text = "\n".join(lines)
        self.scan_output.setPlainText(text)

    def _handle_adc_response(self, line: str):
        # "ADC <ads_ch> <mv>"   ->   route to the GUI channel whose ads_ch matches
        parts = line.split()
        if len(parts) != 3:
            return
        try:
            ads_ch = int(parts[1])
            mv     = int(parts[2])
        except ValueError:
            return
        idx = ADS_CH_TO_IDX.get(ads_ch)
        if idx is None:
            return
        volts = mv / 1000.0
        self.ads_bars[idx].setValue(
            max(0, min(int(ADS_FULLSCALE_V * 1000), mv)))
        self.ads_labels[idx].setText(f"{volts:.3f} V")
        # Mirror into the NA tab's slim readback if that widget exists.
        na_v_lbl = getattr(self, "na_ads_labels", {}).get(idx)
        if na_v_lbl is not None:
            na_v_lbl.setText(f"{volts:.3f} V")

    def _handle_m4_adc_response(self, line: str):
        # "MADC <m4_ch> <mv>"   ->   convert INA output to load current in mA
        parts = line.split()
        if len(parts) != 3:
            return
        try:
            m4_ch = int(parts[1])
            mv    = int(parts[2])
        except ValueError:
            return
        idx = M4_CH_TO_IDX.get(m4_ch)
        if idx is None:
            return
        r     = self._r_shunt(idx)                 # live value (checkbox may
                                                   # have overridden the map)
        i_ma  = mv / (r * INA_GAIN)                # V_mV / (R * G) = I_mA
        # Bar is scaled 0..1000 = 0..100% of I_max for that channel.
        i_max = self._i_max_ma(idx)
        pct   = int(max(0.0, min(1.0, i_ma / i_max)) * 1000) if i_max > 0 else 0
        self.m4_bars[idx].setValue(pct)
        # Precision picks itself: sub-mA channels get µA display.
        if i_max < 1.0:
            text = f"{i_ma * 1000:7.1f} µA"
        else:
            text = f"{i_ma:7.3f} mA"
        self.m4_labels[idx].setText(text)
        na_i_lbl = getattr(self, "na_m4_labels", {}).get(idx)
        if na_i_lbl is not None:
            na_i_lbl.setText(text)

    # ---------------- Channel mode ----------------
    def _on_mode_selected(self, mode: str):
        self.mode = mode
        self._apply_mode_to_ui()
        if self.ser and not self.streaming:
            self._send(f"CHAN {mode}")

    def _apply_mode_to_ui(self):
        active = set(MODE_CHANS[self.mode])

        for chan, curve in self.curves.items():
            curve.setVisible(chan in active)
            if chan not in active:
                curve.setData([], [])

        # Dim inactive channel stats
        mono = "font-family: 'Menlo','Consolas',monospace;"
        for chan in (CHAN_A0, CHAN_A1):
            color = CHAN_COLORS[chan] if chan in active else "#3a4552"
            for lbl_map in (self.lbl_rate, self.lbl_count,
                            self.lbl_dropped, self.lbl_last):
                lbl_map[chan].setStyleSheet(f"color:{color}; {mono}")

        if self.mode == MODE_BOTH:
            self.title_lbl.setText("ADC  ·  A0 / A1  ·  12-bit")
        else:
            self.title_lbl.setText(f"ADC  ·  {self.mode}  ·  12-bit")

    # ---------------- Connection ----------------
    def _refresh_ports(self):
        ports = list(serial.tools.list_ports.comports())
        for combo in (self.port_combo,
                      getattr(self, "synth_port_combo", None)):
            if combo is None:
                continue
            current = combo.currentText()
            combo.clear()
            for p in ports:
                label = f"{p.device}  —  {p.description}"
                combo.addItem(label, p.device)
            idx = combo.findText(current)
            if idx >= 0:
                combo.setCurrentIndex(idx)
        self._refresh_pwr_sensors()

    def _refresh_pwr_sensors(self):
        combo = getattr(self, "pwr_combo", None)
        if combo is None:
            return
        current = combo.currentText()
        combo.clear()
        for d in list_pwr_sensors():
            sn = f"  SN {d['serial']}" if d["serial"] else ""
            combo.addItem(f"{d['product']}{sn}", d["path"])
        if combo.count() == 0:
            combo.addItem("(no Mini-Circuits sensor found)", None)
        idx = combo.findText(current)
        if idx >= 0:
            combo.setCurrentIndex(idx)

    def _toggle_connection(self):
        if self.ser is None:
            self._connect()
        else:
            self._disconnect()

    def _connect(self):
        if self.port_combo.count() == 0:
            self._log("No serial ports available")
            return
        device = self.port_combo.currentData()
        try:
            self.ser = serial.Serial(device, 115200, timeout=0.05)
        except serial.SerialException as e:
            self._log(f"Open failed: {e}")
            self.ser = None
            return

        self.reader = SerialReader(
            self.ser, self.sample_q,
            status_cb=lambda s: QtCore.QMetaObject.invokeMethod(
                self, "_on_status", QtCore.Qt.ConnectionType.QueuedConnection,
                QtCore.Q_ARG(str, s)),
            dropped_cb=lambda c, n: QtCore.QMetaObject.invokeMethod(
                self, "_on_dropped", QtCore.Qt.ConnectionType.QueuedConnection,
                QtCore.Q_ARG(int, c), QtCore.Q_ARG(int, n)),
        )
        self.reader.start()

        self.connect_btn.setText("Disconnect")
        self._set_streaming_ui(False, connected=True)
        self.statusBar().showMessage(f"Connected to {device} — verifying…")
        self._send("PING")
        # Boot INFO line with shield flags is dropped by USB CDC if the host
        # wasn't attached when it fired.  STATUS re-emits it so the shield
        # tab's status parser can populate.
        self._send("STATUS")
        self._send(f"CHAN {self.mode}")
        # Any serial device opens without complaint; only the firmware's
        # reply proves this is the Feather.  If nothing recognisable
        # arrives before the timer fires, drop the connection.
        self._feather_verified = False
        self._feather_probe_timer.start()

    def _feather_probe_timeout(self):
        if self._feather_verified or self.ser is None:
            return
        port = self.port_combo.currentText().split("—")[0].strip()
        self._log("No reply to PING — this port doesn't look like the "
                  "Feather. Disconnecting.")
        self._disconnect()
        self._ff_show_error(
            "Not the Feather?",
            f"Opened {port}, but the device did not answer PING within "
            "2.5 s.\n\nLikely causes:\n"
            "• Wrong COM port selected (another device also shows up as a "
            "serial port — e.g. the SynthUSB3)\n"
            "• The Feather isn't running the ADC-streamer firmware\n"
            "• The board is still booting — wait a moment and retry")

    def _disconnect(self):
        self._feather_probe_timer.stop()
        if self.streaming:
            self._stop_stream()
        if self.reader:
            self.reader.stop()
            self.reader.join(timeout=1.0)
            self.reader = None
        if self.ser:
            try: self.ser.close()
            except Exception: pass
            self.ser = None
        self._close_csv()
        # Forget the previous session's shield state so a fresh Connect
        # re-reads it from the boot line.
        self.shield_bus = False
        self.shield_ads_ok = False
        self.shield_dac_ok = False
        self.shield_skipped = False
        self._apply_shield_status(connected=False)
        self.connect_btn.setText("Connect")
        self._set_streaming_ui(False, connected=False)
        self.statusBar().showMessage("Disconnected")

    # ---------------- Streaming ----------------
    def _send(self, line: str):
        if not self.ser:
            return
        try:
            with self._ser_write_lock:
                self.ser.write((line + "\n").encode("ascii"))
        except serial.SerialException as e:
            self._log(f"write error: {e}")

    def _start_stream(self):
        if not self.ser:
            return
        self.sample_q.clear()
        for chan in self.channels.values():
            chan.clear()
        self._wf_reset()
        self.t0 = None
        self.t_last = None
        self._counts_at_last_stats = {CHAN_A0: 0, CHAN_A1: 0}
        self._last_stats_time = time.monotonic()
        if self.reader:
            self.reader.reset_seq()
        if self.log_check.isChecked():
            self._open_csv()
        # Live view: fixed 0..VREF y-range and a rolling x-window (set each
        # refresh); _post_run_view() re-zooms to the data at Stop.
        vb = self.plot_widget.getPlotItem().getViewBox()
        vb.setAutoVisible(y=False)
        self.plot_widget.setMouseEnabled(x=True, y=False)
        self.plot_widget.setYRange(0, ADC_VREF_V)
        self.plot_widget.setTitle(None)    # Vpp readout returns at Stop
        self._send(f"CHAN {self.mode}")
        self._send(f"RATE {self.rate_spin.value()}")
        self._send("START")
        self.streaming = True
        self._set_streaming_ui(True, connected=True)

    def _stop_stream(self):
        self._send("STOP")
        self.streaming = False
        self._set_streaming_ui(False, connected=True)
        self._close_csv()
        self._update_histogram()
        self._update_fft()
        self._wf_process_new()     # fold any tail samples into the waterfall
        self._post_run_view()
        self._update_vpp_title()
        self._stop_test_audio()

    def _apply_rate(self):
        if self.ser:
            self._send(f"RATE {self.rate_spin.value()}")

    # ---------------- PC sound-card IQ test signal ----------------
    def _run_iq_test(self):
        if not _HAVE_SOUNDDEVICE:
            self._log("Test signal: sounddevice not installed.")
            return
        if not self.ser:
            self._log("Test signal: connect to the Feather first.")
            return

        # Stop any in-progress stream + test so we start from a clean slate.
        if self.streaming:
            self._stop_stream()
        self._stop_test_audio()

        # Force BOTH so A0 and A1 both stream; toggling the radio pushes
        # CHAN BOTH to the firmware while idle.
        if not self.rb_both.isChecked():
            self.rb_both.setChecked(True)

        freq = float(self.test_freq_spin.value())
        dur  = float(self.test_dur_spin.value())
        amp  = float(self.test_amp_spin.value())

        # Query the default output device's sample rate rather than picking
        # one — 44.1 kHz laptops and 48 kHz USB DACs both work this way.
        try:
            dev_info = sd.query_devices(kind="output")
            fs = int(dev_info.get("default_samplerate", 48000)) or 48000
        except Exception as e:
            self._log(f"Test signal: audio device query failed: {e}")
            return

        n  = int(fs * dur)
        t  = np.arange(n, dtype=np.float64) / fs
        w  = 2.0 * np.pi * freq
        i_wave = amp * np.cos(w * t)          # I on Left
        q_wave = amp * np.sin(w * t)          # Q on Right (quadrature)
        stereo = np.column_stack([i_wave, q_wave]).astype(np.float32)

        try:
            sd.play(stereo, samplerate=fs)
        except Exception as e:
            self._log(f"Test signal: audio playback failed: {e}")
            return
        self._test_signal_active = True
        self._log(f"IQ test: {freq:.1f} Hz, amp={amp:.2f}, {dur:.1f} s "
                  f"(fs={fs} Hz, mode=BOTH)")

        # Start streaming, then auto-stop after `dur` seconds.
        self._start_stream()
        QtCore.QTimer.singleShot(int(dur * 1000), self._stop_iq_test_timer)

    def _stop_iq_test_timer(self):
        # Called by the singleShot; if the user hasn't already hit Stop,
        # stopping the stream also tears down the audio via _stop_stream.
        if self.streaming:
            self._stop_stream()
        else:
            self._stop_test_audio()

    def _stop_test_audio(self):
        if not self._test_signal_active:
            return
        if _HAVE_SOUNDDEVICE:
            try:
                sd.stop()
            except Exception:
                pass
        self._test_signal_active = False
        self._log("IQ test signal stopped.")

    def _set_streaming_ui(self, streaming: bool, connected: bool):
        self.start_btn.setEnabled(connected and not streaming)
        self.stop_btn.setEnabled(connected and streaming)
        self.rate_spin.setEnabled(connected)
        self.port_combo.setEnabled(not connected)
        # Channel change requires stop -> change -> start; lock the group
        # while streaming so the mode can't drift out of sync with firmware.
        for rb in (self.rb_a0, self.rb_a1, self.rb_both):
            rb.setEnabled(not streaming)
        # Test-signal button: needs connection, no active stream, and the
        # sounddevice import to have succeeded at startup.
        self.test_run_btn.setEnabled(
            _HAVE_SOUNDDEVICE and connected and not streaming)
        self._set_shield_ui(connected=connected)

    # ---------------- CSV ----------------
    def _browse_csv(self):
        default = time.strftime("radar_%Y%m%d_%H%M%S.csv")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save CSV", default, "CSV files (*.csv)")
        if path:
            self.csv_path = path
            self.log_path_edit.setText(path)

    def _open_csv(self):
        path = self.csv_path
        if not path:
            path = time.strftime("radar_%Y%m%d_%H%M%S.csv")
            self.csv_path = path
            self.log_path_edit.setText(path)
        try:
            self.csv_file = open(path, "w", newline="")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(
                ["host_time_s", "seq", "channel", "raw", "volts"])
            self._log(f"Logging -> {path}")
        except OSError as e:
            self.csv_writer = None
            self.csv_file = None
            self._log(f"CSV open failed: {e}")

    def _close_csv(self):
        if self.csv_file:
            try: self.csv_file.close()
            except Exception: pass
        self.csv_file = None
        self.csv_writer = None

    # ---------------- Drain & plot ----------------
    def _drain_and_update(self):
        if not self.sample_q:
            return
        n = len(self.sample_q)
        new = [self.sample_q.popleft() for _ in range(n)]

        if self.t0 is None and new:
            self.t0 = new[0].t
        if new:
            self.t_last = new[-1].t

        rows_for_csv = []
        # Sample time from the unwrapped seq index at the nominal rate:
        # arrival time (s.t) is bursty (USB chunks), but seq spacing is the
        # ADC timer's and plots samples uniformly.  t0/t_last stay wall
        # clock - they feed the measured-fs estimate for the FFT.
        fs = float(self.rate_spin.value())
        for s in new:
            buf = self.channels.get(s.chan)
            if buf is None:
                continue
            rel_t = s.idx / fs
            volts = s.value * (ADC_VREF_V / ADC_FULLSCALE)
            buf.t.append(rel_t)
            buf.v.append(volts)
            buf.all_raws.append(s.value)
            buf.total_received += 1
            buf.last_v = volts
            buf.last_raw = s.value
            if self.csv_writer:
                rows_for_csv.append(
                    (f"{rel_t:.6f}", s.seq, CHAN_NAMES[s.chan],
                     s.value, f"{volts:.5f}"))

        if self.csv_writer and rows_for_csv:
            try:
                self.csv_writer.writerows(rows_for_csv)
            except OSError as e:
                self._log(f"CSV write error: {e}")
                self._close_csv()

        self._refresh_plot()
        self._wf_process_new()
        self._refresh_last_labels()

    def _refresh_plot(self):
        active = MODE_CHANS[self.mode]
        t_now = 0.0
        for chan in active:
            if self.channels[chan].t:
                t_now = max(t_now, self.channels[chan].t[-1])
        if t_now <= 0.0:
            return
        t_min = max(0.0, t_now - PLOT_SECONDS)

        for chan in active:
            buf = self.channels[chan]
            # Only trim to the rolling window while live: the firmware's
            # last samples trail in AFTER Stop, and this method still runs
            # for them - it must not shrink the retained capture then.
            if self.streaming:
                while buf.t and buf.t[0] < t_min:
                    buf.t.popleft()
                    buf.v.popleft()
            if not buf.t:
                self.curves[chan].setData([], [])
                continue
            xs = np.fromiter(buf.t, dtype=np.float64, count=len(buf.t))
            ys = np.fromiter(buf.v, dtype=np.float64, count=len(buf.v))
            if xs.size > MAX_PLOT_POINTS:
                step = xs.size // MAX_PLOT_POINTS
                xs = xs[::step]
                ys = ys[::step]
            self.curves[chan].setData(xs, ys)

        # Impose the rolling x-window only while live.  Trailing samples
        # drained after Stop used to land here and yank the view back to
        # the full span, silently overriding the post-run zoom a few ms
        # after _post_run_view() set it.
        if self.streaming:
            self.plot_widget.setXRange(t_min, t_now, padding=0)

    def _update_histogram(self):
        active = MODE_CHANS[self.mode]
        # If nothing to show, leave the pane in whatever state it was in.
        if not any(self.channels[c].all_raws for c in active):
            return

        title_bits: list[str] = []
        for chan in (CHAN_A0, CHAN_A1):
            curve = self.hist_curves[chan]
            buf = self.channels[chan]
            if chan not in active or not buf.all_raws:
                curve.setData([], [])
                curve.setVisible(False)
                continue
            volts = (np.asarray(buf.all_raws, dtype=np.int32)
                     * (ADC_VREF_V / ADC_FULLSCALE))
            counts, edges = np.histogram(
                volts, bins=HIST_BINS, range=(0.0, ADC_VREF_V))
            # stepMode='center': x = bin edges (len N+1), y = counts (len N)
            curve.setData(edges, counts, stepMode="center")
            curve.setVisible(True)
            title_bits.append(
                f"<span style='color:{CHAN_COLORS[chan]}'>"
                f"{CHAN_NAMES[chan]}: μ={volts.mean():.3f} V  "
                f"σ={volts.std():.3f} V  n={volts.size:,}"
                f"</span>"
            )

        self.hist_widget.setTitle(" &nbsp;|&nbsp; ".join(title_bits))
        self.hist_widget.setVisible(True)

    def _post_run_view(self):
        """Post-Stop view: y autoscaled to the data, x pinned to the last
        POST_RUN_VIEW_SAMPLES samples - deliberately NOT x-autoscaled.
        Fitting a whole multi-second run across one plot width packs
        hundreds of waveform cycles into a few pixels each; all that
        survives visually is the quantization grid (horizontal bands of
        dots).  A fixed 200-sample window resolves any tone the sampling
        itself resolves.  Full x/y pan+zoom is unlocked for exploring the
        rest of the capture; y keeps auto-fitting to the visible x
        window, scope-style."""
        active = MODE_CHANS[self.mode]
        t_max = 0.0
        for chan in active:
            buf = self.channels[chan]
            if buf.t:
                t_max = max(t_max, buf.t[-1])
        vb = self.plot_widget.getPlotItem().getViewBox()
        self.plot_widget.setMouseEnabled(x=True, y=True)
        if t_max <= 0.0:
            self.plot_widget.autoRange()
            return
        fs = max(float(self.rate_spin.value()), 1.0)
        span = min(POST_RUN_VIEW_SAMPLES / fs, t_max)
        x0 = max(0.0, t_max - span)
        vb.setAutoVisible(y=True)
        vb.enableAutoRange(axis=vb.YAxis)
        self.plot_widget.setXRange(x0, t_max, padding=0.02)
        vb.updateAutoRange()    # apply now - the deferred update can lag

    def _update_vpp_title(self):
        """Scope-style averaged peak-to-peak readout, shown in the time
        plot's title after a run.  The stream is chunked into FFT-frame-
        sized segments, Vpp measured per segment and averaged - one noise
        spike therefore shifts the mean by its share of one segment
        instead of setting the whole answer, and σ across segments shows
        how stationary the amplitude was.  Streams shorter than two
        segments fall back to whole-stream max-min."""
        active = MODE_CHANS[self.mode]
        seg_len = int(self.fft_size_combo.currentData())
        bits: list[str] = []
        for chan in (CHAN_A0, CHAN_A1):
            buf = self.channels[chan]
            if chan not in active or not buf.all_raws:
                continue
            v = (np.asarray(buf.all_raws, dtype=np.float64)
                 * (ADC_VREF_V / ADC_FULLSCALE))
            n_seg = v.size // seg_len
            if n_seg >= 2:
                seg = v[:n_seg * seg_len].reshape(n_seg, seg_len)
                pp = seg.max(axis=1) - seg.min(axis=1)
                bits.append(
                    f"<span style='color:{CHAN_COLORS[chan]}'>"
                    f"{CHAN_NAMES[chan]}: avg Vpp = {pp.mean():.4f} V  "
                    f"(σ = {pp.std():.4f} V, {n_seg} × {seg_len:,}-pt segments)"
                    f"</span>")
            else:
                bits.append(
                    f"<span style='color:{CHAN_COLORS[chan]}'>"
                    f"{CHAN_NAMES[chan]}: Vpp = {v.max() - v.min():.4f} V  "
                    f"(whole stream, n={v.size:,})"
                    f"</span>")
        self.plot_widget.setTitle(" &nbsp;|&nbsp; ".join(bits) or None)

    def _update_fft(self):
        active = MODE_CHANS[self.mode]
        # Need at least a handful of samples for FFT to mean anything.
        if not any(len(self.channels[c].all_raws) >= 32 for c in active):
            return

        # Effective sample rate: prefer measured from drain timestamps.  If
        # we don't have a good elapsed span, fall back to the nominal rate
        # from the spinbox (still good to within a fraction of a percent).
        fs_default = float(self.rate_spin.value())
        title_bits: list[str] = []

        for chan in (CHAN_A0, CHAN_A1):
            curve = self.fft_curves[chan]
            buf   = self.channels[chan]
            if chan not in active or len(buf.all_raws) < 32:
                curve.setData([], [])
                curve.setVisible(False)
                continue

            volts = (np.asarray(buf.all_raws, dtype=np.float64)
                     * (ADC_VREF_V / ADC_FULLSCALE))
            n = volts.size

            # Prefer measured fs from timestamps (accounts for the SAMD51
            # timer not landing exactly on the requested rate).
            if (self.t0 is not None and self.t_last is not None
                    and self.t_last > self.t0 and buf.total_received > 1):
                # buf.total_received is per-channel; span covers the whole run.
                fs = (buf.total_received - 1) / (self.t_last - self.t0)
                if not np.isfinite(fs) or fs <= 0:
                    fs = fs_default
            else:
                fs = fs_default

            # Remove DC then apply the user-selected window.  Amplitude
            # normalization 2/sum(win) recovers the peak value of a pure
            # sine in volts, so the y-axis reads directly in dBV of tone
            # amplitude.
            x = volts - volts.mean()
            win = self._fft_window_array(n)
            spec = np.fft.rfft(x * win)
            freqs = np.fft.rfftfreq(n, d=1.0 / fs)
            mag = (2.0 / win.sum()) * np.abs(spec)
            mag_db = 20.0 * np.log10(np.maximum(mag, 10 ** (FFT_DB_FLOOR / 20)))

            # Decimate for display if the spectrum is huge (long captures).
            if freqs.size > FFT_MAX_PLOT_POINTS:
                step   = freqs.size // FFT_MAX_PLOT_POINTS
                freqs  = freqs[::step]
                mag_db = mag_db[::step]
            curve.setData(freqs, mag_db)
            curve.setVisible(True)

            # Peak away from DC: skip bin 0.
            if mag.size > 2:
                peak_i  = int(np.argmax(mag[1:]) + 1)
                peak_hz = float(np.fft.rfftfreq(n, d=1.0 / fs)[peak_i])
                peak_db = 20.0 * np.log10(
                    max(mag[peak_i], 10 ** (FFT_DB_FLOOR / 20)))
                title_bits.append(
                    f"<span style='color:{CHAN_COLORS[chan]}'>"
                    f"{CHAN_NAMES[chan]}: peak={peak_hz:.1f} Hz  "
                    f"level={peak_db:.1f} dBV  "
                    f"fs={fs:.0f} Hz  n={n:,}"
                    f"</span>"
                )

        title_bits.append(
            f"<span style='color:#8fa2b8'>"
            f"{self.fft_window_combo.currentText()} window · full series"
            f"</span>")
        self.fft_widget.setTitle(" &nbsp;|&nbsp; ".join(title_bits))
        self.fft_widget.setVisible(True)

    # ---------------- Waterfall (STFT) ----------------
    def _fft_window_array(self, n: int) -> np.ndarray:
        fn = FFT_WINDOWS.get(self.fft_window_combo.currentText(), np.hanning)
        return np.asarray(fn(n), dtype=np.float64)

    def _wf_params_changed(self, *_args):
        # The signature check inside _wf_process_new spots the change and
        # rebuilds the waterfall from the stored run.
        self._wf_process_new()
        if not self.streaming:
            self._update_fft()      # window choice reshapes the Stop FFT too

    def _wf_reset(self):
        self._wf_frames = deque(maxlen=max(1, int(self.wf_rows_spin.value())))
        self._wf_pos = 0
        self._wf_sig = None
        if getattr(self, "wf_img", None) is not None:
            self.wf_img.clear()
            self.wf_plot.setTitle("")

    def _wf_process_new(self):
        """Consume samples appended to all_raws since the last call and
        append the corresponding STFT frames to the waterfall.  all_raws
        holds the whole run, so after a parameter change this regenerates
        the complete waterfall in one pass."""
        if getattr(self, "wf_img", None) is None:
            return
        size    = int(self.fft_size_combo.currentData())
        overlap = int(self.fft_overlap_spin.value())
        rows    = int(self.wf_rows_spin.value())
        sig = (size, overlap, rows,
               self.fft_window_combo.currentText(), self.mode)
        if sig != self._wf_sig:
            self._wf_reset()
            self._wf_sig = sig
        hop = max(1, int(round(size * (1.0 - overlap / 100.0))))
        is_complex = self.mode == MODE_BOTH
        scale = ADC_VREF_V / ADC_FULLSCALE
        b0 = self.channels[CHAN_A0].all_raws
        b1 = self.channels[CHAN_A1].all_raws
        if is_complex:
            n_avail = min(len(b0), len(b1))   # I/Q arrive interleaved
        elif self.mode == MODE_A1:
            n_avail = len(b1)
        else:
            n_avail = len(b0)
        if self._wf_pos + size > n_avail:
            return
        win = self._fft_window_array(size)
        wsum = max(float(win.sum()), 1e-12)
        floor_lin = 10 ** (FFT_DB_FLOOR / 20)
        while self._wf_pos + size <= n_avail:
            i0, i1 = self._wf_pos, self._wf_pos + size
            if is_complex:
                vi = np.asarray(b0[i0:i1], dtype=np.float64) * scale
                vq = np.asarray(b1[i0:i1], dtype=np.float64) * scale
                x = (vi - vi.mean()) + 1j * (vq - vq.mean())
                spec = np.fft.fftshift(np.fft.fft(x * win))
                mag = np.abs(spec) / wsum         # complex-tone amp in V
            else:
                src = b1 if self.mode == MODE_A1 else b0
                v = np.asarray(src[i0:i1], dtype=np.float64) * scale
                x = v - v.mean()
                spec = np.fft.rfft(x * win)
                mag = 2.0 * np.abs(spec) / wsum   # real-tone amp in V
            self._wf_frames.append(
                20.0 * np.log10(np.maximum(mag, floor_lin)))
            self._wf_pos += hop
        self._wf_render(size, hop, is_complex)

    def _wf_render(self, size: int, hop: int, is_complex: bool):
        if not self._wf_frames:
            return
        img = np.vstack(self._wf_frames)      # row 0 = oldest retained
        # Nominal fs keeps the axis scale stable while streaming; the
        # SAMD51 timer lands within a fraction of a percent of it.
        fs = float(self.rate_spin.value())
        if is_complex:
            f0, fspan = -fs / 2.0, fs
        else:
            f0, fspan = 0.0, fs / 2.0
        t_span = img.shape[0] * hop / fs
        lo = max(float(np.percentile(img, 5.0)), FFT_DB_FLOOR)
        hi = float(img.max())
        if hi <= lo:
            hi = lo + 1.0
        self.wf_img.setImage(img, autoLevels=False, levels=(lo, hi))
        self.wf_img.setRect(QtCore.QRectF(f0, 0.0, fspan, t_span))
        self.wf_plot.setTitle(
            f"{img.shape[0]} × {size:,}-pt frames, hop {hop:,} — "
            f"{'I/Q complex' if is_complex else 'real'} FFT, "
            f"Δf = {fs / size:.2f} Hz")

    def _refresh_last_labels(self):
        active = set(MODE_CHANS[self.mode])
        for chan in (CHAN_A0, CHAN_A1):
            buf = self.channels[chan]
            if chan in active and buf.last_v is not None:
                self.lbl_last[chan].setText(
                    f"{buf.last_v:.4f} V  (raw {buf.last_raw})")
            elif chan not in active:
                self.lbl_last[chan].setText("—")

    def _update_stats(self):
        now = time.monotonic()
        elapsed = now - self._last_stats_time
        if elapsed <= 0:
            return
        active = set(MODE_CHANS[self.mode])
        for chan in (CHAN_A0, CHAN_A1):
            buf = self.channels[chan]
            count_now = buf.total_received
            delta = count_now - self._counts_at_last_stats[chan]
            rate = delta / elapsed
            self._counts_at_last_stats[chan] = count_now

            self.lbl_count[chan].setText(f"{count_now:,}")
            self.lbl_dropped[chan].setText(f"{buf.dropped}")
            if chan in active:
                if self.streaming:
                    self.lbl_rate[chan].setText(f"{rate:7.1f} sps")
                else:
                    self.lbl_rate[chan].setText("idle")
            else:
                self.lbl_rate[chan].setText("—")
        self._last_stats_time = now

    # ---------------- Slots from reader thread ----------------
    # Line prefixes the ADC-streamer firmware can emit; seeing one is the
    # proof that the selected COM port really is the Feather.
    _FEATHER_PREFIXES = ("PONG", "OK", "INFO", "ERR", "SCAN", "ADC ", "MADC ")

    @QtCore.pyqtSlot(str)
    def _on_status(self, line: str):
        if (not self._feather_verified
                and line.startswith(self._FEATHER_PREFIXES)):
            self._feather_verified = True
            self._feather_probe_timer.stop()
            self.statusBar().showMessage(
                f"Connected to {self.port_combo.currentData()}")
        if line.startswith("SCAN"):
            self._handle_scan_response(line)
        elif line.startswith("MADC "):
            self._handle_m4_adc_response(line)
        elif line.startswith("ADC "):
            self._handle_adc_response(line)
        elif "streamer ready" in line and "bus=" in line:
            self._handle_boot_info(line)
        self._log(line)

    def _handle_boot_info(self, line: str):
        # "INFO Feather M4 ADC streamer ready; bus=1 ads=1 dac=1 skip=0"
        def flag(name: str) -> Optional[bool]:
            tag = name + "="
            i = line.find(tag)
            if i < 0:
                return None
            j = i + len(tag)
            end = j
            while end < len(line) and line[end].isdigit():
                end += 1
            if end == j:
                return None
            return line[j:end] != "0"

        bus  = flag("bus")
        ads  = flag("ads")
        dac  = flag("dac")
        skip = flag("skip")
        if bus  is not None: self.shield_bus     = bus
        if ads  is not None: self.shield_ads_ok  = ads
        if dac  is not None: self.shield_dac_ok  = dac
        if skip is not None: self.shield_skipped = skip

        self._apply_shield_status(connected=self.ser is not None)
        self._set_shield_ui(connected=self.ser is not None)

        # Surface a warning to the console so it's obvious in the log too.
        problems = []
        if self.shield_skipped:
            problems.append("firmware skipped I2C (previous boot hung)")
        elif not self.shield_bus:
            problems.append("bus pre-flight failed")
        if not self.shield_ads_ok: problems.append("ADS1015 missing")
        if not self.shield_dac_ok: problems.append("MCP4728 missing")
        if problems:
            self._log("Shield warning: " + "; ".join(problems)
                      + ". Streaming (A0/A1) still available.")

    @QtCore.pyqtSlot(int, int)
    def _on_dropped(self, chan: int, n: int):
        if chan in self.channels:
            self.channels[chan].dropped += n

    # ---------------- Misc ----------------
    def _log(self, text: str):
        ts = time.strftime("%H:%M:%S")
        self.console.appendPlainText(f"[{ts}] {text}")

    # ================================================================
    # FieldFox N9917A spectrum-analyzer tab
    # ================================================================
    def _build_fieldfox_tab(self, parent: QtWidgets.QWidget):
        root = QtWidgets.QHBoxLayout(parent)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        # If pyvisa isn't installed, show a placeholder rather than a
        # non-functional panel.  All the ff_* widget attributes get stubbed
        # to None so the shutdown/gating code can skip them cleanly.
        if not _HAVE_PYVISA:
            placeholder = QtWidgets.QLabel(
                "pyvisa / pyvisa-py not installed.\n\n"
                "Run:  pip install pyvisa pyvisa-py\n"
                "then relaunch the GUI to enable FieldFox capture.")
            placeholder.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            placeholder.setStyleSheet("color:#e06c75; font-size:11pt;")
            root.addWidget(placeholder, 1)
            self.ff_ip_edit = None
            return

        mono = "font-family: 'Menlo','Consolas',monospace;"

        # -------- Left column: controls --------
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(10)
        root.addLayout(left, 0)

        # (FieldFox connection UI now lives on the Comm tab.)

        # Sweep configuration
        cfg = QtWidgets.QGroupBox("Sweep Configuration")
        cg = QtWidgets.QGridLayout(cfg)
        cg.setHorizontalSpacing(8)

        self.ff_start_spin = QtWidgets.QDoubleSpinBox()
        self.ff_start_spin.setRange(0.0001, 26.5)
        self.ff_start_spin.setDecimals(4)
        self.ff_start_spin.setSingleStep(0.005)
        self.ff_start_spin.setValue(FF_DEFAULT_START_HZ / 1e9)
        self.ff_start_spin.setSuffix(" GHz")

        self.ff_stop_spin = QtWidgets.QDoubleSpinBox()
        self.ff_stop_spin.setRange(0.0002, 26.5)
        self.ff_stop_spin.setDecimals(4)
        self.ff_stop_spin.setSingleStep(0.005)
        self.ff_stop_spin.setValue(FF_DEFAULT_STOP_HZ / 1e9)
        self.ff_stop_spin.setSuffix(" GHz")

        self.ff_points_combo = QtWidgets.QComboBox()
        for p in FF_SWEEP_POINTS:
            self.ff_points_combo.addItem(str(p), p)
        default_idx = (FF_SWEEP_POINTS.index(FF_DEFAULT_POINTS)
                       if FF_DEFAULT_POINTS in FF_SWEEP_POINTS else 2)
        self.ff_points_combo.setCurrentIndex(default_idx)

        bw_values = [_ff_fmt_bw(b) for b in FF_BW_PRESETS_HZ]
        self.ff_rbw_combo = QtWidgets.QComboBox()
        self.ff_rbw_combo.setEditable(True)
        self.ff_rbw_combo.addItems(bw_values)
        self.ff_rbw_combo.setCurrentText(_ff_fmt_bw(FF_DEFAULT_RBW_HZ))
        self.ff_rbw_auto = QtWidgets.QCheckBox("Auto")
        self.ff_rbw_auto.toggled.connect(
            lambda on: self.ff_rbw_combo.setEnabled(not on))

        self.ff_vbw_combo = QtWidgets.QComboBox()
        self.ff_vbw_combo.setEditable(True)
        self.ff_vbw_combo.addItems(bw_values)
        self.ff_vbw_combo.setCurrentText(_ff_fmt_bw(FF_DEFAULT_VBW_HZ))
        self.ff_vbw_auto = QtWidgets.QCheckBox("Auto")
        self.ff_vbw_auto.toggled.connect(
            lambda on: self.ff_vbw_combo.setEnabled(not on))

        self.ff_interval_spin = QtWidgets.QDoubleSpinBox()
        self.ff_interval_spin.setRange(0.1, 3600.0)
        self.ff_interval_spin.setDecimals(1)
        self.ff_interval_spin.setSingleStep(0.5)
        self.ff_interval_spin.setValue(FF_DEFAULT_SWEEP_INT)
        self.ff_interval_spin.setSuffix(" s")

        r = 0
        cg.addWidget(QtWidgets.QLabel("Start:"),    r, 0); cg.addWidget(self.ff_start_spin,    r, 1, 1, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("Stop:"),     r, 0); cg.addWidget(self.ff_stop_spin,     r, 1, 1, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("Points:"),   r, 0); cg.addWidget(self.ff_points_combo,  r, 1, 1, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("RBW:"),      r, 0); cg.addWidget(self.ff_rbw_combo,     r, 1);       cg.addWidget(self.ff_rbw_auto, r, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("VBW:"),      r, 0); cg.addWidget(self.ff_vbw_combo,     r, 1);       cg.addWidget(self.ff_vbw_auto, r, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("Interval:"), r, 0); cg.addWidget(self.ff_interval_spin, r, 1, 1, 2); r += 1
        left.addWidget(cfg)

        # Actions
        act = QtWidgets.QGroupBox("Actions")
        ag = QtWidgets.QGridLayout(act)
        self.ff_single_btn = QtWidgets.QPushButton("Single Sweep")
        self.ff_single_btn.clicked.connect(self._ff_single_sweep)
        self.ff_continuous_btn = QtWidgets.QPushButton("▶ Start Continuous")
        self.ff_continuous_btn.clicked.connect(self._ff_start_continuous)
        self.ff_stop_sweep_btn = QtWidgets.QPushButton("■ Stop Continuous")
        self.ff_stop_sweep_btn.clicked.connect(
            lambda: self._ff_stop_continuous(join_timeout=0.0))
        self.ff_save_btn = QtWidgets.QPushButton("Save CSV…")
        self.ff_save_btn.clicked.connect(self._ff_save_csv)
        self.ff_clear_hist_btn = QtWidgets.QPushButton("Clear Histograms")
        self.ff_clear_hist_btn.clicked.connect(self._ff_clear_histograms)
        ag.addWidget(self.ff_single_btn,     0, 0)
        ag.addWidget(self.ff_save_btn,       0, 1)
        ag.addWidget(self.ff_continuous_btn, 1, 0)
        ag.addWidget(self.ff_stop_sweep_btn, 1, 1)
        ag.addWidget(self.ff_clear_hist_btn, 2, 0, 1, 2)
        left.addWidget(act)

        # Save directory
        dirg = QtWidgets.QGroupBox("Save directory")
        dg = QtWidgets.QGridLayout(dirg)
        self.ff_dir_edit = QtWidgets.QLineEdit(FF_DEFAULT_DIR)
        ff_dir_browse = QtWidgets.QPushButton("…")
        ff_dir_browse.setMaximumWidth(32)
        ff_dir_browse.clicked.connect(self._ff_browse_dir)
        dg.addWidget(self.ff_dir_edit, 0, 0)
        dg.addWidget(ff_dir_browse,    0, 1)
        left.addWidget(dirg)

        # Status
        status_box = QtWidgets.QGroupBox("Status")
        sv = QtWidgets.QVBoxLayout(status_box)
        self.ff_status_lbl = QtWidgets.QLabel("Ready.")
        self.ff_status_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.ff_status_lbl.setWordWrap(True)
        sv.addWidget(self.ff_status_lbl)
        left.addWidget(status_box)
        left.addStretch(1)

        # -------- Right: plots --------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(0)
        root.addLayout(right, 1)

        title_row = QtWidgets.QHBoxLayout()
        self.ff_title_lbl = QtWidgets.QLabel("FieldFox  ·  Spectrum Analyzer")
        self.ff_title_lbl.setStyleSheet(
            "color:#4ec9b0; font-size:14pt; font-weight:600; letter-spacing:1px;")
        self.ff_subtitle_lbl = QtWidgets.QLabel("Idle")
        self.ff_subtitle_lbl.setStyleSheet(
            "color:#5a6877; font-size:10pt; letter-spacing:2px;")
        title_row.addWidget(self.ff_title_lbl)
        title_row.addStretch(1)
        title_row.addWidget(self.ff_subtitle_lbl)
        right.addLayout(title_row)

        # Spectrum plot
        self.ff_spec_widget = pg.PlotWidget()
        self.ff_spec_widget.setLabel("left", "Amplitude", units="dBm")
        self.ff_spec_widget.setLabel("bottom", "Frequency", units="Hz")
        self.ff_spec_widget.showGrid(x=True, y=True, alpha=0.2)
        self.ff_spec_curve = self.ff_spec_widget.plot(
            pen=pg.mkPen(color="#4ec9b0", width=1.4))
        self.ff_peak_line = pg.InfiniteLine(
            angle=90,
            pen=pg.mkPen(color="#e06c75", width=1,
                         style=QtCore.Qt.PenStyle.DashLine))
        self.ff_peak_line.setVisible(False)
        self.ff_spec_widget.addItem(self.ff_peak_line)
        self.ff_peak_text = pg.TextItem(anchor=(0, 1), color="#e06c75")
        self.ff_peak_text.setVisible(False)
        self.ff_spec_widget.addItem(self.ff_peak_text)

        # Histograms
        self.ff_hist_pwr_widget = pg.PlotWidget()
        self.ff_hist_pwr_widget.setLabel("left", "Count")
        self.ff_hist_pwr_widget.setLabel("bottom", "Peak amplitude", units="dBm")
        self.ff_hist_pwr_widget.showGrid(x=True, y=True, alpha=0.2)
        self.ff_hist_pwr_curve = self.ff_hist_pwr_widget.plot(
            pen=pg.mkPen("#4ec9b0", width=1.2),
            fillLevel=0, brush=pg.mkBrush("#4ec9b040"))

        self.ff_hist_frq_widget = pg.PlotWidget()
        self.ff_hist_frq_widget.setLabel("left", "Count")
        self.ff_hist_frq_widget.setLabel("bottom", "Peak frequency", units="Hz")
        self.ff_hist_frq_widget.showGrid(x=True, y=True, alpha=0.2)
        self.ff_hist_frq_curve = self.ff_hist_frq_widget.plot(
            pen=pg.mkPen("#e5c07b", width=1.2),
            fillLevel=0, brush=pg.mkBrush("#e5c07b40"))

        hist_split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        hist_split.addWidget(self.ff_hist_pwr_widget)
        hist_split.addWidget(self.ff_hist_frq_widget)
        hist_split.setSizes([400, 400])
        hist_split.setChildrenCollapsible(False)

        self.ff_hist_stats_lbl = QtWidgets.QLabel("No sweeps yet.")
        self.ff_hist_stats_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")

        hist_container = QtWidgets.QWidget()
        hc = QtWidgets.QVBoxLayout(hist_container)
        hc.setContentsMargins(0, 0, 0, 0)
        hc.addWidget(self.ff_hist_stats_lbl)
        hc.addWidget(hist_split, 1)

        ff_split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        ff_split.addWidget(self.ff_spec_widget)
        ff_split.addWidget(hist_container)
        ff_split.setSizes([500, 260])
        ff_split.setChildrenCollapsible(False)
        right.addWidget(ff_split, 1)

        self._ff_set_button_state(connected=False, single=False, continuous=False)

    # -- Button / subtitle gating -----------------------------------------
    def _ff_set_button_state(self, connected: bool,
                             single: bool, continuous: bool):
        if getattr(self, "ff_ip_edit", None) is None:
            return                                   # placeholder mode
        busy = single or continuous
        self.ff_connect_btn.setEnabled(not busy)
        self.ff_ip_edit.setEnabled(not connected and not busy)
        self.ff_single_btn.setEnabled(connected and not busy)
        self.ff_continuous_btn.setEnabled(connected and not busy)
        self.ff_stop_sweep_btn.setEnabled(connected and continuous)
        self.ff_save_btn.setEnabled(self.ff_last_freq is not None)
        # Continuous reuses the initial config every iteration, so lock the
        # config inputs while any sweep is in flight.
        for w in (self.ff_start_spin, self.ff_stop_spin,
                  self.ff_points_combo, self.ff_rbw_combo, self.ff_vbw_combo,
                  self.ff_rbw_auto, self.ff_vbw_auto, self.ff_interval_spin):
            w.setEnabled(not busy)
        if not busy:
            self.ff_rbw_combo.setEnabled(not self.ff_rbw_auto.isChecked())
            self.ff_vbw_combo.setEnabled(not self.ff_vbw_auto.isChecked())
        self.ff_subtitle_lbl.setText(
            "Continuous" if continuous else
            ("Sweeping…" if single else
             ("Connected" if connected else "Idle")))
        # The noise tab shares the FieldFox link; keep its buttons in step
        # with connect/disconnect (guarded: SA tab is built first).
        self._noise_sync_buttons()

    # -- Connection --------------------------------------------------------
    def _ff_toggle_connect(self):
        if self._ff_conn_worker is not None and self._ff_conn_worker.is_alive():
            return                        # attempt already in flight
        if self.ff is None:
            self._ff_connect()
        else:
            self._ff_disconnect()

    def _ff_connect(self):
        ip = self.ff_ip_edit.text().strip()
        if not ip:
            self._ff_show_error("Bad IP", "Enter an IP address first.")
            return
        # Everything that can block (TCP connect, *IDN?) runs off-thread so
        # a wrong IP can't freeze the GUI for the length of a timeout.
        self.ff_connect_btn.setEnabled(False)
        self._ff_set_status(f"Connecting to {ip}…")
        self._log(f"FieldFox: connecting to {ip}…")
        self._ff_conn_worker = Thread(
            target=self._ff_connect_worker, args=(ip,), daemon=True)
        self._ff_conn_worker.start()

    def _ff_connect_worker(self, ip: str):
        # Cheap reachability check first: a wrong IP fails here in ~3 s
        # with a precise message instead of a slow opaque VISA error.
        try:
            probe = socket.create_connection((ip, FF_SCPI_PORT), timeout=3.0)
            probe.close()
        except socket.timeout:
            self.ff_connect_done.emit(
                None, f"Nothing answered at {ip}:{FF_SCPI_PORT} within 3 s.\n\n"
                      "Check the IP on the FieldFox (System → Network) and "
                      "that it's on the same network — try pinging it.")
            return
        except OSError as e:
            self.ff_connect_done.emit(
                None, f"Could not reach {ip}:{FF_SCPI_PORT}:\n{e}\n\n"
                      "If the connection was refused, something is at that "
                      "IP but it isn't listening for SCPI — probably not a "
                      "FieldFox.")
            return
        try:
            ff = FieldFoxSA(ip)
            # Short timeout for the identity probe: a device that accepted
            # the socket but won't answer *IDN? isn't a FieldFox, and we
            # don't want to sit on the default 20 s to find out.
            ff.inst.timeout = 5000
            try:
                idn = ff.idn()
            finally:
                ff.inst.timeout = ff._timeout_ms
            # Do NOT change the instrument mode here.  The SA and NA workers
            # each call select_sa_mode() / select_na_mode() before their
            # configure, so whichever mode the user is actively driving is
            # the one selected; leaving the FF alone at connect time means a
            # tab switch (SA <-> NA) is what changes the mode.
        except Exception as e:
            try: ff.close()
            except Exception: pass
            self.ff_connect_done.emit(
                None, f"{ip} accepted the connection but did not identify "
                      f"itself:\n\n{e}\n\nProbably not a FieldFox at this "
                      "address.")
            return
        # If the instrument is already sitting in NA mode (typical after a
        # front-panel calibration), snapshot its sweep setup so the NA tab
        # can start from the instrument's state instead of GUI defaults.
        # Deliberately no mode switch here - connect never changes modes.
        na_state = None
        try:
            mode = ff.inst.query('INST:SEL?').strip().strip('"').upper()
            if mode == "NA":
                na_state = ff.read_na_actual()
        except Exception:
            na_state = None
        self.ff_connect_done.emit(ff, {"idn": idn, "na": na_state})

    @QtCore.pyqtSlot(object, object)
    def _on_ff_connect_done(self, ff, payload):
        self.ff_connect_btn.setEnabled(True)
        if ff is None:
            msg = str(payload)
            self._ff_show_error("FieldFox connection failed", msg)
            self._ff_set_status("Connection failed.")
            self._log(f"FieldFox: connection failed: {msg.splitlines()[0]}")
            return
        idn = payload["idn"]
        self.ff = ff
        self.ff_idn_lbl.setText(idn)
        self.ff_connect_btn.setText("Disconnect")
        self._ff_set_status("Connected.")
        self._log(f"FieldFox connected: {idn}")
        self._ff_set_button_state(connected=True, single=False, continuous=False)
        if payload.get("na"):
            self._na_load_instrument_state(payload["na"])

    def _na_load_instrument_state(self, a: dict):
        """Reflect the instrument's current NA sweep setup in the NA tab."""
        self.na_start_spin.setValue(a["start_hz"] / 1e9)
        self.na_stop_spin.setValue(a["stop_hz"] / 1e9)
        pts = int(a["points"])
        i = self.na_points_combo.findData(pts)
        if i < 0:                       # odd count from the front panel
            self.na_points_combo.addItem(str(pts), pts)
            i = self.na_points_combo.count() - 1
        self.na_points_combo.setCurrentIndex(i)
        msg = (f"Loaded instrument state: "
               f"{a['start_hz'] / 1e9:.4f}–{a['stop_hz'] / 1e9:.4f} GHz, "
               f"{pts} pts, user cal {'ON' if a.get('cal_on') else 'OFF'}")
        self._na_set_status(msg)
        self._log(f"FieldFox NA: {msg}")

    def _ff_disconnect(self):
        # Stop the continuous workers (SA and NA) first so we don't yank the
        # socket out from under them.  self.ff is shared with the NA tab.
        self._ff_stop_continuous(join_timeout=2.0)
        self._na_stop_continuous(join_timeout=2.0)
        for w in (self._ff_worker, self._na_worker, self._noise_worker):
            if w is not None and w.is_alive():
                w.join(timeout=2.0)
        if self.ff is not None:
            # Give the instrument back to the bench: live sweep + the
            # full 4-trace layout (best-effort - the link may be dead).
            try: self.ff.restore_front_panel()
            except Exception: pass
            try: self.ff.close()
            except Exception: pass
            self.ff = None
        if getattr(self, "ff_ip_edit", None) is None:
            return
        self.ff_idn_lbl.setText("(not connected)")
        self.ff_connect_btn.setText("Connect")
        self._ff_set_status("Disconnected.")
        self._log("FieldFox disconnected.")
        self._ff_set_button_state(connected=False, single=False, continuous=False)

    # -- Config parsing ----------------------------------------------------
    def _ff_read_user_config(self) -> dict:
        start_hz = self.ff_start_spin.value() * 1e9
        stop_hz  = self.ff_stop_spin.value()  * 1e9
        if not (stop_hz > start_hz):
            raise ValueError("Stop frequency must be greater than start.")
        pdata = self.ff_points_combo.currentData()
        points = int(pdata) if pdata is not None else int(self.ff_points_combo.currentText())
        rbw_hz = (None if self.ff_rbw_auto.isChecked()
                  else _ff_parse_bw(self.ff_rbw_combo.currentText()))
        vbw_hz = (None if self.ff_vbw_auto.isChecked()
                  else _ff_parse_bw(self.ff_vbw_combo.currentText()))
        return {
            "start_hz": start_hz, "stop_hz": stop_hz,
            "rbw_hz":   rbw_hz,   "vbw_hz":  vbw_hz,
            "points":   points,
        }

    # -- Single sweep ------------------------------------------------------
    def _ff_single_sweep(self):
        if self.ff is None:
            return
        if (self._ff_continuous_worker is not None
                and self._ff_continuous_worker.is_alive()):
            self._ff_show_error("Busy", "Stop the continuous sweep first.")
            return
        if self._ff_worker is not None and self._ff_worker.is_alive():
            return
        try:
            cfg = self._ff_read_user_config()
        except ValueError as e:
            self._ff_show_error("Bad configuration", str(e))
            return
        self._ff_set_status("Sweeping…")
        self._ff_set_button_state(connected=True, single=True, continuous=False)
        self._ff_worker = Thread(
            target=self._ff_single_sweep_worker, args=(cfg,), daemon=True)
        self._ff_worker.start()

    def _ff_single_sweep_worker(self, cfg: dict):
        try:
            # Re-select SA mode in case the NA tab switched the FieldFox.
            self.ff.select_sa_mode()
            self.ff.configure(cfg["start_hz"], cfg["stop_hz"],
                              cfg["rbw_hz"], cfg["vbw_hz"], cfg["points"])
            freq, amp = self.ff.sweep_once()
            actual = self.ff.read_actual()
            self.ff_sweep_ready.emit(freq, amp, actual, False)
            self.ff_status_signal.emit(
                f"Sweep complete — {len(freq)} points, "
                f"RBW={_ff_fmt_bw(actual['rbw_hz'])}, "
                f"VBW={_ff_fmt_bw(actual['vbw_hz'])}.")
        except Exception as e:
            self.ff_error_signal.emit("Sweep failed", str(e))
            self.ff_status_signal.emit("Sweep failed.")
        finally:
            self.ff_worker_finished.emit(False)

    # -- Continuous sweep --------------------------------------------------
    def _ff_start_continuous(self):
        if self.ff is None:
            return
        if (self._ff_continuous_worker is not None
                and self._ff_continuous_worker.is_alive()):
            return
        try:
            cfg = self._ff_read_user_config()
            interval = float(self.ff_interval_spin.value())
        except ValueError as e:
            self._ff_show_error("Bad configuration", str(e))
            return
        try:
            # Re-select SA mode in case the NA tab switched the FieldFox.
            self.ff.select_sa_mode()
            self.ff.configure(cfg["start_hz"], cfg["stop_hz"],
                              cfg["rbw_hz"], cfg["vbw_hz"], cfg["points"])
            self.ff_last_settings = self.ff.read_actual()
        except Exception as e:
            self._ff_show_error("Configure failed", str(e))
            return
        self._ff_stop_event.clear()
        self._ff_set_button_state(connected=True, single=False, continuous=True)
        self._ff_set_status(
            f"Continuous sweep every {interval:g} s. Watching peak…")
        self._ff_continuous_worker = Thread(
            target=self._ff_continuous_worker_fn, args=(interval,), daemon=True)
        self._ff_continuous_worker.start()

    def _ff_continuous_worker_fn(self, interval: float):
        try:
            while not self._ff_stop_event.is_set():
                try:
                    freq, amp = self.ff.sweep_once()
                except Exception as e:
                    self.ff_status_signal.emit(f"Sweep error: {e}")
                    # Back off but keep trying until user hits Stop.
                    if self._ff_stop_event.wait(interval):
                        break
                    continue
                self.ff_sweep_ready.emit(
                    freq, amp, self.ff_last_settings, True)
                # Interruptible sleep: wait() returns True when Stop fires.
                if self._ff_stop_event.wait(interval):
                    break
        finally:
            self.ff_worker_finished.emit(True)

    def _ff_stop_continuous(self, join_timeout: float = 0.0):
        self._ff_stop_event.set()
        if join_timeout > 0:
            w = self._ff_continuous_worker
            if w is not None and w.is_alive():
                w.join(timeout=join_timeout)

    # -- Signal slots (run on UI thread) -----------------------------------
    @QtCore.pyqtSlot(object, object, dict, bool)
    def _ff_on_sweep_ready(self, freq, amp, actual: dict, is_continuous: bool):
        self.ff_last_freq = freq
        self.ff_last_amp = amp
        self.ff_last_settings = actual
        self._ff_plot_spectrum()
        if is_continuous:
            peak_i = int(np.argmax(amp))
            peak_a = float(amp[peak_i])
            peak_f = float(freq[peak_i])
            self.ff_peak_powers.append(peak_a)
            self.ff_peak_freqs.append(peak_f)
            self._ff_plot_histograms()
            self._ff_set_status(
                f"[{len(self.ff_peak_powers)}] peak "
                f"{peak_a:.2f} dBm @ {peak_f / 1e9:.4f} GHz")
        if getattr(self, "ff_save_btn", None) is not None:
            self.ff_save_btn.setEnabled(True)

    @QtCore.pyqtSlot(str)
    def _ff_set_status(self, msg: str):
        if getattr(self, "ff_status_lbl", None) is not None:
            self.ff_status_lbl.setText(msg)

    @QtCore.pyqtSlot(str, str)
    def _ff_show_error(self, title: str, body: str):
        QtWidgets.QMessageBox.critical(self, title, body)

    @QtCore.pyqtSlot(bool)
    def _ff_on_worker_finished(self, was_continuous: bool):
        connected = self.ff is not None
        self._ff_set_button_state(
            connected=connected, single=False, continuous=False)
        if was_continuous and connected:
            n = len(self.ff_peak_powers)
            self._ff_set_status(
                f"Continuous sweep stopped. {n} peaks recorded.")

    # -- Plotting ----------------------------------------------------------
    def _ff_plot_spectrum(self):
        if self.ff_last_freq is None or self.ff_last_amp is None:
            return
        self.ff_spec_curve.setData(self.ff_last_freq, self.ff_last_amp)
        peak_i = int(np.argmax(self.ff_last_amp))
        peak_f = float(self.ff_last_freq[peak_i])
        peak_a = float(self.ff_last_amp[peak_i])
        self.ff_peak_line.setPos(peak_f)
        self.ff_peak_line.setVisible(True)
        self.ff_peak_text.setText(
            f"peak {peak_a:.2f} dBm  @  {peak_f / 1e9:.4f} GHz")
        self.ff_peak_text.setPos(peak_f, peak_a)
        self.ff_peak_text.setVisible(True)
        self.ff_spec_widget.setTitle(
            f"<span style='color:#4ec9b0'>"
            f"{len(self.ff_last_freq)} pts  "
            f"RBW={_ff_fmt_bw(self.ff_last_settings.get('rbw_hz', 0))}  "
            f"VBW={_ff_fmt_bw(self.ff_last_settings.get('vbw_hz', 0))}"
            f"</span>")

    def _ff_plot_histograms(self):
        n = len(self.ff_peak_powers)
        if n == 0:
            self.ff_hist_pwr_curve.setData([], [])
            self.ff_hist_frq_curve.setData([], [])
            self.ff_hist_stats_lbl.setText("No sweeps yet.")
            return
        pwr = np.asarray(self.ff_peak_powers, dtype=np.float64)
        frq = np.asarray(self.ff_peak_freqs,  dtype=np.float64)
        # Auto binning; floor to 8 to avoid degenerate bars, cap at 64.
        nbins = max(8, min(64, int(np.ceil(np.sqrt(n)))))
        pwr_counts, pwr_edges = np.histogram(pwr, bins=nbins)
        frq_counts, frq_edges = np.histogram(frq, bins=nbins)
        self.ff_hist_pwr_curve.setData(pwr_edges, pwr_counts, stepMode="center")
        self.ff_hist_frq_curve.setData(frq_edges, frq_counts, stepMode="center")
        self.ff_hist_stats_lbl.setText(
            f"Samples: {n}   "
            f"Power dBm — min {pwr.min():.2f}, mean {pwr.mean():.2f}, "
            f"max {pwr.max():.2f}   "
            f"Freq GHz — min {frq.min()/1e9:.4f}, "
            f"mean {frq.mean()/1e9:.4f}, max {frq.max()/1e9:.4f}")

    def _ff_clear_histograms(self):
        self.ff_peak_powers.clear()
        self.ff_peak_freqs.clear()
        self._ff_plot_histograms()
        self._ff_set_status("Histograms cleared.")

    # -- CSV / directory --------------------------------------------------
    def _ff_browse_dir(self):
        d = QtWidgets.QFileDialog.getExistingDirectory(
            self, "Select save directory",
            self.ff_dir_edit.text() or os.getcwd())
        if d:
            self.ff_dir_edit.setText(d)

    def _ff_save_csv(self):
        if self.ff_last_freq is None or self.ff_last_amp is None:
            self._ff_show_error("No data", "Take a sweep first.")
            return
        target_dir = self.ff_dir_edit.text().strip() or FF_DEFAULT_DIR
        try:
            os.makedirs(target_dir, exist_ok=True)
        except OSError as e:
            self._ff_show_error("Bad directory", str(e))
            return
        default_name = f"fieldfox_sa_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save FieldFox spectrum",
            os.path.join(target_dir, default_name),
            "CSV files (*.csv);;All files (*)")
        if not path:
            return
        try:
            _ff_write_csv(path, self.ff_last_freq,
                          self.ff_last_amp, self.ff_last_settings)
            self._ff_set_status(f"Saved: {os.path.basename(path)}")
        except OSError as e:
            self._ff_show_error("Save failed", str(e))
            self._ff_set_status("Save failed.")

    # ================================================================
    # FieldFox Y-factor noise tab
    # ================================================================
    # Classic hot/cold noise measurement: the user manually switches a
    # calibrated noise diode OFF (cold) and ON (hot) and captures one SA
    # trace in each state.  With the diode's ENR table and the source's
    # cold physical temperature, the Y-factor gives the noise temperature
    # and noise figure of the chain feeding the FieldFox:
    #     Y   = P_hot / P_off              (linear power ratio per point)
    #     T_h = T0·ENR_lin + T_c           (excess noise rides on T_c)
    #     T_e = (T_h − Y·T_c)/(Y − 1)
    #     F   = 1 + T_e/T0,  NF = 10·log10(F)
    # With T_c = T0 = 290 K this reduces to the familiar
    # NF = ENR_dB − 10·log10(Y−1).
    def _build_noise_tab(self, parent: QtWidgets.QWidget):
        root = QtWidgets.QHBoxLayout(parent)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        if not _HAVE_PYVISA:
            placeholder = QtWidgets.QLabel(
                "pyvisa / pyvisa-py not installed.\n\n"
                "Run:  pip install pyvisa pyvisa-py\n"
                "then relaunch the GUI to enable noise measurements.")
            placeholder.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            placeholder.setStyleSheet("color:#e06c75; font-size:11pt;")
            root.addWidget(placeholder, 1)
            self.noise_cold_btn = None
            return

        mono = "font-family: 'Menlo','Consolas',monospace;"
        self._noise_results: Optional[dict] = None

        # -------- Left column: controls --------
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(10)
        root.addLayout(left, 0)

        # Sweep configuration (same controls as the SA tab, noise defaults)
        cfg = QtWidgets.QGroupBox("Sweep Configuration")
        cg = QtWidgets.QGridLayout(cfg)
        cg.setHorizontalSpacing(8)

        self.noise_start_spin = QtWidgets.QDoubleSpinBox()
        self.noise_start_spin.setRange(0.0001, 26.5)
        self.noise_start_spin.setDecimals(4)
        self.noise_start_spin.setSingleStep(0.1)
        self.noise_start_spin.setValue(NOISE_DEFAULT_START_HZ / 1e9)
        self.noise_start_spin.setSuffix(" GHz")

        self.noise_stop_spin = QtWidgets.QDoubleSpinBox()
        self.noise_stop_spin.setRange(0.0002, 26.5)
        self.noise_stop_spin.setDecimals(4)
        self.noise_stop_spin.setSingleStep(0.1)
        self.noise_stop_spin.setValue(NOISE_DEFAULT_STOP_HZ / 1e9)
        self.noise_stop_spin.setSuffix(" GHz")

        self.noise_points_combo = QtWidgets.QComboBox()
        for p in FF_SWEEP_POINTS:
            self.noise_points_combo.addItem(str(p), p)
        self.noise_points_combo.setCurrentIndex(
            FF_SWEEP_POINTS.index(NOISE_DEFAULT_POINTS)
            if NOISE_DEFAULT_POINTS in FF_SWEEP_POINTS else 2)

        bw_values = [_ff_fmt_bw(b) for b in FF_BW_PRESETS_HZ]
        self.noise_rbw_combo = QtWidgets.QComboBox()
        self.noise_rbw_combo.setEditable(True)
        self.noise_rbw_combo.addItems(bw_values)
        self.noise_rbw_combo.setCurrentText(_ff_fmt_bw(NOISE_DEFAULT_RBW_HZ))
        self.noise_rbw_auto = QtWidgets.QCheckBox("Auto")
        self.noise_rbw_auto.toggled.connect(
            lambda on: self.noise_rbw_combo.setEnabled(not on))

        self.noise_vbw_combo = QtWidgets.QComboBox()
        self.noise_vbw_combo.setEditable(True)
        self.noise_vbw_combo.addItems(bw_values)
        self.noise_vbw_combo.setCurrentText(_ff_fmt_bw(NOISE_DEFAULT_VBW_HZ))
        self.noise_vbw_auto = QtWidgets.QCheckBox("Auto")
        self.noise_vbw_auto.toggled.connect(
            lambda on: self.noise_vbw_combo.setEnabled(not on))

        self.noise_avg_spin = QtWidgets.QSpinBox()
        self.noise_avg_spin.setRange(1, 100)
        self.noise_avg_spin.setValue(1)
        self.noise_avg_spin.setToolTip(
            "Sweeps averaged (in linear power) per trace.  More averages "
            "lower the trace variance, at the cost of measurement time.")

        r = 0
        cg.addWidget(QtWidgets.QLabel("Start:"),    r, 0); cg.addWidget(self.noise_start_spin,   r, 1, 1, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("Stop:"),     r, 0); cg.addWidget(self.noise_stop_spin,    r, 1, 1, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("Points:"),   r, 0); cg.addWidget(self.noise_points_combo, r, 1, 1, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("RBW:"),      r, 0); cg.addWidget(self.noise_rbw_combo,    r, 1);       cg.addWidget(self.noise_rbw_auto, r, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("VBW:"),      r, 0); cg.addWidget(self.noise_vbw_combo,    r, 1);       cg.addWidget(self.noise_vbw_auto, r, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("Averages:"), r, 0); cg.addWidget(self.noise_avg_spin,     r, 1, 1, 2); r += 1
        left.addWidget(cfg)

        # Y-factor measurement actions
        meas = QtWidgets.QGroupBox("Y-Factor Measurement")
        mg = QtWidgets.QGridLayout(meas)
        hint = QtWidgets.QLabel(
            "Switch the noise diode by hand, then run the matching sweep.")
        hint.setStyleSheet("color:#8fa2b8;")
        hint.setWordWrap(True)
        self.noise_cold_btn = QtWidgets.QPushButton("Sweep — Diode OFF (cold)")
        self.noise_cold_btn.clicked.connect(lambda: self._noise_measure(False))
        self.noise_hot_btn = QtWidgets.QPushButton("Sweep — Diode ON (hot)")
        self.noise_hot_btn.clicked.connect(lambda: self._noise_measure(True))
        self.noise_clear_btn = QtWidgets.QPushButton("Clear Traces")
        self.noise_clear_btn.clicked.connect(self._noise_clear)
        self.noise_save_btn = QtWidgets.QPushButton("Save CSV…")
        self.noise_save_btn.clicked.connect(self._noise_save_csv)
        mg.addWidget(hint,                 0, 0, 1, 2)
        mg.addWidget(self.noise_cold_btn,  1, 0, 1, 2)
        mg.addWidget(self.noise_hot_btn,   2, 0, 1, 2)
        mg.addWidget(self.noise_clear_btn, 3, 0)
        mg.addWidget(self.noise_save_btn,  3, 1)
        left.addWidget(meas)

        # Noise source: cold physical temperature + editable ENR table
        src = QtWidgets.QGroupBox("Noise Source")
        sg = QtWidgets.QGridLayout(src)
        sg.addWidget(QtWidgets.QLabel("T_cold (phys):"), 0, 0)
        self.noise_tcold_spin = QtWidgets.QDoubleSpinBox()
        self.noise_tcold_spin.setRange(4.0, 400.0)
        self.noise_tcold_spin.setDecimals(1)
        self.noise_tcold_spin.setSingleStep(1.0)
        self.noise_tcold_spin.setValue(NOISE_DEFAULT_TCOLD_K)
        self.noise_tcold_spin.setSuffix(" K")
        self.noise_tcold_spin.setToolTip(
            "Physical temperature of the noise source with the diode OFF.")
        self.noise_tcold_spin.valueChanged.connect(
            lambda _v: self._noise_update_results())
        sg.addWidget(self.noise_tcold_spin, 0, 1)

        self.noise_enr_table = QtWidgets.QTableWidget(len(NOISE_DEFAULT_ENR), 2)
        self.noise_enr_table.setHorizontalHeaderLabels(
            ["Freq (GHz)", "ENR (dB)"])
        self.noise_enr_table.verticalHeader().setVisible(False)
        self.noise_enr_table.horizontalHeader().setSectionResizeMode(
            QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.noise_enr_table.blockSignals(True)
        for i, (f_hz, enr_db) in enumerate(NOISE_DEFAULT_ENR):
            self.noise_enr_table.setItem(
                i, 0, QtWidgets.QTableWidgetItem(f"{f_hz / 1e9:g}"))
            self.noise_enr_table.setItem(
                i, 1, QtWidgets.QTableWidgetItem(f"{enr_db:.2f}"))
        self.noise_enr_table.blockSignals(False)
        self.noise_enr_table.setMinimumHeight(240)
        self.noise_enr_table.itemChanged.connect(
            lambda _it: self._noise_update_results())
        sg.addWidget(self.noise_enr_table, 1, 0, 1, 2)

        enr_add_btn = QtWidgets.QPushButton("Add Row")
        enr_add_btn.clicked.connect(self._noise_enr_add_row)
        enr_del_btn = QtWidgets.QPushButton("Remove Row")
        enr_del_btn.clicked.connect(self._noise_enr_del_row)
        sg.addWidget(enr_add_btn, 2, 0)
        sg.addWidget(enr_del_btn, 2, 1)
        left.addWidget(src)

        # Status
        status_box = QtWidgets.QGroupBox("Status")
        sv = QtWidgets.QVBoxLayout(status_box)
        self.noise_status_lbl = QtWidgets.QLabel(
            "Ready. Connect to the FieldFox on the Comm tab.")
        self.noise_status_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.noise_status_lbl.setWordWrap(True)
        sv.addWidget(self.noise_status_lbl)
        left.addWidget(status_box)
        left.addStretch(1)

        # -------- Right: plots --------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(0)
        root.addLayout(right, 1)

        title_row = QtWidgets.QHBoxLayout()
        self.noise_title_lbl = QtWidgets.QLabel("FieldFox  ·  Y-Factor Noise")
        self.noise_title_lbl.setStyleSheet(
            "color:#4ec9b0; font-size:14pt; font-weight:600; letter-spacing:1px;")
        self.noise_subtitle_lbl = QtWidgets.QLabel("Idle")
        self.noise_subtitle_lbl.setStyleSheet(
            "color:#5a6877; font-size:10pt; letter-spacing:2px;")
        title_row.addWidget(self.noise_title_lbl)
        title_row.addStretch(1)
        title_row.addWidget(self.noise_subtitle_lbl)
        right.addLayout(title_row)

        # Hot/cold power traces
        self.noise_pwr_widget = pg.PlotWidget()
        self.noise_pwr_widget.setLabel("left", "Noise power", units="dBm")
        self.noise_pwr_widget.setLabel("bottom", "Frequency", units="Hz")
        self.noise_pwr_widget.showGrid(x=True, y=True, alpha=0.2)
        self.noise_pwr_widget.addLegend(offset=(10, 10))
        self.noise_hot_curve = self.noise_pwr_widget.plot(
            pen=pg.mkPen("#e06c75", width=1.4), name="Diode ON (hot)")
        self.noise_cold_curve = self.noise_pwr_widget.plot(
            pen=pg.mkPen("#61afef", width=1.4), name="Diode OFF (cold)")

        # Computed noise figure
        self.noise_nf_widget = pg.PlotWidget()
        self.noise_nf_widget.setLabel("left", "Noise figure", units="dB")
        self.noise_nf_widget.setLabel("bottom", "Frequency", units="Hz")
        self.noise_nf_widget.showGrid(x=True, y=True, alpha=0.2)
        self.noise_nf_curve = self.noise_nf_widget.plot(
            pen=pg.mkPen("#4ec9b0", width=1.6), connect="finite")
        self.noise_nf_widget.setXLink(self.noise_pwr_widget)

        self.noise_result_lbl = QtWidgets.QLabel(
            "Capture a cold and a hot trace to compute the noise figure.")
        self.noise_result_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.noise_result_lbl.setWordWrap(True)

        nf_container = QtWidgets.QWidget()
        nc = QtWidgets.QVBoxLayout(nf_container)
        nc.setContentsMargins(0, 0, 0, 0)
        nc.addWidget(self.noise_result_lbl)
        nc.addWidget(self.noise_nf_widget, 1)

        noise_split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Vertical)
        noise_split.addWidget(self.noise_pwr_widget)
        noise_split.addWidget(nf_container)
        noise_split.setSizes([380, 380])
        noise_split.setChildrenCollapsible(False)
        right.addWidget(noise_split, 1)

        self._noise_sync_buttons()

    # -- Button gating ------------------------------------------------------
    def _noise_sync_buttons(self):
        if getattr(self, "noise_cold_btn", None) is None:
            return                                   # placeholder mode
        connected = self.ff is not None
        busy = self._noise_worker is not None and self._noise_worker.is_alive()
        self.noise_cold_btn.setEnabled(connected and not busy)
        self.noise_hot_btn.setEnabled(connected and not busy)
        for w in (self.noise_start_spin, self.noise_stop_spin,
                  self.noise_points_combo, self.noise_rbw_combo,
                  self.noise_vbw_combo, self.noise_rbw_auto,
                  self.noise_vbw_auto, self.noise_avg_spin):
            w.setEnabled(not busy)
        if not busy:
            self.noise_rbw_combo.setEnabled(not self.noise_rbw_auto.isChecked())
            self.noise_vbw_combo.setEnabled(not self.noise_vbw_auto.isChecked())
        self.noise_save_btn.setEnabled(self._noise_results is not None)
        self.noise_subtitle_lbl.setText(
            "Sweeping…" if busy else ("Connected" if connected else "Idle"))

    # -- Config / measurement ------------------------------------------------
    def _noise_read_user_config(self) -> dict:
        start_hz = self.noise_start_spin.value() * 1e9
        stop_hz  = self.noise_stop_spin.value()  * 1e9
        if not (stop_hz > start_hz):
            raise ValueError("Stop frequency must be greater than start.")
        pdata = self.noise_points_combo.currentData()
        points = (int(pdata) if pdata is not None
                  else int(self.noise_points_combo.currentText()))
        rbw_hz = (None if self.noise_rbw_auto.isChecked()
                  else _ff_parse_bw(self.noise_rbw_combo.currentText()))
        vbw_hz = (None if self.noise_vbw_auto.isChecked()
                  else _ff_parse_bw(self.noise_vbw_combo.currentText()))
        return {
            "start_hz": start_hz, "stop_hz": stop_hz,
            "rbw_hz":   rbw_hz,   "vbw_hz":  vbw_hz,
            "points":   points,
        }

    def _noise_measure(self, is_hot: bool):
        if self.ff is None:
            return
        if self._noise_worker is not None and self._noise_worker.is_alive():
            return
        for w, what in ((self._ff_continuous_worker, "SA continuous sweep"),
                        (self._na_continuous_worker, "NA continuous sweep")):
            if w is not None and w.is_alive():
                self._ff_show_error("Busy", f"Stop the {what} first.")
                return
        try:
            cfg = self._noise_read_user_config()
        except ValueError as e:
            self._ff_show_error("Bad configuration", str(e))
            return
        n_avg = int(self.noise_avg_spin.value())
        label = "hot (diode ON)" if is_hot else "cold (diode OFF)"
        self._noise_set_status(f"Sweeping {label}…")
        self._noise_worker = Thread(
            target=self._noise_sweep_worker, args=(cfg, n_avg, is_hot),
            daemon=True)
        self._noise_worker.start()
        self._noise_sync_buttons()

    def _noise_sweep_worker(self, cfg: dict, n_avg: int, is_hot: bool):
        label = "hot (diode ON)" if is_hot else "cold (diode OFF)"
        try:
            # Re-select SA mode in case the NA tab switched the FieldFox.
            self.ff.select_sa_mode()
            self.ff.configure(cfg["start_hz"], cfg["stop_hz"],
                              cfg["rbw_hz"], cfg["vbw_hz"], cfg["points"])
            lin_acc = None
            count = 0
            freq = None
            for i in range(n_avg):
                if n_avg > 1:
                    self.noise_status_signal.emit(
                        f"Sweeping {label}: {i + 1}/{n_avg}…")
                freq, amp = self.ff.sweep_once()
                lin = np.power(10.0, np.asarray(amp, dtype=float) / 10.0)
                if lin_acc is None or lin_acc.shape != lin.shape:
                    lin_acc, count = lin, 1   # (re)start on size change
                else:
                    lin_acc = lin_acc + lin
                    count += 1
            amp_avg = 10.0 * np.log10(lin_acc / count)
            actual = self.ff.read_actual()
            self.noise_sweep_ready.emit(freq, amp_avg, actual, is_hot)
            self.noise_status_signal.emit(
                f"{label} trace captured — {len(freq)} points, "
                f"RBW={_ff_fmt_bw(actual['rbw_hz'])}, "
                f"VBW={_ff_fmt_bw(actual['vbw_hz'])}, {count} avg.")
        except Exception as e:
            self.ff_error_signal.emit("Noise sweep failed", str(e))
            self.noise_status_signal.emit(f"{label} sweep failed.")
        finally:
            self.noise_worker_finished.emit()

    # -- Signal slots (run on UI thread) --------------------------------------
    @QtCore.pyqtSlot(object, object, dict, bool)
    def _noise_on_sweep_ready(self, freq, amp, actual: dict, is_hot: bool):
        if is_hot:
            self.noise_hot_freq, self.noise_hot_amp = freq, amp
        else:
            self.noise_cold_freq, self.noise_cold_amp = freq, amp
        self.noise_last_settings = actual
        self._noise_update_results()

    @QtCore.pyqtSlot(str)
    def _noise_set_status(self, msg: str):
        if getattr(self, "noise_status_lbl", None) is not None:
            self.noise_status_lbl.setText(msg)

    @QtCore.pyqtSlot()
    def _noise_on_worker_finished(self):
        self._noise_sync_buttons()

    # -- ENR table -------------------------------------------------------------
    def _noise_enr_add_row(self):
        self.noise_enr_table.insertRow(self.noise_enr_table.rowCount())

    def _noise_enr_del_row(self):
        row = self.noise_enr_table.currentRow()
        if row < 0:
            row = self.noise_enr_table.rowCount() - 1
        if row >= 0:
            self.noise_enr_table.removeRow(row)
            self._noise_update_results()

    def _noise_enr_points(self) -> tuple[np.ndarray, np.ndarray]:
        """Valid (freq_Hz, ENR_dB) pairs from the table, sorted by
        frequency.  Blank or unparsable rows are skipped."""
        freqs, enrs = [], []
        for row in range(self.noise_enr_table.rowCount()):
            fi = self.noise_enr_table.item(row, 0)
            ei = self.noise_enr_table.item(row, 1)
            if fi is None or ei is None:
                continue
            try:
                f_ghz = float(fi.text())
                e_db  = float(ei.text())
            except ValueError:
                continue
            if f_ghz <= 0:
                continue
            freqs.append(f_ghz * 1e9)
            enrs.append(e_db)
        order = np.argsort(freqs)
        return (np.asarray(freqs, dtype=float)[order],
                np.asarray(enrs, dtype=float)[order])

    # -- Y-factor computation ---------------------------------------------------
    def _noise_update_results(self):
        if getattr(self, "noise_cold_btn", None) is None:
            return                                   # placeholder mode
        self._noise_results = None
        if self.noise_cold_amp is not None:
            self.noise_cold_curve.setData(self.noise_cold_freq,
                                          self.noise_cold_amp)
        else:
            self.noise_cold_curve.clear()
        if self.noise_hot_amp is not None:
            self.noise_hot_curve.setData(self.noise_hot_freq,
                                         self.noise_hot_amp)
        else:
            self.noise_hot_curve.clear()

        have_both = (self.noise_cold_amp is not None
                     and self.noise_hot_amp is not None)
        if not have_both:
            self.noise_nf_curve.clear()
            missing = []
            if self.noise_cold_amp is None:
                missing.append("cold (diode OFF)")
            if self.noise_hot_amp is None:
                missing.append("hot (diode ON)")
            self.noise_result_lbl.setText(
                "Waiting for " + " and ".join(missing) + " trace.")
            self._noise_sync_buttons()
            return
        if (len(self.noise_cold_freq) != len(self.noise_hot_freq)
                or not np.allclose(self.noise_cold_freq,
                                   self.noise_hot_freq)):
            self.noise_nf_curve.clear()
            self.noise_result_lbl.setText(
                "Hot/cold frequency grids differ — the sweep configuration "
                "changed between captures. Re-run one of the sweeps.")
            self._noise_sync_buttons()
            return
        enr_f, enr_db = self._noise_enr_points()
        if enr_f.size == 0:
            self.noise_nf_curve.clear()
            self.noise_result_lbl.setText(
                "ENR table has no valid rows — enter at least one "
                "frequency/ENR pair.")
            self._noise_sync_buttons()
            return

        freq = self.noise_cold_freq
        # np.interp clamps to the end values outside the table's range.
        enr_interp = np.interp(freq, enr_f, enr_db)
        t_cold = float(self.noise_tcold_spin.value())
        y_db = self.noise_hot_amp - self.noise_cold_amp
        y = np.power(10.0, y_db / 10.0)
        t_hot = NOISE_T0_K * np.power(10.0, enr_interp / 10.0) + t_cold
        with np.errstate(divide="ignore", invalid="ignore"):
            t_e = np.where(y > 1.0, (t_hot - y * t_cold) / (y - 1.0), np.nan)
            nf_db = np.where(t_e >= 0,
                             10.0 * np.log10(1.0 + t_e / NOISE_T0_K), np.nan)
        self.noise_nf_curve.setData(freq, nf_db)

        valid = np.isfinite(nf_db)
        if not valid.any():
            self.noise_result_lbl.setText(
                "Y ≤ 1 across the band — hot and cold traces are "
                "indistinguishable. Is the diode actually switching, and is "
                "the SA noise floor low enough (narrow attenuation, "
                "preamp on)?")
            self._noise_sync_buttons()
            return
        extrap = (freq.min() < enr_f.min() - 1.0
                  or freq.max() > enr_f.max() + 1.0)
        med_nf = float(np.median(nf_db[valid]))
        med_te = float(np.median(t_e[valid]))
        med_y  = float(np.median(y_db[valid]))
        self._noise_results = {
            "freq": freq, "p_cold": self.noise_cold_amp,
            "p_hot": self.noise_hot_amp, "y_db": y_db,
            "enr_db": enr_interp, "nf_db": nf_db, "t_e": t_e,
            "t_cold": t_cold,
        }
        n_bad = int((~valid).sum())
        msg = (f"Median: Y = {med_y:.2f} dB, NF = {med_nf:.2f} dB, "
               f"T_e = {med_te:.0f} K   (T_cold = {t_cold:g} K)")
        if n_bad:
            msg += f"   [{n_bad} point(s) with Y ≤ 1 dropped]"
        if extrap:
            msg += "   [ENR held flat outside the cal table range]"
        self.noise_result_lbl.setText(msg)
        self._noise_sync_buttons()

    # -- Housekeeping -----------------------------------------------------------
    def _noise_clear(self):
        self.noise_cold_freq = self.noise_cold_amp = None
        self.noise_hot_freq = self.noise_hot_amp = None
        self._noise_results = None
        self.noise_cold_curve.clear()
        self.noise_hot_curve.clear()
        self.noise_nf_curve.clear()
        self.noise_result_lbl.setText(
            "Capture a cold and a hot trace to compute the noise figure.")
        self._noise_set_status("Traces cleared.")
        self._noise_sync_buttons()

    def _noise_save_csv(self):
        res = self._noise_results
        if res is None:
            self._ff_show_error(
                "No data", "Capture matching cold and hot traces first.")
            return
        target_dir = FF_DEFAULT_DIR
        if getattr(self, "ff_dir_edit", None) is not None:
            target_dir = self.ff_dir_edit.text().strip() or FF_DEFAULT_DIR
        try:
            os.makedirs(target_dir, exist_ok=True)
        except OSError as e:
            self._ff_show_error("Bad directory", str(e))
            return
        default_name = f"fieldfox_noise_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save Y-factor noise measurement",
            os.path.join(target_dir, default_name),
            "CSV files (*.csv);;All files (*)")
        if not path:
            return
        s = self.noise_last_settings
        try:
            with open(path, "w", encoding="utf-8", newline="") as f:
                f.write("# FieldFox Y-factor noise measurement\n")
                f.write(f"# Generated: "
                        f"{datetime.datetime.now().isoformat(timespec='seconds')}\n")
                f.write(f"# RBW_Hz:  {s.get('rbw_hz', 0):.6f}\n")
                f.write(f"# VBW_Hz:  {s.get('vbw_hz', 0):.6f}\n")
                f.write(f"# Points:  {s.get('points', len(res['freq']))}\n")
                f.write(f"# Averages: {int(self.noise_avg_spin.value())}\n")
                f.write(f"# T_cold_K: {res['t_cold']:.2f}\n")
                f.write(f"# T0_K:     {NOISE_T0_K:.1f}\n")
                f.write("frequency_Hz,p_cold_dBm,p_hot_dBm,y_dB,"
                        "enr_dB,nf_dB,te_K\n")
                for i in range(len(res["freq"])):
                    f.write(f"{res['freq'][i]:.6f},"
                            f"{res['p_cold'][i]:.4f},"
                            f"{res['p_hot'][i]:.4f},"
                            f"{res['y_db'][i]:.4f},"
                            f"{res['enr_db'][i]:.4f},"
                            f"{res['nf_db'][i]:.4f},"
                            f"{res['t_e'][i]:.2f}\n")
            self._noise_set_status(f"Saved: {os.path.basename(path)}")
        except OSError as e:
            self._ff_show_error("Save failed", str(e))
            self._noise_set_status("Save failed.")

    # ================================================================
    # DRO bias-optimize tab
    # ================================================================
    def _build_dro_tab(self, parent: QtWidgets.QWidget):
        root = QtWidgets.QHBoxLayout(parent)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        # This tab drives DAC0/DAC1 on the Feather shield and reads spectra
        # off the FieldFox, so both must be present.  If pyvisa isn't
        # installed, drop a placeholder rather than a half-functional panel.
        if not _HAVE_PYVISA:
            placeholder = QtWidgets.QLabel(
                "DRO tune needs the FieldFox SA panel, which needs pyvisa.\n\n"
                "Run:  pip install pyvisa pyvisa-py\n"
                "then relaunch the GUI.")
            placeholder.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            placeholder.setStyleSheet("color:#e06c75; font-size:11pt;")
            root.addWidget(placeholder, 1)
            self.dro_prereq_lbl = None
            self.dro_start_btn  = None
            return

        mono = "font-family: 'Menlo','Consolas',monospace;"

        # -------- Left column: controls --------
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(10)
        root.addLayout(left, 0)

        # Prerequisites (updated by a small timer)
        prereq = QtWidgets.QGroupBox("Prerequisites")
        pl = QtWidgets.QVBoxLayout(prereq)
        self.dro_prereq_lbl = QtWidgets.QLabel("(refreshing…)")
        self.dro_prereq_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.dro_prereq_lbl.setWordWrap(True)
        pl.addWidget(self.dro_prereq_lbl)
        hint = QtWidgets.QLabel(
            "Sweep configuration (start/stop/RBW/VBW/points) is taken from "
            "the FieldFox SA tab. Set it there before starting.")
        hint.setStyleSheet("color:#5a6877; font-size:9pt;")
        hint.setWordWrap(True)
        pl.addWidget(hint)
        left.addWidget(prereq)

        # Target
        tg = QtWidgets.QGroupBox("Target peak")
        tgl = QtWidgets.QGridLayout(tg)
        self.dro_target_spin = QtWidgets.QDoubleSpinBox()
        self.dro_target_spin.setRange(0.001, 26.5)
        self.dro_target_spin.setDecimals(4)
        self.dro_target_spin.setSingleStep(0.01)
        self.dro_target_spin.setValue(DRO_DEFAULT_TARGET_GHZ)
        self.dro_target_spin.setSuffix(" GHz")
        self.dro_tol_spin = QtWidgets.QDoubleSpinBox()
        self.dro_tol_spin.setRange(0.001, 5000.0)
        self.dro_tol_spin.setDecimals(3)
        self.dro_tol_spin.setSingleStep(1.0)
        self.dro_tol_spin.setValue(DRO_DEFAULT_TOL_MHZ)
        self.dro_tol_spin.setSuffix(" MHz")
        tgl.addWidget(QtWidgets.QLabel("Freq:"), 0, 0)
        tgl.addWidget(self.dro_target_spin,      0, 1)
        tgl.addWidget(QtWidgets.QLabel("± tol:"),1, 0)
        tgl.addWidget(self.dro_tol_spin,         1, 1)
        left.addWidget(tg)

        # Sweep mode
        smode = QtWidgets.QGroupBox("Sweep mode")
        sm = QtWidgets.QHBoxLayout(smode)
        self.dro_rb_dac0 = QtWidgets.QRadioButton("DAC0 only")
        self.dro_rb_dac1 = QtWidgets.QRadioButton("DAC1 only")
        self.dro_rb_2d   = QtWidgets.QRadioButton("2D grid")
        self.dro_rb_dac0.setChecked(True)
        self.dro_mode_group = QtWidgets.QButtonGroup(self)
        for rb in (self.dro_rb_dac0, self.dro_rb_dac1, self.dro_rb_2d):
            self.dro_mode_group.addButton(rb)
            rb.toggled.connect(self._dro_apply_mode)
        sm.addWidget(self.dro_rb_dac0)
        sm.addWidget(self.dro_rb_dac1)
        sm.addWidget(self.dro_rb_2d)
        left.addWidget(smode)

        # DAC0 sweep row
        dac0 = QtWidgets.QGroupBox("DAC0  (VOUT0, Ch 0)")
        d0g = QtWidgets.QGridLayout(dac0)
        (self.dro_dac0_start, self.dro_dac0_stop,
         self.dro_dac0_steps, self.dro_dac0_fixed) = self._dro_make_dac_row(d0g)
        left.addWidget(dac0)

        # DAC1 sweep row
        dac1 = QtWidgets.QGroupBox("DAC1  (VOUT1, Ch 1)")
        d1g = QtWidgets.QGridLayout(dac1)
        (self.dro_dac1_start, self.dro_dac1_stop,
         self.dro_dac1_steps, self.dro_dac1_fixed) = self._dro_make_dac_row(d1g)
        left.addWidget(dac1)

        # Settle time
        st = QtWidgets.QGroupBox("Settle time")
        stg = QtWidgets.QGridLayout(st)
        self.dro_settle_spin = QtWidgets.QSpinBox()
        self.dro_settle_spin.setRange(0, 5000)
        self.dro_settle_spin.setSingleStep(10)
        self.dro_settle_spin.setValue(DRO_DEFAULT_SETTLE_MS)
        self.dro_settle_spin.setSuffix(" ms")
        stg.addWidget(QtWidgets.QLabel("Bias settle:"), 0, 0)
        stg.addWidget(self.dro_settle_spin,             0, 1)
        left.addWidget(st)

        # Actions
        act = QtWidgets.QGroupBox("Actions")
        ag = QtWidgets.QGridLayout(act)
        self.dro_start_btn = QtWidgets.QPushButton("● Start Optimize")
        self.dro_start_btn.setObjectName("startBtn")
        self.dro_start_btn.clicked.connect(self._dro_start)
        self.dro_stop_btn = QtWidgets.QPushButton("■ Stop")
        self.dro_stop_btn.setObjectName("stopBtn")
        self.dro_stop_btn.clicked.connect(self._dro_stop)
        self.dro_stop_btn.setEnabled(False)
        self.dro_save_btn = QtWidgets.QPushButton("Save CSV…")
        self.dro_save_btn.clicked.connect(self._dro_save_csv)
        self.dro_save_btn.setEnabled(False)
        self.dro_set_best_btn = QtWidgets.QPushButton("Set DACs to Best")
        self.dro_set_best_btn.clicked.connect(self._dro_set_dacs_to_best)
        self.dro_set_best_btn.setEnabled(False)
        ag.addWidget(self.dro_start_btn,    0, 0)
        ag.addWidget(self.dro_stop_btn,     0, 1)
        ag.addWidget(self.dro_save_btn,     1, 0)
        ag.addWidget(self.dro_set_best_btn, 1, 1)
        left.addWidget(act)
        left.addStretch(1)

        # -------- Right: progress + plot --------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(6)
        root.addLayout(right, 1)

        title_row = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("DRO Bias Optimize")
        title.setStyleSheet(
            "color:#4ec9b0; font-size:14pt; font-weight:600; letter-spacing:1px;")
        self.dro_subtitle = QtWidgets.QLabel("Idle")
        self.dro_subtitle.setStyleSheet(
            "color:#5a6877; font-size:10pt; letter-spacing:2px;")
        title_row.addWidget(title)
        title_row.addStretch(1)
        title_row.addWidget(self.dro_subtitle)
        right.addLayout(title_row)

        self.dro_progress_bar = QtWidgets.QProgressBar()
        self.dro_progress_bar.setValue(0)
        self.dro_progress_bar.setFormat("%v / %m")
        right.addWidget(self.dro_progress_bar)

        self.dro_status_lbl = QtWidgets.QLabel("Idle.")
        self.dro_status_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.dro_status_lbl.setWordWrap(True)
        right.addWidget(self.dro_status_lbl)

        # 1D plot: peak power vs voltage
        self.dro_plot1d = pg.PlotWidget()
        self.dro_plot1d.setLabel("left", "Peak power", units="dBm")
        self.dro_plot1d.setLabel("bottom", "Voltage", units="V")
        self.dro_plot1d.showGrid(x=True, y=True, alpha=0.2)
        self.dro_curve1d = self.dro_plot1d.plot(
            pen=pg.mkPen("#4ec9b0", width=1.6),
            symbol='o', symbolPen=None, symbolBrush="#4ec9b0", symbolSize=6)
        self.dro_best_marker1d = pg.ScatterPlotItem(
            pen=pg.mkPen("#e06c75", width=2), brush=None,
            size=14, symbol='o')
        self.dro_plot1d.addItem(self.dro_best_marker1d)

        # 2D heatmap: peak power over (DAC0, DAC1)
        self.dro_plot2d = pg.PlotWidget()
        self.dro_plot2d.setLabel("left",   "DAC0", units="V")
        self.dro_plot2d.setLabel("bottom", "DAC1", units="V")
        self.dro_img = pg.ImageItem(axisOrder='row-major')
        try:
            self.dro_img.setColorMap(pg.colormap.get("viridis"))
        except Exception:
            pass    # Older pyqtgraph: fall back to default LUT.
        self.dro_plot2d.addItem(self.dro_img)
        self.dro_best_marker2d = pg.ScatterPlotItem(
            pen=pg.mkPen("#e06c75", width=2), brush=None,
            size=16, symbol='+')
        self.dro_plot2d.addItem(self.dro_best_marker2d)

        self.dro_plot_stack = QtWidgets.QStackedWidget()
        self.dro_plot_stack.addWidget(self.dro_plot1d)
        self.dro_plot_stack.addWidget(self.dro_plot2d)
        right.addWidget(self.dro_plot_stack, 1)

        self._dro_apply_mode()

        # Prereq refresh: fast enough to feel snappy, slow enough not to
        # hammer the UI (we're only reading a handful of bools).
        self._dro_prereq_timer = QtCore.QTimer(self)
        self._dro_prereq_timer.setInterval(750)
        self._dro_prereq_timer.timeout.connect(self._dro_refresh_prereqs)
        self._dro_prereq_timer.start()
        self._dro_refresh_prereqs()

    def _dro_make_dac_row(self, layout: QtWidgets.QGridLayout):
        start = QtWidgets.QDoubleSpinBox()
        start.setRange(0.0, DAC_VMAX); start.setDecimals(3)
        start.setSingleStep(0.05); start.setValue(0.0); start.setSuffix(" V")
        stop = QtWidgets.QDoubleSpinBox()
        stop.setRange(0.0, DAC_VMAX);  stop.setDecimals(3)
        stop.setSingleStep(0.05); stop.setValue(DAC_VMAX); stop.setSuffix(" V")
        steps = QtWidgets.QSpinBox()
        steps.setRange(2, 401)
        steps.setValue(DRO_DEFAULT_STEPS)
        fixed = QtWidgets.QDoubleSpinBox()
        fixed.setRange(0.0, DAC_VMAX); fixed.setDecimals(3)
        fixed.setSingleStep(0.05); fixed.setValue(DRO_DEFAULT_FIXED_V)
        fixed.setSuffix(" V")
        layout.addWidget(QtWidgets.QLabel("Start:"), 0, 0); layout.addWidget(start, 0, 1)
        layout.addWidget(QtWidgets.QLabel("Stop:"),  0, 2); layout.addWidget(stop,  0, 3)
        layout.addWidget(QtWidgets.QLabel("Steps:"), 1, 0); layout.addWidget(steps, 1, 1)
        layout.addWidget(QtWidgets.QLabel("Fixed:"), 1, 2); layout.addWidget(fixed, 1, 3)
        return start, stop, steps, fixed

    def _dro_apply_mode(self):
        """Grey out the fields that don't apply in the current mode and
        switch the plot stack between 1D and 2D."""
        if not hasattr(self, "dro_rb_dac0"):
            return
        if self._dro_worker is not None and self._dro_worker.is_alive():
            return    # don't touch enable states mid-run
        sweep0 = self.dro_rb_dac0.isChecked() or self.dro_rb_2d.isChecked()
        sweep1 = self.dro_rb_dac1.isChecked() or self.dro_rb_2d.isChecked()
        for w in (self.dro_dac0_start, self.dro_dac0_stop, self.dro_dac0_steps):
            w.setEnabled(sweep0)
        self.dro_dac0_fixed.setEnabled(not sweep0)
        for w in (self.dro_dac1_start, self.dro_dac1_stop, self.dro_dac1_steps):
            w.setEnabled(sweep1)
        self.dro_dac1_fixed.setEnabled(not sweep1)
        self.dro_plot_stack.setCurrentIndex(1 if self.dro_rb_2d.isChecked() else 0)

    # -- Prerequisites ----------------------------------------------------
    def _dro_check_prereqs(self) -> tuple[bool, list[str]]:
        reasons: list[str] = []
        if self.ser is None:
            reasons.append("Feather not connected (Comm tab)")
        if self.ff is None:
            reasons.append("FieldFox not connected (FieldFox SA tab)")
        if not self.shield_dac_ok:
            reasons.append("MCP4728 DAC not detected on shield")
        if self.streaming:
            reasons.append("Feather streaming — stop from Streaming tab first")
        if (self._ff_continuous_worker is not None
                and self._ff_continuous_worker.is_alive()):
            reasons.append("FieldFox continuous sweep active — stop it first")
        return (not reasons, reasons)

    def _dro_refresh_prereqs(self):
        if getattr(self, "dro_prereq_lbl", None) is None:
            return
        ok, reasons = self._dro_check_prereqs()
        mono = "font-family: 'Menlo','Consolas',monospace;"
        if ok:
            self.dro_prereq_lbl.setText("✓ Ready to optimize")
            self.dro_prereq_lbl.setStyleSheet(f"color:#9adfaf; {mono}")
        else:
            self.dro_prereq_lbl.setText("✗ " + "\n✗ ".join(reasons))
            self.dro_prereq_lbl.setStyleSheet(f"color:#e69ea3; {mono}")
        running = self._dro_worker is not None and self._dro_worker.is_alive()
        self.dro_start_btn.setEnabled(ok and not running)

    # -- Start / stop -----------------------------------------------------
    def _dro_start(self):
        ok, reasons = self._dro_check_prereqs()
        if not ok:
            self._ff_show_error("Cannot start DRO optimize",
                                "Prerequisites not met:\n  • "
                                + "\n  • ".join(reasons))
            return
        if self._dro_worker is not None and self._dro_worker.is_alive():
            return
        # Kill auto-read on ADC/DAC tab so it doesn't race the DAC writes.
        if self.auto_read_check.isChecked():
            self.auto_read_check.setChecked(False)
        # Pull the FieldFox sweep config from the FieldFox SA tab.
        try:
            sweep_cfg = self._ff_read_user_config()
        except (ValueError, AttributeError) as e:
            self._ff_show_error("FieldFox configuration invalid", str(e))
            return

        # Build the (V0, V1) sweep grid based on mode.
        if self.dro_rb_dac0.isChecked():
            mode = "DAC0"
            v0_arr = np.linspace(self.dro_dac0_start.value(),
                                 self.dro_dac0_stop.value(),
                                 self.dro_dac0_steps.value())
            v1_arr = np.array([self.dro_dac1_fixed.value()])
        elif self.dro_rb_dac1.isChecked():
            mode = "DAC1"
            v0_arr = np.array([self.dro_dac0_fixed.value()])
            v1_arr = np.linspace(self.dro_dac1_start.value(),
                                 self.dro_dac1_stop.value(),
                                 self.dro_dac1_steps.value())
        else:
            mode = "2D"
            v0_arr = np.linspace(self.dro_dac0_start.value(),
                                 self.dro_dac0_stop.value(),
                                 self.dro_dac0_steps.value())
            v1_arr = np.linspace(self.dro_dac1_start.value(),
                                 self.dro_dac1_stop.value(),
                                 self.dro_dac1_steps.value())

        target_hz = self.dro_target_spin.value() * 1e9
        tol_hz    = self.dro_tol_spin.value() * 1e6
        # Sanity: the tolerance window must intersect the FieldFox sweep.
        if (target_hz + tol_hz < sweep_cfg["start_hz"]
                or target_hz - tol_hz > sweep_cfg["stop_hz"]):
            self._ff_show_error(
                "Target outside sweep",
                f"Target {target_hz/1e9:.4f} GHz ± {tol_hz/1e6:g} MHz is "
                f"outside the FieldFox sweep\n"
                f"{sweep_cfg['start_hz']/1e9:.4f} – "
                f"{sweep_cfg['stop_hz']/1e9:.4f} GHz.")
            return
        settle_s = self.dro_settle_spin.value() / 1000.0

        self.dro_v0_arr = v0_arr
        self.dro_v1_arr = v1_arr
        self.dro_power_grid = np.full((len(v0_arr), len(v1_arr)),
                                      DRO_MISSING_DBM, dtype=np.float64)
        self.dro_freq_grid = np.zeros_like(self.dro_power_grid)
        self._dro_reset_plots()
        self.dro_save_btn.setEnabled(False)
        self.dro_set_best_btn.setEnabled(False)

        self.dro_progress_bar.setMaximum(len(v0_arr) * len(v1_arr))
        self.dro_progress_bar.setValue(0)
        self.dro_subtitle.setText("Optimizing…")
        self.dro_status_lbl.setText(
            f"Mode: {mode}   Target: {target_hz/1e9:.4f} GHz "
            f"± {tol_hz/1e6:g} MHz   "
            f"Grid: {len(v0_arr)}×{len(v1_arr)} "
            f"= {len(v0_arr) * len(v1_arr)} points")
        self._dro_set_buttons_running(True)

        # Show the right plot for the mode.
        self.dro_plot_stack.setCurrentIndex(1 if mode == "2D" else 0)

        self._dro_stop_event.clear()
        self._dro_worker = Thread(
            target=self._dro_run,
            args=({"mode": mode,
                   "v0_arr": v0_arr, "v1_arr": v1_arr,
                   "target_hz": target_hz, "tol_hz": tol_hz,
                   "settle_s": settle_s}, sweep_cfg),
            daemon=True)
        self._dro_worker.start()

    def _dro_stop(self):
        self._dro_stop_event.set()
        self.dro_status_lbl.setText("Stopping…")

    def _dro_set_buttons_running(self, running: bool):
        self.dro_start_btn.setEnabled(not running)
        self.dro_stop_btn.setEnabled(running)
        for w in (self.dro_target_spin, self.dro_tol_spin,
                  self.dro_rb_dac0, self.dro_rb_dac1, self.dro_rb_2d,
                  self.dro_dac0_start, self.dro_dac0_stop,
                  self.dro_dac0_steps, self.dro_dac0_fixed,
                  self.dro_dac1_start, self.dro_dac1_stop,
                  self.dro_dac1_steps, self.dro_dac1_fixed,
                  self.dro_settle_spin):
            w.setEnabled(not running)
        if not running:
            self._dro_apply_mode()   # restore the per-mode gating

    # -- Worker -----------------------------------------------------------
    def _dro_run(self, cfg: dict, sweep_cfg: dict):
        try:
            self.ff.configure(sweep_cfg["start_hz"], sweep_cfg["stop_hz"],
                              sweep_cfg["rbw_hz"], sweep_cfg["vbw_hz"],
                              sweep_cfg["points"])
        except Exception as e:
            self.dro_error_signal.emit("FieldFox configure failed", str(e))
            self.dro_finished_signal.emit(
                {"error": str(e), "mode": cfg["mode"]})
            return

        target_hz = cfg["target_hz"]; tol_hz = cfg["tol_hz"]
        v0_arr = cfg["v0_arr"]; v1_arr = cfg["v1_arr"]
        settle_s = cfg["settle_s"]
        n0, n1 = len(v0_arr), len(v1_arr)
        total = n0 * n1
        power_grid = np.full((n0, n1), DRO_MISSING_DBM, dtype=np.float64)
        freq_grid  = np.zeros((n0, n1), dtype=np.float64)
        best = {"dbm": float("-inf"), "v0": None, "v1": None,
                "hz": 0.0, "i0": 0, "i1": 0}
        idx = 0
        stopped_early = False

        try:
            for i0, v0 in enumerate(v0_arr):
                if self._dro_stop_event.is_set():
                    stopped_early = True; break
                for i1, v1 in enumerate(v1_arr):
                    if self._dro_stop_event.is_set():
                        stopped_early = True; break
                    # Set both DACs so the un-swept one keeps its fixed
                    # value even if the shield lost power between points.
                    self._send(f"DACW 0 {_volts_to_dac_code(float(v0))}")
                    self._send(f"DACW 1 {_volts_to_dac_code(float(v1))}")
                    if settle_s > 0:
                        if self._dro_stop_event.wait(settle_s):
                            stopped_early = True; break
                    try:
                        freq, amp = self.ff.sweep_once()
                    except Exception as e:
                        self.dro_error_signal.emit("Sweep failed", str(e))
                        stopped_early = True; break

                    mask = ((freq >= target_hz - tol_hz)
                            & (freq <= target_hz + tol_hz))
                    if not mask.any():
                        peak_dbm, peak_hz = float("-inf"), 0.0
                    else:
                        window_amp = amp[mask]
                        window_frq = freq[mask]
                        k = int(np.argmax(window_amp))
                        peak_dbm = float(window_amp[k])
                        peak_hz = float(window_frq[k])

                    power_grid[i0, i1] = peak_dbm
                    freq_grid[i0, i1] = peak_hz
                    idx += 1
                    is_best = peak_dbm > best["dbm"]
                    if is_best:
                        best = {"dbm": peak_dbm,
                                "v0": float(v0), "v1": float(v1),
                                "hz": peak_hz, "i0": i0, "i1": i1}
                    self.dro_point_signal.emit({
                        "i0": i0, "i1": i1,
                        "v0": float(v0), "v1": float(v1),
                        "peak_dbm": peak_dbm, "peak_hz": peak_hz,
                        "is_best": is_best,
                        "best_v0": best["v0"], "best_v1": best["v1"],
                        "best_dbm": best["dbm"], "best_hz": best["hz"],
                    })
                    self.dro_progress_signal.emit(idx, total)
        finally:
            self.dro_finished_signal.emit({
                "mode": cfg["mode"],
                "v0_arr": v0_arr, "v1_arr": v1_arr,
                "power_grid": power_grid, "freq_grid": freq_grid,
                "best_v0": best["v0"], "best_v1": best["v1"],
                "best_dbm": best["dbm"], "best_hz": best["hz"],
                "best_i0": best["i0"], "best_i1": best["i1"],
                "target_hz": target_hz, "tol_hz": tol_hz,
                "stopped_early": stopped_early,
            })

    # -- UI-thread slots --------------------------------------------------
    @QtCore.pyqtSlot(int, int)
    def _dro_on_progress(self, done: int, total: int):
        self.dro_progress_bar.setMaximum(total)
        self.dro_progress_bar.setValue(done)

    @QtCore.pyqtSlot(dict)
    def _dro_on_point(self, p: dict):
        i0, i1 = p["i0"], p["i1"]
        if self.dro_power_grid is not None:
            self.dro_power_grid[i0, i1] = p["peak_dbm"]
            self.dro_freq_grid[i0, i1] = p["peak_hz"]
        self._dro_update_plot()
        peak_hz = p["peak_hz"]
        hz_str = (f"{peak_hz/1e9:.4f} GHz"
                  if peak_hz > 0 else "  no peak in window ")
        best_dbm = p["best_dbm"] if p["best_dbm"] != float("-inf") else 0.0
        best_str = ""
        if p["best_v0"] is not None:
            best_str = (f"   |   best V0={p['best_v0']:.3f} V "
                        f"V1={p['best_v1']:.3f} V  →  "
                        f"{best_dbm:+.2f} dBm @ {p['best_hz']/1e9:.4f} GHz")
        self.dro_status_lbl.setText(
            f"V0={p['v0']:.3f} V  V1={p['v1']:.3f} V  →  "
            f"{p['peak_dbm']:+7.2f} dBm @ {hz_str}{best_str}")

    @QtCore.pyqtSlot(dict)
    def _dro_on_finished(self, summary: dict):
        self.dro_last_summary = summary
        self._dro_set_buttons_running(False)
        if "error" in summary:
            self.dro_subtitle.setText("Failed")
            return
        have_best = summary.get("best_v0") is not None
        self.dro_save_btn.setEnabled(True)
        self.dro_set_best_btn.setEnabled(have_best and self.ser is not None)
        self.dro_subtitle.setText(
            "Stopped" if summary.get("stopped_early") else "Done")
        if not have_best:
            self.dro_status_lbl.setText(
                "No peak was found inside the target window at any bias.")
            return
        self.dro_status_lbl.setText(
            f"BEST — V0={summary['best_v0']:.3f} V  "
            f"V1={summary['best_v1']:.3f} V  →  "
            f"{summary['best_dbm']:+.2f} dBm @ "
            f"{summary['best_hz']/1e9:.4f} GHz"
            + ("   (run stopped early)"
               if summary.get("stopped_early") else ""))

    def _dro_set_dacs_to_best(self):
        s = self.dro_last_summary
        if not s or s.get("best_v0") is None or self.ser is None:
            return
        self._send(f"DACW 0 {_volts_to_dac_code(float(s['best_v0']))}")
        self._send(f"DACW 1 {_volts_to_dac_code(float(s['best_v1']))}")
        QtCore.QTimer.singleShot(NA_DAC_SETTLE_MS, self._read_all_adcs)
        self.dro_status_lbl.setText(
            f"DACs set — V0={s['best_v0']:.3f} V, "
            f"V1={s['best_v1']:.3f} V.")

    # -- Plotting ---------------------------------------------------------
    def _dro_reset_plots(self):
        self.dro_curve1d.setData([], [])
        self.dro_best_marker1d.setData([], [])
        self.dro_img.clear()
        self.dro_best_marker2d.setData([], [])

    def _dro_update_plot(self):
        grid = self.dro_power_grid
        if grid is None or self.dro_v0_arr is None or self.dro_v1_arr is None:
            return
        n0, n1 = grid.shape
        # 1D: exactly one axis has a single value.
        if n0 == 1 or n1 == 1:
            if n0 == 1:
                xs = self.dro_v1_arr
                ys = grid[0, :]
            else:
                xs = self.dro_v0_arr
                ys = grid[:, 0]
            valid = ys > DRO_MISSING_DBM
            self.dro_curve1d.setData(xs[valid], ys[valid])
            if valid.any():
                masked = np.where(valid, ys, float("-inf"))
                k = int(np.argmax(masked))
                self.dro_best_marker1d.setData([float(xs[k])], [float(ys[k])])
            return

        # 2D heatmap.  We use axisOrder='row-major' so grid[i0, i1] shows as
        # (y=i0, x=i1) — DAC0 on left axis, DAC1 on bottom axis.
        finite = grid[grid > DRO_MISSING_DBM]
        if finite.size == 0:
            return
        lo = float(np.min(finite)); hi = float(np.max(finite))
        if hi <= lo:
            hi = lo + 1.0
        self.dro_img.setImage(grid, autoLevels=False, levels=(lo, hi))
        v0_min, v0_max = float(self.dro_v0_arr[0]), float(self.dro_v0_arr[-1])
        v1_min, v1_max = float(self.dro_v1_arr[0]), float(self.dro_v1_arr[-1])
        w = max(v1_max - v1_min, 1e-9)
        h = max(v0_max - v0_min, 1e-9)
        self.dro_img.setRect(QtCore.QRectF(v1_min, v0_min, w, h))
        # Best marker at (V1, V0)
        masked = np.where(grid > DRO_MISSING_DBM, grid, float("-inf"))
        flat_i = int(np.argmax(masked))
        best_i0, best_i1 = np.unravel_index(flat_i, masked.shape)
        self.dro_best_marker2d.setData(
            [float(self.dro_v1_arr[best_i1])],
            [float(self.dro_v0_arr[best_i0])])

    # -- CSV --------------------------------------------------------------
    def _dro_save_csv(self):
        s = self.dro_last_summary
        if not s or s.get("power_grid") is None:
            self._ff_show_error("No data", "Run an optimize sweep first.")
            return
        default_dir = (self.ff_dir_edit.text().strip()
                       if getattr(self, "ff_dir_edit", None) is not None
                       else "")
        if not default_dir:
            default_dir = os.getcwd()
        try:
            os.makedirs(default_dir, exist_ok=True)
        except OSError:
            pass
        default_name = f"dro_tune_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save DRO optimize result",
            os.path.join(default_dir, default_name),
            "CSV files (*.csv);;All files (*)")
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8", newline="") as f:
                f.write("# DRO bias optimize\n")
                f.write(f"# Generated: {datetime.datetime.now().isoformat(timespec='seconds')}\n")
                f.write(f"# Mode:      {s['mode']}\n")
                f.write(f"# Target_Hz: {s['target_hz']:.6f}\n")
                f.write(f"# Tol_Hz:    {s['tol_hz']:.6f}\n")
                if s.get("best_v0") is not None:
                    f.write(f"# Best:      V0={s['best_v0']:.4f} V, "
                            f"V1={s['best_v1']:.4f} V, "
                            f"{s['best_dbm']:.3f} dBm @ "
                            f"{s['best_hz']:.6f} Hz\n")
                else:
                    f.write("# Best:      (no peak inside window)\n")
                if s.get("stopped_early"):
                    f.write("# Note:      run was stopped early\n")
                f.write("V0_V,V1_V,peak_dBm,peak_Hz\n")
                v0_arr = s["v0_arr"]; v1_arr = s["v1_arr"]
                pg_ = s["power_grid"]; fg = s["freq_grid"]
                for i0, v0 in enumerate(v0_arr):
                    for i1, v1 in enumerate(v1_arr):
                        p = pg_[i0, i1]
                        if p <= DRO_MISSING_DBM:
                            continue
                        f.write(f"{v0:.6f},{v1:.6f},"
                                f"{p:.4f},{fg[i0, i1]:.6f}\n")
            self.dro_status_lbl.setText(f"Saved: {os.path.basename(path)}")
        except OSError as e:
            self._ff_show_error("Save failed", str(e))

    # ================================================================
    # FieldFox NA (S-parameter) tab
    # ================================================================
    def _build_na_tab(self, parent: QtWidgets.QWidget):
        root = QtWidgets.QHBoxLayout(parent)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)

        if not _HAVE_PYVISA:
            placeholder = QtWidgets.QLabel(
                "FieldFox NA tab needs pyvisa.\n\n"
                "Run:  pip install pyvisa pyvisa-py\n"
                "then relaunch the GUI.")
            placeholder.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
            placeholder.setStyleSheet("color:#e06c75; font-size:11pt;")
            root.addWidget(placeholder, 1)
            self.na_status_lbl = None
            self.na_single_btn = None
            return

        mono = "font-family: 'Menlo','Consolas',monospace;"

        # -------- Left column: controls --------
        # Wrap the control stack in a QScrollArea so short windows scroll
        # instead of squeezing the DAC bias / actions groups.  The minimum
        # width keeps labels + spinboxes from getting horizontally clipped
        # when the tab is narrow.
        left_container = QtWidgets.QWidget()
        left = QtWidgets.QVBoxLayout(left_container)
        left.setContentsMargins(0, 0, 6, 0)
        left.setSpacing(10)
        left_scroll = QtWidgets.QScrollArea()
        left_scroll.setWidgetResizable(True)
        left_scroll.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        left_scroll.setHorizontalScrollBarPolicy(
            QtCore.Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        left_scroll.setVerticalScrollBarPolicy(
            QtCore.Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        left_scroll.setWidget(left_container)
        left_scroll.setMinimumWidth(360)
        root.addWidget(left_scroll, 0)

        # Connection status (shared with FieldFox SA tab)
        prereq = QtWidgets.QGroupBox("FieldFox connection")
        pl = QtWidgets.QVBoxLayout(prereq)
        self.na_prereq_lbl = QtWidgets.QLabel("(refreshing…)")
        self.na_prereq_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.na_prereq_lbl.setWordWrap(True)
        pl.addWidget(self.na_prereq_lbl)
        hint = QtWidgets.QLabel(
            "Uses the FieldFox from the FieldFox SA tab. "
            "Connect there first, then return here.")
        hint.setStyleSheet("color:#5a6877; font-size:9pt;")
        hint.setWordWrap(True)
        pl.addWidget(hint)
        left.addWidget(prereq)

        # Sweep configuration
        cfg = QtWidgets.QGroupBox("Sweep Configuration")
        cg = QtWidgets.QGridLayout(cfg)
        cg.setHorizontalSpacing(8)

        self.na_start_spin = QtWidgets.QDoubleSpinBox()
        self.na_start_spin.setRange(0.0001, 26.5); self.na_start_spin.setDecimals(4)
        self.na_start_spin.setSingleStep(0.005)
        self.na_start_spin.setValue(NA_DEFAULT_START_HZ / 1e9)
        self.na_start_spin.setSuffix(" GHz")

        self.na_stop_spin = QtWidgets.QDoubleSpinBox()
        self.na_stop_spin.setRange(0.0002, 26.5); self.na_stop_spin.setDecimals(4)
        self.na_stop_spin.setSingleStep(0.005)
        self.na_stop_spin.setValue(NA_DEFAULT_STOP_HZ / 1e9)
        self.na_stop_spin.setSuffix(" GHz")

        self.na_points_combo = QtWidgets.QComboBox()
        for p in NA_POINT_PRESETS:
            self.na_points_combo.addItem(str(p), p)
        default_idx = (NA_POINT_PRESETS.index(NA_DEFAULT_POINTS)
                       if NA_DEFAULT_POINTS in NA_POINT_PRESETS else 3)
        self.na_points_combo.setCurrentIndex(default_idx)

        self.na_ifbw_combo = QtWidgets.QComboBox()
        self.na_ifbw_combo.setEditable(True)
        self.na_ifbw_combo.addItems([_ff_fmt_bw(b) for b in NA_IFBW_PRESETS_HZ])
        self.na_ifbw_combo.setCurrentText(_ff_fmt_bw(NA_DEFAULT_IFBW_HZ))

        self.na_interval_spin = QtWidgets.QDoubleSpinBox()
        self.na_interval_spin.setRange(0.1, 3600.0); self.na_interval_spin.setDecimals(1)
        self.na_interval_spin.setSingleStep(0.5)
        self.na_interval_spin.setValue(NA_DEFAULT_SWEEP_INT)
        self.na_interval_spin.setSuffix(" s")

        r = 0
        cg.addWidget(QtWidgets.QLabel("Start:"),    r, 0); cg.addWidget(self.na_start_spin,    r, 1); r += 1
        cg.addWidget(QtWidgets.QLabel("Stop:"),     r, 0); cg.addWidget(self.na_stop_spin,     r, 1); r += 1
        cg.addWidget(QtWidgets.QLabel("Points:"),   r, 0); cg.addWidget(self.na_points_combo,  r, 1); r += 1
        cg.addWidget(QtWidgets.QLabel("IFBW:"),     r, 0); cg.addWidget(self.na_ifbw_combo,    r, 1); r += 1
        cg.addWidget(QtWidgets.QLabel("Interval:"), r, 0); cg.addWidget(self.na_interval_spin, r, 1); r += 1
        left.addWidget(cfg)

        # Traces
        tr = QtWidgets.QGroupBox("Traces")
        tg = QtWidgets.QGridLayout(tr)
        self.na_trace_checks: dict[str, QtWidgets.QCheckBox] = {}
        for i, s in enumerate(NA_TRACES_ALL):
            cb = QtWidgets.QCheckBox(s)
            cb.setChecked(True)
            cb.setStyleSheet(
                f"QCheckBox {{ color:{NA_TRACE_COLORS[s]}; font-weight:600; }}")
            cb.toggled.connect(self._na_update_trace_visibility)
            self.na_trace_checks[s] = cb
            tg.addWidget(cb, i // 2, i % 2)
        left.addWidget(tr)

        # DAC bias — slimmed set-and-read for the shield channels we
        # commonly tune while acquiring NA sweeps.  Uses the same board
        # channel map (RADAR_CHANNELS) and shares the shield tab's ADCR /
        # MADCR response handlers, which mirror V_out and I_load into
        # `na_ads_labels` / `na_m4_labels` below.
        bias = QtWidgets.QGroupBox(
            f"DAC Bias  (Ch {', '.join(str(i) for i in NA_BIAS_CHANNELS)})")
        bg = QtWidgets.QGridLayout(bias)
        bg.setHorizontalSpacing(8)
        self.na_dac_spins: dict[int, QtWidgets.QDoubleSpinBox] = {}
        self.na_ads_labels: dict[int, QtWidgets.QLabel]        = {}
        self.na_m4_labels:  dict[int, QtWidgets.QLabel]        = {}
        # Row-header labels ("DAC0 (100 Ω):", etc.) - kept mutable so a
        # shunt-checkbox toggle on the ADC/DAC tab updates the suffix here.
        self.na_dac_row_labels: dict[int, QtWidgets.QLabel]    = {}

        hdr_style = "color:#8fa2b8; font-weight:600;"
        set_hdr = QtWidgets.QLabel("Set");    set_hdr.setStyleSheet(hdr_style)
        v_hdr   = QtWidgets.QLabel("V_out");  v_hdr.setStyleSheet(hdr_style)
        i_hdr   = QtWidgets.QLabel("I_load"); i_hdr.setStyleSheet(hdr_style)
        bg.addWidget(set_hdr, 0, 1, alignment=QtCore.Qt.AlignmentFlag.AlignHCenter)
        bg.addWidget(v_hdr,   0, 2, alignment=QtCore.Qt.AlignmentFlag.AlignHCenter)
        bg.addWidget(i_hdr,   0, 3, alignment=QtCore.Qt.AlignmentFlag.AlignHCenter)

        for row, idx in enumerate(NA_BIAS_CHANNELS, start=1):
            c = RADAR_CHANNELS[idx]
            # Row label carries the DAC index AND the current shunt value
            # (populated by _refresh_na_dac_row_label, which also runs when
            # the ADC/DAC-tab checkbox toggles).
            dac_row_lbl = QtWidgets.QLabel()
            self.na_dac_row_labels[idx] = dac_row_lbl
            self._refresh_na_dac_row_label(idx)
            bg.addWidget(dac_row_lbl, row, 0)
            # QDoubleSpinBox up/down arrows step by singleStep; typed values
            # above DAC_VMAX or below 0 are clamped by setRange() on focus
            # loss / Enter.  _na_set_and_read also re-checks before writing
            # so nothing outside 0..DAC_VMAX ever reaches the MCP4728.
            spin = QtWidgets.QDoubleSpinBox()
            spin.setRange(0.0, DAC_VMAX)
            spin.setDecimals(3)
            spin.setSingleStep(0.010)
            spin.setSuffix(" V")
            spin.setValue(0.0)
            spin.setMinimumWidth(96)
            # Live: editing here routes through the ADC/DAC tab's control
            # (debounced DACW + automatic ADC read-back) - the two tabs
            # always show the same bias values.
            spin.valueChanged.connect(
                lambda v, i=idx: self._on_na_dac_changed(i, v))
            bg.addWidget(spin, row, 1)
            self.na_dac_spins[idx] = spin

            v_lbl = QtWidgets.QLabel("—")
            v_lbl.setStyleSheet(f"color:#4ec9b0; {mono}")
            v_lbl.setMinimumWidth(72)
            v_lbl.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight
                               | QtCore.Qt.AlignmentFlag.AlignVCenter)
            bg.addWidget(v_lbl, row, 2)
            self.na_ads_labels[idx] = v_lbl

            i_lbl = QtWidgets.QLabel("—")
            i_lbl.setStyleSheet(f"color:#e5c07b; {mono}")
            i_lbl.setMinimumWidth(72)
            i_lbl.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight
                               | QtCore.Qt.AlignmentFlag.AlignVCenter)
            bg.addWidget(i_lbl, row, 3)
            self.na_m4_labels[idx] = i_lbl

        self.na_set_dac_btn = QtWidgets.QPushButton("Set DACs & Read ADCs")
        self.na_set_dac_btn.clicked.connect(self._na_set_and_read)
        bg.addWidget(self.na_set_dac_btn,
                     len(NA_BIAS_CHANNELS) + 1, 0, 1, 4)
        hint = QtWidgets.QLabel(
            f"MCP4728 range: 0.000 – {DAC_VMAX:.3f} V (VDD = 3.3 V). "
            "Requires Feather connected, shield DAC detected, streaming off.")
        hint.setStyleSheet("color:#5a6877; font-size:9pt;")
        hint.setWordWrap(True)
        bg.addWidget(hint, len(NA_BIAS_CHANNELS) + 2, 0, 1, 4)
        left.addWidget(bias)

        # Actions
        act = QtWidgets.QGroupBox("Actions")
        ag = QtWidgets.QGridLayout(act)
        self.na_single_btn = QtWidgets.QPushButton("Single Sweep")
        self.na_single_btn.clicked.connect(self._na_single_sweep)
        self.na_continuous_btn = QtWidgets.QPushButton("▶ Start Continuous")
        self.na_continuous_btn.clicked.connect(self._na_start_continuous)
        self.na_stop_btn = QtWidgets.QPushButton("■ Stop Continuous")
        self.na_stop_btn.clicked.connect(
            lambda: self._na_stop_continuous(join_timeout=0.0))
        self.na_save_btn = QtWidgets.QPushButton("Save S-Params…")
        self.na_save_btn.clicked.connect(self._na_save)
        ag.addWidget(self.na_single_btn,     0, 0)
        ag.addWidget(self.na_save_btn,       0, 1)
        ag.addWidget(self.na_continuous_btn, 1, 0)
        ag.addWidget(self.na_stop_btn,       1, 1)
        left.addWidget(act)

        # Save directory
        dirg = QtWidgets.QGroupBox("Save directory")
        dg = QtWidgets.QGridLayout(dirg)
        default_dir = os.path.abspath("./sparam_data")
        self.na_dir_edit = QtWidgets.QLineEdit(default_dir)
        na_dir_browse = QtWidgets.QPushButton("…")
        na_dir_browse.setMaximumWidth(32)
        na_dir_browse.clicked.connect(self._na_browse_dir)
        dg.addWidget(self.na_dir_edit, 0, 0)
        dg.addWidget(na_dir_browse,    0, 1)
        left.addWidget(dirg)

        # Status
        status_box = QtWidgets.QGroupBox("Status")
        sv = QtWidgets.QVBoxLayout(status_box)
        self.na_status_lbl = QtWidgets.QLabel("Ready.")
        self.na_status_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.na_status_lbl.setWordWrap(True)
        sv.addWidget(self.na_status_lbl)
        left.addWidget(status_box)
        left.addStretch(1)

        # -------- Right: 2x2 magnitude plots --------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(6)
        root.addLayout(right, 1)

        title_row = QtWidgets.QHBoxLayout()
        title = QtWidgets.QLabel("FieldFox  ·  Network Analyzer")
        title.setStyleSheet(
            "color:#4ec9b0; font-size:14pt; font-weight:600; letter-spacing:1px;")
        self.na_subtitle_lbl = QtWidgets.QLabel("Idle")
        self.na_subtitle_lbl.setStyleSheet(
            "color:#5a6877; font-size:10pt; letter-spacing:2px;")
        title_row.addWidget(title)
        title_row.addStretch(1)
        title_row.addWidget(self.na_subtitle_lbl)
        right.addLayout(title_row)

        grid_widget = QtWidgets.QWidget()
        grid = QtWidgets.QGridLayout(grid_widget)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(4)
        self.na_plots: dict[str, pg.PlotWidget] = {}
        self.na_curves: dict[str, pg.PlotDataItem] = {}
        positions = {"S11": (0, 0), "S21": (0, 1),
                     "S12": (1, 0), "S22": (1, 1)}
        for s, (row, col) in positions.items():
            pw = pg.PlotWidget()
            pw.setLabel("left", f"|{s}|", units="dB")
            pw.setLabel("bottom", "Frequency", units="Hz")
            pw.showGrid(x=True, y=True, alpha=0.2)
            pw.setTitle(f"<span style='color:{NA_TRACE_COLORS[s]}'>{s}</span>")
            curve = pw.plot(pen=pg.mkPen(NA_TRACE_COLORS[s], width=1.5))
            self.na_plots[s] = pw
            self.na_curves[s] = curve
            grid.addWidget(pw, row, col)
        right.addWidget(grid_widget, 1)

        self._na_update_trace_visibility()
        self._na_set_buttons(connected=False, single=False, continuous=False)

        # Shared-connection prereq refresh timer.
        self._na_prereq_timer = QtCore.QTimer(self)
        self._na_prereq_timer.setInterval(750)
        self._na_prereq_timer.timeout.connect(self._na_refresh_prereqs)
        self._na_prereq_timer.start()
        self._na_refresh_prereqs()

    def _na_selected_traces(self) -> tuple[str, ...]:
        return tuple(s for s in NA_TRACES_ALL
                     if self.na_trace_checks[s].isChecked())

    # -- DAC bias set-and-read (Ch 0..2 mirror of the shield tab) ---------
    def _na_set_and_read(self):
        """Write the three DAC spinbox values to the shield and then trigger
        an ADC read on all three channels.  The ADC responses come back
        asynchronously and land in `_handle_adc_response` /
        `_handle_m4_adc_response`, which mirror V_out / I_load into
        na_ads_labels and na_m4_labels."""
        reasons: list[str] = []
        if self.ser is None:
            reasons.append("Feather not connected (Comm tab)")
        if not self.shield_dac_ok:
            reasons.append("MCP4728 DAC not detected on shield")
        if self.streaming:
            reasons.append("Feather streaming — stop it first "
                           "(shield commands are locked while streaming)")
        if reasons:
            self._ff_show_error("Cannot set DAC bias",
                                "• " + "\n• ".join(reasons))
            return

        written: list[str] = []
        for idx, spin in self.na_dac_spins.items():
            v = spin.value()
            # setRange already clamps at edit time, but re-validate before
            # sending anything to the MCP4728 - this is the hard boundary
            # the user asked us to enforce.
            if v < 0.0 or v > DAC_VMAX:
                clamped = max(0.0, min(DAC_VMAX, v))
                spin.setValue(clamped)
                v = clamped
            c = RADAR_CHANNELS[idx]
            code = _volts_to_dac_code(v)
            self._send(f"DACW {c.dac_ch} {code}")
            written.append(f"DAC{c.dac_ch}={v:.3f} V")
        self._log("NA bias: " + ", ".join(written))
        # Let the DACs settle before reading the shunt / load current.
        QtCore.QTimer.singleShot(NA_DAC_SETTLE_MS, self._na_read_biases)

    def _na_read_biases(self):
        if self.ser is None:
            return
        for idx in self.na_dac_spins.keys():
            c = RADAR_CHANNELS[idx]
            self._send(f"ADCR {c.ads_ch}")
            self._send(f"MADCR {c.m4_ch}")

    def _na_update_trace_visibility(self):
        if not hasattr(self, "na_plots"):
            return
        for s in NA_TRACES_ALL:
            on = self.na_trace_checks[s].isChecked()
            self.na_plots[s].setVisible(on)

    def _na_refresh_prereqs(self):
        if getattr(self, "na_prereq_lbl", None) is None:
            return
        mono = "font-family: 'Menlo','Consolas',monospace;"
        connected = self.ff is not None
        if connected:
            self.na_prereq_lbl.setText("✓ FieldFox connected")
            self.na_prereq_lbl.setStyleSheet(f"color:#9adfaf; {mono}")
        else:
            self.na_prereq_lbl.setText(
                "✗ FieldFox not connected — open the FieldFox SA tab and "
                "connect.")
            self.na_prereq_lbl.setStyleSheet(f"color:#e69ea3; {mono}")
        running = self._na_worker_is_active()
        self.na_single_btn.setEnabled(connected and not running)
        self.na_continuous_btn.setEnabled(connected and not running)
        self.na_stop_btn.setEnabled(
            connected
            and self._na_continuous_worker is not None
            and self._na_continuous_worker.is_alive())

    def _na_worker_is_active(self) -> bool:
        for w in (self._na_worker, self._na_continuous_worker):
            if w is not None and w.is_alive():
                return True
        return False

    def _na_set_buttons(self, connected: bool,
                        single: bool, continuous: bool):
        if getattr(self, "na_single_btn", None) is None:
            return
        busy = single or continuous
        self.na_single_btn.setEnabled(connected and not busy)
        self.na_continuous_btn.setEnabled(connected and not busy)
        self.na_stop_btn.setEnabled(connected and continuous)
        self.na_save_btn.setEnabled(self.na_last_freq is not None)
        for w in (self.na_start_spin, self.na_stop_spin,
                  self.na_points_combo, self.na_ifbw_combo,
                  self.na_interval_spin):
            w.setEnabled(not busy)
        for cb in self.na_trace_checks.values():
            cb.setEnabled(not busy)
        self.na_subtitle_lbl.setText(
            "Continuous" if continuous else
            ("Sweeping…" if single else
             ("Connected" if connected else "Idle")))

    # -- Config parsing ---------------------------------------------------
    def _na_read_user_config(self) -> dict:
        start_hz = self.na_start_spin.value() * 1e9
        stop_hz  = self.na_stop_spin.value()  * 1e9
        if not (stop_hz > start_hz):
            raise ValueError("Stop frequency must be greater than start.")
        pdata = self.na_points_combo.currentData()
        points = int(pdata) if pdata is not None else int(
            self.na_points_combo.currentText())
        ifbw_hz = _ff_parse_bw(self.na_ifbw_combo.currentText())
        traces = self._na_selected_traces()
        if not traces:
            raise ValueError("Select at least one S-parameter trace.")
        return {
            "start_hz": start_hz, "stop_hz": stop_hz,
            "ifbw_hz":  ifbw_hz,  "points":  points,
            "traces":   traces,
        }

    # -- Single sweep -----------------------------------------------------
    def _na_single_sweep(self):
        if self.ff is None:
            return
        if self._na_worker_is_active():
            return
        try:
            cfg = self._na_read_user_config()
        except ValueError as e:
            self._ff_show_error("Bad configuration", str(e))
            return
        self._na_set_status("Sweeping…")
        self._na_set_buttons(connected=True, single=True, continuous=False)
        self._na_worker = Thread(
            target=self._na_single_sweep_worker, args=(cfg,), daemon=True)
        self._na_worker.start()

    def _na_single_sweep_worker(self, cfg: dict):
        try:
            self.ff.select_na_mode()
            self.ff.configure_na(cfg["start_hz"], cfg["stop_hz"],
                                 cfg["ifbw_hz"], cfg["points"],
                                 cfg["traces"])
            freq, data = self.ff.sweep_na_all(cfg["traces"])
            actual = self.ff.read_na_actual()
            actual["traces"] = cfg["traces"]
            self.na_sweep_ready.emit(freq, data, actual, False)
            # Data is in hand: hand the instrument back to free-running so
            # the front panel stays live between GUI single sweeps.
            try:
                self.ff.resume_continuous()
            except Exception:
                pass                       # cosmetic - never fail the sweep
            self.na_status_signal.emit(
                f"Sweep complete — {len(freq)} pts, "
                f"IFBW={_ff_fmt_bw(actual['ifbw_hz'])}, "
                f"traces={','.join(cfg['traces'])}, "
                f"user cal {'ON' if actual.get('cal_on') else 'OFF'}. "
                f"Instrument resumed live sweep.")
        except Exception as e:
            self.ff_error_signal.emit("NA sweep failed", str(e))
            self.na_status_signal.emit("Sweep failed.")
        finally:
            self.na_worker_finished.emit(False)

    # -- Continuous sweep -------------------------------------------------
    def _na_start_continuous(self):
        if self.ff is None:
            return
        if (self._na_continuous_worker is not None
                and self._na_continuous_worker.is_alive()):
            return
        try:
            cfg = self._na_read_user_config()
            interval = float(self.na_interval_spin.value())
        except ValueError as e:
            self._ff_show_error("Bad configuration", str(e))
            return
        try:
            self.ff.select_na_mode()
            self.ff.configure_na(cfg["start_hz"], cfg["stop_hz"],
                                 cfg["ifbw_hz"], cfg["points"],
                                 cfg["traces"])
            actual = self.ff.read_na_actual()
            actual["traces"] = cfg["traces"]
            self.na_last_settings = actual
        except Exception as e:
            self._ff_show_error("NA configure failed", str(e))
            return
        self._na_stop_event.clear()
        self._na_set_buttons(connected=True, single=False, continuous=True)
        self._na_set_status(
            f"Continuous sweep every {interval:g} s. "
            f"Traces: {','.join(cfg['traces'])}")
        self._na_continuous_worker = Thread(
            target=self._na_continuous_worker_fn,
            args=(interval, cfg["traces"]),
            daemon=True)
        self._na_continuous_worker.start()

    def _na_continuous_worker_fn(self, interval: float, traces: tuple[str, ...]):
        try:
            while not self._na_stop_event.is_set():
                try:
                    freq, data = self.ff.sweep_na_all(traces)
                except Exception as e:
                    self.na_status_signal.emit(f"Sweep error: {e}")
                    if self._na_stop_event.wait(interval):
                        break
                    continue
                self.na_sweep_ready.emit(
                    freq, data, self.na_last_settings, True)
                if self._na_stop_event.wait(interval):
                    break
        finally:
            self.na_worker_finished.emit(True)

    def _na_stop_continuous(self, join_timeout: float = 0.0):
        self._na_stop_event.set()
        if join_timeout > 0:
            w = self._na_continuous_worker
            if w is not None and w.is_alive():
                w.join(timeout=join_timeout)

    # -- UI-thread slots --------------------------------------------------
    @QtCore.pyqtSlot(object, object, dict, bool)
    def _na_on_sweep_ready(self, freq, data: dict, actual: dict,
                           is_continuous: bool):
        self.na_last_freq = freq
        self.na_last_data = data
        self.na_last_settings = actual
        self._na_plot()
        self.na_save_btn.setEnabled(True)

    @QtCore.pyqtSlot(str)
    def _na_set_status(self, msg: str):
        if getattr(self, "na_status_lbl", None) is not None:
            self.na_status_lbl.setText(msg)

    @QtCore.pyqtSlot(bool)
    def _na_on_worker_finished(self, was_continuous: bool):
        connected = self.ff is not None
        self._na_set_buttons(
            connected=connected, single=False, continuous=False)
        if was_continuous and connected:
            self._na_set_status("Continuous sweep stopped.")

    # -- Plotting ---------------------------------------------------------
    def _na_plot(self):
        if self.na_last_freq is None or self.na_last_data is None:
            return
        for s in NA_TRACES_ALL:
            curve = self.na_curves[s]
            arr = self.na_last_data.get(s)
            if arr is None:
                curve.setData([], [])
                continue
            mag = np.abs(arr)
            # Clamp before log10 to avoid -inf on zeros.
            mag_db = 20.0 * np.log10(np.maximum(mag, 1e-15))
            curve.setData(self.na_last_freq, mag_db)
            # Title with min/max for a quick read.
            self.na_plots[s].setTitle(
                f"<span style='color:{NA_TRACE_COLORS[s]}'>{s}</span>  "
                f"<span style='color:#8fa2b8'>"
                f"min {mag_db.min():.2f} dB, max {mag_db.max():.2f} dB"
                f"</span>")

    # -- Save -------------------------------------------------------------
    def _na_browse_dir(self):
        d = QtWidgets.QFileDialog.getExistingDirectory(
            self, "Select save directory",
            self.na_dir_edit.text() or os.getcwd())
        if d:
            self.na_dir_edit.setText(d)

    def _na_default_extension(self) -> str:
        traces = set(self.na_last_settings.get("traces", ()))
        if traces == set(NA_TRACES_ALL):
            return ".s2p"
        if traces == {"S11"}:
            return ".s1p"
        return ".csv"

    def _na_save(self):
        if self.na_last_freq is None or self.na_last_data is None:
            self._ff_show_error("No data", "Run an NA sweep first.")
            return
        target_dir = self.na_dir_edit.text().strip() or os.getcwd()
        try:
            os.makedirs(target_dir, exist_ok=True)
        except OSError as e:
            self._ff_show_error("Bad directory", str(e))
            return
        ext = self._na_default_extension()
        default_name = f"sparam_{time.strftime('%Y%m%d_%H%M%S')}{ext}"
        path, chosen_filter = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save S-parameters",
            os.path.join(target_dir, default_name),
            "Touchstone S2P (*.s2p);;Touchstone S1P (*.s1p);;CSV (*.csv);;All files (*)")
        if not path:
            return
        # Prefer the extension the user typed; fall back to the chosen filter.
        low = path.lower()
        if   low.endswith(".s2p"): fmt = "s2p"
        elif low.endswith(".s1p"): fmt = "s1p"
        elif low.endswith(".csv"): fmt = "csv"
        else:
            if   "s2p" in chosen_filter.lower(): fmt = "s2p"
            elif "s1p" in chosen_filter.lower(): fmt = "s1p"
            elif "csv" in chosen_filter.lower(): fmt = "csv"
            else:                                fmt = "csv"
            path = path + "." + fmt
        try:
            if fmt == "s2p":
                self._na_write_touchstone_s2p(path)
            elif fmt == "s1p":
                self._na_write_touchstone_s1p(path)
            else:
                self._na_write_csv(path)
            self._na_set_status(f"Saved: {os.path.basename(path)}")
        except OSError as e:
            self._ff_show_error("Save failed", str(e))

    def _na_touchstone_header(self, f, port_count: int, missing: list[str]):
        s = self.na_last_settings
        f.write("! FieldFox N9917A S-parameter capture\n")
        f.write(f"! Generated: {datetime.datetime.now().isoformat(timespec='seconds')}\n")
        f.write(f"! Start_Hz : {s.get('start_hz', 0):.6f}\n")
        f.write(f"! Stop_Hz  : {s.get('stop_hz',  0):.6f}\n")
        f.write(f"! IFBW_Hz  : {s.get('ifbw_hz',  0):.6f}\n")
        f.write(f"! Points   : {s.get('points',   0)}\n")
        f.write(f"! Traces   : {','.join(s.get('traces', ()))}\n")
        if "cal_on" in s:
            f.write(f"! UserCal  : {'ON' if s['cal_on'] else 'OFF'}\n")
        if missing:
            f.write(f"! WARNING  : traces not measured, saved as 0+0j: "
                    f"{','.join(missing)}\n")
        # Touchstone options line: frequency unit, S-parameter, format,
        # normalizing impedance.  RI = real/imag; R 50 = 50 ohm reference.
        f.write("# Hz S RI R 50\n")

    def _na_write_touchstone_s2p(self, path: str):
        freq = self.na_last_freq
        data = self.na_last_data
        n = len(freq)
        # .s2p column order is S11, S21, S12, S22 (per Touchstone spec).
        needed = ("S11", "S21", "S12", "S22")
        missing = [s for s in needed if s not in data]
        zero = np.zeros(n, dtype=np.complex128)
        arrays = {s: data.get(s, zero) for s in needed}
        with open(path, "w", encoding="utf-8", newline="") as f:
            self._na_touchstone_header(f, 2, missing)
            for i in range(n):
                row = [f"{freq[i]:.6f}"]
                for s in needed:
                    z = arrays[s][i]
                    row.append(f"{z.real:.9e}")
                    row.append(f"{z.imag:.9e}")
                f.write(" ".join(row) + "\n")

    def _na_write_touchstone_s1p(self, path: str):
        freq = self.na_last_freq
        data = self.na_last_data
        # Prefer S11; otherwise use whichever single trace we have.
        trace = "S11" if "S11" in data else next(iter(data.keys()))
        arr = data[trace]
        with open(path, "w", encoding="utf-8", newline="") as f:
            self._na_touchstone_header(f, 1, [])
            f.write(f"! Single-port data: {trace}\n")
            for i in range(len(freq)):
                z = arr[i]
                f.write(f"{freq[i]:.6f} {z.real:.9e} {z.imag:.9e}\n")

    def _na_write_csv(self, path: str):
        freq = self.na_last_freq
        data = self.na_last_data
        s_settings = self.na_last_settings
        # Column order follows whatever the user selected, preserving
        # NA_TRACES_ALL for a stable header.
        traces = [s for s in NA_TRACES_ALL if s in data]
        with open(path, "w", encoding="utf-8", newline="") as f:
            f.write("# FieldFox N9917A S-parameter capture (CSV)\n")
            f.write(f"# Generated: {datetime.datetime.now().isoformat(timespec='seconds')}\n")
            f.write(f"# Start_Hz : {s_settings.get('start_hz', 0):.6f}\n")
            f.write(f"# Stop_Hz  : {s_settings.get('stop_hz',  0):.6f}\n")
            f.write(f"# IFBW_Hz  : {s_settings.get('ifbw_hz',  0):.6f}\n")
            f.write(f"# Points   : {s_settings.get('points',   0)}\n")
            f.write(f"# Traces   : {','.join(traces)}\n")
            hdr = ["frequency_Hz"]
            for s in traces:
                hdr.append(f"Re_{s}"); hdr.append(f"Im_{s}")
            f.write(",".join(hdr) + "\n")
            for i in range(len(freq)):
                row = [f"{freq[i]:.6f}"]
                for s in traces:
                    z = data[s][i]
                    row.append(f"{z.real:.9e}")
                    row.append(f"{z.imag:.9e}")
                f.write(",".join(row) + "\n")

    # ======================================================================
    # SynthUSB3 tab
    # ======================================================================
    def _build_synth_tab(self, parent: QtWidgets.QWidget):
        root = QtWidgets.QHBoxLayout(parent)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)
        mono = "font-family: 'Menlo','Consolas',monospace;"

        # -------- Left column: controls --------
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(10)
        root.addLayout(left, 0)

        # CW output
        cw = QtWidgets.QGroupBox("CW Output")
        cg = QtWidgets.QGridLayout(cw)
        cg.setHorizontalSpacing(8)

        self.synth_freq_spin = QtWidgets.QDoubleSpinBox()
        self.synth_freq_spin.setRange(SYNTH_FREQ_MIN_MHZ, SYNTH_FREQ_MAX_MHZ)
        self.synth_freq_spin.setDecimals(6)
        self.synth_freq_spin.setSingleStep(1.0)
        self.synth_freq_spin.setSuffix(" MHz")
        self.synth_freq_spin.setValue(5800.0)       # course radar band
        self.synth_freq_spin.setMinimumWidth(160)
        self.synth_freq_set_btn = QtWidgets.QPushButton("Set")
        self.synth_freq_set_btn.clicked.connect(self._synth_set_freq)

        self.synth_pow_spin = QtWidgets.QDoubleSpinBox()
        self.synth_pow_spin.setRange(SYNTH_POW_MIN_DBM, SYNTH_POW_MAX_DBM)
        self.synth_pow_spin.setDecimals(2)
        self.synth_pow_spin.setSingleStep(1.0)
        self.synth_pow_spin.setSuffix(" dBm")
        self.synth_pow_spin.setValue(SYNTH_POW_MIN_DBM)   # safe default
        self.synth_pow_set_btn = QtWidgets.QPushButton("Set")
        self.synth_pow_set_btn.clicked.connect(self._synth_set_power)

        self.synth_rf_btn = QtWidgets.QPushButton("RF OUTPUT: OFF")
        self.synth_rf_btn.setObjectName("synthRfBtn")
        self.synth_rf_btn.setCheckable(True)
        self.synth_rf_btn.clicked.connect(self._synth_rf_clicked)

        r = 0
        cg.addWidget(QtWidgets.QLabel("Frequency:"), r, 0)
        cg.addWidget(self.synth_freq_spin,           r, 1)
        cg.addWidget(self.synth_freq_set_btn,        r, 2); r += 1
        cg.addWidget(QtWidgets.QLabel("Power:"),     r, 0)
        cg.addWidget(self.synth_pow_spin,            r, 1)
        cg.addWidget(self.synth_pow_set_btn,         r, 2); r += 1
        cg.addWidget(self.synth_rf_btn,              r, 0, 1, 3); r += 1
        cw_hint = QtWidgets.QLabel(
            "RF off = PLL/VCO powered down (command E0). RF is forced OFF "
            "at connect; power starts at -50 dBm.")
        cw_hint.setStyleSheet("color:#5a6877; font-size:9pt;")
        cw_hint.setWordWrap(True)
        cg.addWidget(cw_hint, r, 0, 1, 3)
        left.addWidget(cw)

        # Linear sweep (runs inside the instrument)
        sw = QtWidgets.QGroupBox("Linear Sweep  (device-side)")
        sg = QtWidgets.QGridLayout(sw)
        sg.setHorizontalSpacing(8)

        def _mhz_spin(value: float) -> QtWidgets.QDoubleSpinBox:
            s = QtWidgets.QDoubleSpinBox()
            s.setRange(SYNTH_FREQ_MIN_MHZ, SYNTH_FREQ_MAX_MHZ)
            s.setDecimals(6); s.setSingleStep(1.0)
            s.setSuffix(" MHz"); s.setValue(value)
            return s

        def _dbm_spin(value: float) -> QtWidgets.QDoubleSpinBox:
            s = QtWidgets.QDoubleSpinBox()
            s.setRange(SYNTH_POW_MIN_DBM, SYNTH_POW_MAX_DBM)
            s.setDecimals(2); s.setSingleStep(1.0)
            s.setSuffix(" dBm"); s.setValue(value)
            return s

        self.synth_sw_lower_spin = _mhz_spin(5725.0)   # ISM band edges
        self.synth_sw_upper_spin = _mhz_spin(5875.0)
        self.synth_sw_step_spin = QtWidgets.QDoubleSpinBox()
        self.synth_sw_step_spin.setRange(1e-6, SYNTH_FREQ_MAX_MHZ)
        self.synth_sw_step_spin.setDecimals(6)
        self.synth_sw_step_spin.setSingleStep(0.1)
        self.synth_sw_step_spin.setSuffix(" MHz")
        self.synth_sw_step_spin.setValue(1.0)
        self.synth_sw_time_spin = QtWidgets.QDoubleSpinBox()
        self.synth_sw_time_spin.setRange(SYNTH_STEP_TIME_MIN_MS,
                                         SYNTH_STEP_TIME_MAX_MS)
        self.synth_sw_time_spin.setDecimals(2)
        self.synth_sw_time_spin.setSingleStep(1.0)
        self.synth_sw_time_spin.setSuffix(" ms")
        self.synth_sw_time_spin.setValue(10.0)
        self.synth_sw_plow_spin = _dbm_spin(SYNTH_POW_MIN_DBM)
        self.synth_sw_phigh_spin = _dbm_spin(SYNTH_POW_MIN_DBM)
        self.synth_sw_dir_combo = QtWidgets.QComboBox()
        self.synth_sw_dir_combo.addItem("Low → High", True)
        self.synth_sw_dir_combo.addItem("High → Low", False)
        self.synth_sw_cont_check = QtWidgets.QCheckBox("Continuous (loop)")

        self.synth_sw_run_btn = QtWidgets.QPushButton("▶ Run Sweep")
        self.synth_sw_run_btn.setObjectName("startBtn")
        self.synth_sw_run_btn.clicked.connect(self._synth_sweep_start)
        self.synth_sw_stop_btn = QtWidgets.QPushButton("■ Stop Sweep")
        self.synth_sw_stop_btn.setObjectName("stopBtn")
        self.synth_sw_stop_btn.clicked.connect(self._synth_sweep_stop)

        r = 0
        sg.addWidget(QtWidgets.QLabel("Lower:"),     r, 0)
        sg.addWidget(self.synth_sw_lower_spin,       r, 1)
        sg.addWidget(QtWidgets.QLabel("Upper:"),     r, 2)
        sg.addWidget(self.synth_sw_upper_spin,       r, 3); r += 1
        sg.addWidget(QtWidgets.QLabel("Step:"),      r, 0)
        sg.addWidget(self.synth_sw_step_spin,        r, 1)
        sg.addWidget(QtWidgets.QLabel("Step time:"), r, 2)
        sg.addWidget(self.synth_sw_time_spin,        r, 3); r += 1
        sg.addWidget(QtWidgets.QLabel("Pwr @ low:"), r, 0)
        sg.addWidget(self.synth_sw_plow_spin,        r, 1)
        sg.addWidget(QtWidgets.QLabel("Pwr @ high:"), r, 2)
        sg.addWidget(self.synth_sw_phigh_spin,       r, 3); r += 1
        sg.addWidget(QtWidgets.QLabel("Direction:"), r, 0)
        sg.addWidget(self.synth_sw_dir_combo,        r, 1)
        sg.addWidget(self.synth_sw_cont_check,       r, 2, 1, 2); r += 1
        sg.addWidget(self.synth_sw_run_btn,          r, 0, 1, 2)
        sg.addWidget(self.synth_sw_stop_btn,         r, 2, 1, 2); r += 1
        sw_hint = QtWidgets.QLabel(
            "The sweep steps inside the SynthUSB3 (commands l/u/s/t/[/]); "
            "Run turns RF on. The frequency readback follows the sweep.")
        sw_hint.setStyleSheet("color:#5a6877; font-size:9pt;")
        sw_hint.setWordWrap(True)
        sg.addWidget(sw_hint, r, 0, 1, 4)
        left.addWidget(sw)

        # Reference
        ref = QtWidgets.QGroupBox("Reference")
        rg = QtWidgets.QGridLayout(ref)
        self.synth_ref_combo = QtWidgets.QComboBox()
        self.synth_ref_combo.addItem("Internal 27 MHz", True)
        self.synth_ref_combo.addItem("External", False)
        self.synth_ref_freq_spin = QtWidgets.QDoubleSpinBox()
        self.synth_ref_freq_spin.setRange(SYNTH_REF_MIN_MHZ, SYNTH_REF_MAX_MHZ)
        self.synth_ref_freq_spin.setDecimals(3)
        self.synth_ref_freq_spin.setSuffix(" MHz")
        self.synth_ref_freq_spin.setValue(10.0)
        self.synth_ref_freq_spin.setEnabled(False)
        self.synth_ref_combo.currentIndexChanged.connect(
            lambda _i: self.synth_ref_freq_spin.setEnabled(
                self.synth_ref_combo.currentData() is False))
        self.synth_ref_apply_btn = QtWidgets.QPushButton("Apply")
        self.synth_ref_apply_btn.clicked.connect(self._synth_apply_ref)
        rg.addWidget(self.synth_ref_combo,     0, 0)
        rg.addWidget(self.synth_ref_freq_spin, 0, 1)
        rg.addWidget(self.synth_ref_apply_btn, 0, 2)
        left.addWidget(ref)
        left.addStretch(1)

        # -------- Right column: status --------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(10)
        root.addLayout(right, 1)

        st = QtWidgets.QGroupBox("Status  (polled every 1 s)")
        stg = QtWidgets.QGridLayout(st)

        self.synth_freq_readback = QtWidgets.QLabel("————.—————— MHz")
        self.synth_freq_readback.setStyleSheet(
            f"color:#4ec9b0; font-size:22pt; font-weight:600; {mono}")
        self.synth_freq_readback.setAlignment(
            QtCore.Qt.AlignmentFlag.AlignCenter)

        self.synth_pow_readback = QtWidgets.QLabel("Power: — dBm")
        self.synth_pow_readback.setStyleSheet(f"color:#e5c07b; {mono}")
        self.synth_lock_lbl = QtWidgets.QLabel("Lock: —")
        self.synth_lock_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.synth_temp_lbl = QtWidgets.QLabel("Temp: — °C")
        self.synth_temp_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.synth_cal_lbl = QtWidgets.QLabel("Leveled: —")
        self.synth_cal_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")

        stg.addWidget(self.synth_freq_readback, 0, 0, 1, 2)
        stg.addWidget(self.synth_pow_readback,  1, 0)
        stg.addWidget(self.synth_lock_lbl,      1, 1)
        stg.addWidget(self.synth_cal_lbl,       2, 0)
        stg.addWidget(self.synth_temp_lbl,      2, 1)
        right.addWidget(st)

        note = QtWidgets.QLabel(
            "Windfreak SynthUSB3 — 12.5 MHz to 6.4 GHz, -50 to +10 dBm.\n"
            "Connect from the Comm tab. The power spec is frequency-"
            "dependent; 'Leveled: yes' means the unit hit the requested "
            "power after its internal cal.")
        note.setStyleSheet("color:#5a6877; font-size:9pt;")
        note.setWordWrap(True)
        right.addWidget(note)
        right.addStretch(1)

        self._synth_set_ui(connected=False)

    # -- connection --------------------------------------------------------
    def _synth_toggle_connect(self):
        if (self._synth_conn_worker is not None
                and self._synth_conn_worker.is_alive()):
            return                        # attempt already in flight
        if self.synth is None:
            self._synth_connect()
        else:
            self._synth_disconnect()

    def _synth_connect(self):
        if self.synth_port_combo.count() == 0:
            self._log("SynthUSB3: no serial ports available")
            return
        device = self.synth_port_combo.currentData()
        self.synth_connect_btn.setEnabled(False)
        self._log(f"SynthUSB3: connecting to {device}…")
        # Open + identity probe run off-thread: a wrong port costs a ~1 s
        # query timeout per attempt and must not stall the GUI.
        self._synth_conn_worker = Thread(
            target=self._synth_connect_worker, args=(device,), daemon=True)
        self._synth_conn_worker.start()

    def _synth_connect_worker(self, device: str):
        try:
            sy = SynthUSB3(device)
        except Exception as e:
            self.synth_connect_done.emit(
                None, f"Could not open {device}:\n\n{e}\n\n"
                      "If it says 'access denied', the port is already in "
                      "use — perhaps it's the Feather's port and the "
                      "Feather is connected.")
            return
        try:
            idn = sy.idn()                 # probe: wrong device won't answer
            # Safety convention (same as the synthesizer apps): RF comes up
            # OFF, whatever state the unit was left in.
            sy.set_rf(False)
            payload = {"idn": idn,
                       "freq": sy.get_freq_mhz(),
                       "pow": sy.get_power_dbm()}
        except Exception as e:
            try: sy.close()
            except Exception: pass
            self.synth_connect_done.emit(
                None, f"{device} opened, but did not answer like a "
                      f"SynthUSB3:\n\n{e}\n\n"
                      "Check that this is the synth's port (it enumerates "
                      "as a USB serial / Teensy device), not the Feather's.")
            return
        self.synth_connect_done.emit(sy, payload)

    @QtCore.pyqtSlot(object, object)
    def _on_synth_connect_done(self, sy, payload):
        self.synth_connect_btn.setEnabled(True)
        if sy is None:
            self._log(f"SynthUSB3: connection failed: "
                      f"{str(payload).splitlines()[0]}")
            self._ff_show_error("SynthUSB3 connection failed", str(payload))
            return
        self.synth = sy
        self.synth_idn_lbl.setText(payload["idn"])
        self.synth_connect_btn.setText("Disconnect")
        self._log(f"SynthUSB3 connected: {payload['idn']} — RF forced OFF")
        # Reflect the unit's current settings in the controls.
        self.synth_freq_spin.setValue(payload["freq"])
        self.synth_pow_spin.setValue(payload["pow"])
        self._synth_apply_rf_state(False)
        self._synth_set_ui(connected=True)
        self.synth_poll_timer.start()

    def _synth_disconnect(self):
        self.synth_poll_timer.stop()
        if self.synth is not None:
            try:
                self.synth.sweep_run(False)
                self.synth.set_rf(False)   # leave the bench safe
                self._log("SynthUSB3: RF switched OFF at disconnect")
            except Exception:
                pass
            try: self.synth.close()
            except Exception: pass
            self.synth = None
        self._synth_sweeping = False
        self.synth_idn_lbl.setText("(not connected)")
        self.synth_connect_btn.setText("Connect")
        self._log("SynthUSB3 disconnected.")
        self._synth_set_ui(connected=False)

    def _synth_lost(self, what: str, e: Exception):
        """A command failed mid-session: drop the connection cleanly."""
        self._log(f"SynthUSB3: {what} failed: {e}")
        self.synth_poll_timer.stop()
        if self.synth is not None:
            try: self.synth.close()
            except Exception: pass
            self.synth = None
        self._synth_sweeping = False
        self.synth_idn_lbl.setText("(not connected)")
        self.synth_connect_btn.setText("Connect")
        self._synth_set_ui(connected=False)
        self._ff_show_error("SynthUSB3 lost",
                            f"{what} failed — connection closed:\n\n{e}")

    def _synth_set_ui(self, connected: bool):
        for w in (self.synth_freq_spin, self.synth_freq_set_btn,
                  self.synth_pow_spin, self.synth_pow_set_btn,
                  self.synth_rf_btn,
                  self.synth_sw_lower_spin, self.synth_sw_upper_spin,
                  self.synth_sw_step_spin, self.synth_sw_time_spin,
                  self.synth_sw_plow_spin, self.synth_sw_phigh_spin,
                  self.synth_sw_dir_combo, self.synth_sw_cont_check,
                  self.synth_sw_run_btn, self.synth_sw_stop_btn,
                  self.synth_ref_combo, self.synth_ref_apply_btn):
            w.setEnabled(connected)
        self.synth_ref_freq_spin.setEnabled(
            connected and self.synth_ref_combo.currentData() is False)
        if connected:
            self.synth_sw_run_btn.setEnabled(not self._synth_sweeping)
            self.synth_sw_stop_btn.setEnabled(self._synth_sweeping)
        else:
            self.synth_freq_readback.setText("————.—————— MHz")
            self.synth_pow_readback.setText("Power: — dBm")
            self.synth_lock_lbl.setText("Lock: —")
            self.synth_temp_lbl.setText("Temp: — °C")
            self.synth_cal_lbl.setText("Leveled: —")
            self.synth_rf_btn.setChecked(False)
            self.synth_rf_btn.setText("RF OUTPUT: OFF")

    # -- CW actions --------------------------------------------------------
    def _synth_set_freq(self):
        if self.synth is None:
            return
        try:
            actual = self.synth.set_freq_mhz(self.synth_freq_spin.value())
        except ValueError as e:
            self._ff_show_error("Bad frequency", str(e)); return
        except Exception as e:
            self._synth_lost("set frequency", e); return
        self._log(f"SynthUSB3: frequency set, reads back {actual:.6f} MHz")
        self._synth_show_freq(actual)

    def _synth_set_power(self):
        if self.synth is None:
            return
        try:
            actual = self.synth.set_power_dbm(self.synth_pow_spin.value())
            leveled = self.synth.cal_ok()
        except ValueError as e:
            self._ff_show_error("Bad power", str(e)); return
        except Exception as e:
            self._synth_lost("set power", e); return
        self._log(f"SynthUSB3: power set, reads back {actual:.2f} dBm "
                  f"(leveled: {'yes' if leveled else 'NO'})")
        self.synth_pow_readback.setText(f"Power: {actual:.2f} dBm")
        self._synth_show_cal(leveled)

    def _synth_rf_clicked(self, want_on: bool):
        if self.synth is None:
            return
        try:
            on = self.synth.set_rf(want_on)
        except Exception as e:
            self._synth_lost("RF switch", e); return
        self._log(f"SynthUSB3: RF {'ON' if on else 'OFF'}")
        self._synth_apply_rf_state(on)

    def _synth_apply_rf_state(self, on: bool):
        self.synth_rf_btn.setChecked(on)
        self.synth_rf_btn.setText("RF OUTPUT: ON" if on else "RF OUTPUT: OFF")

    # -- sweep actions -----------------------------------------------------
    def _synth_sweep_start(self):
        if self.synth is None:
            return
        try:
            self.synth.sweep_configure(
                self.synth_sw_lower_spin.value(),
                self.synth_sw_upper_spin.value(),
                self.synth_sw_step_spin.value(),
                self.synth_sw_time_spin.value(),
                self.synth_sw_plow_spin.value(),
                self.synth_sw_phigh_spin.value(),
                upward=bool(self.synth_sw_dir_combo.currentData()))
        except ValueError as e:
            self._ff_show_error("Bad sweep configuration", str(e)); return
        except Exception as e:
            self._synth_lost("sweep configure", e); return
        try:
            # The sweep needs the PLL running; make the RF state explicit
            # rather than letting g1 imply it silently.
            on = self.synth.set_rf(True)
            self.synth.sweep_run(
                True, continuous=self.synth_sw_cont_check.isChecked())
        except Exception as e:
            self._synth_lost("sweep start", e); return
        self._synth_apply_rf_state(on)
        self._synth_sweeping = True
        self._synth_set_ui(connected=True)
        self._log("SynthUSB3: sweep running "
                  f"({self.synth_sw_lower_spin.value():.3f}–"
                  f"{self.synth_sw_upper_spin.value():.3f} MHz, "
                  f"step {self.synth_sw_step_spin.value():g} MHz / "
                  f"{self.synth_sw_time_spin.value():g} ms"
                  f"{', continuous' if self.synth_sw_cont_check.isChecked() else ''})")

    def _synth_sweep_stop(self):
        if self.synth is None:
            return
        try:
            self.synth.sweep_run(False)
        except Exception as e:
            self._synth_lost("sweep stop", e); return
        self._synth_sweeping = False
        self._synth_set_ui(connected=True)
        self._log("SynthUSB3: sweep stopped (RF left ON — use the RF "
                  "button to switch it off)")

    # -- reference ---------------------------------------------------------
    def _synth_apply_ref(self):
        if self.synth is None:
            return
        internal = bool(self.synth_ref_combo.currentData())
        try:
            self.synth.set_reference(
                internal,
                ext_mhz=(None if internal
                         else self.synth_ref_freq_spin.value()))
        except ValueError as e:
            self._ff_show_error("Bad reference", str(e)); return
        except Exception as e:
            self._synth_lost("reference change", e); return
        self._log("SynthUSB3: reference set to "
                  + ("internal 27 MHz" if internal else
                     f"external {self.synth_ref_freq_spin.value():.3f} MHz"))

    # -- polling -----------------------------------------------------------
    def _synth_poll(self):
        if self.synth is None:
            return
        try:
            freq = self.synth.get_freq_mhz()
            pow_dbm = self.synth.get_power_dbm()
            lock = self.synth.lock_ok()
            temp = self.synth.temperature_c()
        except Exception as e:
            self._synth_lost("status poll", e)
            return
        self._synth_show_freq(freq)
        self.synth_pow_readback.setText(f"Power: {pow_dbm:.2f} dBm")
        self.synth_lock_lbl.setText("Lock: LOCKED" if lock else "Lock: UNLOCKED")
        self.synth_lock_lbl.setStyleSheet(
            "color:#9adfaf;" if lock else "color:#e69ea3;")
        if temp is not None:
            self.synth_temp_lbl.setText(f"Temp: {temp:.1f} °C")

    def _synth_show_freq(self, mhz: float):
        self.synth_freq_readback.setText(f"{mhz:.6f} MHz")

    def _synth_show_cal(self, ok: bool):
        self.synth_cal_lbl.setText("Leveled: yes" if ok else "Leveled: NO")
        self.synth_cal_lbl.setStyleSheet(
            "color:#9adfaf;" if ok else "color:#e69ea3;")

    # ======================================================================
    # PWR-8FS power sensor tab
    # ======================================================================
    def _build_pwr_tab(self, parent: QtWidgets.QWidget):
        root = QtWidgets.QHBoxLayout(parent)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(10)
        mono = "font-family: 'Menlo','Consolas',monospace;"

        # -------- Left column: controls --------
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(10)
        root.addLayout(left, 0)

        cfg = QtWidgets.QGroupBox("Measurement")
        cg = QtWidgets.QGridLayout(cfg)
        cg.setHorizontalSpacing(8)

        self.pwr_freq_spin = QtWidgets.QDoubleSpinBox()
        self.pwr_freq_spin.setRange(PWR_FREQ_MIN_MHZ, PWR_FREQ_MAX_MHZ)
        self.pwr_freq_spin.setDecimals(0)
        self.pwr_freq_spin.setSingleStep(10)
        self.pwr_freq_spin.setSuffix(" MHz")
        self.pwr_freq_spin.setValue(self._pwr_freq_mhz)
        self.pwr_freq_spin.setMinimumWidth(130)
        self.pwr_freq_spin.valueChanged.connect(self._pwr_freq_changed)

        self.pwr_offset_spin = QtWidgets.QDoubleSpinBox()
        self.pwr_offset_spin.setRange(-100.0, 100.0)
        self.pwr_offset_spin.setDecimals(2)
        self.pwr_offset_spin.setSingleStep(1.0)
        self.pwr_offset_spin.setSuffix(" dB")
        self.pwr_offset_spin.setValue(0.0)
        self.pwr_offset_spin.setToolTip(
            "Added to the sensor reading before display: enter the "
            "attenuation between DUT and sensor (e.g. +30 for a 30 dB "
            "pad) to read out DUT power directly.")

        r = 0
        cg.addWidget(QtWidgets.QLabel("Frequency:"), r, 0)
        cg.addWidget(self.pwr_freq_spin,             r, 1); r += 1
        cg.addWidget(QtWidgets.QLabel("Offset:"),    r, 0)
        cg.addWidget(self.pwr_offset_spin,           r, 1); r += 1
        freq_hint = QtWidgets.QLabel(
            "Frequency sets the sensor's internal cal factor — match it "
            "to the signal you're measuring. The PWR-8FS is a CW sensor "
            "(1 MHz–8 GHz).")
        freq_hint.setStyleSheet("color:#5a6877; font-size:9pt;")
        freq_hint.setWordWrap(True)
        cg.addWidget(freq_hint, r, 0, 1, 2)
        left.addWidget(cfg)

        act = QtWidgets.QGroupBox("Actions")
        ag = QtWidgets.QGridLayout(act)
        self.pwr_maxreset_btn = QtWidgets.QPushButton("Reset Max Hold")
        self.pwr_maxreset_btn.clicked.connect(self._pwr_reset_max)
        self.pwr_clear_btn = QtWidgets.QPushButton("Clear Chart")
        self.pwr_clear_btn.clicked.connect(self._pwr_clear_chart)
        ag.addWidget(self.pwr_maxreset_btn, 0, 0)
        ag.addWidget(self.pwr_clear_btn,    0, 1)
        left.addWidget(act)
        left.addStretch(1)

        # -------- Right column: readout + strip chart --------
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(6)
        root.addLayout(right, 1)

        self.pwr_big_lbl = QtWidgets.QLabel("——.—— dBm")
        self.pwr_big_lbl.setStyleSheet(
            f"color:#4ec9b0; font-size:34pt; font-weight:600; {mono}")
        self.pwr_big_lbl.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        right.addWidget(self.pwr_big_lbl)

        sub = QtWidgets.QHBoxLayout()
        self.pwr_mw_lbl = QtWidgets.QLabel("— mW")
        self.pwr_mw_lbl.setStyleSheet(f"color:#e5c07b; {mono}")
        self.pwr_max_lbl = QtWidgets.QLabel("max: —")
        self.pwr_max_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        self.pwr_temp_lbl = QtWidgets.QLabel("temp: —")
        self.pwr_temp_lbl.setStyleSheet(f"color:#8fa2b8; {mono}")
        sub.addWidget(self.pwr_mw_lbl)
        sub.addStretch(1)
        sub.addWidget(self.pwr_max_lbl)
        sub.addSpacing(16)
        sub.addWidget(self.pwr_temp_lbl)
        right.addLayout(sub)

        self.pwr_plot = pg.PlotWidget()
        self.pwr_plot.setLabel("left", "Power", units="dBm")
        self.pwr_plot.setLabel("bottom", "Time", units="s")
        self.pwr_plot.showGrid(x=True, y=True, alpha=0.2)
        self.pwr_curve = self.pwr_plot.plot(
            pen=pg.mkPen("#4ec9b0", width=1.4))
        right.addWidget(self.pwr_plot, 1)

        self._pwr_set_ui(connected=False)

    def _pwr_set_ui(self, connected: bool):
        for w in (self.pwr_freq_spin, self.pwr_offset_spin,
                  self.pwr_maxreset_btn, self.pwr_clear_btn):
            w.setEnabled(connected)
        if not connected:
            self.pwr_big_lbl.setText("——.—— dBm")
            self.pwr_mw_lbl.setText("— mW")
            self.pwr_temp_lbl.setText("temp: —")

    # -- connection --------------------------------------------------------
    def _pwr_toggle_connect(self):
        if (self._pwr_conn_worker is not None
                and self._pwr_conn_worker.is_alive()):
            return
        if self.pwr is None:
            self._pwr_connect()
        else:
            self._pwr_disconnect()

    def _pwr_connect(self):
        path = self.pwr_combo.currentData() if self.pwr_combo else None
        if path is None:
            self._log("Power sensor: no Mini-Circuits sensor found — "
                      "plug it in and hit ↻")
            return
        self.pwr_connect_btn.setEnabled(False)
        self._log("Power sensor: connecting…")
        self._pwr_conn_worker = Thread(
            target=self._pwr_connect_worker, args=(path,), daemon=True)
        self._pwr_conn_worker.start()

    def _pwr_connect_worker(self, path):
        try:
            p = MclPowerSensor(path)
        except Exception as e:
            self.pwr_connect_done.emit(
                None, f"Could not open the power sensor:\n\n{e}\n\n"
                      "If it says 'open failed', the sensor may be in use "
                      "by the Mini-Circuits GUI - close it and retry.")
            return
        try:
            idn = p.idn()                  # probe: wrong device won't answer
        except Exception as e:
            try: p.close()
            except Exception: pass
            self.pwr_connect_done.emit(
                None, f"Device opened but did not identify as a "
                      f"Mini-Circuits power sensor:\n\n{e}")
            return
        self.pwr_connect_done.emit(p, idn)

    @QtCore.pyqtSlot(object, object)
    def _on_pwr_connect_done(self, p, payload):
        self.pwr_connect_btn.setEnabled(True)
        if p is None:
            self._log(f"Power sensor: connection failed: "
                      f"{str(payload).splitlines()[0]}")
            self._ff_show_error("Power sensor connection failed",
                                str(payload))
            return
        self.pwr = p
        self.pwr_idn_lbl.setText(str(payload))
        self.pwr_connect_btn.setText("Disconnect")
        self._log(f"Power sensor connected: {payload}")
        self._pwr_clear_chart()
        self._pwr_reset_max()
        self._pwr_set_ui(connected=True)
        self._pwr_stop.clear()
        self._pwr_reader = Thread(target=self._pwr_reader_fn, daemon=True)
        self._pwr_reader.start()

    def _pwr_disconnect(self):
        self._pwr_stop.set()
        w = self._pwr_reader
        if w is not None and w.is_alive():
            w.join(timeout=2.0)
        if self.pwr is not None:
            try: self.pwr.close()
            except Exception: pass
            self.pwr = None
        self.pwr_idn_lbl.setText("(not connected)")
        self.pwr_connect_btn.setText("Connect")
        self._pwr_set_ui(connected=False)
        self._log("Power sensor disconnected.")

    @QtCore.pyqtSlot(str)
    def _on_pwr_lost(self, msg: str):
        if self.pwr is None:
            return
        self._log(f"Power sensor: lost: {msg}")
        self._pwr_disconnect()
        self._ff_show_error(
            "Power sensor lost",
            f"A reading failed — connection closed:\n\n{msg}\n\n"
            "Check the USB cable, then reconnect from the Comm tab.")

    # -- reader thread -----------------------------------------------------
    def _pwr_reader_fn(self):
        """Continuous readout: one power reading every PWR_POLL_MS, with a
        temperature reading folded in every ~2 s."""
        n = 0
        while not self._pwr_stop.is_set():
            t_next = time.monotonic() + PWR_POLL_MS / 1000.0
            try:
                dbm = self.pwr.read_power_dbm(self._pwr_freq_mhz)
                temp = self.pwr.temperature_c() if n % 8 == 0 else None
            except Exception as e:
                if not self._pwr_stop.is_set():
                    self.pwr_lost.emit(str(e))
                return
            self.pwr_reading.emit(time.monotonic(), dbm, temp)
            n += 1
            self._pwr_stop.wait(max(0.0, t_next - time.monotonic()))

    @QtCore.pyqtSlot(float, float, object)
    def _on_pwr_reading(self, t: float, dbm_raw: float, temp):
        dbm = dbm_raw + self.pwr_offset_spin.value()
        if self._pwr_t0 is None:
            self._pwr_t0 = t
        self._pwr_hist_t.append(t - self._pwr_t0)
        self._pwr_hist_dbm.append(dbm)
        if self._pwr_max_dbm is None or dbm > self._pwr_max_dbm:
            self._pwr_max_dbm = dbm
        self.pwr_big_lbl.setText(f"{dbm:+7.2f} dBm")
        mw = 10.0 ** (dbm / 10.0)
        self.pwr_mw_lbl.setText(
            f"{mw * 1000:.2f} µW" if mw < 1.0 else f"{mw:.3f} mW")
        self.pwr_max_lbl.setText(f"max: {self._pwr_max_dbm:+.2f} dBm")
        if temp is not None:
            self.pwr_temp_lbl.setText(f"temp: {float(temp):.1f} °C")
        self.pwr_curve.setData(list(self._pwr_hist_t),
                               list(self._pwr_hist_dbm))

    # -- tab actions -------------------------------------------------------
    def _pwr_freq_changed(self, mhz: float):
        # Read by the reader thread on its next cycle; float store is
        # atomic under the GIL.
        self._pwr_freq_mhz = float(mhz)

    def _pwr_reset_max(self):
        self._pwr_max_dbm = None
        self.pwr_max_lbl.setText("max: —")

    def _pwr_clear_chart(self):
        self._pwr_hist_t.clear()
        self._pwr_hist_dbm.clear()
        self._pwr_t0 = None
        self.pwr_curve.setData([], [])

    def closeEvent(self, ev):
        self._pwr_stop.set()
        if self._pwr_reader is not None and self._pwr_reader.is_alive():
            self._pwr_reader.join(timeout=2.0)
        if self.pwr is not None:
            try: self.pwr.close()
            except Exception: pass
        self._dro_stop_event.set()
        if self._dro_worker is not None and self._dro_worker.is_alive():
            self._dro_worker.join(timeout=2.0)
        self._na_stop_event.set()
        for w in (self._na_worker, self._na_continuous_worker):
            if w is not None and w.is_alive():
                w.join(timeout=2.0)
        self._disconnect()
        self._ff_disconnect()
        self._synth_disconnect()
        super().closeEvent(ev)


# ============================================================================
def main():
    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
