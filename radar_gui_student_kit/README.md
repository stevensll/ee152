# Radar Readout GUI — Student Distribution Kit

Live-plot ADC streamer, DAC/shield controls, FieldFox SA/NA integration, DRO bias-tuning, and Windfreak SynthUSB3 signal-generator control for the radar-readout board. Runs on macOS and Windows.

---

## Contents of this kit

```
radar_gui_student_kit/
├── README.md                 ← you are here
├── requirements.txt          ← Python dependencies
├── radar_gui.py              ← main GUI (PyQt6)
├── radar_board.png           ← annotated board photo (J17/J18 DAC pinout, shown on the ADC/DAC tab)
├── firmware/                 ← Feather M4 firmware source (PlatformIO)
│   ├── platformio.ini
│   └── src/main.cpp
├── run_mac.sh                ← launcher (macOS/Linux)
└── run_windows.bat           ← launcher (Windows)
```

---

## Hardware you need

- **Adafruit Feather M4 Express** (ATSAMD51) flashed with the firmware in `firmware/`
- **radar-readout PCB** (the daughterboard with MCP4728 DAC + ADS1015 ADC + INA181 current sensors)
- **USB Micro-B cable** — connects the Feather to your computer
- **Keysight FieldFox N9917A** on the same network as your computer (for the FieldFox SA/NA and DRO Tune tabs)
- Optional: **Windfreak SynthUSB3** signal generator on USB (for the SynthUSB3 tab)
- Optional: **Mini-Circuits PWR-8FS** USB power sensor (for the Power Sensor tab)
- Optional: a way to loop the PC audio output back into the Feather's A0/A1 for the built-in IQ test signal

---

## Part 1 — Install Python

You need **Python 3.10 or newer**. Check what you have with `python --version` (Windows) or `python3 --version` (macOS).

### macOS

Install with [Homebrew](https://brew.sh) (recommended) or the installer from python.org:

```bash
brew install python@3.12
```

After install, verify:
```bash
python3 --version
```

### Windows

Download from [python.org/downloads](https://www.python.org/downloads/). **During install, check "Add Python to PATH"** or things get painful later.

Verify in a new PowerShell or Command Prompt:
```powershell
python --version
```

---

## Part 2 — Install the GUI

### macOS

Open Terminal, `cd` into this folder, then:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install -r requirements.txt
```

You should see roughly 40–80 MB of packages install (PyQt6 is the largest). Any warnings about wheels can usually be ignored; hard errors mean the install failed.

### Windows

Open PowerShell (not Command Prompt), `cd` into this folder, then:

```powershell
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install --upgrade pip
pip install -r requirements.txt
```

If PowerShell blocks `Activate.ps1` with an execution-policy error, run this once as your user (not admin):
```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```
Then re-run the activation.

---

## Part 3 — Flash the Feather M4 firmware

The firmware sources are under `firmware/`. There are two supported paths:

### Option A — PlatformIO (recommended, one command)

1. Install [Visual Studio Code](https://code.visualstudio.com/)
2. In VS Code, install the **PlatformIO IDE** extension
3. Open the `firmware/` folder in VS Code
4. Plug in the Feather M4 via USB
5. Click the PlatformIO **Upload** button (right-arrow in the status bar) — it compiles and flashes in one step

PlatformIO handles the toolchain and libraries (Adafruit ADS1X15, MCP4728, BusIO) automatically per `platformio.ini`. If Windows **Smart App Control** blocks the build ("An Application Control policy has blocked this file"), `platformio.ini` already pins a toolchain that passes — see its comments.

### Option B — Arduino IDE

If you already use the Arduino IDE:
1. Install Arduino IDE 2.x
2. Add the Adafruit SAMD board package (Board Manager → search "Adafruit SAMD")
3. Install libraries: **Adafruit ADS1X15**, **Adafruit MCP4728**, **Adafruit BusIO**
4. Copy `firmware/src/main.cpp` into a new sketch (rename to `.ino` if needed)
5. Select **Board → Adafruit Feather M4 Express**, choose the correct port, click Upload

### Verify the firmware is running

After flashing:
- **macOS:** `ls /dev/tty.usb*` should show a new device (e.g. `/dev/tty.usbmodem14201`)
- **Windows:** open Device Manager → Ports (COM & LPT). You should see a new `COMx` entry

Also try opening a serial monitor at **115200 baud**. Within a second of connecting you should see an `INFO` line like:
```
INFO fw=... rate=2000 bus=1 ads=1 dac=1 skip=0
```
This tells the GUI which shield chips were detected. If `ads=0` or `dac=0` the I2C shield isn't wired correctly — see Troubleshooting.

---

## Part 4 — Set up the FieldFox

The GUI talks to the FieldFox over **raw SCPI on TCP port 5025**.

1. On the FieldFox: **System → Preferences → Network** and confirm it has an IP address on the same subnet as your laptop
2. Ping the FieldFox from your machine to confirm reachability:
   ```
   ping 192.168.0.194        (or whatever the FieldFox reports)
   ```
3. In the GUI's **Comm** tab, enter the FieldFox IP and click Connect. The IDN string should populate within a couple of seconds.

The FieldFox holds only one instrument mode at a time (SA / NA / CAT / …). The GUI's SA and NA tabs each set the appropriate mode when you first use them; you don't need to change modes manually.

---

## Part 5 — Run the GUI

### The easy way

- **macOS:** double-click `run_mac.sh` (or `./run_mac.sh` from Terminal)
- **Windows:** double-click `run_windows.bat`

Both scripts activate the venv, then launch `radar_gui.py`.

### The manual way

With the venv activated:

```bash
python radar_gui.py       # macOS
python radar_gui.py       # Windows (same, once venv is active)
```

---

## Tab-by-tab guide

### Comm

The gateway for both instruments.
- **Feather Connection** — pick the Feather's serial port (hit `↻` to refresh), click Connect
- **FieldFox Connection** — enter the FieldFox IP, click Connect; the IDN line confirms it
- **SynthUSB3 Connection** — pick the synth's serial port (it enumerates as a USB serial / "Teensy" device — not the Feather's port!), click Connect; model/serial/firmware appear
- **PWR-8FS Power Sensor Connection** — Mini-Circuits sensors are USB HID devices (no COM port); detected sensors are listed by model and serial, click Connect
- **Device messages** — everything the firmware prints (INFO on boot, status/error lines) shows up here

You must connect the Feather before any of the streaming, DAC/ADC, or DRO-tune features become usable.

All three connections check that the right device is actually there: the Feather must answer `PING` within 2.5 s (picking the wrong COM port gives you a dialog explaining so, not a dead "connected" state), a wrong FieldFox IP fails within ~3 s with a hint instead of freezing the window, and the SynthUSB3 port is rejected if whatever is on it doesn't speak the synth's protocol.

### Streaming

Live plot of the Feather's A0 / A1 ADC channels (12-bit, up to 50 kSps per channel).

- **Channel** — A0 only, A1 only, or Both (I/Q)
- **Sample rate** — set 10 Hz to 50 kHz, then Apply
- **Start / Stop** — begin/end streaming
- **IQ Test Signal** — emits a cos/sin pair from the PC's sound card (Left=I, Right=Q). Loopback into A0/A1 lets you validate the full signal chain without any RF. Requires the `sounddevice` package (in requirements.txt)
- **CSV Logging** — checkbox + file picker; every sample is written while streaming

When you Stop, a histogram and FFT of the captured data appear below the time-domain plot. Useful for measuring bias distribution and SNR of test tones.

### ADC/DAC

Direct control of the radar-readout shield's chips.

- **Shield Status** pills — turn green when the firmware detects the I2C chips (ADS1015, MCP4728)
- **Channel 0–3** groups — each has a DAC set (slider + spinbox), ADS1015 V_out readout (progress bar + volts), and INA181 current readout (progress bar + mA). Moving a slider or editing a spinbox **applies live**: once you pause (~0.2 s) the DACs are written and the ADCs read back automatically — no button press needed
- **Sense R** checkbox (each channel) — toggles the effective INA181 shunt between **1 Ω** (checked, current-sensing — the default on all four channels) and **100 Ω** (unchecked, voltage-sensing). **Set this to match the physical resistor fitted on your board** — wrong value scales the reported I_load by 100× in either direction. The group-box title (`R_shunt`, `I_max`) and both mA readouts update immediately on toggle.
- **Actions** — Write All DACs pushes the current spinbox values; Zero All snaps everything to 0 V; Read All ADCs takes one measurement; Auto-read polls at 1 Hz. Every DAC write (including Zero All and the DRO tab's *Set DACs to best*) is automatically followed by an ADC read-back after a short settle, so the displayed V_out / I_load always reflect what was just written

The default shunt value and I_max for each channel are shown live in the channel group-box titles; the full board channel map is the `RADAR_CHANNELS` table near the top of `radar_gui.py`.

### FieldFox SA (Spectrum Analyzer)

Once connected on the Comm tab:
- Set **Start/Stop frequency**, **RBW / VBW**, **Points**
- **Single Sweep** — one capture; **Continuous** — repeated sweeps at the interval you set
- **Save CSV** — writes the current trace with header metadata (frequency, RBW, peak, timestamp)
- The right pane tracks peak power and frequency across sweeps

### FieldFox NA (Network Analyzer)

Same shape as SA, but S-parameters:
- **On connect** (if the FieldFox is sitting in NA mode) the panel loads the instrument's current start/stop frequency and points — so after a front-panel calibration you sweep the calibrated span by default
- Select any subset of **S11 / S21 / S12 / S22**
- Set start/stop/IFBW/points
- Single or continuous sweeps
- Save as Touchstone `.s2p` — compatible with any network-analyzer / RF-design software
- **DAC Bias** panel — live bias control for the four board DAC channels while sweeping: the spins mirror the ADC/DAC tab's values both ways, and editing one here writes the DACs and reads the ADCs back automatically (same debounce as the ADC/DAC tab). Each row label carries the currently-configured sense resistor (e.g. `DAC0 (1 Ω):`) and updates live if you toggle the Sense-R checkbox on the ADC/DAC tab, so the mA readout here is always computed against the same shunt shown there.
- **Ghost curves** — each completed sweep is preserved as a faint trace behind the current sweep for direct visual comparison; changing display format clears them (would otherwise mix units).
- **Plot View** — explicit x-range control decoupled from the instrument sweep span, with an Auto override.

### DRO Tune

Coordinated DAC-bias sweep against a FieldFox SA capture. Used for finding the DAC voltage pair that maximizes a peak (typically an oscillator's output) inside a target frequency window.
- Pick two DAC channels (V0 and V1) to sweep, or fix one and sweep the other (1-D mode)
- Set the target frequency and tolerance
- Set the number of steps per axis and settling time
- **Run** — the GUI walks the grid, captures a spectrum at each point, records peak power inside the tolerance window, and shows a heatmap of results

### SynthUSB3

CW and sweep control of a Windfreak SynthUSB3 signal generator (12.5 MHz–6.4 GHz, −50 to +10 dBm). Connect it on the Comm tab first.

- **CW Output** — frequency and power with Set buttons, plus a big **RF OUTPUT** toggle. Safety: RF is forced **OFF** at connect (and at disconnect/app close), and power starts at −50 dBm.
- **Linear Sweep** — lower/upper/step/step-time, power at each end, direction, and continuous looping. The sweep runs *inside* the instrument; Run turns RF on explicitly, and Stop leaves RF on (use the RF button to kill it).
- **Status** (polled 1 s) — live frequency readback (follows a running sweep), power, PLL lock, temperature, and whether the output was successfully leveled at the requested power.
- **Reference** — internal 27 MHz (default) or an external 10–100 MHz reference.

### Power Sensor

Live readout of a Mini-Circuits PWR-8FS USB power sensor (1 MHz–8 GHz CW, connect it on the Comm tab).

- **Frequency** — tells the sensor where you're measuring so it applies its internal cal factor; match it to your signal
- **Offset** — added to the reading before display: enter the attenuation between DUT and sensor (e.g. +30 for a 30 dB pad) to read DUT power directly
- **Big readout** — updates 4× per second, with mW/µW conversion, a max-hold value, and the sensor-head temperature
- **Strip chart** — rolling power-vs-time plot; Clear Chart restarts it
- A reading of **−99 dBm means no RF input** (below the sensor's floor), not a fault

---

## Troubleshooting

**Can't find the Feather serial port**
- macOS: no drivers needed. If nothing appears, try another USB cable (many are power-only). Or try a different port.
- Windows: usually needs the Adafruit driver package first — [learn.adafruit.com/adafruit-metro-m4-express-featuring-atsamd51/windows-driver-installation](https://learn.adafruit.com/adafruit-metro-m4-express-featuring-atsamd51/windows-driver-installation)

**PyQt6 fails to install**
- macOS Apple Silicon: make sure you're on Python 3.10+; older builds don't have M1/M2 wheels
- If pip complains about `qt6-tools`, ignore — you don't need it

**"pyvisa-py not installed" or FieldFox connect fails**
- The requirements.txt already includes `pyvisa` and `pyvisa-py`. If the FieldFox tabs are disabled, activate your venv and rerun `pip install -r requirements.txt`

**"sounddevice not installed" (IQ Test button disabled)**
- Same fix — activate the venv and reinstall requirements. On Linux you may also need `sudo apt install libportaudio2`

**Feather connects but ADC/DAC controls are locked**
- Check the Comm tab console for a boot INFO line. If `bus=0` the I2C bus didn't come up (usually a wiring or shield-seating issue). If `ads=0` or `dac=0`, that specific chip wasn't detected — check for solder shorts on SDA/SCL, and confirm shield power

**FieldFox NA sweep reports "did not finish within N s — connection re-synchronised"**
- The GUI scales its wait to the configured sweep (points × IFBW), so this is rare; it means the sweep ran even longer than expected. The connection is automatically re-synchronised — just sweep again, or widen the IFBW / reduce points. If a trace ever errors with "incomplete trace read", the same advice applies; the GUI will never silently save a zero-filled trace.

**Serial permission denied on macOS/Linux**
- Add yourself to the `dialout` group (Linux): `sudo usermod -a -G dialout $USER` then re-login
- macOS should not need any permission setup; if it prompts, allow

---

## What each dependency is for

| Package | Why it's needed |
|---|---|
| `pyserial` | Talks to the Feather M4 over USB |
| `PyQt6` | GUI framework (windows, widgets, event loop) |
| `pyqtgraph` | Fast live-plot library used for all real-time plots |
| `numpy` | Array math, FFTs, general number crunching |
| `pyvisa` + `pyvisa-py` | SCPI transport to the FieldFox over TCP |
| `sounddevice` | Emits the IQ test signal from the PC sound card |
| `hidapi` | Talks to the Mini-Circuits PWR-8FS power sensor (USB HID) |

---

## Getting help

- The **Device messages** console on the Comm tab shows firmware boot state and every status/error line — always the first place to check
- Serial protocol: 7-byte binary frames `AA 55 <seq16> <chan8> <sample16>`; ASCII lines are firmware status messages
- Board channel map: the `RADAR_CHANNELS` table near the top of `radar_gui.py`
- Firmware source: `firmware/src/main.cpp`

Report issues to the course instructor with:
1. Your OS + Python version (`python --version`)
2. The full text of any error from the terminal / Device messages console
3. What you were doing when it happened

---

## Quick reference — full startup from cold

```bash
# 1. From this folder, one-time setup:
python3 -m venv .venv                          # (or `python` on Windows)
source .venv/bin/activate                      # (or `.venv\Scripts\Activate.ps1`)
pip install -r requirements.txt

# 2. Flash firmware (once per Feather):
# Open firmware/ in VS Code with PlatformIO, hit Upload

# 3. Every session after that:
./run_mac.sh                                   # or double-click run_windows.bat
```
