# Radar CSV post-processing

This standalone tool reads a radar GUI streaming CSV and displays four windows: raw ADC voltage for the full recording and selected FFT interval together, the interval FFT, a spectrogram, and peak-based radial speed magnitude versus time. The FFT marks and labels the strongest peak in the search band and its corresponding radial speed; a peak below the detection threshold is labeled as such. It does not modify the GUI or the input CSV.

Install the two dependencies in your Python environment:

```bash
python -m pip install numpy matplotlib
```

From the project directory, run the supplied **synthetic**, not measured, test recording:

```bash
python radar_postprocess/process.py example_radar.csv
```

For a GUI recording:

```bash
python radar_postprocess/process.py radar_20261204_120000.csv
```

The GUI normally saves a bare filename in its working directory; its file picker can save anywhere. The processor checks the current directory, `radar_gui_student_kit/`, and `radar_postprocess/`. If the file is elsewhere, pass its path. If the same name appears in multiple locations, pass an explicit path. The input should have a header and time and voltage columns. The GUI's `host_time_s`, `channel`, and `volts` are supported, as are `time_s` or `time`, and `voltage` or `value`. If a channel column is present, A0 is selected by default. This handles recordings independent of their signal content; arbitrary CSV layouts need conversion first.

The assumed transmitter frequency is **5.8 GHz**; replace it with your measured transmitter frequency when interpreting speed:

```bash
python radar_postprocess/process.py recording.csv --frequency-ghz 5.85
```

Other useful options:

```bash
python radar_postprocess/process.py recording.csv --channel A1 --window 1.5 --fft-start 3 --min-hz 100 --max-hz 900 --save results.png
python radar_postprocess/process.py recording.csv --save results.png --no-show
python radar_postprocess/process.py --help
```

`--save results.png` saves four files: `results_adc.png`, `results_fft.png`, `results_spectrogram.png`, and `results_speed.png`. Use `--no-show` to save without opening windows.

`--window` sets both the selected FFT interval's length and each spectrogram window, in seconds (default 1). `--fft-start` chooses the FFT interval's start (default 0). The estimated speed is the largest spectral peak in the search band (default 10 Hz to Nyquist), if its amplitude is at least 8 dB above the median in-band amplitude; use `--threshold-db` to adjust this heuristic. A threshold passing is not proof of a target: interference and noise may produce false peaks, while weak targets may be missed. Review the spectrogram and choose a band suited to your experiment. Frequency resolution is approximately 1/window seconds; longer windows smooth changes over time.

The plot reports radial speed magnitude, not direction or the full road speed. No angle correction is applied. The script derives sample rate from the CSV time spacing and rejects irregular or missing samples rather than silently distorting the spectrum. Keep the GUI's sample rate fixed during a capture, and do not use a recording with dropped samples. The GUI's time field uses the configured nominal rate; independently verify the rate if high accuracy is needed. The eight-second synthetic signal starts at 350 Hz and then rises after 3 s, so its radial-speed trace should start around 20 mph at 5.8 GHz and climb after that.
