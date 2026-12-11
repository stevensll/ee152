#!/usr/bin/env python3
"""Plot an EE152 radar GUI recording: python process.py recording.csv."""
import argparse
import csv
import sys
from pathlib import Path

try:
    import numpy as np
    import matplotlib.pyplot as plt
except ImportError as exc:
    sys.exit(f"Missing dependency: {exc.name}. Install with: python -m pip install numpy matplotlib")

ROOT = Path(__file__).resolve().parent
KIT = ROOT.parent / 'radar_gui_student_kit'
C = 299_792_458.0


def locate(name):
    path = Path(name).expanduser()
    candidates = [path] if path.is_absolute() or path.parent != Path('.') else [path, KIT / path, ROOT / path]
    matches = list(dict.fromkeys(p.resolve() for p in candidates if p.is_file()))
    if not matches:
        raise ValueError(f"CSV not found: {name}. Pass its full path if it was saved elsewhere.")
    if len(matches) > 1:
        raise ValueError('Filename exists in multiple locations; pass an explicit path: ' + ', '.join(map(str, matches)))
    return matches[0]


def read_csv(path, channel):
    with path.open(newline='', encoding='utf-8-sig') as f:
        reader = csv.DictReader(f)
        if not reader.fieldnames:
            raise ValueError('CSV needs a header row.')
        names = {n.strip().lower(): n for n in reader.fieldnames}
        time_key = next((names[x] for x in ('host_time_s', 'time_s', 'time') if x in names), None)
        value_key = next((names[x] for x in ('volts', 'voltage', 'value') if x in names), None)
        if not time_key or not value_key:
            raise ValueError('CSV needs time (host_time_s, time_s, or time) and signal (volts, voltage, or value) columns.')
        channel_key = names.get('channel')
        available = set()
        t, y = [], []
        for line, row in enumerate(reader, 2):
            if channel_key:
                ch = (row[channel_key] or '').strip().upper()
                available.add(ch)
                if ch != channel.upper():
                    continue
            try:
                t.append(float(row[time_key])); y.append(float(row[value_key]))
            except (TypeError, ValueError) as exc:
                raise ValueError(f'Invalid numeric data on line {line}.') from exc
    if len(t) < 16:
        raise ValueError(f'Not enough samples for {channel}; available channels: {sorted(available)}')
    t, y = np.asarray(t), np.asarray(y)
    if not np.all(np.isfinite(t)) or not np.all(np.isfinite(y)):
        raise ValueError('Time and signal values must be finite.')
    dt = np.diff(t)
    if np.any(dt <= 0):
        raise ValueError('Sample times must increase strictly within the selected channel.')
    step = np.median(dt)
    # GUI timestamps are rounded to 1 microsecond. Reject missing samples;
    # treating a gapped series as contiguous corrupts its frequency axis.
    if np.max(np.abs(dt - step)) > max(step * .05, 1.1e-6):
        raise ValueError('Nonuniform sample times or dropped samples detected. Analyze an uninterrupted capture.')
    return t - t[0], y, 1.0 / step


def analyze(t, y, fs, args):
    n = int(round(args.window * fs))
    if n < 16 or n > len(y):
        raise ValueError(f'Window requires {n} samples, but capture contains {len(y)}; adjust --window.')
    hop = max(1, int(round(n * (1 - args.overlap))))
    starts = np.arange(0, len(y) - n + 1, hop)
    win = np.hanning(n)
    frames = np.array([y[i:i+n] - np.mean(y[i:i+n]) for i in starts])
    spectra = np.abs(np.fft.rfft(frames * win, axis=1)) * (2 / win.sum())
    freqs = np.fft.rfftfreq(n, 1 / fs)
    times = t[starts] + (n - 1) / (2 * fs)
    hi = args.max_hz if args.max_hz is not None else fs / 2
    if not 0 <= args.min_hz < hi <= fs / 2 + 1e-8:
        raise ValueError(f'Frequency limits must satisfy 0 <= min < max <= Nyquist ({fs/2:.2f} Hz).')
    mask = (freqs >= args.min_hz) & (freqs <= hi) & (freqs > 0)
    if mask.sum() < 3:
        raise ValueError('Frequency search range must contain at least 3 FFT bins.')
    band = spectra[:, mask]
    idx = np.argmax(band, axis=1)
    peaks = band[np.arange(len(band)), idx]
    # Median in-band amplitude is a simple noise-floor estimate, not a calibrated detector.
    floor = np.maximum(np.median(band, axis=1), 1e-15)
    snr = 20 * np.log10(np.maximum(peaks, 1e-15) / floor)
    peak_freq = freqs[mask][idx].astype(float)
    peak_freq[snr < args.threshold_db] = np.nan
    return freqs, times, spectra, peak_freq, starts, n


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv', help='GUI CSV filename or path')
    p.add_argument('--frequency-ghz', type=float, default=5.8, help='actual transmitter frequency (default: 5.8 GHz, assumed)')
    p.add_argument('--channel', default='A0', help='channel to analyze (default: A0)')
    p.add_argument('--window', type=float, default=1.0, help='FFT window duration in seconds (default: 1)')
    p.add_argument('--overlap', type=float, default=.75, help='fractional window overlap (default: 0.75)')
    p.add_argument('--min-hz', type=float, default=10, help='minimum peak-search frequency (default: 10 Hz)')
    p.add_argument('--max-hz', type=float, help='maximum peak-search frequency (default: Nyquist)')
    p.add_argument('--threshold-db', type=float, default=8, help='minimum peak-to-median-band level in dB (default: 8)')
    p.add_argument('--fft-start', type=float, default=0, help='start time of the FFT interval in seconds (default: 0)')
    p.add_argument('--save', type=Path, help='save four figures using this filename as a prefix (e.g. results.png)')
    p.add_argument('--no-show', action='store_true', help='do not open a plot window (use with --save)')
    args = p.parse_args()
    try:
        if args.frequency_ghz <= 0 or args.window <= 0 or not 0 <= args.overlap < 1 or args.fft_start < 0:
            raise ValueError('Frequency and window must be positive, overlap in [0, 1), and FFT start nonnegative.')
        path = locate(args.csv)
        t, y, fs = read_csv(path, args.channel)
        f, ts, spectrum, peak, starts, n = analyze(t, y, fs, args)
        start = int(np.searchsorted(t, args.fft_start))
        if start + n > len(y):
            raise ValueError('Selected FFT interval extends beyond the recording.')
        w = np.hanning(n)
        fft = np.abs(np.fft.rfft((y[start:start+n] - np.mean(y[start:start+n])) * w)) * 2 / w.sum()
        to_mph = C / (2 * args.frequency_ghz * 1e9) / 0.44704
        # Use the same search band and confidence heuristic as the speed trace.
        band_mask = (f >= args.min_hz) & (f <= (args.max_hz if args.max_hz is not None else fs / 2)) & (f > 0)
        band_indices = np.flatnonzero(band_mask)
        peak_idx = band_indices[np.argmax(fft[band_mask])]
        peak_db = 20 * np.log10(max(fft[peak_idx], 1e-12))
        floor = max(np.median(fft[band_mask]), 1e-15)
        peak_snr = 20 * np.log10(max(fft[peak_idx], 1e-15) / floor)
        adc_fig, adc_axes = plt.subplots(2, 1, figsize=(11, 8), constrained_layout=True)
        fft_fig, fft_ax = plt.subplots(figsize=(10, 6), constrained_layout=True)
        spectrogram_fig, spectrogram_ax = plt.subplots(figsize=(10, 6), constrained_layout=True)
        speed_fig, speed_ax = plt.subplots(figsize=(10, 6), constrained_layout=True)
        figures = {'adc': adc_fig, 'fft': fft_fig, 'spectrogram': spectrogram_fig, 'speed': speed_fig}
        ax = [*adc_axes, fft_ax, spectrogram_ax, speed_ax]
        ax[0].plot(t, y, linestyle='none', marker='.', markersize=2)
        ax[0].axvspan(t[start], t[start] + n / fs, color='orange', alpha=.18, label='FFT interval')
        ax[0].set(xlabel='Time (s)', ylabel='ADC voltage (V)', title='Raw ADC voltage')
        ax[0].grid(True, alpha=.3)
        ax[0].legend(loc='upper right')
        ax[1].plot(t[start:start+n], y[start:start+n], linestyle='none', marker='.', markersize=2)
        ax[1].set(xlabel='Time (s)', ylabel='ADC voltage (V)',
                  title=f'ADC samples in FFT interval: {t[start]:.2f}–{t[start]+n/fs:.2f} s')
        ax[1].grid(True, alpha=.3)
        ax[2].plot(f, 20*np.log10(np.maximum(fft, 1e-12)))
        ax[2].plot(f[peak_idx], peak_db, 'ro', markersize=5)
        confidence = '' if peak_snr >= args.threshold_db else '\nBelow detection threshold'
        ax[2].annotate(f'{f[peak_idx]:.1f} Hz, {f[peak_idx]*to_mph:.1f} mph{confidence}',
                       xy=(f[peak_idx], peak_db), xytext=(12, -25),
                       textcoords='offset points', arrowprops={'arrowstyle': '->'},
                       bbox={'boxstyle': 'round', 'fc': 'white', 'alpha': .85})
        ax[2].set(xlabel='Doppler frequency (Hz)', ylabel='Amplitude (dBV peak)', title=f'FFT: {t[start]:.2f}–{t[start]+n/fs:.2f} s')
        ax[2].set_xlim(0, args.max_hz or fs/2); ax[2].grid(True, alpha=.3)
        image = ax[3].pcolormesh(ts, f, 20*np.log10(np.maximum(spectrum.T, 1e-12)), shading='nearest', cmap='viridis')
        ax[3].set(xlabel='Time (s)', ylabel='Doppler frequency (Hz)', title='Spectrogram')
        ax[3].set_ylim(0, args.max_hz or fs/2)
        spectrogram_fig.colorbar(image, ax=ax[3], label='Amplitude (dBV peak)')
        ax[4].plot(ts, peak * to_mph, '.-', markersize=3)
        ax[4].set(xlabel='Time (s)', ylabel='Radial speed magnitude (mph)', title=f'Peak-based estimate; transmitter assumed {args.frequency_ghz:g} GHz')
        ax[4].grid(True, alpha=.3)
        print(f'Selected FFT peak: {f[peak_idx]:.2f} Hz, {f[peak_idx]*to_mph:.2f} mph radial; peak-to-median {peak_snr:.1f} dB' + (' (below threshold)' if peak_snr < args.threshold_db else ''))
        for name, fig in figures.items():
            fig.suptitle(f'{path.name} | {args.channel} | {fs:.1f} samples/s')
            fig.canvas.manager.set_window_title(f'{name.capitalize()} — {path.name}')
            if args.save:
                suffix = args.save.suffix or '.png'
                output = args.save.with_name(f'{args.save.stem}_{name}{suffix}')
                fig.savefig(output, dpi=150)
                print(f'Saved {output}')
        print(f'{len(y)} samples, estimated sample rate {fs:.3f} Hz, {len(ts)} windows; {np.count_nonzero(np.isfinite(peak))} estimates passed threshold.')
        print('Speed is radial magnitude; verify transmitter frequency and inspect the spectrogram for false peaks.')
        if not args.no_show:
            plt.show()
        for fig in figures.values():
            plt.close(fig)
    except (OSError, ValueError) as exc:
        p.exit(2, f'Error: {exc}\n')


if __name__ == '__main__':
    main()
