"""Read-only PCM16 diagnostics. Run with: uv run --with scipy --with matplotlib python ...

Positive lag means the target channel is later than ch1. Correlation peaks
include acoustic propagation and cannot by themselves establish clock errors.
"""

import argparse
import csv
import hashlib
import json
import struct
import wave
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy import signal


def lag_peaks(block, fs):
    n = 8192
    values = block[:n] - block[:n].mean(axis=0)
    spectrum = np.fft.rfft(values * np.hanning(n)[:, None], n=2 * n, axis=0)
    frequency = np.fft.rfftfreq(2 * n, 1 / fs)
    spectrum[(frequency < 500) | (frequency > 7000)] = 0
    energy = np.fft.irfft(abs(spectrum) ** 2, n=2 * n, axis=0)[0]
    lags = np.arange(-round(fs * 0.01), round(fs * 0.01) + 1)
    result = []
    for ch in range(1, block.shape[1]):
        cross = np.fft.irfft(spectrum[:, ch] * spectrum[:, 0].conj(), n=2 * n)
        scale = np.sqrt(energy[ch] * energy[0])
        corr = cross[lags % (2 * n)] / scale if scale else np.zeros(len(lags))
        peak = np.argmax(abs(corr))
        result.extend([int(lags[peak]), float(corr[peak])])
    return result


def self_check():
    rng = np.random.default_rng(42)
    source = rng.normal(size=48000)
    channels = np.column_stack([source, np.roll(source, 7), -np.roll(source, -5),
                                rng.normal(size=48000)])
    found = lag_peaks(channels, 48000)
    assert found[0] == 7 and found[1] > 0.99, found
    assert found[2] == -5 and found[3] < -0.99, found
    assert abs(found[5]) < 0.15, found
    print("PASS: delayed, advanced/inverted, and independent channels")


def analyze(source, output):
    with wave.open(str(source), "rb") as wav:
        fs, channels, frames = wav.getframerate(), wav.getnchannels(), wav.getnframes()
        if wav.getsampwidth() != 2 or channels < 2 or fs < 16000:
            raise ValueError("Requires multichannel PCM16, sample rate >= 16000 Hz")
        pcm = wav.readframes(frames)
    data = np.frombuffer(pcm, dtype="<i2").reshape(-1, channels)
    if len(data) != frames or frames < max(fs, 8192):
        raise ValueError("Incomplete data or recording shorter than one second")
    with source.open("rb") as file:
        digest = hashlib.file_digest(file, "sha256").hexdigest()
        file.seek(0)
        riff, riff_size, kind = struct.unpack("<4sI4s", file.read(12))
        chunks = []
        while header := file.read(8):
            chunk_id, size = struct.unpack("<4sI", header)
            chunks.append({"id": chunk_id.decode("ascii", errors="replace"),
                           "offset": file.tell(), "bytes": size})
            file.seek(size + size % 2, 1)
    stats = []
    for ch in range(channels):
        values = data[:, ch].astype(float)
        rms = float(np.sqrt(np.mean(values ** 2)))
        stats.append({"channel": ch + 1, "min": int(values.min()), "max": int(values.max()),
                      "mean": float(values.mean()), "rms_pcm_units": rms,
                      "rms_dbfs": float(20 * np.log10(rms / 32768)) if rms else None,
                      "rail_samples": int(np.count_nonzero((values == -32768) | (values == 32767)))})

    # ponytail: integer lags in non-overlapping windows; use fractional-delay calibration
    # and continuous known excitation when measuring sub-sample synchronization.
    rows, psds, crosses, local_coherence = [], [], [], []
    for second in range(frames // fs):
        block = data[second * fs:(second + 1) * fs].astype(float) / 32768
        frequency, psd = signal.welch(block, fs=fs, nperseg=8192, axis=0)
        cross = np.column_stack([signal.csd(block[:, 0], block[:, ch], fs=fs, nperseg=8192)[1]
                                 for ch in range(1, channels)])
        coh = abs(cross) ** 2 / np.maximum(psd[:, :1] * psd[:, 1:], 1e-300)
        local_coherence.append(np.median(coh[(frequency >= 2000) & (frequency < 7000)], axis=0))
        psds.append(psd)
        crosses.append(cross)
    for start in range(0, frames - 8192 + 1, 8192):
        rows.append([start / fs, *lag_peaks(data[start:start + 8192].astype(float), fs)])
    psd = np.mean(psds, axis=0)
    cross = np.mean(crosses, axis=0)
    coherence = abs(cross) ** 2 / np.maximum(psd[:, :1] * psd[:, 1:], 1e-300)
    rows = np.array(rows)
    bands = [(100, 400), (500, 1000), (1000, 2000), (2000, 4000), (4000, 7000)]
    band_coherence = {f"{lo}-{hi}_Hz": np.median(coherence[(frequency >= lo) & (frequency < hi)], axis=0).tolist()
                      for lo, hi in bands}
    lag_summary = []
    for ch in range(1, channels):
        valid = abs(rows[:, 2 * ch]) >= 0.5
        lags = rows[valid, 2 * ch - 1]
        lag_summary.append({"channel": ch + 1, "windows_abs_correlation_ge_0.5": int(valid.sum()),
                            "lag_quantiles_samples_min_p10_p50_p90_max":
                            np.quantile(lags, [0, .1, .5, .9, 1]).tolist() if len(lags) else None})
    summary = {"source": str(source.resolve()), "sha256": digest, "bytes": source.stat().st_size,
               "riff_size_matches_file": riff == b"RIFF" and kind == b"WAVE" and riff_size + 8 == source.stat().st_size,
               "chunks": chunks, "sample_rate": fs, "channels": channels, "bits": 16,
               "frames": frames, "duration_seconds": frames / fs, "channel_stats": stats,
               "all_zero_frames": int(np.count_nonzero(np.all(data == 0, axis=1))),
               "analysis": {"one_second_spectral_windows": len(psds),
                            "spectral_unprocessed_tail_seconds": frames / fs - len(psds),
                            "lag_windows": len(rows), "lag_unprocessed_tail_seconds": (frames % 8192) / fs,
                            "welch_segment_samples": 8192, "welch_overlap_samples": 4096,
                            "lag_window_samples": 8192, "lag_band_hz": [500, 7000], "lag_search_ms": 10},
               "lag_summary": lag_summary, "global_median_magnitude_squared_coherence": band_coherence,
               "median_one_second_coherence_2000_7000_Hz": np.median(local_coherence, axis=0).tolist()}
    output.mkdir(parents=True, exist_ok=True)
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    with (output / "lags.csv").open("w") as file:
        writer = csv.writer(file)
        writer.writerow(["time_s", *[name for ch in range(2, channels + 1)
                                      for name in (f"ch{ch}_lag_samples", f"ch{ch}_signed_correlation")]])
        writer.writerows(rows)
    colors = ["#0072B2", "#D55E00", "#009E73", "#CC79A7"]
    fig, axes = plt.subplots(4, 1, figsize=(10, 12), layout="constrained")
    for ch in range(channels):
        axes[0].semilogx(frequency[1:], 10 * np.log10(np.maximum(psd[1:, ch], 1e-30)),
                        color=colors[ch % 4], label=f"ch{ch + 1}", linewidth=0.8)
    axes[0].set(xlim=(50, min(20000, fs / 2)), ylim=(-150, -80),
                ylabel="PSD (dBFS/Hz)", xlabel="Frequency (Hz)", title="Average spectrum (contiguous 1 s blocks)")
    for ch in range(1, channels):
        axes[1].semilogx(frequency[1:], coherence[1:, ch - 1], color=colors[ch % 4],
                        label=f"ch{ch + 1} / ch1", linewidth=0.8)
        valid = abs(rows[:, 2 * ch]) >= 0.5
        for ax in axes[2:]:
            ax.scatter(rows[valid, 0], rows[valid, 2 * ch - 1], s=7,
                       color=colors[ch % 4], label=f"ch{ch + 1} - ch1", alpha=0.7)
    axes[1].set(xlim=(50, min(20000, fs / 2)), ylim=(0, 1), ylabel="Magnitude-squared coherence",
                xlabel="Frequency (Hz)", title="Whole-record cross-channel coherence (motion can reduce this)")
    axes[2].set(xlim=(0, frames / fs), ylabel="Lag (samples; positive = later)", xlabel="Recording time (s)",
                title="500-7000 Hz correlation peaks, |r| >= 0.5; acoustic delay included")
    axes[3].set(xlim=(0, frames / fs), ylim=(-15, 15), ylabel="Lag (samples; positive = later)",
                xlabel="Recording time (s)", title="Same peaks, zoomed to +/-15 samples (outliers shown above)")
    for ax in axes:
        ax.grid(alpha=0.2)
        ax.legend(loc="best", ncol=channels)
    fig.suptitle(f"{source.name} | {fs / 1000:g} kHz, {channels} ch, PCM16 | {frames / fs:.3f} s", fontsize=14)
    fig.savefig(output / "diagnostics.png", dpi=170)
    fig.savefig(output / "diagnostics.svg")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", nargs="?", type=Path)
    parser.add_argument("output", nargs="?", type=Path)
    parser.add_argument("--self-check", action="store_true")
    args = parser.parse_args()
    if args.self_check:
        self_check()
    elif args.source and args.output:
        analyze(args.source, args.output)
    else:
        parser.error("Provide source WAV and output directory, or --self-check")
