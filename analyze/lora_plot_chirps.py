#!/usr/bin/env python3
"""
lora_plot_chirps.py  -  Visualize the individual LoRa chirps in a capture.

Unlike test_find_bursts.py (which spans the whole 5 MHz / whole capture, so a burst
is a thin line), this zooms into ONE 125 kHz channel and a short time window around
a single burst, so you can see the modulation itself: the 8 preamble upchirps, the
2 sync chirps, and the payload symbols (the wrapping sawtooth ramps).

It produces TWO separate figures:
  1) a high-resolution spectrogram (frequency vs time), like a classic LoRa frame view
  2) an instantaneous-frequency line plot (the chirp ramps drawn as a line)

Pipeline (pure numpy/scipy, no gr-lora_sdr needed):
  read sc16 -> complex -> frequency-shift the target channel to DC -> low-pass +
  decimate to OSR*bw -> auto-locate the loudest burst on that channel -> plot.

Usage
-----
  python3 lora_plot_chirps.py ~/captures/join_test.sc16 --sig-freq 904.3e6
  python3 lora_plot_chirps.py cap.sc16 --sig-freq 903.5e6 --sf 10 \
      --t-start 10.2 --duration 0.4      # manual window instead of auto

Defaults match the standard capture (903.8 MHz center, 5 MS/s). Frequency axis on
the spectrogram is kHz relative to the channel center.
"""

import argparse
import sys

import numpy as np
from scipy import signal
import matplotlib
matplotlib.use("Agg")            # headless; write PNGs
import matplotlib.pyplot as plt


def parse_args():
    p = argparse.ArgumentParser(description="Plot the LoRa chirps of one burst from an sc16 capture.")
    p.add_argument("path", help="sc16 capture file (interleaved int16 I/Q)")
    p.add_argument("--capture-freq", type=float, default=903.8e6, help="Capture center freq Hz (default 903.8e6)")
    p.add_argument("--sig-freq", type=float, required=True, help="Target channel center freq Hz (e.g. 904.3e6)")
    p.add_argument("--samp-rate", type=float, default=5e6, help="Capture sample rate S/s (default 5e6)")
    p.add_argument("--bw", type=float, default=125000, help="LoRa bandwidth Hz (default 125000)")
    p.add_argument("--osr", type=int, default=8, help="Oversampling into the channel (default 8 -> 1 MS/s for 125 kHz)")
    p.add_argument("--sf", type=int, default=10, help="Spreading factor (used only to size the window/FFT, default 10)")
    p.add_argument("--t-start", type=float, default=None, help="Manual window start (s). Omit to auto-locate loudest burst.")
    p.add_argument("--duration", type=float, default=None, help="Manual window length (s). Default auto ~1.3x one frame.")
    p.add_argument("--nfft", type=int, default=None, help="Spectrogram FFT size (default from SF/OSR)")
    p.add_argument("--dyn-range", type=float, default=60.0,
                   help="Spectrogram color span in dB below peak (default 60). "
                        "Lower it (e.g. 25-30) to brighten faint chirps against noise.")
    p.add_argument("--cmap", default="viridis", help="Matplotlib colormap (default viridis)")
    p.add_argument("--out-prefix", default=None, help="Output PNG prefix (default: capture path)")
    return p.parse_args()


def load_channel(path, samp_rate, f_offset, bw, osr, block_s=2.0):
    """Memory-efficient channelizer. Streams the sc16 file in blocks via memmap,
    shifting the target channel to DC, low-pass filtering, and decimating each block,
    so the full-rate capture is NEVER fully materialized. Returns the decimated
    complex channel (small) and its sample rate.

    A 90 s / 5 MS/s capture is ~450M samples; loading+filtering it whole needs ~18 GB.
    Block streaming keeps peak memory to a few hundred MB regardless of capture length.
    """
    chan_rate = bw * osr
    decim = max(1, int(round(samp_rate / chan_rate)))

    # memmap the interleaved int16 file without reading it into RAM
    mm = np.memmap(path, dtype=np.int16, mode="r")
    total_iq = mm.size // 2
    if total_iq < 4:
        sys.exit("capture too short / not readable")

    # FIR low-pass at ~0.6*bw; apply per-block with state carried across blocks
    numtaps = 129
    taps = signal.firwin(numtaps, cutoff=0.6 * bw, fs=samp_rate).astype(np.complex64)
    zi = np.zeros(numtaps - 1, dtype=np.complex64)

    block = int(block_s * samp_rate)
    block -= block % decim                      # keep decimation phase-aligned
    if block < decim:
        block = decim

    out_chunks = []
    n0 = 0
    phase = 0.0                                  # running phase for the freq shift
    w = -2 * np.pi * (f_offset / samp_rate)
    while n0 < total_iq:
        n1 = min(n0 + block, total_iq)
        seg = mm[2 * n0:2 * n1]                  # int16 view, no full-file copy
        x = (seg[0::2].astype(np.float32) + 1j * seg[1::2].astype(np.float32)) / 32768.0
        x = x.astype(np.complex64)

        # frequency shift with continuous phase across blocks
        m = np.arange(x.size)
        x *= np.exp(1j * (phase + w * m)).astype(np.complex64)
        phase = (phase + w * x.size) % (2 * np.pi)

        # filter (carry state) then decimate
        y, zi = signal.lfilter(taps, 1.0, x, zi=zi)
        out_chunks.append(y[::decim].astype(np.complex64))
        n0 = n1

    del mm
    iq = np.concatenate(out_chunks) if out_chunks else np.zeros(0, dtype=np.complex64)
    return iq, samp_rate / decim


def find_burst_matched(iq, fs, sf, bw, max_frame_s, pad_s=0.006):
    """Locate a LoRa burst by dechirping + FFT (the standard LoRa detection method),
    which works far below the noise floor where an energy detector fails (e.g. the
    weak target device). Multiplying by a base downchirp collapses the preamble up-chirps
    into a single tone; a sliding FFT then shows concentrated energy (one bin >> the
    rest) exactly during the burst. Returns (start_idx, win_len) or None."""
    osr = fs / bw
    n_sym = int(round((2 ** sf) * osr))
    if n_sym < 8 or iq.size < 4 * n_sym:
        return None

    # base up-chirp over one symbol; its conjugate is the dechirp (down-chirp)
    t = np.arange(n_sym) / fs
    k = bw / ((2 ** sf) / bw)                        # chirp rate (Hz/s)
    base = np.exp(1j * 2 * np.pi * (-bw / 2 * t + 0.5 * k * t ** 2)).astype(np.complex64)
    down = np.conj(base)

    # slide a one-symbol window (quarter-symbol hops), dechirp, FFT, score = peak/mean
    step = max(1, n_sym // 4)
    idxs = np.arange(0, iq.size - n_sym, step)
    if idxs.size == 0:
        return None
    scores = np.empty(idxs.size, dtype=np.float32)
    for j, i in enumerate(idxs):
        S = np.abs(np.fft.fft(iq[i:i + n_sym] * down))
        scores[j] = S.max() / (S.mean() + 1e-9)

    peak = int(np.argmax(scores))
    med = np.percentile(scores, 50)
    if scores[peak] < med * 4.0:                     # no clear preamble tone
        return None

    # The strong dechirp peak is the PREAMBLE (8 identical up-chirps dechirp to one
    # clean tone). The payload that follows dechirps to scattered bins and scores
    # lower, so we must NOT just walk while-above-threshold (that collapses to the
    # preamble). Instead: find the preamble's leading edge, then extend one full
    # frame forward so the whole burst (preamble + sync + payload) is captured.
    thr = med + 0.30 * (scores[peak] - med)

    # leading edge: walk left from the peak while still on the preamble ridge
    lead = peak
    while lead > 0 and scores[lead] > thr:
        lead -= 1

    # trailing edge: walk right, but tolerate gaps (payload dips below thr) up to
    # ~4 symbols before deciding the burst has really ended
    gap_syms = 4
    gap_hops = max(1, int(gap_syms * n_sym / step))
    trail = peak
    gap = 0
    while trail < scores.size - 1 and gap < gap_hops:
        trail += 1
        if scores[trail] > thr:
            gap = 0
        else:
            gap += 1
    trail -= gap                                      # back off the trailing gap

    # ensure at least one full frame span from the preamble's leading edge
    frame_hops = int(max_frame_s * fs / step)
    if trail - lead < frame_hops:
        trail = min(scores.size - 1, lead + frame_hops)

    pad = int(pad_s * fs)
    start = max(0, int(idxs[lead]) - pad)
    end = min(iq.size, int(idxs[trail]) + n_sym + pad)
    if (end - start) / fs > max_frame_s * 2.5:
        end = min(iq.size, start + int(max_frame_s * 2.5 * fs))
    if end - start < n_sym:
        return None
    return start, end - start


def find_loudest_burst(iq, fs, max_frame_s, pad_s=0.006):
    """Energy-detector burst finder (fallback for strong signals). Uses a smoothed
    power envelope, a threshold between noise and peak, and morphological closing so
    brief amplitude dips at symbol wraps don't split the burst."""
    from scipy import ndimage

    power = np.abs(iq) ** 2
    k = max(1, int(0.001 * fs))                      # ~1 ms smoothing
    env = np.convolve(power, np.ones(k, dtype=np.float32) / k, mode="same")

    peak = int(np.argmax(env))
    noise = np.percentile(env, 10)   # robust noise-floor estimate (works even if signal fills much of the window)
    thresh = max(noise * 4.0, env[peak] * 0.10)

    mask = env > thresh
    # bridge gaps up to ~5 ms (symbol-wrap dips) so one frame stays one region
    close_len = max(1, int(0.005 * fs))
    mask = ndimage.binary_closing(mask, structure=np.ones(close_len))

    lbl, num = ndimage.label(mask)
    if num == 0 or lbl[peak] == 0:
        # fallback: fixed window around the peak
        win = int(max_frame_s * fs)
        start = max(0, min(peak - win // 2, iq.size - win))
        return start, min(win, iq.size - start)

    idx = np.where(lbl == lbl[peak])[0]
    lo, hi = idx[0], idx[-1]
    pad = int(pad_s * fs)
    start = max(0, lo - pad)
    end = min(iq.size, hi + pad)
    # safety cap so a pathologically noisy channel can't grab the whole file
    if (end - start) / fs > max_frame_s * 2.0:
        end = min(iq.size, start + int(max_frame_s * 2.0 * fs))
    return start, end - start


def main():
    a = parse_args()
    f_offset = a.sig_freq - a.capture_freq

    # one SF10/BW125 symbol = 2^sf/bw seconds; a join frame ~ (8+2+~25) symbols
    sym_s = (2 ** a.sf) / a.bw
    frame_s = 40 * sym_s                      # generous single-frame span

    iq, fs = load_channel(a.path, a.samp_rate, f_offset, a.bw, a.osr)
    if iq.size == 0:
        sys.exit("no samples after channelization")

    # choose window
    if a.t_start is not None:
        start = int(a.t_start * fs)
        dur = a.duration if a.duration is not None else frame_s * 1.3
        win = int(dur * fs)
        start = max(0, min(start, iq.size - 1))
        win = max(1, min(win, iq.size - start))
        how = f"manual t={a.t_start:.3f}s"
    else:
        if a.duration is not None:
            # user gave a length; center it on the loudest point
            power = np.abs(iq) ** 2
            k = max(1, int(0.001 * fs))
            env = np.convolve(power, np.ones(k) / k, mode="same")
            center = int(np.argmax(env))
            win = int(a.duration * fs)
            start = max(0, min(center - win // 2, iq.size - win))
        else:
            # try matched-filter (chirp correlation) first -- works below the noise
            # floor where the energy detector fails (e.g. a weak, distant device)
            mf = find_burst_matched(iq, fs, a.sf, a.bw, frame_s)
            if mf is not None:
                start, win = mf
                how = "auto (matched filter)"
            else:
                start, win = find_loudest_burst(iq, fs, frame_s)
                how = "auto (energy detector)"

    seg = iq[start:start + win]
    t0 = start / fs
    print(f"Channel      : {a.sig_freq/1e6:.3f} MHz (offset {f_offset/1e3:+.0f} kHz)  chan rate {fs/1e3:.0f} kS/s")
    print(f"Window       : {how}  start={t0*1e3:.1f} ms  len={win/fs*1e3:.1f} ms  ({seg.size} samples)")

    prefix = a.out_prefix or a.path
    spec_png = f"{prefix}.chirps_spectrogram.png"
    ifreq_png = f"{prefix}.chirps_instfreq.png"

    # ---- Figure 1: high-resolution spectrogram ----
    nfft = a.nfft or int(2 ** np.ceil(np.log2((2 ** a.sf) * a.osr / 8)))
    nfft = max(128, min(nfft, 2048))
    noverlap = int(nfft * 0.9)
    f, t, Sxx = signal.spectrogram(seg, fs=fs, window="hann", nperseg=nfft,
                                   noverlap=noverlap, return_onesided=False,
                                   scaling="density", mode="magnitude")
    f = np.fft.fftshift(f)
    Sxx = np.fft.fftshift(Sxx, axes=0)
    Sxx_db = 20 * np.log10(Sxx + 1e-12)
    vmax = np.percentile(Sxx_db, 99.5)
    vmin = vmax - a.dyn_range

    fig1, ax1 = plt.subplots(figsize=(10, 5))
    im = ax1.pcolormesh((t + t0) * 1e3, f / 1e3, Sxx_db, cmap=a.cmap,
                        vmin=vmin, vmax=vmax, shading="auto")
    ax1.set_title(f"LoRa chirps  |  {a.sig_freq/1e6:.3f} MHz  SF{a.sf}  BW{int(a.bw/1e3)}k")
    ax1.set_xlabel("Time (ms)")
    ax1.set_ylabel("Frequency (kHz, rel. to channel center)")
    ax1.set_ylim(-a.bw / 2 / 1e3 * 1.1, a.bw / 2 / 1e3 * 1.1)
    cb = fig1.colorbar(im, ax=ax1)
    cb.set_label("Power (dB)")
    fig1.tight_layout()
    fig1.savefig(spec_png, dpi=130)
    print(f"spectrogram   -> {spec_png}")

    # ---- Figure 2: instantaneous frequency ----
    # IF = derivative of the unwrapped phase
    phase = np.unwrap(np.angle(seg))
    inst_f = np.diff(phase) / (2 * np.pi) * fs
    tt = (np.arange(inst_f.size) / fs + t0) * 1e3
    # light smoothing to tame noise
    ksm = max(1, int(fs * sym_s / 64))
    if ksm > 1:
        inst_f = np.convolve(inst_f, np.ones(ksm) / ksm, mode="same")

    fig2, ax2 = plt.subplots(figsize=(10, 5))
    ax2.plot(tt, inst_f / 1e3, lw=0.6)
    ax2.set_title(f"Instantaneous frequency  |  {a.sig_freq/1e6:.3f} MHz  SF{a.sf}")
    ax2.set_xlabel("Time (ms)")
    ax2.set_ylabel("Inst. frequency (kHz)")
    ax2.set_ylim(-a.bw / 2 / 1e3 * 1.3, a.bw / 2 / 1e3 * 1.3)
    ax2.grid(True, alpha=0.3)
    fig2.tight_layout()
    fig2.savefig(ifreq_png, dpi=130)
    print(f"inst-freq     -> {ifreq_png}")


if __name__ == "__main__":
    main()
