#!/usr/bin/env python3
"""
test_find_bursts.py  -  Locate LoRaWAN transmissions from the RN2903 test mote
in a B210 IQ capture.

RN2903-specific variant of find_bursts.py. The Microchip RN2903 mote is our
designated bench TEST DEVICE: a controllable, known transmitter used to prove
the SDR receive-and-decode pipeline before pointing it at the real target
sensor.

Purpose
-------
After capturing the mote's uplinks with the B210 (arm the SDR, then trigger a
few uplinks or an OTAA join from the mote via mote-control.py), this script
scans the recording, detects energy bursts against the noise floor, and reports
each burst's time, center frequency, occupied bandwidth, and SNR. It also writes
a spectrogram PNG with the detected bursts marked.

That output tells you exactly where to point gr-lora_sdr next: center frequency
and bandwidth per burst, plus a rough symbol-duration / spreading-factor hint.
Pair each burst with the matching network-server received-frame log line to get
its exact frequency and SF as ground truth.

Capture / defaults for this setup
---------------------------------
The RN2903 + a US915 gateway use sub-bands 1+2 (902.3-905.3 MHz). The standard
capture is centered at 903.8 MHz, 5 MS/s, which spans that whole block:

    uhd_rx_cfile -a "type=b200" -f 903.8e6 -r 5e6 -g 40 -A RX2 -s -N 300000000 \
        -v captures/rn2903_test.sc16

Because this tool is dedicated to that setup, --rate and --freq DEFAULT to
5e6 and 903.8e6. Override them if you analyze a capture taken at other settings.

Input
-----
Raw IQ from `uhd_rx_cfile -s` (interleaved int16 / sc16), default.
Also supports `--dtype fc32` for complex float32 (e.g. a GRC file sink).

Usage
-----
    python3 test_find_bursts.py ~/captures/rn2903_test.sc16
    python3 test_find_bursts.py capture.sc16 --freq 903.8e6 --rate 5e6
    python3 test_find_bursts.py capture.fc32 --dtype fc32 --threshold-db 8

Dependencies: numpy, scipy, matplotlib
"""

import argparse
import sys
import numpy as np

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAVE_MPL = True
except Exception:
    HAVE_MPL = False


def parse_args():
    p = argparse.ArgumentParser(description="Find RN2903 test-mote LoRaWAN bursts in a B210 IQ capture.")
    p.add_argument("path", help="IQ capture file")
    p.add_argument("--rate", type=float, default=5e6,
                   help="Sample rate in S/s (default 5e6, the RN2903 test-capture rate)")
    p.add_argument("--freq", type=float, default=903.8e6,
                   help="Capture center frequency in Hz (default 903.8e6, the RN2903 test center)")
    p.add_argument("--dtype", choices=["sc16", "fc32"], default="sc16",
                   help="File sample format: sc16 (uhd_rx_cfile -s) or fc32")
    p.add_argument("--block", type=int, default=1 << 20,
                   help="Samples per processing block (default 1048576)")
    p.add_argument("--threshold-db", type=float, default=8.0,
                   help="Detection threshold above the noise floor, in dB (default 8)")
    p.add_argument("--min-dur-ms", type=float, default=8.0,
                   help="Ignore bursts shorter than this many ms (default 8)")
    p.add_argument("--png", default=None, help="Output spectrogram PNG (default: <path>.png)")
    p.add_argument("--max-cols", type=int, default=2000,
                   help="Max spectrogram time columns to keep for plotting (default 2000)")
    return p.parse_args()


def iter_blocks(path, dtype, block):
    """Yield complex64 blocks from the capture file, memory-safe."""
    if dtype == "sc16":
        raw = np.memmap(path, dtype=np.int16, mode="r")
        n_iq = raw.shape[0] // 2
        raw = raw[: n_iq * 2].reshape(-1, 2)
        scale = 1.0 / 32768.0
        for start in range(0, n_iq, block):
            chunk = raw[start:start + block]
            iq = (chunk[:, 0].astype(np.float32) + 1j * chunk[:, 1].astype(np.float32)) * scale
            yield start, iq.astype(np.complex64)
    else:  # fc32
        raw = np.memmap(path, dtype=np.complex64, mode="r")
        n_iq = raw.shape[0]
        for start in range(0, n_iq, block):
            yield start, np.asarray(raw[start:start + block])


def main():
    a = parse_args()
    nfft = 1024

    # First pass: per-block mean power (envelope) and an averaged spectrum per block.
    starts = []
    powers = []
    spec_cols = []      # one averaged power spectrum per block (for spectrogram + freq id)
    total = 0

    for start, iq in iter_blocks(a.path, a.dtype, a.block):
        if iq.size == 0:
            continue
        total = start + iq.size
        starts.append(start)
        powers.append(float(np.mean(np.abs(iq) ** 2)) + 1e-20)

        # Averaged periodogram for this block (Welch-like, cheap).
        n = (iq.size // nfft) * nfft
        if n >= nfft:
            frames = iq[:n].reshape(-1, nfft)
            win = np.hanning(nfft).astype(np.float32)
            spec = np.mean(np.abs(np.fft.fftshift(np.fft.fft(frames * win, axis=1), axes=1)) ** 2, axis=0)
        else:
            spec = np.full(nfft, 1e-20, dtype=np.float32)
        spec_cols.append(spec.astype(np.float32))

    if not starts:
        print("No samples read. Check --dtype and the file path.", file=sys.stderr)
        sys.exit(1)

    starts = np.array(starts)
    powers = np.array(powers)
    block_dt = a.block / a.rate  # seconds per block

    # Noise floor from the median block power; threshold in dB above it.
    noise = np.median(powers)
    thr = noise * (10.0 ** (a.threshold_db / 10.0))
    active = powers > thr

    # Group consecutive active blocks into bursts.
    bursts = []
    i = 0
    while i < len(active):
        if active[i]:
            j = i
            while j < len(active) and active[j]:
                j += 1
            bursts.append((i, j))  # block index range [i, j)
            i = j
        else:
            i += 1

    freqs = (np.fft.fftshift(np.fft.fftfreq(nfft, d=1.0 / a.rate)) + a.freq)

    print(f"\nCapture      : {a.path}")
    print(f"Device       : RN2903 test mote (US915 sub-bands 1+2)")
    print(f"Center freq  : {a.freq/1e6:.3f} MHz   Rate: {a.rate/1e6:.3f} MS/s")
    print(f"Duration     : {total / a.rate:.2f} s   Blocks: {len(starts)}   Block: {block_dt*1e3:.1f} ms")
    print(f"Noise floor  : {10*np.log10(noise):.1f} dB (rel)   Threshold: +{a.threshold_db:.0f} dB\n")

    if not bursts:
        print("No bursts above threshold. Try lowering --threshold-db, or the mote "
              "may not have transmitted in the capture window.")
    else:
        print(f"{'#':>2}  {'t_start(s)':>10}  {'dur(ms)':>8}  {'f_center(MHz)':>13}  "
              f"{'offset(kHz)':>11}  {'occ_BW(kHz)':>11}  {'SNR(dB)':>7}")
        print("-" * 82)

    results = []
    for k, (bi, bj) in enumerate(bursts):
        dur_ms = (bj - bi) * block_dt * 1e3
        if dur_ms < a.min_dur_ms:
            continue
        t_start = starts[bi] / a.rate

        # Averaged spectrum across the burst blocks -> find center + occupied BW.
        seg = np.mean(np.stack(spec_cols[bi:bj], axis=0), axis=0)
        seg_db = 10 * np.log10(seg + 1e-20)
        floor_db = np.median(10 * np.log10(np.stack(spec_cols, axis=0).mean(axis=0) + 1e-20))
        peak_idx = int(np.argmax(seg_db))
        f_center = freqs[peak_idx]
        offset = f_center - a.freq
        snr = float(seg_db[peak_idx] - floor_db)

        # Occupied bandwidth: bins within 10 dB of the peak.
        mask = seg_db > (seg_db[peak_idx] - 10.0)
        occ_bins = np.where(mask)[0]
        occ_bw = (occ_bins.max() - occ_bins.min() + 1) * (a.rate / nfft) if occ_bins.size else 0.0

        results.append(dict(t=t_start, dur=dur_ms, fc=f_center, off=offset, bw=occ_bw, snr=snr))
        print(f"{k:>2}  {t_start:>10.3f}  {dur_ms:>8.1f}  {f_center/1e6:>13.4f}  "
              f"{offset/1e3:>+11.1f}  {occ_bw/1e3:>11.1f}  {snr:>7.1f}")

    # SF hint tailored to the RN2903 on US915.
    # LoRa symbol time = 2^SF / BW, so dwell time distinguishes the spreading factors.
    if results:
        print("\nHint (RN2903 @ US915):")
        print("  ~125 kHz occ BW + long dwell (hundreds of ms)  => high SF: SF10/BW125 JoinRequest")
        print("  ~125 kHz occ BW + short dwell (tens of ms)     => SF7/BW125: a DR3 data uplink")
        print("  ~500 kHz occ BW                                => SF8/BW500: the 500 kHz join channel")
        print("Confirm the exact SF from the matching network-server received-frame log line,")
        print("then feed f_center and bandwidth into gr-lora_sdr (LoRaWAN sync word 0x34).")

    # Spectrogram PNG.
    if HAVE_MPL and spec_cols:
        S = np.stack(spec_cols, axis=0)  # [time, freq]
        if S.shape[0] > a.max_cols:
            step = S.shape[0] // a.max_cols
            S = S[::step]
            t_axis = starts[::step] / a.rate
        else:
            t_axis = starts / a.rate
        S_db = 10 * np.log10(S.T + 1e-20)  # [freq, time]
        vmin = np.percentile(S_db, 5)
        vmax = np.percentile(S_db, 99.9)

        plt.figure(figsize=(12, 6))
        plt.imshow(S_db, aspect="auto", origin="lower",
                   extent=[t_axis[0], t_axis[-1], freqs[0] / 1e6, freqs[-1] / 1e6],
                   vmin=vmin, vmax=vmax, cmap="viridis")
        plt.colorbar(label="Power (dB, rel)")
        for r in results:
            plt.plot(r["t"], r["fc"] / 1e6, "r_", markersize=18, markeredgewidth=2)
        plt.xlabel("Time (s)")
        plt.ylabel("Frequency (MHz)")
        plt.title("RN2903 test-mote capture  |  red marks = detected bursts")
        out = a.png or (a.path + ".png")
        plt.tight_layout()
        plt.savefig(out, dpi=120)
        print(f"\nSpectrogram written to: {out}")
    elif not HAVE_MPL:
        print("\n(matplotlib not available; skipped the spectrogram PNG.)")


if __name__ == "__main__":
    main()
