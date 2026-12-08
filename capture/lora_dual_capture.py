#!/usr/bin/env python3
"""
lora_dual_capture.py - Simultaneous two-channel capture on the USRP B210.

Captures the SAME over-the-air signal on both RF channels at once, into two
separate sc16 files. Channel 0 = "measurement" (RX2-A), channel 1 = "attacker"
(RX2-B by default). Both channels share the B210 LO + clock, so the two files are
sample-synchronized.

Output files are standard sc16 (interleaved int16 I/Q), identical in format to
uhd_rx_cfile output, so lora_decode*.py / lora_plot_chirps.py work on either file.

Ports:
  measurement -> channel 0, RX2   (your usual capture port)
  attacker    -> channel 1, RX2   (default; use --attacker-ant "TX/RX" to try that)

Usage:
  python3 lora_dual_capture.py                       # 90 s, 903.8 MHz, 5 MS/s, gain 40/40
  python3 lora_dual_capture.py --duration 120 --attacker-ant "TX/RX"
  python3 lora_dual_capture.py --meas-gain 40 --atk-gain 55

Notes:
  * Two channels at 5 MS/s = ~10 MS/s total over USB (~40 MB/s to disk). USB3 handles
    it; scattered 'O' overflows are OK, a continuous wall means lower --rate.
  * Receive-only, so no TX current load (avoids the brown-out risk of transmitting).
"""

import argparse
import sys
import time

from gnuradio import gr, uhd, blocks


def parse_args():
    p = argparse.ArgumentParser(description="Simultaneous 2-channel B210 capture to separate files.")
    p.add_argument("--freq", type=float, default=903.8e6, help="Center freq Hz (default 903.8e6)")
    p.add_argument("--rate", type=float, default=5e6, help="Sample rate S/s per channel (default 5e6)")
    p.add_argument("--meas-gain", type=float, default=40.0, help="Measurement (ch0) gain dB (default 40)")
    p.add_argument("--atk-gain", type=float, default=40.0, help="Attacker (ch1) gain dB (default 40)")
    p.add_argument("--meas-ant", default="RX2", help="Measurement antenna port (default RX2)")
    p.add_argument("--attacker-ant", default="RX2", help="Attacker antenna port: RX2 or TX/RX (default RX2)")
    p.add_argument("--duration", type=float, default=90.0, help="Capture seconds (default 90)")
    p.add_argument("--meas-file", default="captures/join_measurement.sc16")
    p.add_argument("--atk-file", default="captures/join_attacker.sc16")
    p.add_argument("--args", default="type=b200", help="UHD device args (default type=b200)")
    return p.parse_args()


class DualCapture(gr.top_block):
    def __init__(self, a):
        gr.top_block.__init__(self, "lora_dual_capture")

        # 2-channel USRP source
        self.src = uhd.usrp_source(
            ",".join((a.args, "")),
            uhd.stream_args(cpu_format="sc16", args="", channels=[0, 1]),
        )
        self.src.set_samp_rate(a.rate)

        # channel 0 = measurement
        self.src.set_center_freq(a.freq, 0)
        self.src.set_gain(a.meas_gain, 0)
        self.src.set_antenna(a.meas_ant, 0)

        # channel 1 = attacker
        self.src.set_center_freq(a.freq, 1)
        self.src.set_gain(a.atk_gain, 1)
        self.src.set_antenna(a.attacker_ant, 1)

        # sc16 file sinks (one per channel); item size = 2x int16 = 4 bytes
        self.meas_sink = blocks.file_sink(gr.sizeof_short * 2, a.meas_file, False)
        self.atk_sink = blocks.file_sink(gr.sizeof_short * 2, a.atk_file, False)
        self.meas_sink.set_unbuffered(False)
        self.atk_sink.set_unbuffered(False)

        self.connect((self.src, 0), self.meas_sink)
        self.connect((self.src, 1), self.atk_sink)


def main():
    a = parse_args()
    print("=== lora_dual_capture (B210 2-channel) ===")
    print(f"Center      : {a.freq/1e6:.3f} MHz   rate {a.rate/1e6:.1f} MS/s   duration {a.duration:.0f} s")
    print(f"Measurement : ch0  ant {a.meas_ant}  gain {a.meas_gain} dB -> {a.meas_file}")
    print(f"Attacker    : ch1  ant {a.attacker_ant}  gain {a.atk_gain} dB -> {a.atk_file}")
    print("Streaming... (scattered 'O' overflows are OK)\n")

    tb = DualCapture(a)
    tb.start()
    try:
        time.sleep(a.duration)
    except KeyboardInterrupt:
        pass
    tb.stop()
    tb.wait()
    print("\ndone. Two files written:")
    print(f"  measurement: {a.meas_file}")
    print(f"  attacker   : {a.atk_file}")
    print("Decode each with lora_decode_join.py --sig-freq <f> --sf 10 and compare.")


if __name__ == "__main__":
    main()
