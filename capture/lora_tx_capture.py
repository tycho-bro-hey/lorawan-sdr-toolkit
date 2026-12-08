#!/usr/bin/env python3
"""
lora_tx_capture.py - Full-duplex on the B210: TRANSMIT on the attacker chain while
                     CAPTURING on the measurement chain, simultaneously.

  Channel 1 (attacker)    -> TX  a LoRa frame (like lora_tx.py), port TX/RX
  Channel 0 (measurement) -> RX  the whole sub-band to an sc16 file, port RX2

Both chains run in one process off the shared B210 clock, so the measurement capture
is time-aligned with the injected transmission. The measurement file is standard sc16,
so lora_decode*.py / lora_plot_chirps.py work on it directly.

The TX chain matches the installed gr-lora_sdr build (same as lora_tx.py):
  message_strobe(payload) -> whitening(is_hex=True) -> header -> add_crc ->
  hamming_enc -> interleaver -> gray_demap -> modulate -> usrp_sink(ch1)

CAVEATS
  * Self-interference: during each TX burst the measurement capture is dominated by
    your own (adjacent-antenna) signal -- you WILL see your injection clearly; weak
    external signals are only clean between bursts.
  * USB load: full-duplex is the heaviest load on the B210. This unit has browned out
    under TX before -- if it drops off the bus, use a short/quality USB3 cable or a
    powered hub, or run TX and capture as separate sequential steps.
  * TX must use the TX/RX port (not RX2). Attacker antenna must be on TX/RX-B (ch1).

Usage
-----
  python3 lora_tx_capture.py --payload <PHYPayload-hex> --tx-freq 903.9e6 --sf 10 \
      --tx-gain 60 --count 5 --meas-file captures/measurement.sc16
"""

import argparse
import sys
import time

from gnuradio import gr, blocks, uhd
import gnuradio.lora_sdr as lora_sdr
import pmt


def parse_args():
    p = argparse.ArgumentParser(description="B210 full-duplex: attacker TX (ch1) + measurement RX (ch0).")
    # --- attacker TX (channel 1) ---
    p.add_argument("--payload", required=True,
                   help="REQUIRED PHYPayload hex to transmit (WITHOUT the LoRa CRC; add_crc appends it).")
    p.add_argument("--tx-freq", type=float, default=903.9e6, help="Attacker TX center freq Hz (default 903.9e6)")
    p.add_argument("--sf", type=int, default=10, help="Spreading factor (default 10)")
    p.add_argument("--bw", type=int, default=125000, help="Bandwidth Hz (default 125000)")
    p.add_argument("--tx-rate", type=float, default=500000, help="TX sample rate S/s (default 500000)")
    p.add_argument("--sync", type=lambda x: int(x, 0), default=0x34, help="Sync word (default 0x34)")
    p.add_argument("--cr", type=int, default=1, help="Coding rate index (1 = 4/5)")
    p.add_argument("--tx-gain", type=float, default=60.0, help="Attacker TX gain dB (default 60)")
    p.add_argument("--tx-ant", default="TX/RX", help="Attacker TX antenna port on ch1 (default TX/RX)")
    p.add_argument("--count", type=int, default=3, help="Approx number of TX bursts (default 3)")
    p.add_argument("--period", type=float, default=3.0, help="Seconds between TX bursts (default 3.0)")
    p.add_argument("--impl-head", action="store_true", help="Implicit header (default explicit)")
    p.add_argument("--no-crc", action="store_true", help="No CRC (default has CRC)")
    # --- measurement RX (channel 0) ---
    p.add_argument("--meas-freq", type=float, default=903.8e6, help="Measurement RX center freq Hz (default 903.8e6)")
    p.add_argument("--meas-rate", type=float, default=5e6, help="Measurement RX rate S/s (default 5e6)")
    p.add_argument("--meas-gain", type=float, default=40.0, help="Measurement RX gain dB (default 40)")
    p.add_argument("--meas-ant", default="RX2", help="Measurement RX antenna port on ch0 (default RX2)")
    p.add_argument("--meas-file", default="captures/measurement.sc16", help="Measurement output sc16 file")
    p.add_argument("--args", default="type=b200", help="UHD device args (default type=b200)")
    return p.parse_args()


def describe_payload(hexstr):
    MT = {0:"JoinRequest",2:"UnconfDataUp",4:"ConfDataUp"}
    try:
        b = bytes.fromhex(hexstr)
    except ValueError:
        return "(payload not valid hex)"
    if not b:
        return "(empty)"
    mt = (b[0] >> 5) & 0x7
    s = f"MHDR 0x{b[0]:02x} -> {MT.get(mt,'?')}, {len(b)} bytes"
    if mt == 0 and len(b) >= 23:
        s += f"; DevEUI {b[9:17][::-1].hex()}, DevNonce {b[17:19][::-1].hex()}"
    return s


class TxCapture(gr.top_block):
    def __init__(self, a):
        gr.top_block.__init__(self, "lora_tx_capture")
        has_crc = not a.no_crc

        # ---- Shared 2-channel USRP: ch0 = RX (source), ch1 = TX (sink) ----
        # NOTE: the B210 uses one chain for TX and one for RX here (full-duplex).
        self.usrp_rx = uhd.usrp_source(
            ",".join((a.args, "")),
            uhd.stream_args(cpu_format="sc16", args="", channels=[0]),
        )
        self.usrp_rx.set_samp_rate(a.meas_rate)
        self.usrp_rx.set_center_freq(a.meas_freq, 0)
        self.usrp_rx.set_gain(a.meas_gain, 0)
        self.usrp_rx.set_antenna(a.meas_ant, 0)

        self.usrp_tx = uhd.usrp_sink(
            ",".join((a.args, "")),
            uhd.stream_args(cpu_format="fc32", args="", channels=[1]),
            "frame_len",
        )
        self.usrp_tx.set_samp_rate(int(a.tx_rate))
        self.usrp_tx.set_center_freq(a.tx_freq, 0)
        self.usrp_tx.set_gain(a.tx_gain, 0)
        self.usrp_tx.set_antenna(a.tx_ant, 0)
        self.usrp_tx.set_bandwidth(max(a.bw, 200000), 0)

        # ---- Measurement RX -> sc16 file ----
        self.meas_sink = blocks.file_sink(gr.sizeof_short * 2, a.meas_file, False)
        self.connect((self.usrp_rx, 0), self.meas_sink)

        # ---- Attacker TX chain (gr-lora_sdr) ----
        frame_zpad = int(20 * 2 ** a.sf * a.tx_rate / a.bw)
        self.strobe = blocks.message_strobe(pmt.intern(a.payload), int(a.period * 1000))
        self.whitening = lora_sdr.whitening(True, False, ',', 'packet_len')
        self.header = lora_sdr.header(a.impl_head, has_crc, a.cr)
        self.add_crc = lora_sdr.add_crc(has_crc)
        self.hamming = lora_sdr.hamming_enc(a.cr, a.sf)
        self.interleaver = lora_sdr.interleaver(a.cr, a.sf, 0, 125000)
        self.gray = lora_sdr.gray_demap(a.sf)
        self.modulate = lora_sdr.modulate(a.sf, int(a.tx_rate), a.bw, [a.sync], frame_zpad, 8)
        self.modulate.set_min_output_buffer(10000000)

        self.msg_connect((self.strobe, 'strobe'), (self.whitening, 'msg'))
        self.connect(self.whitening, self.header, self.add_crc, self.hamming,
                     self.interleaver, self.gray, self.modulate, self.usrp_tx)


def main():
    a = parse_args()
    try:
        bytes.fromhex(a.payload)
    except ValueError:
        sys.exit("--payload must be valid hex")

    print("=== lora_tx_capture (B210 full-duplex) ===")
    print(f"Attacker TX  : ch1 ant {a.tx_ant}  {a.tx_freq/1e6:.3f} MHz  SF{a.sf} BW{a.bw//1000}k "
          f"gain {a.tx_gain}  ~{a.count} bursts @ {a.period}s")
    print(f"   payload   : {a.payload}")
    print(f"             : {describe_payload(a.payload)}")
    print(f"Measurement  : ch0 ant {a.meas_ant}  {a.meas_freq/1e6:.3f} MHz  {a.meas_rate/1e6:.1f} MS/s "
          f"gain {a.meas_gain} -> {a.meas_file}")
    print("\nFULL-DUPLEX: measurement will be saturated by your own TX during each burst.")
    print("Watch for B210 USB brown-out under TX load.\n")

    tb = TxCapture(a)
    tb.start()
    try:
        time.sleep(a.count * a.period + 1.5)
    except KeyboardInterrupt:
        pass
    tb.stop()
    tb.wait()
    print("done. Measurement capture written to:")
    print(f"  {a.meas_file}")
    print(f"Decode your injection from it: lora_decode_join.py {a.meas_file} --sig-freq {a.tx_freq:.0f} --sf {a.sf}")


if __name__ == "__main__":
    main()
