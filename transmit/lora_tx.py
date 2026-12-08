#!/usr/bin/env python3
"""
lora_tx.py  -  Transmit a LoRaWAN frame from the USRP B210 via gr-lora_sdr.

PURPOSE
-------
Active transmit test against a LoRaWAN gateway you own and are authorized to test.
Two use modes:
  1) REPLAY (default): re-transmit an exact PHYPayload you already captured/decoded
     -- e.g. a JoinRequest -- to prove the B210 TX chain reaches your gateway (it
     shows up as a received-frame entry in your gateway/network-server log). A
     replayed JoinRequest will typically be rejected as a stale DevNonce (no
     join-accept), which itself confirms replay protection is working; the raw
     received-frame log entry still proves the RF path.
  2) CRAFTED frame: pass any PHYPayload hex via --payload (e.g. a fresh JoinRequest
     with a novel DevNonce and correct MIC) to attempt an accepted transaction.

The TX chain (from the installed lora_TX.py) is:
  message_strobe(payload) -> whitening(is_hex=True) -> header -> add_crc ->
  hamming_enc -> interleaver -> gray_demap -> modulate -> uhd.usrp_sink
(The example's payload_id_inc block is intentionally omitted so the payload is
sent byte-exact instead of having an incrementing counter appended.)

INPUT PAYLOAD
-------------
--payload is the PHYPayload WITHOUT the 2-byte LoRa PHY CRC (add_crc appends it).
Default = a PLACEHOLDER JoinRequest (dummy identifiers; replace with your own):
  00010203040506070811121314151617180102aabbccdd
  = MHDR(00) JoinEUI(0102..0708) DevEUI(1112..1718) DevNonce(0102) MIC(aabbccdd)

SAFETY / OPERATION / AUTHORIZATION
----------------------------------
Only transmit on hardware and spectrum you are authorized to use. Start at LOW
--gain and few --count; watch your network server for the resulting received-frame
log entry and its reported RSSI, then adjust. Keep transmissions brief and low
duty cycle.

Usage
-----
  python3 lora_tx.py                         # replay placeholder join, 903.9 MHz, SF10, gain 30, x3
  python3 lora_tx.py --freq 904.3e6 --gain 40 --count 5
  python3 lora_tx.py --payload <hex> --sf 10 # transmit a crafted frame

Sync word 0x34 (LoRaWAN public). Default TX rate 500 kS/s (OSR 4 for 125 kHz).
"""

import argparse
import sys
import time

from gnuradio import gr, blocks, uhd
import gnuradio.lora_sdr as lora_sdr
import pmt


MTYPE = {0:"JoinRequest",1:"JoinAccept",2:"UnconfDataUp",3:"UnconfDataDown",
         4:"ConfDataUp",5:"ConfDataDown",6:"RejoinRequest",7:"Proprietary"}


def parse_args():
    p = argparse.ArgumentParser(description="Transmit a LoRaWAN frame from the B210 (gr-lora_sdr).")
    p.add_argument("--payload", default="00010203040506070811121314151617180102aabbccdd",
                   help="PHYPayload hex WITHOUT the LoRa CRC (add_crc appends it). "
                        "Default = PLACEHOLDER JoinRequest with dummy identifiers; "
                        "replace with your own captured/crafted payload.")
    p.add_argument("--freq", type=float, default=903.9e6, help="Center freq Hz (a gateway uplink channel). Default 903.9e6")
    p.add_argument("--sf", type=int, default=10, help="Spreading factor (default 10)")
    p.add_argument("--bw", type=int, default=125000, help="Bandwidth Hz (default 125000)")
    p.add_argument("--samp-rate", type=float, default=500000, help="TX sample rate S/s (default 500000 = OSR4)")
    p.add_argument("--sync", type=lambda x: int(x, 0), default=0x34, help="Sync word (default 0x34 LoRaWAN public)")
    p.add_argument("--cr", type=int, default=1, help="Coding rate index (1 = 4/5)")
    p.add_argument("--gain", type=float, default=30.0, help="TX gain dB (B210 0..89.8). START LOW.")
    p.add_argument("--count", type=int, default=3, help="Approx number of transmissions")
    p.add_argument("--period", type=float, default=3.0, help="Seconds between transmissions")
    p.add_argument("--impl-head", action="store_true", help="Implicit header (default explicit)")
    p.add_argument("--no-crc", action="store_true", help="No CRC (default: has CRC)")
    p.add_argument("--args", default="type=b200", help="UHD device args (default type=b200)")
    return p.parse_args()


def describe_payload(hexstr):
    try:
        b = bytes.fromhex(hexstr)
    except ValueError:
        return "(payload is not valid hex)"
    if not b:
        return "(empty)"
    mhdr = b[0]; mtype = (mhdr >> 5) & 0x7
    s = f"MHDR 0x{mhdr:02x} -> {MTYPE.get(mtype,'?')}, {len(b)} bytes"
    if mtype == 0 and len(b) >= 23:               # JoinRequest
        s += f"; JoinEUI {b[1:9][::-1].hex()}, DevEUI {b[9:17][::-1].hex()}, " \
             f"DevNonce {b[17:19][::-1].hex()}, MIC {b[19:23].hex()}"
    elif mtype in (2,4) and len(b) >= 12:          # data up
        s += f"; DevAddr {b[1:5][::-1].hex()}, FCnt {int.from_bytes(b[6:8],'little')}, MIC {b[-4:].hex()}"
    return s


class LoRaTx(gr.top_block):
    def __init__(self, a):
        gr.top_block.__init__(self, "lora_tx")
        has_crc = not a.no_crc
        frame_zpad = int(20 * 2 ** a.sf * a.samp_rate / a.bw)

        # payload strobe -> TX chain
        self.strobe = blocks.message_strobe(pmt.intern(a.payload), int(a.period * 1000))  # period in ms (int required)
        self.whitening = lora_sdr.whitening(True, False, ',', 'packet_len')             # is_hex=True
        self.header = lora_sdr.header(a.impl_head, has_crc, a.cr)
        self.add_crc = lora_sdr.add_crc(has_crc)
        self.hamming = lora_sdr.hamming_enc(a.cr, a.sf)
        self.interleaver = lora_sdr.interleaver(a.cr, a.sf, 0, 125000)
        self.gray = lora_sdr.gray_demap(a.sf)
        self.modulate = lora_sdr.modulate(a.sf, int(a.samp_rate), a.bw, [a.sync], frame_zpad, 8)
        self.modulate.set_min_output_buffer(10000000)

        self.sink = uhd.usrp_sink(
            ",".join(('', a.args)),
            uhd.stream_args(cpu_format="fc32", args='', channels=list(range(0, 1))),
            'frame_len',
        )
        self.sink.set_samp_rate(int(a.samp_rate))
        self.sink.set_center_freq(a.freq, 0)
        self.sink.set_antenna('TX/RX', 0)
        self.sink.set_bandwidth(max(a.bw, 200000), 0)  # B210 min analog BW is 200 kHz
        self.sink.set_gain(a.gain, 0)

        self.msg_connect((self.strobe, 'strobe'), (self.whitening, 'msg'))
        self.connect(self.whitening, self.header, self.add_crc, self.hamming,
                     self.interleaver, self.gray, self.modulate, self.sink)


def main():
    a = parse_args()
    try:
        bytes.fromhex(a.payload)
    except ValueError:
        sys.exit("--payload must be valid hex (PHYPayload without the LoRa CRC)")

    print("=== lora_tx (B210 -> gateway) ===")
    print(f"Payload   : {a.payload}")
    print(f"            {describe_payload(a.payload)}")
    print(f"Channel   : {a.freq/1e6:.3f} MHz   SF{a.sf}  BW{a.bw//1000}k  sync=0x{a.sync:02x}")
    print(f"TX rate   : {a.samp_rate/1e3:.0f} kS/s   gain {a.gain} dB   antenna TX/RX")
    print(f"Bursts    : ~{a.count} (every {a.period}s)\n")
    print("Watch your network server for a received-frame entry with this DevEUI/DevNonce.")
    print("A replayed join will likely NOT be accepted (stale DevNonce) -- that is expected.\n")

    tb = LoRaTx(a)
    tb.start()
    try:
        time.sleep(a.count * a.period + 1.5)
    except KeyboardInterrupt:
        pass
    tb.stop()
    tb.wait()
    print("done (radio stopped).")


if __name__ == "__main__":
    main()
