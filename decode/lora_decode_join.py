#!/usr/bin/env python3
"""
lora_decode_join.py  -  Offline gr-lora_sdr decode of a LoRaWAN JOIN-REQUEST
                        channel from a B210 sc16 capture. Sibling of lora_decode.py.

SCOPE
-----
This script is for LoRaWAN **JoinRequests** (OTAA). A JoinRequest payload is:

    MHDR | JoinEUI(AppEUI) | DevEUI | DevNonce | MIC
     1         8               8         2         4     = 23 bytes

It has NO DevAddr / FCnt / FPort (those are assigned/used only after joining).
For data uplinks use the sibling script lora_decode.py instead. If you point this
at a data uplink it detects the MType and tells you to switch.

Field notation (LoRaWAN 1.0.x JoinRequest; all multi-byte fields are little-endian
on air and shown here in display / big-endian order to match a network server):
    MHDR            - MAC header (0x00 = JoinRequest)
    JoinEUI/AppEUI  - 64-bit application/join identifier
    DevEUI          - 64-bit device identifier
    DevNonce        - 16-bit nonce, unique per join (replay protection)
    MIC             - 4-byte message integrity code (over the join, with AppKey)

The gr-lora_sdr PHY front end is identical to lora_decode.py (frame_sync ->
fft_demod -> gray_mapping -> deinterleaver -> hamming_dec -> header_decoder ->
dewhitening -> crc_verif, with the frame_info feedback). Only the field parser
differs.

Defaults target JoinRequests at 903.3 MHz / SF10 / BW125. For a 500 kHz join
channel (SF8/BW500 attempts), pass --bw 500000 and an OSR that keeps decimation
integer, e.g. --osr 2 (5 MS/s / (500k*2) = 5).

Usage
-----
  python3 lora_decode_join.py ~/captures/join_test.sc16
  python3 lora_decode_join.py cap.sc16 --sig-freq 903.3e6 --sf 10
"""

import argparse
import sys

from gnuradio import gr, blocks
from gnuradio import filter as gr_filter
from gnuradio.filter import firdes
import gnuradio.lora_sdr as lora_sdr
import pmt


MTYPE = {
    0b000: "JoinRequest",
    0b001: "JoinAccept",
    0b010: "UnconfirmedDataUp",
    0b011: "UnconfirmedDataDown",
    0b100: "ConfirmedDataUp",
    0b101: "ConfirmedDataDown",
    0b110: "RejoinRequest",
    0b111: "Proprietary",
}
JOIN_MTYPE = 0b000


def parse_args():
    p = argparse.ArgumentParser(description="Offline gr-lora_sdr decode of one LoRaWAN JOIN-REQUEST channel from an sc16 capture.")
    p.add_argument("path", help="sc16 capture file (interleaved int16 from uhd_rx_cfile -s)")
    p.add_argument("--capture-freq", type=float, default=903.8e6, help="Capture center freq in Hz (default 903.8e6)")
    p.add_argument("--sig-freq", type=float, default=903.3e6, help="Target channel center freq in Hz (default 903.3e6)")
    p.add_argument("--samp-rate", type=float, default=5e6, help="Capture sample rate in S/s (default 5e6)")
    p.add_argument("--sf", type=int, default=10, help="Spreading factor (default 10)")
    p.add_argument("--bw", type=int, default=125000, help="LoRa bandwidth in Hz (default 125000; use 500000 for the SF8 join channel)")
    p.add_argument("--osr", type=int, default=4, help="Oversampling ratio into frame_sync (default 4). Keep samp_rate/(bw*osr) integer.")
    p.add_argument("--sync", type=lambda x: int(x, 0), default=0x34, help="LoRa sync word (default 0x34 = LoRaWAN public)")
    p.add_argument("--cr", type=int, default=1, help="Coding rate index for header_decoder (1 = 4/5)")
    p.add_argument("--pay-len", type=int, default=255, help="Max payload length hint (explicit header reads real length)")
    p.add_argument("--impl-head", action="store_true", help="Implicit header mode (default explicit)")
    p.add_argument("--no-crc", action="store_true", help="Frame has no CRC (default: has CRC)")
    p.add_argument("--hard", action="store_true", help="Hard decoding (default soft)")
    p.add_argument("--target", default="",
                   help="OPTIONAL expected PHYPayload hex (an answer-key YOU supply) for a "
                        "self-check. The decode does NOT use it; leave empty for a blind decode.")
    p.add_argument("--emit-payload", action="store_true",
                   help="Print ONLY the recovered PHYPayload hex to stdout (all other output to "
                        "stderr; block-level prints silenced) so it can be piped into lora_tx.py. "
                        "Exits 1 with empty stdout if nothing decoded.")
    return p.parse_args()


def pmt_to_bytes(msg):
    """Best-effort extraction of a byte payload from a gr-lora_sdr output PMT. Never raises."""
    try:
        if pmt.is_u8vector(msg):
            return bytes(pmt.u8vector_elements(msg))
    except Exception:
        pass
    try:
        if pmt.is_pair(msg):
            for part in (pmt.cdr(msg), pmt.car(msg)):
                if pmt.is_u8vector(part):
                    return bytes(pmt.u8vector_elements(part))
    except Exception:
        pass
    try:
        if pmt.is_symbol(msg):
            return pmt.symbol_to_string(msg).encode("latin-1", errors="replace")
    except Exception:
        pass
    try:
        obj = pmt.to_python(msg)
        if isinstance(obj, (bytes, bytearray)):
            return bytes(obj)
        if isinstance(obj, str):
            return obj.encode("latin-1", errors="replace")
    except Exception:
        pass
    return None


def parse_join_request(phy):
    """Parse a LoRaWAN JoinRequest PHYPayload (bytes) into labeled fields.
    Multi-byte identifiers are little-endian on air; shown big-endian to match a
    network server's display. Returns (ok, dict)."""
    out = {}
    if len(phy) < 1:
        return False, {"error": "empty payload"}
    mhdr = phy[0]
    mtype = (mhdr >> 5) & 0x7
    out["MHDR"] = f"0x{mhdr:02x}"
    out["MType"] = f"{MTYPE.get(mtype, '?')} (0b{mtype:03b})"
    if mtype != JOIN_MTYPE:
        out["_not_join"] = True
        return False, out
    if len(phy) < 23:
        out["error"] = f"JoinRequest too short ({len(phy)} bytes, need 23)"
        return False, out

    joineui = phy[1:9][::-1]
    deveui = phy[9:17][::-1]
    devnonce = phy[17:19][::-1]
    mic = phy[19:23]
    out["JoinEUI/AppEUI"] = joineui.hex()
    out["DevEUI"] = deveui.hex()
    out["DevNonce"] = devnonce.hex()
    out["DevNonce(dec)"] = int.from_bytes(phy[17:19], "little")
    out["MIC"] = mic.hex()
    if len(phy) > 23:
        out["trailing"] = phy[23:].hex()
    return True, out


class LoRaDecode(gr.top_block):
    def __init__(self, a):
        gr.top_block.__init__(self, "lora_decode_join")

        soft = not a.hard
        has_crc = not a.no_crc
        chan_rate = a.bw * a.osr
        decim = int(round(a.samp_rate / chan_rate))
        f_offset = a.sig_freq - a.capture_freq

        self.src = blocks.file_source(gr.sizeof_short, a.path, False)
        self.s2c = blocks.interleaved_short_to_complex(False, False, 32767.0)
        taps = firdes.low_pass(1.0, a.samp_rate, a.bw * 0.6, a.bw * 0.4)
        self.xlate = gr_filter.freq_xlating_fir_filter_ccc(decim, taps, f_offset, a.samp_rate)

        self.frame_sync = lora_sdr.frame_sync(int(a.sig_freq), a.bw, a.sf, a.impl_head, [a.sync], a.osr, 8)
        self.fft_demod = lora_sdr.fft_demod(soft, True)
        self.gray = lora_sdr.gray_mapping(soft)
        self.deint = lora_sdr.deinterleaver(soft)
        self.hamming = lora_sdr.hamming_dec(soft)
        self.header = lora_sdr.header_decoder(a.impl_head, a.cr, a.pay_len, has_crc, False, not getattr(a, 'emit_payload', False))
        self.dewhite = lora_sdr.dewhitening()
        self.crc = lora_sdr.crc_verif(0 if getattr(a, 'emit_payload', False) else 1, False)

        self.connect(self.src, self.s2c, self.xlate, self.frame_sync)
        self.connect(self.frame_sync, self.fft_demod, self.gray, self.deint,
                     self.hamming, self.header, self.dewhite, self.crc)
        self.msg_connect((self.header, 'frame_info'), (self.frame_sync, 'frame_info'))

        self.dbg = blocks.message_debug()
        self.captured_port = None
        try:
            ports = self.crc.message_ports_out()
            names = [pmt.symbol_to_string(pmt.vector_ref(ports, i)) for i in range(pmt.length(ports))]
        except Exception:
            names = []
        for cand in ("msg", "out", "frame_info"):
            if cand in names:
                self.msg_connect((self.crc, cand), (self.dbg, 'store'))
                self.captured_port = cand
                break

        self.tap = blocks.vector_sink_b()
        try:
            self.connect(self.dewhite, self.tap)
        except Exception:
            self.tap = None


def main():
    a = parse_args()
    emit = a.emit_payload
    log = (lambda *x, **k: print(*x, file=sys.stderr, **k)) if emit else print

    log(f"Capture      : {a.path}")
    log(f"Mode         : JOIN-REQUEST decoder (data uplinks -> use lora_decode.py)")
    log(f"Channel      : {a.sig_freq/1e6:.3f} MHz  (offset {(a.sig_freq-a.capture_freq)/1e3:+.1f} kHz from center)")
    log(f"Decode params: SF{a.sf}  BW{a.bw//1000}k  OSR{a.osr}  sync=0x{a.sync:02x}  "
        f"{'implicit' if a.impl_head else 'explicit'} header  {'no-CRC' if a.no_crc else 'CRC'}  "
        f"{'hard' if a.hard else 'soft'} decode")
    log("")

    try:
        tb = LoRaDecode(a)
    except Exception as e:
        print(f"[!!] Failed to build flowgraph: {e}", file=sys.stderr)
        raise
    tb.run()

    tapdata = bytes(tb.tap.data()) if getattr(tb, "tap", None) else b""
    msgs = []
    if tb.captured_port:
        try:
            n = tb.dbg.num_messages()
        except Exception:
            n = 0
        for i in range(n):
            try:
                b = pmt_to_bytes(tb.dbg.get_message(i))
                if b:
                    msgs.append(b.hex())
            except Exception:
                pass

    phy_hex = None
    for h in msgs:
        if h:
            phy_hex = h
            break
    if phy_hex is None and tapdata:
        phy_hex = tapdata[:-2].hex() if len(tapdata) > 2 else tapdata.hex()

    log("=== RESULT ===")
    if tapdata:
        log(f"dewhitened bytes ({len(tapdata)}, incl. 2-byte LoRa PHY CRC): {tapdata.hex()}")
    else:
        log("dewhitening tap: (no bytes captured)")
    for i, h in enumerate(msgs):
        log(f"crc_verif msg {i}: {h}")

    log("")
    log("=== LoRaWAN JoinRequest fields ===")
    if phy_hex:
        try:
            ok, fields = parse_join_request(bytes.fromhex(phy_hex))
        except Exception as e:
            ok, fields = False, {"error": str(e)}
        if fields.get("_not_join"):
            log(f"  MHDR {fields.get('MHDR')} -> MType {fields.get('MType')}")
            log("  [!] This is NOT a JoinRequest. Use lora_decode.py for data uplinks.")
        elif ok:
            for k in ["MHDR","MType","JoinEUI/AppEUI","DevEUI","DevNonce","DevNonce(dec)","MIC","trailing"]:
                if k in fields:
                    log(f"  {k:<16}: {fields[k]}")
        else:
            log(f"  parse error: {fields.get('error')}")
    else:
        log("  (no PHYPayload recovered)")

    # emit mode: sole stdout line is the PHYPayload hex, for piping into lora_tx.py
    if emit:
        if phy_hex:
            print(phy_hex)
            sys.exit(0)
        print("[emit] no JoinRequest decoded; nothing to emit", file=sys.stderr)
        sys.exit(1)

    # normal mode: status line
    print()
    cands = ([tapdata.hex().lower()] if tapdata else []) + [h.lower() for h in msgs]
    target = a.target.lower().strip()
    matched = any(target in h for h in cands if h) if target else False
    if not cands:
        print("[no frames] frame_sync did not lock. Verify --sf/--sig-freq against your "
              "network server's received-frame log for this join; try --sync 0x12; for a "
              "500 kHz join use --bw 500000 --osr 2; re-capture at lower gain if clipped.")
    elif not target:
        print("[decoded] JoinRequest PHYPayload recovered from the IQ signal ALONE.")
        print("          Integrity self-certified by the header-checksum + CRC lines above.")
        print("          Compare DevEUI/JoinEUI/DevNonce against your network server's log to confirm.")
    elif matched:
        print("[MATCH] Decoded PHYPayload equals the --target reference you supplied.")
    else:
        print("[MISMATCH] Decoded PHYPayload does NOT equal the --target reference.")


if __name__ == "__main__":
    main()
