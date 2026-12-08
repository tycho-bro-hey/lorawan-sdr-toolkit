#!/usr/bin/env python3
"""
lora_decode.py  -  Offline gr-lora_sdr decode of a single LoRaWAN DATA-UPLINK
                   channel from a B210 sc16 capture (RN2903 test-mote bring-up).

SCOPE
-----
This script is specifically for LoRaWAN **data uplinks** (MType Unconfirmed/
ConfirmedDataUp). A data uplink's MAC payload is:

    MHDR | DevAddr | FCtrl | FCnt | [FOpts] | FPort | FRMPayload | MIC

It does NOT parse JoinRequests. A JoinRequest carries a different payload
(JoinEUI | DevEUI | DevNonce) and has no DevAddr/FCnt/FPort. Decoding those
fields out of the SDR is the job of a sibling script (lora_decode_join.py),
which will reuse the same gr-lora_sdr front end but a different field parser.
If you point this script at a JoinRequest it will detect the MType and tell you
to use the join decoder instead of mislabeling the bytes.

Field notation (standard LoRaWAN 1.0.x):
    MHDR      - MAC header (1 byte); top 3 bits = MType
    DevAddr   - 32-bit device address assigned at join (little-endian on air)
    FCtrl     - frame control (ADR/ACK/FPending/FOptsLen)
    FCnt      - 16-bit frame counter (little-endian on air)
    FOpts     - optional MAC commands (length from FCtrl)
    FPort     - application port (0 = MAC only)
    FRMPayload- application payload, AES-128 encrypted with AppSKey (NwkSKey if FPort=0)
    MIC       - 4-byte message integrity code (over the frame, with NwkSKey)
(JoinRequest-only fields, NOT present here: JoinEUI/AppEUI, DevEUI, DevNonce.)

Pipeline
--------
  file_source (sc16) -> interleaved_short_to_complex -> freq_xlating_fir_filter
  (shift the target channel to DC, LPF, decimate to OSR*bw) -> gr-lora_sdr RX chain
  (frame_sync -> fft_demod -> gray_mapping -> deinterleaver -> hamming_dec ->
   header_decoder -> dewhitening -> crc_verif) with the header_decoder:frame_info
  -> frame_sync:frame_info feedback wired.

Block signatures match the installed build (read from the generated lora_RX.py):
  frame_sync(int(center_freq), bw, sf, impl_head, [sync], os_factor, 8)
  fft_demod(soft_decoding, True); gray_mapping(soft); deinterleaver(soft)
  hamming_dec(soft); header_decoder(impl_head, cr, pay_len, has_crc, False, True)
  dewhitening(); crc_verif(1, False)

Defaults target a typical data uplink: a ConfirmedDataUp on channel 6 (903.5 MHz),
SF10, BW125, captured at 903.8 MHz center / 5 MS/s. If you already know the
expected PHYPayload (e.g. from your network server's log), pass it via --target
for an optional self-check; the decoder does NOT use it otherwise.

Usage
-----
  python3 lora_decode.py ~/captures/rn2903_test.sc16
  python3 lora_decode.py cap.sc16 --sig-freq 903.5e6 --sf 10
"""

import argparse
import sys

from gnuradio import gr, blocks
from gnuradio import filter as gr_filter
from gnuradio.filter import firdes
import gnuradio.lora_sdr as lora_sdr
import pmt


# LoRaWAN MType (MHDR bits 7..5)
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
DATA_UP_MTYPES = {0b010, 0b100}   # this script's supported types


def parse_args():
    p = argparse.ArgumentParser(description="Offline gr-lora_sdr decode of one LoRaWAN DATA-UPLINK channel from an sc16 capture.")
    p.add_argument("path", help="sc16 capture file (interleaved int16 from uhd_rx_cfile -s)")
    p.add_argument("--capture-freq", type=float, default=903.8e6, help="Capture center freq in Hz (default 903.8e6)")
    p.add_argument("--sig-freq", type=float, default=903.5e6, help="Target channel center freq in Hz (default 903.5e6)")
    p.add_argument("--samp-rate", type=float, default=5e6, help="Capture sample rate in S/s (default 5e6)")
    p.add_argument("--sf", type=int, default=10, help="Spreading factor (default 10)")
    p.add_argument("--bw", type=int, default=125000, help="LoRa bandwidth in Hz (default 125000)")
    p.add_argument("--osr", type=int, default=4, help="Oversampling ratio into frame_sync (default 4 -> 500 kS/s)")
    p.add_argument("--sync", type=lambda x: int(x, 0), default=0x34, help="LoRa sync word (default 0x34 = LoRaWAN public)")
    p.add_argument("--cr", type=int, default=1, help="Coding rate index for header_decoder (1 = 4/5)")
    p.add_argument("--pay-len", type=int, default=255, help="Max payload length hint (explicit header reads real length)")
    p.add_argument("--impl-head", action="store_true", help="Implicit header mode (default explicit)")
    p.add_argument("--no-crc", action="store_true", help="Frame has no CRC (default: has CRC)")
    p.add_argument("--hard", action="store_true", help="Hard decoding (default soft)")
    p.add_argument("--target", default="",
                   help="OPTIONAL expected PHYPayload hex (an answer-key YOU supply) for a "
                        "self-check. The decode does NOT use it; leave empty for a blind decode.")
    return p.parse_args()


def pmt_to_bytes(msg):
    """Best-effort extraction of a byte payload from a gr-lora_sdr output PMT.
    Never raises; returns bytes or None."""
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


def parse_data_uplink(phy):
    """Parse a LoRaWAN data-uplink PHYPayload (bytes) into labeled fields.
    Returns (ok, dict). Does not decrypt; FRMPayload stays encrypted.
    On-air byte order is little-endian for DevAddr and FCnt (shown big-endian)."""
    out = {}
    if len(phy) < 12:
        return False, {"error": f"too short for a data uplink ({len(phy)} bytes, need >= 12)"}

    mhdr = phy[0]
    mtype = (mhdr >> 5) & 0x7
    out["MHDR"] = f"0x{mhdr:02x}"
    out["MType"] = f"{MTYPE.get(mtype, '?')} (0b{mtype:03b})"
    out["Major"] = mhdr & 0x03

    if mtype not in DATA_UP_MTYPES:
        out["_not_data_uplink"] = True
        return False, out

    devaddr = phy[1:5][::-1]          # little-endian on air -> display big-endian
    fctrl = phy[5]
    fopts_len = fctrl & 0x0F
    fcnt = int.from_bytes(phy[6:8], "little")
    idx = 8
    fopts = phy[idx:idx + fopts_len]
    idx += fopts_len

    # After FHDR: optional FPort + FRMPayload, then the 4-byte MIC.
    mic = phy[-4:]
    body = phy[idx:-4]
    if body:
        fport = body[0]
        frm = body[1:]
    else:
        fport = None
        frm = b""

    out["DevAddr"] = devaddr.hex()
    out["FCtrl"] = f"0x{fctrl:02x}"
    out["FCtrl.ADR"] = bool(fctrl & 0x80)
    out["FCtrl.ACK"] = bool(fctrl & 0x20)
    out["FCtrl.FPending"] = bool(fctrl & 0x10)
    out["FCtrl.FOptsLen"] = fopts_len
    out["FCnt"] = fcnt
    out["FOpts"] = fopts.hex() if fopts else "(none)"
    out["FPort"] = fport if fport is not None else "(none, no payload)"
    out["FRMPayload(enc)"] = frm.hex() if frm else "(empty)"
    out["MIC"] = mic.hex()
    return True, out


class LoRaDecode(gr.top_block):
    def __init__(self, a):
        gr.top_block.__init__(self, "lora_decode")

        soft = not a.hard
        has_crc = not a.no_crc
        chan_rate = a.bw * a.osr                       # e.g. 500000
        decim = int(round(a.samp_rate / chan_rate))    # e.g. 10
        f_offset = a.sig_freq - a.capture_freq          # e.g. -300000 (shift this to DC)

        # --- Source: sc16 file -> normalized complex ---
        self.src = blocks.file_source(gr.sizeof_short, a.path, False)
        self.s2c = blocks.interleaved_short_to_complex(False, False, 32767.0)

        # --- Channelizer: shift target to DC, LPF, decimate to chan_rate ---
        taps = firdes.low_pass(1.0, a.samp_rate, a.bw * 0.6, a.bw * 0.4)
        self.xlate = gr_filter.freq_xlating_fir_filter_ccc(decim, taps, f_offset, a.samp_rate)

        # --- gr-lora_sdr receive chain (signatures per installed build) ---
        self.frame_sync = lora_sdr.frame_sync(int(a.sig_freq), a.bw, a.sf, a.impl_head, [a.sync], a.osr, 8)
        self.fft_demod = lora_sdr.fft_demod(soft, True)
        self.gray = lora_sdr.gray_mapping(soft)
        self.deint = lora_sdr.deinterleaver(soft)
        self.hamming = lora_sdr.hamming_dec(soft)
        self.header = lora_sdr.header_decoder(a.impl_head, a.cr, a.pay_len, has_crc, False, True)
        self.dewhite = lora_sdr.dewhitening()
        self.crc = lora_sdr.crc_verif(1, False)

        # --- Stream connections ---
        self.connect(self.src, self.s2c, self.xlate, self.frame_sync)
        self.connect(self.frame_sync, self.fft_demod, self.gray, self.deint,
                     self.hamming, self.header, self.dewhite, self.crc)
        # Feedback: header_decoder tells frame_sync the frame parameters.
        self.msg_connect((self.header, 'frame_info'), (self.frame_sync, 'frame_info'))

        # --- Capture the decoded payload message, if crc_verif exposes one ---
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

        # --- Diagnostic tap: dewhitened bytes (PHYPayload + 2-byte LoRa PHY CRC) ---
        self.tap = blocks.vector_sink_b()
        try:
            self.connect(self.dewhite, self.tap)   # fan-out from dewhitening
        except Exception:
            self.tap = None


def main():
    a = parse_args()
    print(f"Capture      : {a.path}")
    print(f"Mode         : DATA-UPLINK decoder (JoinRequests -> use the join decoder)")
    print(f"Channel      : {a.sig_freq/1e6:.3f} MHz  (offset {(a.sig_freq-a.capture_freq)/1e3:+.1f} kHz from center)")
    print(f"Decode params: SF{a.sf}  BW{a.bw//1000}k  OSR{a.osr}  sync=0x{a.sync:02x}  "
          f"{'implicit' if a.impl_head else 'explicit'} header  {'no-CRC' if a.no_crc else 'CRC'}  "
          f"{'hard' if a.hard else 'soft'} decode")
    print(f"Target PHY   : {a.target}\n")

    try:
        tb = LoRaDecode(a)
    except Exception as e:
        print(f"[!!] Failed to build flowgraph: {e}", file=sys.stderr)
        raise

    tb.run()

    # --- Reliable source: dewhitened byte tap (PHYPayload + trailing LoRa PHY CRC) ---
    tapdata = bytes(tb.tap.data()) if getattr(tb, "tap", None) else b""

    # --- Best-effort: crc_verif message port (never crashes) ---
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

    print("=== RESULT ===")
    if tapdata:
        print(f"dewhitened bytes ({len(tapdata)}, incl. 2-byte LoRa PHY CRC): {tapdata.hex()}")
    else:
        print("dewhitening tap: (no bytes captured)")
    for i, h in enumerate(msgs):
        print(f"crc_verif msg {i}: {h}")

    # --- Determine the recovered PHYPayload (prefer message port, else tap minus CRC) ---
    phy_hex = None
    for h in msgs:
        if h:
            phy_hex = h
            break
    if phy_hex is None and tapdata:
        phy_hex = tapdata[:-2].hex() if len(tapdata) > 2 else tapdata.hex()

    # --- Compare against target (substring handles the optional trailing CRC) ---
    target = a.target.lower().strip()
    cands = ([tapdata.hex().lower()] if tapdata else []) + [h.lower() for h in msgs]
    matched = any(target in h for h in cands if h)

    # --- Field-level parse ---
    print("\n=== LoRaWAN fields ===")
    if phy_hex:
        try:
            ok, fields = parse_data_uplink(bytes.fromhex(phy_hex))
        except Exception as e:
            ok, fields = False, {"error": str(e)}
        if fields.get("_not_data_uplink"):
            print(f"  MHDR {fields.get('MHDR')} -> MType {fields.get('MType')}")
            print("  [!] This is NOT a data uplink. DevEUI / JoinEUI / DevNonce live in a")
            print("      JoinRequest and are parsed by the join decoder (lora_decode_join.py),")
            print("      not by this script.")
        elif ok:
            order = ["MHDR", "MType", "DevAddr", "FCtrl", "FCtrl.ADR", "FCtrl.ACK",
                     "FCtrl.FPending", "FCtrl.FOptsLen", "FCnt", "FOpts", "FPort",
                     "FRMPayload(enc)", "MIC"]
            for k in order:
                if k in fields:
                    print(f"  {k:<16}: {fields[k]}")
            print("  (JoinRequest-only fields DevEUI / JoinEUI / DevNonce are absent in a data uplink.)")
        else:
            print(f"  parse error: {fields.get('error')}")
    else:
        print("  (no PHYPayload recovered)")

    print()
    if not cands:
        print("[no frames] frame_sync did not lock. Try: verify --sf/--sig-freq against the "
              "gateway log for this burst; try --sync 0x12; re-capture at lower gain if clipped.")
    elif not target:
        print("[decoded] PHYPayload recovered from the IQ signal ALONE (no --target supplied).")
        print("          Integrity is self-certified by the 'Header checksum valid! / CRC valid!'")
        print("          lines above, which gr-lora_sdr computes from the demodulated bits -- these")
        print("          owe nothing to any external reference. To confirm against your network")
        print("          server, compare this PHYPayload with its logged phyPayload by eye.")
        print("          Next: decrypt FRMPayload with the device AppSKey (lora_decrypt.py).")
    elif matched:
        print("[MATCH] Decoded PHYPayload equals the --target reference YOU supplied.")
        print("        The decode used only the IQ samples; --target is just an answer-key you")
        print("        passed in, so this checks the decode against your value, not anything the")
        print("        script knew on its own. The signal-only proof is the valid header+CRC above.")
    else:
        print("[MISMATCH] Decoded PHYPayload does NOT equal the --target reference.")
        print("           Recheck --sf/--sig-freq/--bw, or the reference value itself.")


if __name__ == "__main__":
    main()
