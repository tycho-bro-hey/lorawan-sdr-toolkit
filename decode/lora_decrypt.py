#!/usr/bin/env python3
"""
lora_decrypt.py - Decrypt (or encrypt) a LoRaWAN FRMPayload. Device-agnostic.

LoRaWAN protects FRMPayload with AES-128 in a CTR-like mode (LoRaWAN 1.0.x spec,
sec. 4.3.3). The keystream is built from the session key, DevAddr, frame counter,
and direction, then XORed with the payload. Because it's XOR-based, the same
routine decrypts and encrypts.

Key selection (per spec):
    FPort == 0  -> use NwkSKey
    FPort >  0  -> use AppSKey
Pass whichever applies with --key. Session keys rotate on every OTAA join, so use
the key that was in effect for THIS frame (from your network server's device page).

Inputs typically come from lora_decode.py's parsed fields (DevAddr, FCnt, FPort,
FRMPayload) plus the device's session key.

Usage
-----
  python3 lora_decrypt.py --key <hex16> --devaddr 01020304 --fcnt 5 \
      --frmpayload 0a1b2c3d4e
  # add --dir down for downlinks; --expect <hex> for an optional self-check

Dependency: cryptography
"""

import argparse
import sys

from cryptography.hazmat.primitives.ciphers import Cipher, algorithms, modes


def aes128_ecb_encrypt(key, block):
    enc = Cipher(algorithms.AES(key), modes.ECB()).encryptor()
    return enc.update(block) + enc.finalize()


def lorawan_payload_crypt(key, devaddr_be, fcnt, direction, payload):
    """XOR keystream cipher per LoRaWAN 1.0.x. devaddr_be is 4 bytes in display
    (big-endian) order; direction 0=uplink, 1=downlink. Encrypt == decrypt."""
    devaddr_le = devaddr_be[::-1]
    out = bytearray()
    nblocks = (len(payload) + 15) // 16
    for i in range(1, nblocks + 1):
        a = bytes([0x01, 0x00, 0x00, 0x00, 0x00, direction & 0x01]) \
            + devaddr_le + fcnt.to_bytes(4, "little") + bytes([0x00, i & 0xFF])
        s = aes128_ecb_encrypt(key, a)                 # S_i (16 bytes)
        chunk = payload[(i - 1) * 16 : i * 16]
        out += bytes(c ^ s[j] for j, c in enumerate(chunk))
    return bytes(out)


def main():
    p = argparse.ArgumentParser(description="Decrypt a LoRaWAN FRMPayload (AES-128, LoRaWAN 1.0.x).")
    p.add_argument("--key", required=True, help="Session key hex (16 bytes): AppSKey if FPort>0, NwkSKey if FPort=0")
    p.add_argument("--devaddr", required=True, help="DevAddr hex in display/big-endian order, e.g. 01020304")
    p.add_argument("--fcnt", required=True, type=int, help="Frame counter (32-bit; FCntUp for uplinks)")
    p.add_argument("--frmpayload", required=True, help="Encrypted FRMPayload hex, e.g. 0a1b2c3d4e")
    p.add_argument("--dir", choices=["up", "down"], default="up", help="Direction (default up)")
    p.add_argument("--expect", default="", help="Optional expected plaintext hex, for a self-check")
    a = p.parse_args()

    try:
        key = bytes.fromhex(a.key)
        devaddr = bytes.fromhex(a.devaddr)
        frm = bytes.fromhex(a.frmpayload)
    except ValueError as e:
        sys.exit(f"hex parse error: {e}")
    if len(key) != 16:
        sys.exit(f"--key must be 16 bytes (32 hex chars); got {len(key)}")
    if len(devaddr) != 4:
        sys.exit(f"--devaddr must be 4 bytes (8 hex chars); got {len(devaddr)}")

    direction = 0 if a.dir == "up" else 1
    pt = lorawan_payload_crypt(key, devaddr, a.fcnt, direction, frm)

    print(f"DevAddr    : {a.devaddr.lower()}   FCnt: {a.fcnt}   Dir: {a.dir}")
    print(f"Ciphertext : {frm.hex()}  ({len(frm)} bytes)")
    print(f"Plaintext  : {pt.hex()}")
    try:
        print(f"ASCII      : {pt.decode('ascii')}")
    except UnicodeDecodeError:
        print(f"ASCII      : (binary) {pt.decode('latin-1', errors='replace')}")

    if a.expect:
        want = a.expect.lower().strip()
        print("[MATCH] plaintext == --expect" if pt.hex().lower() == want
              else f"[MISMATCH] got {pt.hex()} vs expected {want}")


if __name__ == "__main__":
    main()
