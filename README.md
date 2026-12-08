# LoRaWAN SDR Toolkit

A small set of Python tools for **capturing, visualizing, decoding, and
(authorized) transmitting LoRaWAN signals** with a software-defined radio.
It was built around a USRP **B210** in the US915 band, using GNU Radio and the
[`gr-lora_sdr`](https://github.com/tapparelj/gr-lora_sdr) out-of-tree module for
the PHY, plus pure NumPy/SciPy for the signal-hunting and plotting steps.

The toolkit takes you end to end:

1. **Find** where a device is transmitting in a wide capture,
2. **Zoom in** and look at the actual LoRa chirps,
3. **Decode** a Join-Request or data uplink down to the LoRaWAN fields,
4. **Decrypt** the application payload (with the session key you hold),
5. **Transmit / replay** a frame to test your own gateway, and
6. **Drive** a Microchip RN2903 test mote over serial as a controllable reference
   transmitter.

![Wideband capture with detected bursts marked in red](docs/images/wideband_capture.png)
*Wideband capture (903.8 MHz center, 5 MS/s) spanning US915 sub-bands 1+2.
`find_bursts.py` marks each detected transmission in red.*

![Zoomed SF10/BW125 LoRa chirps of a single burst](docs/images/chirps_spectrogram.png)
*A single burst zoomed to one 125 kHz channel, produced by `lora_plot_chirps.py` —
the preamble up-chirps, sync chirps, and payload symbols are clearly visible.*

---

## ⚠️ Authorization and legal notice

These tools can **receive, decode, and transmit** radio signals. Transmitting,
and in many jurisdictions even decoding traffic that is not yours, is regulated.

- Only transmit on hardware, frequencies, and networks that **you own or are
  explicitly authorized to test.** The transmit and replay tools here are meant
  for testing your **own** LoRaWAN gateway/device on a bench or licensed testbed.
- Respect local RF regulations (FCC Part 15 / your regional equivalent), duty-cycle
  limits, and power limits.
- Decrypt only payloads for which you legitimately hold the session keys.
- This is provided for **research, education, and security testing of your own
  systems.** You are responsible for using it lawfully.

---

## Requirements

**Hardware**
- A USRP (developed/tested on the **Ettus B210**). Other UHD-supported radios may
  work with adjusted device args/antenna ports.
- *(Optional)* A Microchip **RN2903** LoRaWAN mote as a controllable reference
  transmitter for bring-up.

**Software — not pip-installable, install from your OS/source:**
- [UHD](https://files.ettus.com/manual/) (USRP hardware driver)
- [GNU Radio](https://www.gnuradio.org/) 3.10+
- [`gr-lora_sdr`](https://github.com/tapparelj/gr-lora_sdr) (the LoRa PHY blocks;
  provides the `gnuradio.lora_sdr` Python module used by the capture/transmit/decode scripts)

**Software — pip-installable:**
```bash
pip install -r requirements.txt   # numpy, scipy, matplotlib, cryptography, pyserial
```

> The **analysis** scripts (`find_bursts.py`, `test_find_bursts.py`,
> `lora_plot_chirps.py`) are pure NumPy/SciPy/Matplotlib and need **no** GNU Radio —
> they operate directly on the raw IQ file. GNU Radio + `gr-lora_sdr` are only
> required for the capture, transmit, and gr-lora_sdr-based decode scripts.

---

## Repository layout

```
lorawan-sdr-toolkit/
├── capture/      # record IQ from the radio
│   ├── lora_dual_capture.py    # simultaneous 2-channel capture to two files
│   └── lora_tx_capture.py      # full-duplex: transmit on one chain, capture on the other
├── transmit/
│   └── lora_tx.py              # transmit / replay a LoRaWAN frame
├── analyze/      # pure NumPy/SciPy — no GNU Radio needed
│   ├── find_bursts.py          # scan a wide capture, locate bursts (freq/BW/SNR), spectrogram
│   ├── test_find_bursts.py     # same, tuned for an RN2903 reference mote
│   └── lora_plot_chirps.py     # zoom one channel/burst; plot chirps + instantaneous frequency
├── decode/       # gr-lora_sdr offline decode + payload crypto
│   ├── lora_decode.py          # decode a DATA uplink channel -> LoRaWAN fields
│   ├── lora_decode_join.py     # decode a JOIN-REQUEST channel -> JoinEUI/DevEUI/DevNonce/MIC
│   └── lora_decrypt.py         # AES-128 decrypt/encrypt a FRMPayload
├── device/
│   └── mote-control.py         # interactive serial control of an RN2903 mote
├── archive/      # superseded earlier iterations, kept for reference
│   ├── lora_plot_chirps_v1.py
│   └── lora_plot_chirps_v2.py
├── docs/images/  # the figures shown above
├── requirements.txt
├── LICENSE
└── README.md
```

---

## Tools

### Capture

**`capture/lora_dual_capture.py`** — records the same over-the-air signal on both
B210 RF channels at once into two separate `sc16` files. The two chains share the
LO + clock, so the files are sample-synchronized. Receive-only (no TX current load).

```bash
python3 capture/lora_dual_capture.py --duration 120 --freq 903.8e6 --rate 5e6
```

**`capture/lora_tx_capture.py`** — full-duplex: **transmits** a LoRa frame on one
chain while **capturing** the sub-band on the other, in a single time-aligned
process. Useful for recording your own injection exactly as it goes out.

```bash
python3 capture/lora_tx_capture.py --payload <PHYPayload-hex> --tx-freq 903.9e6 \
    --sf 10 --tx-gain 60 --count 5 --meas-file captures/measurement.sc16
```

### Transmit

**`transmit/lora_tx.py`** — builds a LoRaWAN frame through the full `gr-lora_sdr`
TX chain (whitening → header → CRC → Hamming → interleaver → Gray → modulate) and
transmits it. Replay a captured PHYPayload or craft your own. **Start at low gain
and a small burst count.** The default payload is a dummy placeholder — supply your
own with `--payload`.

```bash
python3 transmit/lora_tx.py --payload <hex> --freq 903.9e6 --sf 10 --gain 30 --count 3
```

### Analyze (no GNU Radio required)

**`analyze/find_bursts.py`** — scans a wideband IQ capture, detects energy bursts
against the noise floor, and prints each burst's time, center frequency, occupied
bandwidth, and SNR, with a spreading-factor hint. Also writes the annotated
spectrogram (first image above).

```bash
python3 analyze/find_bursts.py capture.sc16 --freq 903.8e6 --rate 5e6
```

**`analyze/test_find_bursts.py`** — the same detector, tuned for an RN2903 reference
mote on US915 sub-bands 1+2.

**`analyze/lora_plot_chirps.py`** — channelizes down to one 125 kHz channel,
auto-locates a burst (matched-filter detection that works below the noise floor,
with an energy-detector fallback), and produces a high-resolution chirp
spectrogram (second image above) plus an instantaneous-frequency plot.

```bash
python3 analyze/lora_plot_chirps.py capture.sc16 --sig-freq 903.5e6 --sf 10
```

### Decode

**`decode/lora_decode.py`** — offline `gr-lora_sdr` decode of one **data-uplink**
channel; recovers the PHYPayload from IQ alone and parses the LoRaWAN fields
(DevAddr, FCtrl, FCnt, FPort, encrypted FRMPayload, MIC).

```bash
python3 decode/lora_decode.py capture.sc16 --sig-freq 903.5e6 --sf 10
```

**`decode/lora_decode_join.py`** — the sibling decoder for **Join-Requests**;
parses JoinEUI/AppEUI, DevEUI, DevNonce, and MIC. Can emit just the recovered
PHYPayload hex (`--emit-payload`) for piping into `lora_tx.py`.

```bash
python3 decode/lora_decode_join.py capture.sc16 --sig-freq 903.3e6 --sf 10
```

**`decode/lora_decrypt.py`** — AES-128 decrypt (or encrypt) a FRMPayload per the
LoRaWAN 1.0.x spec. Use AppSKey for FPort > 0, NwkSKey for FPort = 0. Keys come
from your own network server.

```bash
python3 decode/lora_decrypt.py --key <hex16> --devaddr 01020304 --fcnt 5 \
    --frmpayload 0a1b2c3d4e
```

### Device

**`device/mote-control.py`** — an interactive menu for a Microchip RN2903 mote over
USB serial (identity/config, OTAA & ABP keys + join, uplinks, US915 channel masking,
data-rate/power settings, save/reset, and a raw-command mode). Serial-only; it never
touches the gateway or network server.

```bash
sudo python3 device/mote-control.py            # auto-detect /dev/ttyACM*
```

---

## A typical workflow

```text
   RN2903 mote (device/mote-control.py)  ──trigger a join/uplink──►  over the air
                                                                          │
                       USRP B210 capture (capture/lora_dual_capture.py)   │
                                                                          ▼
   find the burst ──►  analyze/find_bursts.py       (freq, BW, SF hint)
                              │
   look at the chirps ──►  analyze/lora_plot_chirps.py --sig-freq <f>
                              │
   decode it      ──►  decode/lora_decode_join.py --sig-freq <f>   (JoinRequest)
                       decode/lora_decode.py      --sig-freq <f>   (data uplink)
                              │
   decrypt payload ──►  decode/lora_decrypt.py --key <AppSKey> ...
                              │
   (authorized) replay/craft ──►  transmit/lora_tx.py --payload <hex>
```

Capture format throughout is standard interleaved-int16 `sc16` (as written by
`uhd_rx_cfile -s`), so every tool interoperates on the same files.

## Notes

- Defaults assume **US915**, 903.8 MHz capture center, 5 MS/s, SF10/BW125. Override
  with the `--freq` / `--sig-freq` / `--rate` / `--sf` / `--bw` flags for other setups.
- LoRaWAN public sync word is `0x34` throughout.
- Device identifiers, keys, and paths in examples are placeholders — substitute
  your own.

## License

[MIT](LICENSE) © 2026 Robert Lois
