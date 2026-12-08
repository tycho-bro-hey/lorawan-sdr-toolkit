#!/usr/bin/env python3
"""
mote-control.py  —  Interactive control for the Microchip RN2903 LoRaWAN mote.

Scope: this tool talks ONLY to the Microchip mote over its USB serial interface
(RN2903 ASCII command set, 57600 8N1). It does NOT touch the gateway or network
server — every action here is a local serial command to the mote.

What it can do:
  * Show firmware / hardware EUI / full LoRaWAN config & join status
  * OTAA: set DevEUI / AppEUI / AppKey and trigger a join
  * ABP: set DevAddr / NwkSKey / AppSKey and activate
  * Send uplinks (confirmed/unconfirmed, text or hex payload, any fPort)
  * US915 channel masking (incl. a sub-band 1+2 preset for US915 gateways)
  * Change settings: data rate, ADR, class, TX power, retransmits
  * Save config to EEPROM, MAC reset, module reboot, factory reset
  * Raw command mode — send ANY RN2903 command the module supports

Usage:
  sudo python3 mote-control.py [PORT]
      PORT defaults to auto-detect (/dev/ttyACM*); it falls back to /dev/ttyACM1.
      (sudo is needed because the tty is root:dialout; the script will offer to
      re-run itself with sudo.)

Reference: a typical RN2903 is fw 0.9.5, US915. Read its DevEUI with the
'Status' menu (sys get hweui). A US915 gateway on sub-bands 1+2 uses channels
0-15 (+ 500 kHz ch 64/65).
"""
import sys, os, time, glob
try:
    import serial
except ImportError:
    sys.exit("pyserial is not installed.  Install with:  pip3 install pyserial")

BAUD = 57600

# ------------------------------------------------------------------ styling ---
def _c(s, code): return f"\033[{code}m{s}\033[0m"
def bold(s): return _c(s, "1")
def grn(s):  return _c(s, "32")
def red(s):  return _c(s, "31")
def yel(s):  return _c(s, "33")
def cya(s):  return _c(s, "36")

# Friendly notes for common RN2903 responses.
HINTS = {
    "accepted": "OTAA join SUCCESS",
    "denied": "join not answered / rejected — retry, check keys & channels",
    "no_free_ch": "no enabled channel free (check the channel mask / duty cycle)",
    "not_joined": "device is not joined — do an OTAA/ABP join first",
    "keys_not_init": "keys not set — set DevEUI/AppEUI/AppKey first",
    "mac_tx_ok": "uplink sent (no downlink received)",
    "mac_err": "MAC error during transmission",
    "invalid_data_len": "payload too long for the current data rate",
    "invalid_param": "unknown command or bad argument",
    "busy": "MAC is busy — try again shortly",
    "frame_counter_err_rejoin_needed": "frame-counter error — rejoin required",
}
OK_WORDS  = {"ok", "accepted", "mac_tx_ok"}
BAD_WORDS = {"denied", "mac_err", "invalid_param", "not_joined",
             "keys_not_init", "no_free_ch", "invalid_data_len", "busy"}


class Mote:
    """Thin wrapper over the RN2903 serial command interface."""
    def __init__(self, port, baud=BAUD):
        self.port, self.baud = port, baud
        self.ser = serial.Serial(port, baud, timeout=0.6)
        time.sleep(0.15)
        self.ser.reset_input_buffer()

    def _line(self, timeout):
        self.ser.timeout = timeout
        raw = self.ser.readline()
        return raw.decode(errors="replace").strip() if raw else ""

    def cmd(self, command, first_to=1.2, second_to=0.0, quiet=False):
        """Send a command; return list of response lines.
        second_to>0 also waits for the delayed 2nd line (join / tx results)."""
        self.ser.reset_input_buffer()
        self.ser.write((command + "\r\n").encode())
        out = []
        l1 = self._line(first_to)
        if l1:
            out.append(l1)
        if second_to and l1 == "ok":
            l2 = self._line(second_to)
            if l2:
                out.append(l2)
        if not quiet:
            print("  " + cya("> " + command))
            for r in out:
                colour = grn if r in OK_WORDS else (red if r in BAD_WORDS else str)
                shown = colour(r) if colour is not str else r
                hint = HINTS.get(r, "")
                print("      " + shown + (f"   ({hint})" if hint else ""))
            if not out:
                print("      " + yel("(no response)"))
        return out

    def get(self, command):
        r = self.cmd(command, quiet=True)
        return r[-1] if r else ""

    def reconnect(self, port=None, baud=None):
        self.close()
        self.port = port or self.port
        self.baud = int(baud) if baud else self.baud
        self.ser = serial.Serial(self.port, self.baud, timeout=0.6)
        time.sleep(0.15)
        self.ser.reset_input_buffer()

    def close(self):
        try:
            self.ser.close()
        except Exception:
            pass


# ------------------------------------------------------------------ helpers ---
def ask(prompt, default=None):
    d = f" [{default}]" if default not in (None, "") else ""
    v = input(bold(f"  {prompt}{d}: ")).strip()
    return v or (default if default is not None else "")

def ask_hex(prompt, nbytes=None):
    while True:
        v = ask(prompt).replace(" ", "").replace(":", "")
        if v == "":
            return ""
        try:
            b = bytes.fromhex(v)
        except ValueError:
            print(red("  not valid hex")); continue
        if nbytes and len(b) != nbytes:
            print(red(f"  need {nbytes} bytes = {nbytes*2} hex chars (got {len(b)})")); continue
        return v.upper()

def compact_ranges(nums):
    if not nums:
        return "(none)"
    nums = sorted(nums); out = []; start = prev = nums[0]
    for n in nums[1:]:
        if n == prev + 1:
            prev = n; continue
        out.append(str(start) if start == prev else f"{start}-{prev}")
        start = prev = n
    out.append(str(start) if start == prev else f"{start}-{prev}")
    return ",".join(out)

def joined_flag(m):
    try:
        return grn("[joined]") if int(m.get("mac get status"), 16) & 0x0001 else yel("[not joined]")
    except Exception:
        return ""

def detect_ports():
    return sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*"))


# -------------------------------------------------------------------- menus ---
def show_status(m):
    print(bold("\n-- Identity / firmware --"))
    m.cmd("sys get ver")
    print("  HW EUI (factory) :", grn(m.get("sys get hweui")))
    print("  Supply (mV)      :", m.get("sys get vdd") or yel("n/a"))
    print(bold("\n-- LoRaWAN config --"))
    for label, g in [("DevEUI", "mac get deveui"), ("AppEUI", "mac get appeui"),
                     ("DevAddr", "mac get devaddr"), ("Data rate", "mac get dr"),
                     ("ADR", "mac get adr"), ("Class", "mac get class"),
                     ("PowerIdx", "mac get pwridx"), ("UpCtr", "mac get upctr"),
                     ("DnCtr", "mac get dnctr"), ("ReTx", "mac get retx")]:
        r = m.get(g)
        print(f"  {label:16}: {r if r else yel('(n/a)')}")
    st = m.get("mac get status")
    print(f"  {'Status word':16}: {st}   joined={joined_flag(m)}")
    print(yel("  scanning channels..."))
    enabled = [ch for ch in range(72) if m.get(f"mac get ch status {ch}") == "on"]
    print(f"  {'Channels on':16}: {len(enabled)}  ->  {compact_ranges(enabled)}")

def otaa_menu(m):
    while True:
        print(bold("\n== OTAA =="))
        print("  1) Set DevEUI (blank = use factory HWEUI)")
        print("  2) Set AppEUI / JoinEUI")
        print("  3) Set AppKey")
        print("  4) JOIN  (mac join otaa)")
        print("  5) Show DevEUI / AppEUI")
        print("  0) Back")
        ch = ask("select", "0")
        if ch == "1":
            v = ask_hex("DevEUI (16 hex, blank=HWEUI)", 8)
            if v == "":
                v = m.get("sys get hweui"); print("  using HWEUI", v)
            if v:
                m.cmd(f"mac set deveui {v}")
        elif ch == "2":
            v = ask_hex("AppEUI (16 hex)", 8)
            if v:
                m.cmd(f"mac set appeui {v}")
        elif ch == "3":
            v = ask_hex("AppKey (32 hex)", 16)
            if v:
                m.cmd(f"mac set appkey {v}")
        elif ch == "4":
            print(yel("  joining (waits up to ~12s for accepted/denied)..."))
            m.cmd("mac join otaa", first_to=3, second_to=12)
        elif ch == "5":
            print("  DevEUI:", grn(m.get("mac get deveui")))
            print("  AppEUI:", grn(m.get("mac get appeui")))
        elif ch == "0":
            return

def abp_menu(m):
    while True:
        print(bold("\n== ABP =="))
        print("  1) Set DevAddr (8 hex)")
        print("  2) Set NwkSKey (32 hex)")
        print("  3) Set AppSKey (32 hex)")
        print("  4) ACTIVATE  (mac join abp)")
        print("  0) Back")
        ch = ask("select", "0")
        if ch == "1":
            v = ask_hex("DevAddr (8 hex)", 4)
            if v:
                m.cmd(f"mac set devaddr {v}")
        elif ch == "2":
            v = ask_hex("NwkSKey (32 hex)", 16)
            if v:
                m.cmd(f"mac set nwkskey {v}")
        elif ch == "3":
            v = ask_hex("AppSKey (32 hex)", 16)
            if v:
                m.cmd(f"mac set appskey {v}")
        elif ch == "4":
            m.cmd("mac join abp", first_to=3, second_to=4)
        elif ch == "0":
            return

def uplink_menu(m):
    print(bold("\n== Send uplink =="))
    if joined_flag(m) and "not" in joined_flag(m):
        print(yel("  note: device is not joined — send will likely return 'not_joined'."))
    port = ask("fPort (1-223)", "1")
    conf = ask("confirmed? (y/N)", "n").lower().startswith("y")
    kind = "cnf" if conf else "uncnf"
    raw = ask("payload — 'hex:AABB..' for raw hex, otherwise text", "hello")
    if raw.lower().startswith("hex:"):
        data = raw[4:].replace(" ", "").upper()
        try:
            bytes.fromhex(data)
        except ValueError:
            print(red("  bad hex")); return
    else:
        data = raw.encode().hex().upper()
    print(f"  tx {kind} port {port}: {data}")
    m.cmd(f"mac tx {kind} {port} {data}", first_to=3, second_to=12)

def channels_menu(m):
    while True:
        print(bold("\n== US915 channels =="))
        print("  1) Apply US915 sub-band 1+2 preset  (enable 0-15,64,65 ; disable rest)  [recommended]")
        print("  2) Enable a channel")
        print("  3) Disable a channel")
        print("  4) Show enabled channels")
        print("  5) Enable ALL (0-71)")
        print("  0) Back")
        ch = ask("select", "0")
        if ch == "1":
            print(yel("  applying US915 sub-band 1+2 mask..."))
            bad = []
            for c in list(range(16, 64)) + list(range(66, 72)):
                if m.get(f"mac set ch status {c} off") != "ok":
                    bad.append(c)
            for c in list(range(0, 16)) + [64, 65]:
                if m.get(f"mac set ch status {c} on") != "ok":
                    bad.append(c)
            print(grn("  done — enabled 0-15,64,65") if not bad else red(f"  issues on: {bad}"))
            print("  tip: run Save (menu 7) to persist across reboots.")
        elif ch == "2":
            n = ask("channel # (0-71)")
            if n:
                m.cmd(f"mac set ch status {n} on")
        elif ch == "3":
            n = ask("channel # (0-71)")
            if n:
                m.cmd(f"mac set ch status {n} off")
        elif ch == "4":
            print(yel("  scanning..."))
            en = [c for c in range(72) if m.get(f"mac get ch status {c}") == "on"]
            print("  enabled:", grn(compact_ranges(en)))
        elif ch == "5":
            for c in range(72):
                m.cmd(f"mac set ch status {c} on", quiet=True)
            print(grn("  all channels enabled"))
        elif ch == "0":
            return

def settings_menu(m):
    while True:
        print(bold("\n== Settings =="))
        print("  1) Data rate (US915: 0=SF10,1=SF9,2=SF8,3=SF7,4=SF8/500k)")
        print("  2) ADR on/off")
        print("  3) Class (a / c)")
        print("  4) TX power index (US915 typ. 5=max .. 10=min)")
        print("  5) Retransmits for confirmed uplinks (0-255)")
        print("  0) Back")
        ch = ask("select", "0")
        if ch == "1":
            m.cmd(f"mac set dr {ask('dr (0-4)', '0')}")
        elif ch == "2":
            m.cmd(f"mac set adr {ask('adr on/off', 'off')}")
        elif ch == "3":
            m.cmd(f"mac set class {ask('class a/c', 'a').lower()}")
        elif ch == "4":
            m.cmd(f"mac set pwridx {ask('pwridx', '5')}")
        elif ch == "5":
            m.cmd(f"mac set retx {ask('retx (0-255)', '0')}")
        elif ch == "0":
            return

def reset_menu(m):
    while True:
        print(bold("\n== Save / Reset =="))
        print("  1) Save config to EEPROM  (mac save)")
        print("  2) MAC reset to band defaults  (mac reset)")
        print("  3) Reboot module  (sys reset)")
        print("  4) FACTORY RESET — wipes ALL settings  (sys factoryRESET)")
        print("  0) Back")
        ch = ask("select", "0")
        if ch == "1":
            m.cmd("mac save", first_to=3)
        elif ch == "2":
            if ask("reset MAC to defaults? (y/N)", "n").lower().startswith("y"):
                m.cmd("mac reset", first_to=2)
        elif ch == "3":
            m.cmd("sys reset", first_to=3)
            print(yel("  module is rebooting (it emits its version banner)."))
        elif ch == "4":
            if ask("type FACTORY to confirm", "") == "FACTORY":
                m.cmd("sys factoryRESET", first_to=3)
            else:
                print("  cancelled.")
        elif ch == "0":
            return

def raw_menu(m):
    print(bold("\n== Raw command mode =="))
    print("  Send ANY RN2903 command, e.g.:")
    print("    sys get ver   |  radio get mod  |  mac get status  |  sys sleep 2000")
    print("  join/tx commands auto-wait for the async result.  Type 'back' to exit.")
    while True:
        try:
            line = input(cya("  RN2903> ")).strip()
        except EOFError:
            return
        if line.lower() in ("back", "exit", "quit", ""):
            return
        wait_async = 12 if ("join" in line or " tx " in line) else 0
        m.cmd(line, first_to=(3 if wait_async else 1.2), second_to=wait_async)

def connection_menu(m):
    print(bold("\n== Connection =="))
    print("  detected ports:", ", ".join(detect_ports()) or "(none)")
    print("  current       :", m.port, "@", m.baud)
    p = ask("port", m.port)
    b = ask("baud", str(m.baud))
    try:
        m.reconnect(p, b)
        ver = m.get("sys get ver")
        print(grn("  reconnected — ") + (ver or yel("(no version response on this port)")))
    except Exception as e:
        print(red(f"  failed to open {p}: {e}"))


# --------------------------------------------------------------------- main ---
def main_loop(m):
    actions = {"1": show_status, "2": otaa_menu, "3": abp_menu, "4": uplink_menu,
               "5": channels_menu, "6": settings_menu, "7": reset_menu,
               "8": raw_menu, "9": connection_menu}
    while True:
        print(bold(cya("\n==== Microchip RN2903 Mote — main menu ====")))
        print(f"  {m.port} @ {m.baud}   DevEUI {m.get('mac get deveui')}  {joined_flag(m)}")
        print("  1) Status & config          2) OTAA (keys + join)")
        print("  3) ABP (keys + activate)    4) Send uplink (data)")
        print("  5) US915 channels           6) Settings (DR/ADR/class/power)")
        print("  7) Save / reset             8) Raw command (anything else)")
        print("  9) Connection (port/baud)   0) Quit")
        ch = ask("select", "0")
        if ch == "0":
            return
        fn = actions.get(ch)
        if not fn:
            print(red("  invalid choice")); continue
        try:
            fn(m)
        except KeyboardInterrupt:
            print(yel("\n  (cancelled — back to menu)"))

def main():
    print(bold(cya("\n  Microchip RN2903 Mote Control  (serial-only; does not touch the gateway/server)")))
    ports = detect_ports()
    arg_port = sys.argv[1] if len(sys.argv) > 1 else None
    if ports and not arg_port:
        print("  detected serial ports:", ", ".join(ports))
    port = arg_port or ("/dev/ttyACM1" if "/dev/ttyACM1" in ports
                        else (ports[0] if ports else "/dev/ttyACM1"))
    try:
        m = Mote(port)
    except serial.SerialException as e:
        if "Permission" in str(e) and os.geteuid() != 0 and sys.stdin.isatty():
            print(yel(f"  permission denied on {port}; re-running with sudo...\n"))
            os.execvp("sudo", ["sudo", sys.executable] + sys.argv)
        print(red(f"  cannot open {port}: {e}"))
        print("  tips: run with sudo, verify the mote is plugged in, or pass a port:")
        print("        sudo python3 mote-control.py /dev/ttyACM0")
        return
    ver = m.get("sys get ver")
    if ver:
        print("  connected:", grn(ver), "on", grn(port))
    else:
        print(yel(f"  opened {port} but got no response to 'sys get ver'."))
        print(yel("  This may be the wrong port/baud (e.g. the second mote on ttyACM0"))
        print(yel("  is unresponsive). Use menu 9 to switch ports."))
    try:
        main_loop(m)
    except KeyboardInterrupt:
        pass
    finally:
        m.close()
        print("\n  serial closed. bye.")

if __name__ == "__main__":
    main()
