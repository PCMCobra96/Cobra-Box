#!/usr/bin/env python3
"""Cobra Box Test 1: talk to the PCM through a USB OBD adapter (ELM327 / STN / OBDLink).

No box involved: car OBD port -> USB adapter -> this laptop.
It also sends the box's exact requests, so the PCM's answers can be compared word for word.

Usage (Windows):  python obd_adapter_test.py            (auto-picks the port if only one exists)
                  python obd_adapter_test.py --port COM7
Needs pyserial (pip install pyserial).

SAFETY: unplug the QuarterHorse's USB from the laptop first. This script only talks to the port it is
given; it never opens a port that doesn't answer like an OBD adapter after the first probe.

Writes obd_adapter_test_YYYYMMDD_HHMMSS.txt next to this script: every line sent, every reply
(text and hex), with times in seconds.
"""
import argparse, datetime, os, re, sys, time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("pyserial missing: run  pip install pyserial")
    sys.exit(1)

BAUDS = [38400, 115200, 9600, 57600, 230400, 500000]
T0 = time.time()
LOG = None


def log(line):
    s = "%8.3f  %s" % (time.time() - T0, line)
    print(s, flush=True)
    if LOG:
        LOG.write(s + "\n")
        LOG.flush()


def show(raw):
    txt = raw.decode("ascii", "replace").replace("\r", "\\r").replace("\n", "\\n")
    hx = " ".join("%02X" % b for b in raw)
    return txt, hx


def read_until_prompt(ser, timeout):
    buf = b""
    end = time.time() + timeout
    while time.time() < end:
        chunk = ser.read(256)
        if chunk:
            buf += chunk
            if b">" in chunk:
                break
    return buf


def cmd(ser, text, timeout=6.0):
    ser.reset_input_buffer()
    log(">> " + text)
    ser.write((text + "\r").encode("ascii"))
    raw = read_until_prompt(ser, timeout)
    txt, hx = show(raw)
    log("<< " + (txt if txt else "(nothing)"))
    if raw:
        log("   hex " + hx)
    if b">" not in raw:
        log("   (no '>' prompt within %.0f s)" % timeout)
    clean = raw.decode("ascii", "replace").replace(">", "").strip()
    return clean


def probe(port):
    for b in BAUDS:
        try:
            ser = serial.Serial(port, b, timeout=0.1)
        except Exception as e:
            log("can't open %s: %s" % (port, e))
            return None, None, None
        time.sleep(0.3)
        ser.reset_input_buffer()
        ser.write(b"\r")
        time.sleep(0.3)
        ser.read(1024)
        log("probe %s at %d baud" % (port, b))
        ser.write(b"ATZ\r")
        raw = read_until_prompt(ser, 3.0)
        txt, hx = show(raw)
        log("<< " + (txt if txt else "(nothing)"))
        up = raw.upper()
        if b"ELM" in up or b"STN" in up or b"OBD" in up:
            return ser, b, raw.decode("ascii", "replace")
        ser.close()
    return None, None, None


ERRORS = ["NO DATA", "BUS ERROR", "FB ERROR", "DATA ERROR", "UNABLE TO CONNECT", "BUS INIT", "CAN ERROR",
          "STOPPED", "BUFFER FULL", "LV RESET", "ERR", "?"]


def errors_in(resp):
    u = resp.upper()
    return [e for e in ERRORS if e in u and not (e == "?" and "?" not in resp)]


def pcm_bytes(resp, mode_pid):
    """Find the data bytes after e.g. '41 0C' in a reply (headers on or off)."""
    hexs = re.findall(r"\b[0-9A-F]{2}\b", resp.upper())
    want = mode_pid.split()
    for i in range(len(hexs) - len(want) + 1):
        if hexs[i:i + len(want)] == want:
            return hexs[i + len(want):]
    return None


def main():
    global LOG
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="COM port of the USB OBD adapter, e.g. COM7")
    ap.add_argument("--seconds", type=float, default=20, help="how long to read RPM")
    a = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    name = os.path.join(here, "obd_adapter_test_%s.txt" % datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    LOG = open(name, "w", encoding="utf-8")
    log("Cobra Box Test 1: USB OBD adapter straight to the PCM. Log: " + name)

    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        log("port %s  vid:pid %s:%s  %s" % (p.device, "%04X" % p.vid if p.vid else "----",
                                            "%04X" % p.pid if p.pid else "----", p.description))
    port = a.port
    if not port:
        if len(ports) == 1:
            port = ports[0].device
        else:
            log("More than one port (or none). Run again with --port COMx for the OBD adapter.")
            log("Do NOT pick the QuarterHorse's port. Unplug the QuarterHorse USB if unsure.")
            return 2

    ser, baud, banner = probe(port)
    if not ser:
        log("RESULT: no OBD adapter answered on %s at any speed. Check the adapter is in the car's OBD port"
            " (it is powered by the car) and that the key is on." % port)
        return 3
    log("adapter found on %s at %d baud" % (port, baud))

    summary = {"port": port, "baud": baud}
    # ---- who is this adapter
    cmd(ser, "ATE0")
    cmd(ser, "ATL0")
    summary["ATI"] = cmd(ser, "ATI")
    summary["AT@1"] = cmd(ser, "AT@1")
    summary["STI"] = cmd(ser, "STI")
    summary["STDI"] = cmd(ser, "STDI")
    summary["ATRV (car battery at the adapter)"] = cmd(ser, "ATRV")

    # ---- J1850 PWM (this car), headers on so we see who answers
    cmd(ser, "ATS1")
    cmd(ser, "ATH1")
    cmd(ser, "ATSP1")
    r = cmd(ser, "0100", 10)
    summary["PWM 0100 (headers on)"] = r
    answered = pcm_bytes(r, "41 00") is not None
    summary["protocol"] = cmd(ser, "ATDP")
    cmd(ser, "ATDPN")
    if not answered:
        log("No answer on J1850 PWM: trying automatic protocol search, to see if the adapter hears anything.")
        cmd(ser, "ATSP0")
        r2 = cmd(ser, "0100", 20)
        summary["AUTO 0100"] = r2
        summary["AUTO protocol"] = cmd(ser, "ATDP")
        cmd(ser, "ATSP1")

    # ---- the box's exact setup and requests (as sent by the box firmware, Dec 13-19)
    log("---- the box's own requests, same words the box sends ----")
    cmd(ser, "ATH0")
    cmd(ser, "ATS0")
    cmd(ser, "ATAT2")
    box = {}
    for req in ["01001", "010C1", "010D1", "01181", "01051"]:
        box[req] = cmd(ser, req, 6)
    summary["box requests"] = box

    # ---- RPM for a while: blip the throttle now
    cmd(ser, "ATS1")
    log("---- reading RPM for %.0f s: BLIP THE THROTTLE NOW ----" % a.seconds)
    rpms, errs = [], {}
    end = time.time() + a.seconds
    while time.time() < end:
        r = cmd(ser, "010C", 3)
        d = pcm_bytes(r, "41 0C")
        if d and len(d) >= 2:
            rpm = (int(d[0], 16) * 256 + int(d[1], 16)) / 4.0
            rpms.append(rpm)
            log("   RPM %.0f" % rpm)
            if rpm > 0:
                answered = True
        else:
            for e in errors_in(r) or ["no '41 0C' in reply"]:
                errs[e] = errs.get(e, 0) + 1

    log("================ SUMMARY ================")
    for k, v in summary.items():
        log("%s: %s" % (k, v))
    if rpms:
        log("RPM readings: %d, min %.0f, max %.0f" % (len(rpms), min(rpms), max(rpms)))
    if errs:
        log("errors while reading RPM: %s" % errs)
    log("PCM ANSWERED: %s" % ("YES" if answered or rpms else "NO"))
    log("Log saved: " + name)
    ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
