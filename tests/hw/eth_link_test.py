#!/usr/bin/env python3
"""
Hardware test for Ethernet link bring-up and the link watchdog (Core/Src/eth_link_wd.c).

Needs: the PLC in Ethernet mode on the same LAN as this machine, a CMSIS-DAP probe on SWD,
openocd, arm-none-eabi-nm and a host C compiler on PATH, and the ELF flashed on the PLC.

Scenarios (each repeated --rounds times; time = until the PLC answers ping again):
  boot      MCU reset over SWD: full boot, PHY init, link-up.
  reneg     PHY auto-negotiation restarted over MDIO: a cable re-plug as the PHY sees it.
            The PHY may come up with RX dead (polarity), which the watchdog must then fix.
  stuck     PHY put into loopback over MDIO: it reports no link although the cable is in.
            Only the watchdog's link-down PHY reset (after 10 s) gets it out: checks
            detection + recovery end to end.
  rxdead    MAC address filter set to drop every frame, then renegotiated: link up, nothing
            received (what a PHY with the receive polarity locked wrong looks like). Checks the
            watchdog resets the PHY ~3 s after link-up; the test then restores the filter (a PHY
            reset cannot repair a MAC setting) and checks the link comes back.

usage: tests/hw/eth_link_test.py [--ip 192.168.1.78] [--elf build/Debug/F407PLC.elf] [--rounds 5]
"""
import argparse
import os
import re
import socket
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OCD_CFG = os.path.join(ROOT, "openocd_daplink.cfg")

# STM32F4 ETH MAC MDIO registers. MACMIIAR: PA[15:11] MR[10:6] CR[4:2] MW[1] MB[0].
MACFFR, MACMIIAR, MACMIIDR = 0x40028004, 0x40028010, 0x40028014
MACFFR_DAIF, MACFFR_BFD = 1 << 3, 1 << 5     # inverse unicast filter + no broadcast = drop all
PHY_ADDR, MDIO_CR = 1, 0x10            # DP83848 at address 1; CR = HCLK/102 as the HAL sets it
BMCR_AN_RESTART, BMCR_LOOPBACK = 0x1200, 0x4000


class Target:
    """One openocd server for the run, driven over its Tcl RPC port (no gdb: loading the LTO
    ELF's debug info takes gdb ~25 s, and openocd halts the PLC for as long as gdb is attached).
    Memory reads go through the AHB access port while the CPU keeps running."""

    def __init__(self, elf):
        self.elf = elf
        self.ocd = subprocess.Popen(["openocd", "-f", OCD_CFG, "-c", "gdb_port disabled",
                                     "-c", "telnet_port disabled", "-c", "tcl_port 6666"],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for _ in range(50):
            try:
                self.sock = socket.create_connection(("127.0.0.1", 6666), 0.2)
                break
            except OSError:
                time.sleep(0.1)
        else:
            raise RuntimeError("openocd did not start (probe connected?)")
        self.sock.settimeout(10)
        self.wd_addr, self.wd_off, self.kicks_addr = wd_layout(elf)

    def close(self):
        try:
            self.cmd("resume")
        except Exception:
            pass
        self.sock.close()
        self.ocd.terminate()
        self.ocd.wait()

    def cmd(self, line):
        self.sock.sendall(line.encode() + b"\x1a")
        buf = b""
        while not buf.endswith(b"\x1a"):
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("openocd closed the connection")
            buf += chunk
        return buf[:-1].decode(errors="replace").strip()

    def read32(self, addr, count=1):
        vals = self.cmd("read_memory %#x 32 %d" % (addr, count)).split()
        return [int(v, 0) for v in vals] if count > 1 else int(vals[0], 0)

    def write32(self, addr, val):
        self.cmd("write_memory %#x 32 {%#x}" % (addr, val))

    def mdio_write(self, reg, val):
        # Halt so the firmware's link thread can't start an MDIO transfer of its own meanwhile.
        self.cmd("halt")
        try:
            for _ in range(50):
                if not self.read32(MACMIIAR) & 1:
                    break
            self.write32(MACMIIDR, val)
            self.write32(MACMIIAR, (PHY_ADDR << 11) | (reg << 6) | MDIO_CR | 3)
            for _ in range(50):
                if not self.read32(MACMIIAR) & 1:
                    break
            else:
                raise RuntimeError("MDIO stayed busy")
        finally:
            self.cmd("resume")

    def reset(self):
        self.cmd("reset run")

    def wd_stats(self):
        words = self.read32(self.wd_addr, (self.wd_off["_size"] + 3) // 4)
        raw = b"".join(w.to_bytes(4, "little") for w in words)
        u32 = lambda k: int.from_bytes(raw[self.wd_off[k]:self.wd_off[k] + 4], "little")
        u8 = lambda k: raw[self.wd_off[k]]
        return {"linkUps": u32("totalLinkUps"), "resets": u32("totalResets"),
                "rxDeadResets": u32("rxDeadResets"), "downResets": u32("downResets"),
                "attempt": u8("attempt"), "proven": u8("proven"),
                "provenAfterMs": u32("lastProvenAfterMs"), "linkUp": u8("linkUp"),
                "txKicks": self.read32(self.kicks_addr)}


def wd_layout(elf):
    """Address of g_eth_link_wd (nm) and its field offsets (compiled from the real header; the
    struct has only bool/uint8_t/uint32_t members, laid out the same on the host as on ARM)."""
    out = subprocess.run(["arm-none-eabi-nm", elf], capture_output=True, text=True, check=True).stdout
    m = re.search(r"^([0-9a-f]+) \w g_eth_link_wd$", out, re.M)
    if not m:
        raise RuntimeError("g_eth_link_wd not in %s" % elf)
    fields = ("linkUp", "proven", "attempt", "totalLinkUps", "totalResets", "rxDeadResets",
              "downResets", "lastProvenAfterMs")
    src = '#include <stdio.h>\n#include <stddef.h>\n#include "eth_link_wd.h"\nint main(void){\n'
    src += "".join('printf("%s %%zu\\n", offsetof(EthLinkWd_t, %s));\n' % (f, f) for f in fields)
    src += 'printf("_size %zu\\n", sizeof(EthLinkWd_t));return 0;}\n'
    with tempfile.TemporaryDirectory() as d:
        c, exe = os.path.join(d, "l.c"), os.path.join(d, "l")
        open(c, "w").write(src)
        subprocess.run(["cc", "-I", os.path.join(ROOT, "Core", "Inc"), c, "-o", exe], check=True)
        lay = dict((k, int(v)) for k, v in (l.split() for l in subprocess.run(
            [exe], capture_output=True, text=True, check=True).stdout.splitlines()))
    k = re.search(r"^([0-9a-f]+) \w g_eth_tx_kicks$", out, re.M)
    if not k:
        raise RuntimeError("g_eth_tx_kicks not in %s" % elf)
    return int(m.group(1), 16), lay, int(k.group(1), 16)


def ping_ok(ip):
    return subprocess.run(["ping", "-c", "1", "-W", "300", ip], stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode == 0


def wait_unreachable(ip, timeout):
    end = time.time() + timeout
    while time.time() < end:
        if not ping_ok(ip):
            return True
    return False


def time_to_ping(ip, t0, timeout):
    while time.time() - t0 < timeout:
        if ping_ok(ip):
            return time.time() - t0
        time.sleep(0.1)
    return None


SCENARIOS = ("boot", "reneg", "stuck", "rxdead")


def wait_stat(t, key, above, timeout):
    """Poll the watchdog until stats[key] > above; returns seconds waited or None."""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if t.wd_stats()[key] > above:
            return time.time() - t0
        time.sleep(0.5)
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", default="192.168.1.78")
    ap.add_argument("--elf", default=os.path.join(ROOT, "build", "Debug", "F407PLC.elf"))
    ap.add_argument("--rounds", type=int, default=5)
    ap.add_argument("--timeout", type=float, default=180.0,
                    help="max seconds to get ping back (this board: ~1 in 5 PHY resets gives a live receiver)")
    ap.add_argument("--only", choices=SCENARIOS)
    args = ap.parse_args()

    t = Target(args.elf)
    results, failures = {}, 0
    try:
        if not ping_ok(args.ip):
            print(f"PLC at {args.ip} does not answer ping: in Ethernet mode and on this LAN?")
            return 2
        scenarios = [s for s in SCENARIOS if args.only in (None, s)]
        for sc in scenarios:
            times = []
            for r in range(args.rounds):
                before = t.wd_stats()
                note, ok = "", True
                t0 = time.time()
                if sc == "boot":
                    t.reset()
                elif sc == "reneg":
                    t.mdio_write(0, BMCR_AN_RESTART)
                elif sc == "stuck":
                    t.mdio_write(0, BMCR_AN_RESTART | BMCR_LOOPBACK)
                else:
                    ffr = t.read32(MACFFR)
                    t.write32(MACFFR, ffr | MACFFR_DAIF | MACFFR_BFD)
                    t.mdio_write(0, BMCR_AN_RESTART)
                    det = wait_stat(t, "rxDeadResets", before["rxDeadResets"], 30.0)
                    t.write32(MACFFR, ffr)
                    ok = det is not None
                    note = "  receiver-dead reset %s" % ("after %.1f s" % det if det else "NEVER")
                    t0 = time.time()                       # recovery timed from the repair
                if sc != "boot" and sc != "rxdead" and not wait_unreachable(args.ip, 5.0):
                    print(f"  {sc} #{r + 1}: link never went away (MDIO write had no effect?)")
                    failures += 1
                    continue
                dt = time_to_ping(args.ip, t0, args.timeout)
                time.sleep(0.5)
                after = t.wd_stats()
                if sc == "boot":                    # the reboot zeroes the counters
                    before = {k: 0 for k in before}
                resets = after["resets"] - before["resets"]
                ok = ok and dt is not None and after["proven"] == 1
                if sc == "stuck":
                    ok = ok and after["downResets"] > before["downResets"]   # watchdog got it out
                failures += 0 if ok else 1
                times.append(dt)
                print(f"  {sc:6} #{r + 1}: {'ping back after %5.1f s' % dt if dt else 'NO PING within %.0f s' % args.timeout}"
                      f"  watchdog resets {resets} (rx-dead {after['rxDeadResets'] - before['rxDeadResets']},"
                      f" link-down {after['downResets'] - before['downResets']}),"
                      f" TX kicks {after['txKicks'] - before['txKicks']}, proven {after['provenAfterMs']} ms after link-up{note}"
                      f"  {'ok' if ok else 'FAIL'}")
            good = [x for x in times if x is not None]
            results[sc] = (len(good), len(times), max(good) if good else None,
                           sum(good) / len(good) if good else None)
    finally:
        t.close()

    print("\nscenario  recovered  mean     worst")
    for sc, (n, tot, worst, mean) in results.items():
        fmt = lambda v: "-" if v is None else "%5.1f s" % v
        print(f"{sc:9} {n}/{tot:<8} {fmt(mean):8} {fmt(worst)}")
    print("ETH LINK TEST PASSED" if failures == 0 else f"ETH LINK TEST FAILED ({failures})")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.stdout.reconfigure(line_buffering=True)
    sys.exit(main())
