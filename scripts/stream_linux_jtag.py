#!/usr/bin/env python3
"""Live streaming JTAG console + telemetry reader for ZynqOoO-LinuxSoC on HLT-ZYNQ_ZERO.
Uses a single persistent OpenOCD TCL socket for high-speed zero-drop streaming of the
2 KiB RAMB18E1 UART TX ring buffer while Linux 6.12 boots & runs benchmarks over PS7 S_AXI_ACP!
"""
import argparse, os, select, socket, subprocess, sys, termios, time

BASE_CFG = (
    "adapter driver ftdi; ftdi vid_pid 0x0403 0x6014; ftdi channel 0; "
    "ftdi layout_init 0x0008 0x000b; transport select jtag; adapter speed 15000; "
    "jtag newtap zynq pl  -irlen 6 -ircapture 0x1 -irmask 0x3f -expected-id 0x13722093; "
    "jtag newtap zynq cpu -irlen 4 -ircapture 0x1 -irmask 0xf -expected-id 0x4ba00477; "
    "tcl_port 6666; telnet_port disabled; gdb_port disabled; "
    "init; irscan zynq.pl 0x02;"
)

def uboot_inv_pl310(tty="/dev/ttyUSB1"):
    fd = os.open(tty, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[4] = attrs[5] = termios.B115200
    attrs[0] = attrs[1] = attrs[3] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    for cmd in ["mw.l f8f02100 0", "mw.l f8f0277c ff", "mw.l f8f02730 0", "mw.l f8f02100 1"]:
        os.write(fd, (cmd + "\r").encode())
        time.sleep(0.05)
    time.sleep(0.1)
    while select.select([fd], [], [], 0.05)[0]:
        os.read(fd, 4096)
    os.close(fd)

class OcdTcl:
    def __init__(self):
        self.proc = subprocess.Popen(
            ["openocd", "-c", BASE_CFG],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        for _ in range(50):
            try:
                self.sock = socket.create_connection(("127.0.0.1", 6666), timeout=2.0)
                break
            except OSError:
                time.sleep(0.05)
        else:
            self.proc.kill()
            raise RuntimeError("Could not connect to OpenOCD TCL port 6666")

    def cmd(self, s):
        self.sock.sendall(s.encode() + b"\x1a")
        buf = b""
        while b"\x1a" not in buf:
            buf += self.sock.recv(65536)
        return buf.split(b"\x1a")[0].decode("latin1").strip()

    def close(self):
        try:
            self.cmd("shutdown")
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass
        self.proc.wait(timeout=3)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--timeout", type=float, default=20.0)
    ap.add_argument("--inv-pl310", action="store_true")
    ap.add_argument("--no-reset", action="store_true")
    args = ap.parse_args()

    if args.inv_pl310:
        uboot_inv_pl310()

    ocd = OcdTcl()
    try:
        # Check ID
        ocd.cmd("drscan zynq.pl 32 0x00000000")
        magic = int(ocd.cmd("drscan zynq.pl 32 0x0000F000"), 16)
        cafe  = int(ocd.cmd("drscan zynq.pl 32 0x00001000"), 16)
        print(f"[JTAG] MAGIC=0x{magic:08x} CHECK=0x{cafe:08x}", flush=True)
        if not args.no_reset:
            # Clear UART & telemetry while holding RV32 in reset, then release RV32!
            ocd.cmd("drscan zynq.pl 32 0x00020000")
            time.sleep(0.01)
            ocd.cmd("drscan zynq.pl 32 0x00011000")

        rd_ptr = 0
        t0 = time.time()
        last_rx = t0
        exited = 0
        while time.time() - t0 < args.timeout:
            st = int(ocd.cmd(f"drscan zynq.pl 32 0x{(0x00011000 | (rd_ptr & 0x7FF)):08x}"), 16)
            tx_cnt = (st >> 8) & 0xFFFF
            exited = (st >> 30) & 1
            # Handle 16-bit counter wrap cleanly
            avail = (tx_cnt - (rd_ptr & 0xFFFF)) & 0xFFFF
            if avail > 0:
                if avail > 2048:
                    sys.stdout.write(f"\n[WARN: ring wrap dropped {avail - 2048}B]\n")
                    rd_ptr = (tx_cnt - 2048) & 0xFFFF
                    avail = 2048
                # Burst-read up to 512 bytes in a single OpenOCD TCL roundtrip!
                chunk = min(avail, 512)
                tcl = f"drscan zynq.pl 32 0x{(0x00011000 | (rd_ptr & 0x7FF)):08x}; set out {{}}; "
                for i in range(chunk):
                    nxt = (rd_ptr + i + 1) & 0x7FF
                    tcl += f"set w [drscan zynq.pl 32 0x{(0x00011000 | nxt):08x}]; append out [string range $w 6 7]; "
                tcl += "return $out"
                hx = ocd.cmd(tcl)
                sys.stdout.write(bytes.fromhex(hx).decode("latin1", errors="replace"))
                sys.stdout.flush()
                rd_ptr = (rd_ptr + chunk) & 0xFFFF
                last_rx = time.time()
            else:
                if exited:
                    break
                time.sleep(0.001)

        # Read final telemetry
        sels = [1, 2, 3, 4, 5, 10, 11, 12, 13, 14]
        ocd.cmd(f"drscan zynq.pl 32 0x{(0x00010000 | (sels[0]<<12)):08x}")
        v = {}
        for i, nxt in enumerate(sels[1:] + [sels[0]]):
            v[sels[i]] = int(ocd.cmd(f"drscan zynq.pl 32 0x{(0x00010000 | (nxt<<12)):08x}"), 16)
        mcyc = (v[3] << 32) | v[2]
        mins = (v[5] << 32) | v[4]
        ipc = mins / mcyc if mcyc else 0.0
        print(f"\n[DONE] t={time.time()-t0:.2f}s exit={(v[1]>>30)&1} pass={(v[1]>>31)&1} exit_code=0x{v[10]:08x} "
              f"pc=0x{v[11]:08x} mcyc={mcyc:,} mins={mins:,} ipc={ipc:.4f} acp_ar={v[12]:,} acp_aw={v[13]:,} axi=0x{v[14]:08x}", flush=True)
    finally:
        ocd.close()

if __name__ == "__main__":
    main()
