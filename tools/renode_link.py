"""Drive a headless Renode from Python on any OS: the monitor socket (time stepping, register reads) and the CAN gateway socket.
This is the core of the Phase 1 bridge: it contains no SocketCAN, so it works on Windows.

    with Renode(renode_exe, root, setup_resc_text, mon_port=5000) as rn:
        rn.run_for(0.001); rn.read_u32(0x20000038)
        can = CanGatewayClient(5555); can.inject(0x100, bytes(8)); frames = can.drain()
"""
import os, re, socket, subprocess, sys, time
from pathlib import Path

PROMPT = re.compile(rb"\((?!monitor\))[^)\r\n]+\) $")   # "(stm32h747) " once a machine exists


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Renode:
    def __init__(self, renode_exe, root, setup_text, mon_port=None, log_name="renode_link.log", boot_timeout=120):
        self.root = Path(root)
        self.port = mon_port or free_port()
        build = self.root / "build"
        build.mkdir(exist_ok=True)
        self.resc = build / f"link_{self.port}.resc"
        self.resc.write_text(setup_text, encoding="utf-8")
        self.log_path = build / log_name
        self._log = open(self.log_path, "w", encoding="utf-8", errors="replace")
        env = dict(os.environ, DOTNET_SYSTEM_GLOBALIZATION_INVARIANT="1")
        self.proc = subprocess.Popen(
            [str(renode_exe), "--disable-gui", "--plain", "--port", str(self.port), "-e", f"include @{self.resc.relative_to(self.root).as_posix()}"],
            cwd=self.root, stdin=subprocess.DEVNULL, stdout=self._log, stderr=subprocess.STDOUT, env=env)
        self.sock = self._connect(boot_timeout)
        self._buf = b""
        self.cmd('echo "@@READY"', timeout=boot_timeout)      # returns once the setup script has finished

    def _connect(self, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.proc.poll() is not None:
                raise RuntimeError(f"Renode exited early (code {self.proc.returncode}); see {self.log_path}")
            try:
                s = socket.create_connection(("127.0.0.1", self.port), timeout=2)
                s.settimeout(None)
                return s
            except OSError:
                time.sleep(0.3)
        raise RuntimeError(f"could not connect to the Renode monitor on port {self.port}; see {self.log_path}")

    def cmd(self, text, timeout=300):
        """Send one monitor command, return its output (without the echo and the prompt)."""
        self.sock.sendall(text.encode() + b"\n")
        buf = self._buf
        self.sock.settimeout(timeout)
        while True:
            m = PROMPT.search(buf)
            if m and (text.encode() in buf[:m.start()] or text.startswith("quit")) and buf.endswith(b"\x20"):
                break
            chunk = self.sock.recv(65536)
            if not chunk:
                raise RuntimeError(f"Renode closed the monitor connection; see {self.log_path}")
            buf += chunk
        self._buf = b""
        out = re.sub(rb"\xff[\xfb-\xfe].", b"", buf[:m.start()]).decode("utf-8", "replace")
        out = out.replace("\r", "")
        lines = out.split("\n")
        # drop the echoed command line(s)
        while lines and lines[0].strip() == "" or (lines and text in lines[0]):
            lines.pop(0)
        return "\n".join(l for l in lines if l.strip() != "" or False).strip()

    def run_for(self, seconds):
        self.cmd(f'emulation RunFor "{seconds}"')

    def run_for_us(self, n):
        self.cmd(f'emulation RunFor "{n/1e6:.6f}"')

    def read_u32(self, addr):
        out = self.cmd(f"sysbus ReadDoubleWord 0x{addr:08x}")
        m = re.search(r"0x([0-9A-Fa-f]{8})", out)
        if not m:
            raise RuntimeError(f"unexpected reply to ReadDoubleWord: {out!r}")
        return int(m.group(1), 16)

    def close(self):
        try:
            self.sock.sendall(b"quit\n")
        except OSError:
            pass
        try:
            self.proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        self._log.close()

    def __enter__(self):
        return self

    def __exit__(self, *a):
        self.close()


class CanGatewayClient:
    """Plain-text TCP client for platform/CanGateway.cs (see the header of that file for the protocol)."""

    def __init__(self, port, timeout=30):
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=timeout)
        self.f = self.sock.makefile("rw", encoding="ascii", newline="\n")

    def _req(self, line):
        self.f.write(line + "\n")
        self.f.flush()
        return self.f.readline().strip()

    def inject(self, can_id, data=b"", extended=False):
        r = self._req(f"INJ {can_id:X} {1 if extended else 0} {bytes(data).hex()}")
        if r != "OK":
            raise RuntimeError(f"gateway refused the frame: {r}")

    def drain(self):
        """Frames the firmware sent since the last call: list of (virtual_time_us, can_id, extended, data_bytes)."""
        head = self._req("DRAIN")
        n = int(head.split()[1])
        frames = []
        for _ in range(n):
            parts = self.f.readline().split()           # F <t_us> <id_hex> <ext> <data_hex>
            frames.append((int(parts[1]), int(parts[2], 16), parts[3] == "1", bytes.fromhex(parts[4]) if len(parts) > 4 else b""))
        return frames

    # ---- lock-step mode (see the SYNC command in platform/CanGateway.cs) -------------------------------------------
    def sync_start(self, period_us):
        """Ask the gateway to pause the emulation every period_us of virtual time. Then start Renode with the monitor command 'start'."""
        r = self._req(f"SYNC {int(period_us)}")
        if r != "OK":
            raise RuntimeError(f"gateway refused lock-step mode: {r}")

    def sync_tick(self):
        """Block until the next tick: returns (virtual_time_us, frames sent by the firmware since the previous tick)."""
        head = self.f.readline().split()                    # TICK <t_us> <n>
        if len(head) != 3 or head[0] != "TICK":
            raise RuntimeError(f"unexpected lock-step message: {head}")
        frames = []
        for _ in range(int(head[2])):
            parts = self.f.readline().split()
            frames.append((int(parts[1]), int(parts[2], 16), parts[3] == "1", bytes.fromhex(parts[4]) if len(parts) > 4 else b""))
        return int(head[1]), frames

    def sync_go(self, inject=()):
        """Deliver frames (can_id, data, extended) to the machine at this tick and let it run to the next tick."""
        out = "".join(f"INJ {i:X} {1 if e else 0} {bytes(d).hex()}\n" for i, d, e in inject) + "GO\n"
        self.f.write(out)
        self.f.flush()

    def sync_stop(self):
        self.f.write("STOP\n")
        self.f.flush()
        r = self.f.readline().strip()
        if r != "OK":
            raise RuntimeError(f"unexpected reply to STOP: {r}")

    def close(self):
        try:
            self._req("QUIT")
        except OSError:
            pass
        self.sock.close()
