"""End-to-end check of radar_probe over a real pyserial port: a pty pair with the device model on the other end."""
import os, pty, sys, threading, time, subprocess, select, tty
sys.path.insert(0, '.'); sys.path.insert(0, 'k230')
from host.sim.kin.radar_peer import RadarPeer
master, slave = pty.openpty()
tty.setraw(master); tty.setraw(slave)
name = os.ttyname(slave)
peer = RadarPeer(grids=[3, 7], scan_ms=1400)
stop = False
def serve():
    t0 = time.monotonic()
    while not stop:
        r, _, _ = select.select([master], [], [], 0.002)
        if r:
            peer.feed(os.read(master, 4096))
        out = peer.poll(int((time.monotonic() - t0) * 1000))
        if out:
            os.write(master, bytes(out))
threading.Thread(target=serve, daemon=True).start()
res = subprocess.run([sys.executable, "-B", "-m", "host.tools.radar_probe", "--port", name, "--zone", "1", "--scans", "2",
                      "--idle-s", "3", "--timeout-s", "20", "--out", "/tmp/pty-radar.txt"], capture_output=True, text=True, timeout=120)
stop = True
print("exit", res.returncode)
print("\n".join(res.stdout.splitlines()[-22:]))
print(res.stderr[-600:])
