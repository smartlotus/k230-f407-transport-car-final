"""zdt_probe and imu_probe over real pyserial ports (pty pairs), device models on the other end."""
import os, pty, sys, threading, time, subprocess, select, tty
sys.path.insert(0, '.'); sys.path.insert(0, 'k230'); sys.path.insert(0, 'host/tests')
from host.sim.kin.zdt_client import ZdtMotors
from host.sim.kin import imu_client

def pair():
    m, s = pty.openpty(); tty.setraw(m); tty.setraw(s); return m, os.ttyname(s)

def run(args, timeout=60):
    r = subprocess.run([sys.executable, "-B", "-m"] + args, capture_output=True, text=True, timeout=timeout)
    return r.returncode, r.stdout, r.stderr

# --- motor bus model behind a pty
master, name = pair()
motors = ZdtMotors(now_us=0.0)
stop = [False]
def serve_motors():
    t0 = time.monotonic()
    while not stop[0]:
        r, _, _ = select.select([master], [], [], 0.0005)
        now = (time.monotonic() - t0) * 1e6
        if r:
            motors.feed(os.read(master, 4096), now)
        motors.advance(now)
        out = motors.poll(now)
        if out:
            os.write(master, out)
threading.Thread(target=serve_motors, daemon=True).start()
for label, args in (("scan", ["scan", "--addresses", "1-5"]), ("watch", ["watch", "--addresses", "1-4", "--seconds", "2"]),
                    ("jog refused", ["jog", "--address", "1", "--rpm", "30", "--seconds", "1"]),
                    ("jog", ["jog", "--address", "2", "--rpm", "30", "--seconds", "1", "--i-am-present"]),
                    ("drive", ["drive", "--rpm", "30", "--seconds", "2", "--i-am-present"])):
    code, out, err = run(["host.tools.zdt_probe", "--port", name, "--out", "/tmp/pty-zdt-%s.txt" % label.split()[0]] + args)
    print("== zdt_probe", label, "exit", code)
    print("   " + "\n   ".join((out + err).strip().splitlines()[-7:]))
print("motor rpm after drive:", [motors.rpm(i) for i in range(4)])
stop[0] = True

# --- IMU stream behind a pty: 100 Hz groups, yaw rate 0.5 rad/s for the --turn style check
master2, name2 = pair()
stop2 = [False]
def serve_imu():
    while not stop2[0]:
        os.write(master2, imu_client.accel_frame(0.0, 0.0, 9.80665) + imu_client.gyro_frame(0.0, 0.0, 0.0) + imu_client.angle_frame(0.0, 0.0, 10.0))
        time.sleep(0.01)
threading.Thread(target=serve_imu, daemon=True).start()
code, out, err = run(["host.tools.imu_probe", "--port", name2, "--baud", "115200", "--seconds", "3", "--out", "/tmp/pty-imu.bin"])
print("== imu_probe exit", code); print("   " + "\n   ".join((out + err).strip().splitlines()[-9:]))
stop2[0] = True
