from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

root = Path(__file__).resolve().parents[1]
with TemporaryDirectory(prefix="transport-motor-") as scratch:
    program = Path(scratch) / "motor_uart_host"
    subprocess.run(["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                    "-Itests/host", "-IBsp/Include", "-IApplication/inc", "-ILink",
                    "tests/motor_uart_host.c", "Bsp/Source/bsp_usart.c", "-lm", "-o", str(program)],
                   cwd=root, check=True)
    subprocess.run([str(program)], check=True)
print("PASS: motor UART backpressure, buffer lifetime, wheel/axis order and finite input")
