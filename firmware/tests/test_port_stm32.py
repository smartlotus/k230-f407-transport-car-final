"""STM32 port logic against the HAL shim (firmware/tests/c/hal_shim):
port_uart.c name parsing, rings, busy-write, error->restart; port_gpio.c name
parsing and 20 ms debounce; port_car.c estop fail-safe and the wheel-output
gate, all under the DEFAULT generated config."""
import ctypes
import unittest
from pathlib import Path

from tools import hostcc

SHIM = Path(__file__).parent / "c" / "hal_shim"
PORT = hostcc.ROOT / "firmware" / "port" / "stm32"

_lib = None
_bound = None


def bound_library():
    """port_car.c rebuilt with the three buttons bound (PE2/PE3/PE4)."""
    global _bound
    if _bound is None:
        lib = ctypes.CDLL(str(hostcc.build(
            [str(SHIM / "shim.c"),
             str(PORT / "port_uart.c"),
             str(PORT / "port_gpio.c"),
             str(PORT / "port_car.c")],
            "port_stm32_bound",
            includes=[SHIM, PORT, hostcc.ROOT / "firmware" / "core",
                      hostcc.ROOT / "firmware" / "board"] +
                     [hostcc.ROOT / "firmware" / "core" / d for d in
                      ("app", "drivers", "est", "geom", "link", "manip",
                       "mission", "motion", "nav", "radar")],
            defines=["PORT_TEST",
                     'CFG_BOARD_START_BUTTON_PIN="PE2"',
                     "CFG_BOARD_START_BUTTON_ACTIVE_LEVEL=0",
                     'CFG_BOARD_ZONE_SWITCH_PIN="PE3"',
                     "CFG_BOARD_ZONE_SWITCH_ACTIVE_LEVEL=1",
                     'CFG_BOARD_ESTOP_PIN="PE4"',
                     "CFG_BOARD_ESTOP_ACTIVE_LEVEL=0"],
            shared=True)))
        u8p = ctypes.POINTER(ctypes.c_uint8)
        lib.Shim_GpioPull.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.PortPin_Open.argtypes = [ctypes.c_char_p, ctypes.c_int]
        _bound = lib
    return _bound


def gpio_of(lib, name):
    sym = "shim_gpio_" + name[4:].lower()
    return ctypes.cast(ctypes.addressof(ctypes.c_int.in_dll(lib, sym)),
                       ctypes.c_void_p)


class _Uart(ctypes.Structure):
    _fields_ = [("Init", ctypes.c_uint32 * 7), ("Instance", ctypes.c_void_p),
                ("gState", ctypes.c_uint32), ("hdmarx", ctypes.c_void_p),
                ("hdmatx", ctypes.c_void_p)]


class _Debounce(ctypes.Structure):
    _fields_ = [("pin", ctypes.c_int), ("active_level", ctypes.c_int),
                ("stable", ctypes.c_int), ("changed_ms", ctypes.c_uint32)]


def library():
    global _lib
    if _lib is None:
        lib = ctypes.CDLL(str(hostcc.build(
            [str(SHIM / "shim.c"),
             str(PORT / "port_uart.c"),
             str(PORT / "port_gpio.c"),
             str(PORT / "port_car.c")],
            "port_stm32_test",
            includes=[SHIM, PORT, hostcc.ROOT / "firmware" / "core",
                      hostcc.ROOT / "firmware" / "board"] +
                     [hostcc.ROOT / "firmware" / "core" / d for d in
                      ("app", "drivers", "est", "geom", "link", "manip",
                       "mission", "motion", "nav", "radar")],
            defines={"PORT_TEST": "1"},
            shared=True)))
        u8p = ctypes.POINTER(ctypes.c_uint8)
        lib.Shim_FeedDma.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        lib.Shim_FeedByte.argtypes = [ctypes.c_void_p, ctypes.c_uint8]
        lib.Shim_UartError.argtypes = [ctypes.c_void_p]
        lib.Shim_TxDone.argtypes = [ctypes.c_void_p]
        lib.Shim_GpioSet.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        lib.Shim_TxLog.argtypes = [ctypes.POINTER(ctypes.c_int)]
        lib.Shim_TxLog.restype = u8p
        lib.PortUart_Open.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_uint]
        lib.PortUart_Read.argtypes = [ctypes.c_uint, u8p, ctypes.c_size_t]
        lib.PortUart_Read.restype = ctypes.c_size_t
        lib.PortUart_Write.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_size_t]
        lib.PortUart_Stats.restype = ctypes.c_void_p
        lib.PortPin_Open.argtypes = [ctypes.c_char_p, ctypes.c_int]
        lib.PortPin_DebounceRead.argtypes = [ctypes.POINTER(_Debounce), ctypes.c_uint32]
        lib.PortUart_EnableTxQueue.argtypes = [ctypes.c_uint, u8p, ctypes.c_size_t]
        lib.PortUart_Queue.argtypes = [ctypes.c_uint, ctypes.c_char_p, ctypes.c_size_t]
        _lib = lib
    return _lib


def huart(i):
    return ctypes.cast(ctypes.addressof(_Uart.in_dll(library(), "huart%d" % i)),
                       ctypes.c_void_p)


def gpio(name):       # "GPIOE" -> &shim_gpio_e (the header's macro target)
    return gpio_of(library(), name)


def stats(ch):
    ptr = library().PortUart_Stats(ch)
    if not ptr:
        return None
    v = (ctypes.c_uint32 * 5).from_address(ptr)
    return dict(zip(("rx_bytes", "tx_bytes", "rx_overruns", "errors", "restarts"), v))


def tx_log():
    lib = library()
    n = ctypes.c_int(0)
    return bytes(bytearray(lib.Shim_TxLog(ctypes.byref(n))[:n.value]))


def read(ch, n=512):
    buf = (ctypes.c_uint8 * n)()
    got = library().PortUart_Read(ch, buf, n)
    return bytes(bytearray(buf[:got]))


class TestUartNames(unittest.TestCase):
    def test_name_parsing(self):
        lib = library()
        for i, name in enumerate(("USART1", "USART2", "USART3", "USART6", "UART4")):
            self.assertEqual(lib.PortUart_Open(i, name.encode(), 115200), 1, name)
        for bad in (b"usart1", b"Usart1", b"USART4", b"USART5", b"UART6", b"",
                    b"USART1 "):
            self.assertEqual(lib.PortUart_Open(0, bad, 115200), 0, bad)
        self.assertEqual(lib.PortUart_Open(9, b"USART1", 115200), 0)

    def test_dma_ring_and_wrap(self):
        lib = library()
        self.assertEqual(lib.PortUart_Open(0, b"USART1", 115200), 1)
        h = huart(1)
        data = bytes((i % 251) for i in range(400))
        lib.Shim_FeedDma(h, data, 400)
        self.assertEqual(read(0, 300), data[:300])
        lib.Shim_FeedDma(h, data[300:], 100)
        # 100 unread from feed 1 (300-399) then the new 100 (400-499)
        self.assertEqual(read(0, 400), data[300:] + data[300:])

    def test_port_owned_tx_dma_parent_link(self):
        """UART4/5/6 TX DMA must carry hdma->Parent = huart: HAL's DMA
        callbacks dereference it. A missing link fails Transmit (shim)."""
        lib = library()
        for name in (b"UART4", b"UART5", b"USART6"):
            lib.Shim_TxLogClear()
            self.assertEqual(lib.PortUart_Open(0, name, 115200), 1, name)
            self.assertEqual(lib.PortUart_Write(0, b"xy", 2), 1, name)
            self.assertEqual(tx_log(), b"xy", name)

    def test_irq_ring_overflow(self):
        lib = library()
        self.assertEqual(lib.PortUart_Open(0, b"USART6", 115200), 1)
        h = huart(6)
        for i in range(600):                       # ring holds 512 - 1 usable
            lib.Shim_FeedByte(h, i & 0xFF)
        self.assertGreater(stats(0)["rx_overruns"], 0)
        self.assertEqual(len(read(0, 600)), 511)
        self.assertGreaterEqual(stats(0)["rx_bytes"], 511)

    def test_write_refused_while_busy(self):
        lib = library()
        self.assertEqual(lib.PortUart_Open(0, b"USART1", 115200), 1)
        h = huart(1)
        self.assertEqual(lib.PortUart_Write(0, b"abc", 3), 1)
        self.assertEqual(lib.PortUart_Write(0, b"def", 3), 0)   # still in flight
        lib.Shim_TxDone(h)
        self.assertEqual(lib.PortUart_Write(0, b"def", 3), 1)
        self.assertEqual(stats(0)["tx_bytes"], 6)

    def test_error_restarts_after_20ms(self):
        lib = library()
        lib.Shim_SetTick(1000)
        self.assertEqual(lib.PortUart_Open(0, b"USART2", 115200), 1)
        lib.Shim_UartError(huart(2))
        self.assertEqual(lib.PortUart_Failed(0), 1)
        lib.PortUart_Tick(0, 1015)                        # <20 ms: no restart yet
        self.assertEqual(lib.PortUart_Failed(0), 1)
        lib.PortUart_Tick(0, 1020)                        # 20 ms: restart
        self.assertEqual(lib.PortUart_Failed(0), 0)
        st = stats(0)
        self.assertEqual(st["errors"], 1)
        self.assertGreaterEqual(st["restarts"], 2)        # open + recovery


class TestGpio(unittest.TestCase):
    def test_pin_names(self):
        lib = library()
        self.assertGreaterEqual(lib.PortPin_Open(b"PE3", 0), 0)
        for bad in (b"pe3", b"PE", b"PE16", b"PZ3", b"PEx", b"3"):
            self.assertEqual(lib.PortPin_Open(bad, 0), -1, bad)

    def test_debounce_20ms(self):
        lib = library()
        pin = lib.PortPin_Open(b"PE2", 0)
        d = _Debounce(pin, 1, 0, 0)
        e = gpio("GPIOE")
        self.assertEqual(lib.PortPin_DebounceRead(ctypes.byref(d), 5), 0)
        lib.Shim_GpioSet(e, 2, 1)                        # raw goes high at t=10
        self.assertEqual(lib.PortPin_DebounceRead(ctypes.byref(d), 10), 0)
        self.assertEqual(lib.PortPin_DebounceRead(ctypes.byref(d), 29), 0)
        self.assertEqual(lib.PortPin_DebounceRead(ctypes.byref(d), 30), 1)  # held 20 ms
        lib.Shim_GpioSet(e, 2, 0)                        # glitch low for 10 ms
        self.assertEqual(lib.PortPin_DebounceRead(ctypes.byref(d), 40), 1)
        lib.Shim_GpioSet(e, 2, 1)
        self.assertEqual(lib.PortPin_DebounceRead(ctypes.byref(d), 50), 1)


class TestPortCar(unittest.TestCase):
    """Default generated config: everything unbound except the idea of it."""

    def test_estop_fail_safe_unbound(self):
        self.assertEqual(library().PortCar_TestEstopActive(), 1)

    def test_no_byte_on_wheel_uart_when_output_0(self):
        lib = library()
        wheel_ch = lib.PortCar_TestWheelChannel()
        self.assertEqual(lib.PortUart_Open(wheel_ch, b"USART1", 115200), 1)
        lib.Shim_TxLogClear()
        rpm = (ctypes.c_float * 4)(30.0, 30.0, 30.0, 30.0)
        for _ in range(1000):
            self.assertEqual(lib.PortCar_TestWheelsSetRpm(rpm), 0)
            lib.PortUart_Tick(wheel_ch, lib.HAL_GetTick())
        self.assertEqual(tx_log(), b"")
        self.assertEqual(stats(wheel_ch)["tx_bytes"], 0)


class TestTxQueue(unittest.TestCase):
    def _open(self, qcap):
        lib = library()
        lib.PortUart_Open(1, b"USART1", 115200)
        buf = (ctypes.c_uint8 * qcap)()
        self.assertEqual(lib.PortUart_EnableTxQueue(1, buf, qcap), 1)
        return lib, buf

    def _drain(self, h, rounds=64):
        lib = library()
        for _ in range(rounds):                    # each TxDone frees one chunk
            lib.Shim_TxDone(h)

    def test_big_block_in_order(self):
        lib, _buf = self._open(4096)
        lib.Shim_TxLogClear()
        h = huart(1)
        block = bytes((i % 256) for i in range(4000))
        self.assertEqual(lib.PortUart_Queue(1, block, len(block)), 1)
        self._drain(h)
        self.assertEqual(tx_log(), block)
        self.assertEqual(stats(1)["tx_bytes"], 4000)

    def test_refused_whole_and_refill(self):
        lib, _buf = self._open(1024)
        lib.Shim_TxLogClear()
        h = huart(1)
        self.assertEqual(lib.PortUart_Queue(1, b"x" * 2000, 2000), 0)   # > cap
        self.assertEqual(tx_log(), b"")
        lib.PortUart_Write(1, b"go", 2)          # UART busy: the queue must hold
        self.assertEqual(lib.PortUart_Queue(1, b"a" * 600, 600), 1)
        self.assertEqual(lib.PortUart_Queue(1, b"b" * 600, 600), 0)     # 424 free only
        self._drain(h)
        self.assertEqual(tx_log(), b"go" + b"a" * 600)                  # none of b's
        self.assertEqual(lib.PortUart_Queue(1, b"b" * 600, 600), 1)
        self._drain(h)
        self.assertEqual(tx_log(), b"go" + b"a" * 600 + b"b" * 600)

    def test_queue_wraps(self):
        lib, _buf = self._open(1024)
        lib.Shim_TxLogClear()
        h = huart(1)
        self.assertEqual(lib.PortUart_Queue(1, b"p" * 700, 700), 1)
        self._drain(h)
        q2 = bytes((i % 97) for i in range(700))                        # head nears cap
        self.assertEqual(lib.PortUart_Queue(1, q2, 700), 1)
        self._drain(h)
        self.assertEqual(tx_log(), b"p" * 700 + q2)


class TestTxQueueIsrSafety(unittest.TestCase):
    def test_irq_nesting_balanced(self):
        lib = library()
        lib.PortUart_Open(1, b"USART1", 115200)
        buf = (ctypes.c_uint8 * 1024)()
        lib.PortUart_EnableTxQueue(1, buf, 1024)
        lib.PortUart_Queue(1, b"a" * 600, 600)
        for _ in range(10):
            lib.Shim_TxDone(huart(1))
        self.assertEqual(lib.Shim_IrqNesting(), 0)

    def test_reentrant_txdone_200_blocks(self):
        """The TX-complete ISR fires inside Transmit (inside the task's pump):
        200 random-size blocks must still leave whole, in order, none twice."""
        import random
        lib = library()
        lib.PortUart_Open(1, b"USART1", 115200)
        buf = (ctypes.c_uint8 * 4096)()
        lib.PortUart_EnableTxQueue(1, buf, 4096)
        lib.Shim_TxLogClear()
        lib.Shim_TxReenter(1 << 20)          # every Transmit nests its callback
        h = huart(1)
        rng = random.Random(7)
        expected = bytearray()
        for _ in range(200):
            n = rng.randint(1, 280)   # stays inside the shim 64 KB tx log
            block = bytes(rng.randrange(256) for _ in range(n))
            while not lib.PortUart_Queue(1, block, n):
                lib.Shim_TxDone(h)          # queue full: drain once, retry
            expected += block
            for _ in range(4):
                lib.Shim_TxDone(h)          # drain aggressively between blocks
        for _ in range(64):
            lib.Shim_TxDone(h)
        lib.Shim_TxReenter(0)
        self.assertEqual(tx_log(), bytes(expected))
        self.assertEqual(lib.Shim_IrqNesting(), 0)


class TestBoundPins(unittest.TestCase):
    def test_pull_selection(self):
        lib = bound_library()
        lib.PortCar_TestOpenButtons()
        # start active=0 -> pulled DOWN? inactive is 1: pull UP. zone active=1 ->
        # pull DOWN. estop active=0 -> pull DOWN (floating reads active).
        self.assertEqual(lib.Shim_GpioPull(gpio_of(lib, "GPIOE"), 2), 1)   # UP
        self.assertEqual(lib.Shim_GpioPull(gpio_of(lib, "GPIOE"), 3), 2)   # DOWN
        self.assertEqual(lib.Shim_GpioPull(gpio_of(lib, "GPIOE"), 4), 2)   # DOWN


class TestSourceHygiene(unittest.TestCase):
    KEYWORDS = set("""auto break case char const continue default do double else
        enum extern float for goto if int long register restrict return short
        signed sizeof static struct switch typedef union unsigned void volatile
        while _Atomic _Bool _Complex _Generic _Imaginary _Noreturn
        _Static_assert _Thread_local""".split())

    def test_no_keyword_macro_names(self):
        roots = [hostcc.ROOT / "firmware" / d for d in
                 ("core", "board", "host", "tests/c")]
        roots.append(hostcc.ROOT / "firmware" / "port" / "stm32")
        bad = []
        for root in roots:
            for src in sorted(root.rglob("*.[ch]")):
                if "cube" in src.parts or "legacy" in src.parts:
                    continue
                for ln, line in enumerate(src.read_text().splitlines(), 1):
                    stripped = line.strip()
                    if not stripped.startswith("#define"):
                        continue
                    parts = stripped.split()
                    if len(parts) > 1 and parts[1].split("(")[0] in self.KEYWORDS:
                        bad.append("%s:%d %s" % (src, ln, stripped))
        self.assertEqual(bad, [])


if __name__ == "__main__":
    unittest.main()
