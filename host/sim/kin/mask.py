"""Official field mask: stdlib PNG decode and the N-frame mapping.

assets/field/field_mask.png is 800x800 8-bit grayscale, non-interlaced, with an
80 px white margin on every side. The 2400 mm field occupies the central
640 px at 3.75 mm/px. N frame (config/core map frame): origin at the image's
top-right corner, +X left, +Y down, mm.
"""
import struct
import zlib
from pathlib import Path

PX_MM = 3.75
MARGIN_PX = 80
SIZE_PX = 800
FIELD_MM = 2400.0

GRAY, YELLOW, STATION, START, RING, OUTSIDE = 0, 1, 2, 3, 6, 255
ALLOWED = frozenset({GRAY, START})

ROOT = Path(__file__).resolve().parents[3]
DEFAULT_PATH = ROOT / "assets" / "field" / "field_mask.png"


def _paeth(a, b, c):
    p = a + b - c
    pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
    if pa <= pb and pa <= pc:
        return a
    return b if pb <= pc else c


def decode_png_gray(data):
    """Decode an 8-bit grayscale non-interlaced PNG to (width, height, pixels).

    pixels is a flat bytes-like list of row-major samples. Raises ValueError on
    anything outside that contract.
    """
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("not a PNG file")
    pos = 8
    width = height = bit_depth = color_type = interlace = None
    idat = bytearray()
    while pos + 8 <= len(data):
        (length,) = struct.unpack(">I", data[pos:pos + 4])
        ctype = data[pos + 4:pos + 8]
        body = data[pos + 8:pos + 8 + length]
        if ctype == b"IHDR":
            width, height, bit_depth, color_type, _comp, _filt, interlace = \
                struct.unpack(">IIBBBBB", body)
        elif ctype == b"IDAT":
            idat += body
        elif ctype == b"IEND":
            break
        pos += 12 + length
    if width is None:
        raise ValueError("PNG has no IHDR")
    if bit_depth != 8 or color_type != 0 or interlace != 0:
        raise ValueError("only 8-bit grayscale non-interlaced PNG is supported")
    raw = zlib.decompress(bytes(idat))
    stride = width
    expect = height * (stride + 1)
    if len(raw) != expect:
        raise ValueError("PNG scanline data has wrong length")
    out = bytearray(height * stride)
    prev = bytearray(stride)
    src = 0
    for row in range(height):
        ftype = raw[src]
        src += 1
        line = bytearray(raw[src:src + stride])
        src += stride
        if ftype == 0:
            pass
        elif ftype == 1:
            for i in range(1, stride):
                line[i] = (line[i] + line[i - 1]) & 0xFF
        elif ftype == 2:
            for i in range(stride):
                line[i] = (line[i] + prev[i]) & 0xFF
        elif ftype == 3:
            for i in range(stride):
                left = line[i - 1] if i else 0
                line[i] = (line[i] + ((left + prev[i]) >> 1)) & 0xFF
        elif ftype == 4:
            for i in range(stride):
                left = line[i - 1] if i else 0
                up_left = prev[i - 1] if i else 0
                line[i] = (line[i] + _paeth(left, prev[i], up_left)) & 0xFF
        else:
            raise ValueError("unknown PNG row filter %d" % ftype)
        out[row * stride:(row + 1) * stride] = line
        prev = line
    return width, height, bytes(out)


def _field_size_mm():
    from host.tools.gen_config import load as _load_config
    node = _load_config()
    for key in ("field", "size_mm"):
        node = node[key]
    return float(node["value"])


class FieldMask:
    def __init__(self, width, height, pixels):
        if width != SIZE_PX or height != SIZE_PX:
            raise ValueError("field mask must be %dx%d, got %dx%d"
                             % (SIZE_PX, SIZE_PX, width, height))
        self.width = width
        self.height = height
        self.pixels = pixels

    @classmethod
    def load(cls, path=None):
        path = Path(path) if path else DEFAULT_PATH
        width, height, pixels = decode_png_gray(path.read_bytes())
        if (SIZE_PX - 2 * MARGIN_PX) * PX_MM != _field_size_mm():
            raise ValueError("mask pixel scale does not match field.size_mm")
        return cls(width, height, pixels)

    def klass(self, x_mm, y_mm):
        import math
        col = MARGIN_PX + math.floor((FIELD_MM - x_mm) / PX_MM)
        row = MARGIN_PX + math.floor(y_mm / PX_MM)
        if col < 0 or col >= self.width or row < 0 or row >= self.height:
            return OUTSIDE
        return self.pixels[row * self.width + col]

    def pixel_center(self, col, row):
        return (FIELD_MM - (col - MARGIN_PX + 0.5) * PX_MM,
                (row - MARGIN_PX + 0.5) * PX_MM)

    def histogram(self):
        counts = {}
        for value in self.pixels:
            counts[value] = counts.get(value, 0) + 1
        return counts

    @staticmethod
    def _group(klass):
        if klass == YELLOW:
            return "yellow"
        if klass in (STATION, RING):
            return "station"
        return "outside"

    def forbidden_rects(self):
        """Forbidden pixels merged into axis-aligned N-mm rectangles.

        Per row, forbidden pixels are grouped (yellow / station(2+6) / outside)
        into column runs; rows with identical run sets per group merge
        vertically. Union area equals forbidden pixel count * PX_MM^2.
        """
        groups = ("yellow", "station", "outside")
        open_runs = {}   # (group, c0, c1) -> [r0, r1, merged]
        # Track per-row run signatures so only identical rows merge.
        row_runs = []
        for row in range(self.height):
            base = row * self.width
            runs = {g: [] for g in groups}
            col = 0
            while col < self.width:
                klass = self.pixels[base + col]
                if klass in ALLOWED:
                    col += 1
                    continue
                group = self._group(klass)
                c0 = col
                while col < self.width and self._group(self.pixels[base + col]) == group \
                        and self.pixels[base + col] not in ALLOWED:
                    col += 1
                runs[group].append((c0, col))
            row_runs.append(runs)
        rects = []
        active = {}  # (group, c0, c1) -> rect index being extended
        for row, runs in enumerate(row_runs):
            seen = set()
            for group in groups:
                for c0, c1 in runs[group]:
                    key = (group, c0, c1)
                    seen.add(key)
                    if key in active:
                        rects[active[key]][1] = row + 1
                    else:
                        active[key] = len(rects)
                        rects.append([row, row + 1, c0, c1, group])
            for key in [k for k in active if k not in seen]:
                del active[key]
        # Convert pixel runs to N-mm rectangles.
        out = []
        for r0, r1, c0, c1, group in rects:
            x0 = FIELD_MM - (c1 - MARGIN_PX) * PX_MM
            x1 = FIELD_MM - (c0 - MARGIN_PX) * PX_MM
            y0 = (r0 - MARGIN_PX) * PX_MM
            y1 = (r1 - MARGIN_PX) * PX_MM
            out.append((x0, y0, x1, y1, group))
        return out
