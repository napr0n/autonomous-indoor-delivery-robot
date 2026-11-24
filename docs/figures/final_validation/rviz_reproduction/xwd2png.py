"""Convert a TrueColor ZPixmap XWD (from `xwd -id`) to PNG. Usage: xwd2png.py in.xwd out.png"""
import struct, sys
import numpy as np
from PIL import Image
data = open(sys.argv[1], 'rb').read()
f = struct.unpack('>25I', data[:100])
(hsize, ver, fmt, depth, w, h, xoff, byte_order, bunit, border, bpad, bpp, bpl, vclass,
 rmask, gmask, bmask, bprgb, cmap_entries, ncolors) = f[:20]
assert ver == 7 and fmt == 2 and bpp in (24, 32), (ver, fmt, bpp)
off = hsize + ncolors * 12
raw = np.frombuffer(data[off:off + h * bpl], dtype=np.uint8).reshape(h, bpl)
nb = 4 if bpl >= 4 * w else bpp // 8   # stride from bytes_per_line
b = raw[:, :w * nb].reshape(h, w, nb).astype(np.uint32)
order = range(nb) if byte_order == 0 else range(nb - 1, -1, -1)   # LSB first when byte_order == 0
px = sum(b[:, :, i] << (8 * k) for k, i in enumerate(order))
def chan(mask):
    shift = (mask & -mask).bit_length() - 1
    return ((px & mask) >> shift).astype(np.uint8)
Image.fromarray(np.dstack([chan(rmask), chan(gmask), chan(bmask)])).save(sys.argv[2])
print(sys.argv[2], w, h)
