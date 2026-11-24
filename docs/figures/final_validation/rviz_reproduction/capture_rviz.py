"""Capture an RViz window on XWayland :0. Usage: capture_rviz.py <title-substring> <out.png>
xwd of the toplevel returns the OpenGL subwindow in a different pixel layout under XWayland,
so the GL child is captured separately and pasted at its offset into the toplevel image."""
import os, re, subprocess, sys, tempfile, importlib.util
from PIL import Image
env = dict(os.environ, DISPLAY=':0')
tree = subprocess.run(['xwininfo', '-root', '-tree'], env=env, capture_output=True, text=True).stdout
top = next(l.split()[0] for l in tree.splitlines() if sys.argv[1] in l and '- RViz' in l)
sub = subprocess.run(['xwininfo', '-id', top, '-tree'], env=env, capture_output=True, text=True).stdout
m = re.search(r'(0x[0-9a-f]+) "rviz2": \("rviz2" "rviz2"\)\s+(\d+)x(\d+)\+(-?\d+)\+(-?\d+)', sub)
child, cw, ch, cx, cy = m.group(1), *map(int, m.groups()[1:])
conv = os.path.join(os.path.dirname(__file__), 'xwd2png.py')
def grab(wid):
    x = tempfile.NamedTemporaryFile(suffix='.xwd', delete=False).name; p = x[:-4] + '.png'
    with open(x, 'wb') as f: subprocess.run(['xwd', '-id', wid, '-silent'], env=env, stdout=f, check=True)
    subprocess.run([sys.executable, conv, x, p], check=True, capture_output=True); os.unlink(x)
    im = Image.open(p).convert('RGB'); os.unlink(p); return im
gl = grab(child)   # the RViz 3D render panel only; the toplevel frame capture is unreliable here
gl.save(sys.argv[2])
print(sys.argv[2], gl.size, 'gl', (cw, ch), 'at', (cx, cy), 'window', top)
