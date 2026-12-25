"""captions + joining: python3 world_post.py OUT.mp4 DIR shot ..."""
import sys, glob, subprocess, cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
CAP = {'over': ('One factory, one entrance', 'All parts come in on the yard side. Three robots in three minutes, shown 15 times faster'),
       'yard': ('Loading yard', 'Full trains leave the halls, empty ones come back. How they are loaded in there is still open'),
       'units': ('Supply train change', 'The empty train leaves over the points, the full one waits its turn on the other track'),
       'arms': ('Arm parts drive through', 'Twelve wagons, two locos: in on one side of the press, out on the other'),
       'out': ('Finished robot', 'Off the line, a quarter turn, and down to the factory floor'),
       'bridge': ('Bridge over the track', 'Up nose first, a half turn on top, down tail first: nose down it would tip over'),
       'works': ('Wagon works', 'Undercarriages get their wheels, one wagon every 55 seconds'),
       'wagons': ('New wagons', 'To the brick press for their wall, then on to the building site')}
B = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'; F = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
import os
if not os.path.exists(F): import matplotlib; d_ = matplotlib.get_data_path() + '/fonts/ttf/'; B, F = d_ + 'DejaVuSans-Bold.ttf', d_ + 'DejaVuSans.ttf'
out, pre = sys.argv[1:3]; w, h, bar = 1280, 720, 92
ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}', '-r', '24', '-i', '-', '-c:v', 'libx264', '-crf', '22', '-preset', 'medium', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out], stdin=subprocess.PIPE)
sky = np.linspace(0, 1, h)[:, None, None]; sky = np.repeat((np.array([[[150, 178, 208]]])*(1 - sky) + np.array([[[222, 230, 238]]])*sky), w, 1).astype(np.uint8)
for s in sys.argv[3:]:
    fl = sorted(glob.glob(f'{pre}/{s}/f_*.png')); im = Image.new('RGB', (w, bar), (18, 20, 24)); d = ImageDraw.Draw(im); d.text((32, 12), CAP[s][0], font=ImageFont.truetype(B, 28), fill=(255, 205, 60)); d.text((32, 50), CAP[s][1], font=ImageFont.truetype(F, 22), fill=(240, 240, 240)); b = np.array(im)
    for k, f in enumerate(fl):
        I = cv2.imread(f, cv2.IMREAD_UNCHANGED)
        if I.shape[2] == 4 and I[..., 3].min() == 255:                                 # rendered on white: the sky is what hangs together with the upper edge
            m = np.zeros((h + 2, w + 2), np.uint8); J = I[..., :3].copy()
            for x in range(0, w, 40):
                if J[0, x].min() > 250 and not m[1, x + 1]: cv2.floodFill(J, m, (x, 0), 0, (4,)*3, (4,)*3, cv2.FLOODFILL_MASK_ONLY | cv2.FLOODFILL_FIXED_RANGE | (255 << 8))
            I[..., 3] = 255 - m[1:-1, 1:-1]
        if I.shape[2] == 4: a = cv2.merge([I[..., 3]]*3); I = cv2.add(cv2.multiply(I[..., 2::-1], a, scale=1/255), cv2.multiply(sky, cv2.bitwise_not(a), scale=1/255))
        else: I = cv2.cvtColor(I, cv2.COLOR_BGR2RGB)
        I[h - bar:h] = cv2.addWeighted(I[h - bar:h], .22, b, .9, 0); e = min(k + 1, len(fl) - k)
        if e <= 6: I = cv2.convertScaleAbs(I, alpha=e/7)
        ff.stdin.write(I.tobytes())
    print(s, len(fl))
ff.stdin.close(); ff.wait()
