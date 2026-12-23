"""captions + joining of the station film: python3 filmS_post.py OUT.mp4 DIR_PREFIX (frames in DIR_PREFIX<shot>/frames/*.png)"""
import sys, glob, subprocess, cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
CAP = {'press': ('Kit press', 'The ram takes the motor and presses plates and brick on from below'),
       'transfer': ('Hand-over', "The wagon's fork slides in, the ram lets go, the kit rides off"),
       'closing': ('Closing the chain (slowed down)', 'Fork bends the chain open, link 34 goes in, fork presses it shut'),
       'handover': ('Chain done', 'The table tilts up and hands the closed chain to the supply wagon')}
out, pre = sys.argv[1], sys.argv[2]
B = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'; F = B.replace('-Bold', '')
try: ImageFont.truetype(B, 10)
except OSError:
    import matplotlib; d = matplotlib.get_data_path() + '/fonts/ttf/'; B, F = d + 'DejaVuSans-Bold.ttf', d + 'DejaVuSans.ttf'
ff = None
for s in ('press', 'transfer', 'closing', 'handover'):
    fl = sorted(glob.glob(f'{pre}{s}/frames/*.png')); h, w = cv2.imread(fl[0]).shape[:2]
    if ff is None: ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{w}x{h}', '-r', '24', '-i', '-', '-c:v', 'libx264', '-crf', '17', '-preset', 'slow', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out], stdin=subprocess.PIPE)
    bar = 92; im = Image.new('RGB', (w, bar), (18, 20, 24)); d = ImageDraw.Draw(im)
    d.text((32, 12), CAP[s][0], font=ImageFont.truetype(B, 28), fill=(255, 205, 60)); d.text((32, 50), CAP[s][1], font=ImageFont.truetype(F, 24), fill=(240, 240, 240))
    b = np.array(im)[..., ::-1]
    for k, f in enumerate(fl):
        I = cv2.imread(f); r = I[h - bar:h]; I[h - bar:h] = cv2.addWeighted(r, .22, b, .9, 0)
        if s != 'transfer' and k < 6: I = cv2.convertScaleAbs(I, alpha=(k + 1)/7)
        if s in ('transfer', 'handover') and len(fl) - k <= 6: I = cv2.convertScaleAbs(I, alpha=(len(fl) - k)/7)
        ff.stdin.write(I.tobytes())
    print(s, len(fl))
ff.stdin.close(); ff.wait()
