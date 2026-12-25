"""captions + joining of the station film: python3 filmS_post.py OUT.mp4 DIR_PREFIX [shot ...] (frames in DIR_PREFIX<shot>/frames/*.png)"""
import sys, glob, subprocess, cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
CAP = {'gates': ('Parts come in by rail', 'The empty supply train leaves for the parts store, a full one takes its place'),
       'robout': ('A finished robot leaves', 'Back from the tool station, a quarter turn on its tracks, out through the gate'),
       'pallet': ('The pallet comes back', 'Empty out, and in again with the next body, on the same belts'),
       'worksw': ('Wheel station', 'Tool trains come through the gate, are used up and leave again'),
       'works': ('Wagon works, non-stop', 'Bench, row of waiting chassis, wheels: a new wagon every 135 seconds'),
       'pressc': ('Brick press, non-stop', 'The walled wagon leaves, the next one and the next bricks come in'),
       'line': ('One full cycle of the robot line', '50 seconds: nothing appears or vanishes in front of the gates'),
       'over': ('The factory', 'Trains bring single parts from outside, finished robots drive off'),
       'pinp': ('Pin press', 'Three pins go into the shoulder brick, a stop behind the wagon takes the push'),
       'press': ('Kit press', 'One push closes the clamps over the cable, then the motor collects its plates and brick'),
       'push': ('Geared pusher', 'Two cranks geared down 5:1; the wall behind the wagon takes the push'),
       'stop': ('Back stop', 'The brick tower behind the tool wagon takes the push of the press'),
       'unit': ('Track-unit line', 'Eight stations: pins, beams, axles and the closed chain, one push each'),
       'tpress': ('Tool press', 'Beam, two axles and the hook become a tool'),
       'armp': ('Arm press', 'Twelve pushes build the long arm of the placer, from single parts'),
       'toolp': ('Tool station', 'The placer gets its arm'),
       'lay': ('The bricklayer', 'One stud holds the brick, the studs below hold it better. Then it is pressed on, two studs at a time'),
       'layall': ('A robot builds the factory', 'One machine lays 4 of 10 of its parts: here a piece of the line\'s guide wall, 55 parts in 7 minutes'),
       'chas': ('Bench for new wagons', 'Undercarriage first, then the brick walls: 16 parts in two minutes. Red lips hold the wagon down'),
       'ramp': ('Down to the factory floor', 'A plate a track piece: the new wagons roll down to the ground track'),
       'wheels': ('Wheel station', 'New wagons get their wheels: pins, L-beams, then wheels, pressed on from both sides'),
       'dock': ('Finding the exact spot', 'The wagon stops 4 mm off. An arm drops a small wheel into a notch and settles it'),
       'band': ('Push and pull back', 'The press pushes the pin in; a rubber band brings the tool back'),
       'wagon': ('The loop closes', 'A robot feeds bricks for a new wagon; the ram centres them and presses them home'),
       'toolb': ('Tool station', 'The robot gets its gripper and tries it'),
       'toolt': ('Tool station', 'The robot gets its hook and tries it'),
       'family': ('Robot family', 'Builder, tug, placer, lifter: same machine, different tool'),
       'lifter': ('Lifter', 'The arm keeps the crate level at every height'),
       'transfer': ('Hand-over', "The fork slides in; the ram goes up and fixed posts push the kit off it"),
       'closing': ('Closing the chain (slowed down)', 'Fork bends the chain open, link 34 goes in, fork presses it shut'),
       'handover': ('Chain done', 'The table tilts up and hands the closed chain to the supply wagon')}
out, pre = sys.argv[1], sys.argv[2]
B = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'; F = B.replace('-Bold', '')
try: ImageFont.truetype(B, 10)
except OSError:
    import matplotlib; d = matplotlib.get_data_path() + '/fonts/ttf/'; B, F = d + 'DejaVuSans-Bold.ttf', d + 'DejaVuSans.ttf'
ff = None
for s in (sys.argv[3:] or ('press', 'transfer', 'closing', 'handover')):
    fl = sorted(glob.glob(f'{pre}{s}/frames/*.png')); w, h = 1280, 720
    if ff is None: ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', f'{w}x{h}', '-r', '24', '-i', '-', '-c:v', 'libx264', '-crf', '17', '-preset', 'slow', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out], stdin=subprocess.PIPE)
    bar = 92; im = Image.new('RGB', (w, bar), (18, 20, 24)); d = ImageDraw.Draw(im)
    d.text((32, 12), CAP[s.rstrip('2')][0], font=ImageFont.truetype(B, 28), fill=(255, 205, 60)); d.text((32, 50), CAP[s.rstrip('2')][1], font=ImageFont.truetype(F, 24), fill=(240, 240, 240))
    b = np.array(im)[..., ::-1]
    for k, f in enumerate(fl):
        I = cv2.imread(f)
        if I.shape[1] != w: I = cv2.resize(I, (w, h), interpolation=cv2.INTER_LANCZOS4)
        r = I[h - bar:h]; I[h - bar:h] = cv2.addWeighted(r, .22, b, .9, 0)
        if s != 'transfer' and k < 6: I = cv2.convertScaleAbs(I, alpha=(k + 1)/7)
        if s != 'press' and len(fl) - k <= 6: I = cv2.convertScaleAbs(I, alpha=(len(fl) - k)/7)
        ff.stdin.write(I.tobytes())
    print(s, len(fl))
ff.stdin.close(); ff.wait()
