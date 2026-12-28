"""Offline comparison. No serial, camera or network connection is opened."""
import argparse
from functools import lru_cache
from math import cos, sin, pi
import subprocess
from types import SimpleNamespace
import numpy as np
import cv2
from PIL import Image, ImageDraw, ImageFont
from mission import sees_h, travel

FPS = 24
DT = 1 / FPS
WIDTH, HEIGHT = 1280, 800
WHITE, DIM = '#edf5fc', '#9db6cc'
BLUE, GOLD = '#51e1d1', '#ffc365'


def camera(x, z, pad):
    """Nadir pinhole view of a tiled apron. Forward points right."""
    scale = 184 / (.63 * (z + .15))
    frame = np.full((184, 184, 3), (69, 59, 49), np.uint8)
    for i in range(-2, 14):
        a = round(92 + (i - x) * scale)
        b = round(92 + (i + .5) * scale)
        cv2.line(frame, (a, 0), (a, 184), (52, 45, 38))
        cv2.line(frame, (0, b), (184, b), (52, 45, 38))
    if pad is not None:
        center = (round(92 + (pad - x) * scale), 92)
        cv2.circle(frame, center, round(.78*scale), (35, 30, 22), -1)
        cv2.circle(frame, center, round(.71*scale), (90, 182, 247), max(2, round(.04*scale)))
        for left, top, right, bottom in [(-.36,-.45,-.21,.45),(.21,-.45,.36,.45),
                                         (-.36,-.075,.36,.075)]:
            def point(a, b):
                return round(center[0]+a*scale), round(92+b*scale)
            cv2.rectangle(frame, point(left, top), point(right, bottom), (250,)*3, -1)
    return frame


class Flight:
    def __init__(self, pad):
        self.pad = pad
        self.x = self.z = self.v = self.vz = 0.
        self.phase = 'Takeoff'
        self.reason = ''
        self.hits = 0
        self.path = []
        self.origin = SimpleNamespace(x=0, y=0)

    def step(self):
        self.frame = camera(self.x, self.z, self.pad)
        if self.phase == 'Landed':
            return
        if not self.reason:
            self.hits = self.hits + 1 if sees_h(self.frame) else 0
            if self.hits >= 3:
                self.reason = 'H confirmed'
        target = climb = 0.
        if not self.reason:
            if self.phase == 'Takeoff' and self.z >= 2.99:
                self.phase = 'Forward'
            if self.phase == 'Forward':
                command = travel(self.origin, SimpleNamespace(x=self.x,y=0), 0)
                if command is None:
                    self.reason = 'Distance reached'
                else:
                    target = command[0]
            else:
                climb = min(1., (2.5 * (3 - self.z))**.5)
        if self.reason:
            self.phase = 'Landing'
            climb = -min(.65, .25 + self.z * .6)
        # Rate-limited velocity changes approximate braking and vertical acceleration.
        def approach(v, goal, accel):
            return v + max(-accel*DT, min(accel*DT, goal-v))
        self.v = approach(self.v, target, .9)
        self.vz = approach(self.vz, climb, 1.5)
        self.x += self.v * DT
        self.z = max(0., min(3., self.z + self.vz * DT))
        if self.z == 0 and self.reason:
            self.phase = 'Landed'
            self.vz = self.v = 0
        self.path.append((self.x, self.z))


@lru_cache(None)
def font(size, mono):
    for name in (('DejaVuSansMono.ttf','consola.ttf') if mono else
                 ('DejaVuSans-Bold.ttf','arialbd.ttf')):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def render(flights, t):
    im = Image.new('RGB', (WIDTH, HEIGHT), '#081321')
    d = ImageDraw.Draw(im)
    def label(x,y,s,color=WHITE,size=18,mono=False,anchor='lm'):
        d.text((x,y), s, font=font(size,mono), fill=color, anchor=anchor)
    label(36,43,'Hexacopter  /  Landing decisions',size=32)
    label(1242,43,'SIMULATION    2×    %05.2f s' % t, DIM, 19, True,'rm')
    for row, (f, color) in enumerate(zip(flights,(BLUE,GOLD))):
        top = 87 + 345*row
        base = top + 278
        d.rounded_rectangle((28,top,1252,top+329),18,'#102337')
        label(52,top+32,('01    Clear route','02    Helipad on route')[row],color,21)
        status = f.phase + ('  /  ' + f.reason if f.reason else '')
        label(521,top+32,status,WHITE,18,False,'mm')
        label(982,top+32,'ALT %4.2f m   X %5.2f m' % (f.z,f.x),color,17,True,'rm')
        d.line((1005,top+20,1005,top+309),'#31485b')
        label(1128,top+33,'DOWN CAMERA',DIM,17,True,'mm')
        im.paste(Image.fromarray(f.frame[:,:,::-1]),(1036,top+71))
        d.rectangle((1035,top+70,1220,top+255),outline=color if f.hits else DIM,width=2)
        label(1128,top+288,'H confirmed' if f.hits>=3 else
              ('H   %d / 3'%f.hits if not f.reason else 'No marker'), color,18,False,'mm')
        def xy(x,z):
            return (133+79*x, base-19-54*z)
        for i in range(11):
            a = xy(i,0)[0]
            d.line((a,top+74,a,base),'#20374b')
            label(a,base+22,str(i)+' m',DIM,15,True,'mm')
        for i in range(1,4):
            b = xy(0,i)[1]
            d.line((103,b,969,b),'#294157')
            label(54,b,str(i)+' m',DIM,15,True)
        d.line((90,base,978,base),'#61798c',2)
        if f.pad is not None:
            p = xy(f.pad,0)[0]
            d.ellipse((p-60,base-8,p+60,base+8),'#5c492c',GOLD,2)
            label(p,base,'H',WHITE,16,False,'mm')
        x,y = xy(f.x,f.z)
        span = 79*.315*(f.z+.15)
        if f.phase != 'Landed':
            d.polygon([(x,y+8),(x-span,base-9),(x+span,base-9)],
                      '#1b454e' if row==0 else '#424036')
        if len(f.path)>1:
            d.line([xy(*pt) for pt in f.path],color,3)
        # Six spinning rotors projected from a shallow oblique angle.
        for k in range(6):
            ang = k*pi/3+.23
            a,b = x+40*cos(ang), y+10*sin(ang)-7
            d.line((x,y,a,b),'#98aec0',4)
            d.rectangle((a-4,b-5,a+4,b+2),color)
            r = 15*cos(ang+ (t*23 if f.phase!='Landed' else 0))
            d.line((a-r,b-6,a+r,b-6),WHITE,2)
        for sign in (-1,1):
            d.line((x+sign*9,y,x+sign*15,y+17),WHITE,3)
        d.line((x-20,y+17,x+20,y+17),WHITE,3)
        d.rounded_rectangle((x-18,y-9,x+18,y+6),5,WHITE)
        d.rounded_rectangle((x-13,y-6,x+13,y+2),3,'#203248')
        d.ellipse((x-5,y+4,x+5,y+13),color)
    return im


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pad', type=float, default=6.,help='marker location in metres (2 to 9)')
    parser.add_argument('--output',default='simulation.mp4')
    args = parser.parse_args()
    if not 2 <= args.pad <= 9:
        parser.error('Choose a pad location between 2 and 9 metres')
    flights = [Flight(None), Flight(args.pad)]
    cmd = ['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24',
           '-s','1280x800','-r',str(FPS),'-i','-','-c:v','libx264','-crf','17',
           '-pix_fmt','yuv420p','-movflags','+faststart',args.output]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as encoder:
        for step in range(40*FPS):
            for flight in flights:
                flight.step()
            if step%2 == 0:
                frame = render(flights, step*DT).tobytes()
                encoder.stdin.write(frame)
                if all(f.phase=='Landed' for f in flights):
                    for _ in range(2*FPS):
                        encoder.stdin.write(frame)
                    break
        else:
            raise RuntimeError('Simulation timed out')
    if encoder.returncode:
        raise RuntimeError('Video encoding failed')
    for f in flights:
        print('%s at %.2f m' % (f.reason,f.x))


if __name__ == '__main__':
    main()
