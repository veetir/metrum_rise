"""The fence, the meadow and the forest floor of a drive, and the hover sounds of the menus. extra_sounds.py SOUNDS_FOLDER"""
import sys
from pathlib import Path

import numpy as np

from drive_sounds import SR, circle, freqs, noise, slow, write

TAU = 2*np.pi


def times(seconds):
    return np.arange(round(seconds*SR))/SR


def band(r, n, centre, width=.85):
    f = freqs(n)
    gain = np.exp(-.5*(np.log2(np.maximum(f, 1)/centre)/width)**2)
    a = circle(noise(r, n), gain)
    return a / (np.std(a)+1e-10)


def add(x, start, y):
    x[(round(start*SR)+np.arange(len(y))) % len(x)] += y


def tap(r, hz, decay, grit=.22):
    t = times(6*decay)
    a = (1-np.exp(-t/min(.00075, decay*.15)))*np.exp(-t/decay)
    p = TAU*hz*(t+.0014*(1-np.exp(-t/.004)))
    return a*(np.sin(p)+.37*np.sin(1.69*p)*np.exp(-t/decay)
              + grit*band(r,len(t),hz*1.6)*np.exp(-2*t/decay))


def fence(r):
    u = r.uniform
    t = times(u(1.46,1.8))
    x = 1.15*tap(r,u(77,102),.065,.45)
    x = np.pad(x,(0,len(t)-len(x)))
    add(x,.009,.61*tap(r,209,.043,.6))
    base = u(280,355)
    rate = u(4.5,6)
    for i in range(32):
        hz = base*r.choice([1,1.52,2.38,3.31,4.76,6.52,8.07])*u(.96,1.04)
        s = np.maximum(0,t-u(.009,.042))
        swing = TAU*rate*u(.81,1.21)*s+u(-.8,.8)
        phase = TAU*hz*(s+u(.002,.009)*(1-np.exp(-s/.047))
                        +u(.00022,.0012)*np.sin(swing)*np.exp(-s/.37))
        env = (1-np.exp(-s/.002))*np.exp(-s*u(2.4,4.3))
        x += .105*env*np.sin(phase)*(.68+.32*np.cos(swing))
    # Post contacts on successive rebounds, loose links following each contact.
    for j in range(10):
        start = .013+j/(2*rate)+.001*j*j
        level = .85*np.exp(-start/.32)
        add(x,start,level*tap(r,u(420,820),.028,.45))
        for _ in range(17):
            hz = u(1040,3650)
            delay = u(0,1)**2*.069
            add(x,start+delay,level*u(.095,.29)*tap(r,hz,u(.003,.019),.65))
        for _ in range(4):
            add(x,start+u(0,.026),level*.155*tap(r,u(870,2350),u(.031,.061),.12))
    return np.tanh(x*1.2)*np.minimum(1,(t[-1]-t)/.12)


def leaves(r, length, hz):
    t = times(length)
    a = np.sin(np.pi*t/length)**1.65
    y = band(r,len(t),hz,.68)*a
    for _ in range(13):
        pos = r.uniform(.14,.86)
        w = r.uniform(.023,.1)
        y += r.uniform(.25,.95)*band(r,len(t),hz*r.uniform(1.3,3),.46)*a*np.exp(-.5*((t/length-pos)/w)**2)
    return y


def terrain(r, forest):
    u = r.uniform
    n = 5*SR
    x = (.19*band(r,n,99,.63)+.079*band(r,n,370)
         +.037*band(r,n,1350))*(1+.18*slow(r,n,7))
    for _ in range(34):
        add(x,u(0,5),u(.26,.86)*tap(r,u(49,92) if forest else u(73,119),
                                      u(.023,.061),.39))
    if forest:
        for _ in range(42):
            start = u(0,5)
            level = u(.33,.86)
            add(x,start,level*tap(r,u(205,470),u(.013,.029),.37))
            add(x,start+u(.015,.052),level*.72*tap(r,u(490,860),.013,.32))
            for _ in range(r.integers(6,15)):
                add(x,start+u(0,.086),level*u(.18,.59)*tap(r,u(660,2640),u(.002,.009),.74))
        for _ in range(14):
            start = u(0,5)
            for delay,hz in [(0,1130),(.011,680),(.018,1760),(.039,420)]:
                add(x,start+delay,u(.44,.89)*tap(r,hz*u(.8,1.2),.006,.67))
    else:
        # Long brush strokes with a high, fast release and individual stems.
        for _ in range(27):
            start = u(0,5)
            length = u(.115,.34)
            t = times(length)
            q = t/length
            level = u(.12,.29)
            y = np.zeros_like(t)
            for pos,hz in [(.28,440),(.55,970),(.72,1840),(.83,3020)]:
                y += band(r,len(t),hz*u(.8,1.2),.44)*np.exp(-((q-pos)/.21)**2)
            add(x,start,level*y*np.sin(np.pi*q))
            for _ in range(10):
                h = u(570,1700)
                d = u(.018,.073)
                z = times(d)
                bend = TAU*h*(z-.37*z*z/d)
                stem = .51*np.sin(bend)+.56*band(r,len(z),h*1.6,.47)
                add(x,start+u(.42,.93)*length,level*u(.45,1.35)*stem*np.sin(np.pi*z/d)**2)
    return np.tanh(x*.88)


def hover(r, kind):
    u = r.uniform
    if kind == 'hover':
        return tap(r,u(620,710),.007,.085)
    if kind == 'hover_rock':
        x = tap(r,u(740,945),.024,.36)
        add(x,.002,.48*tap(r,u(1540,1930),.011,.32))
        add(x,u(.029,.049),.43*tap(r,u(510,690),.015,.44))
        return x
    if kind == 'hover_tree':
        return leaves(r,u(.29,.39),u(850,1220))
    return leaves(r,u(.16,.23),u(1380,1750))


def main(out):
    out = Path(out)
    r = np.random.default_rng(94261)
    for v in range(1,6):
        write(out,'world/drive/fence',fence(r),
              dict(volume_db=-8.0,pitch_semitones=.8,max_voices=2,cooldown_ms=200),
              peak=.7,name=f'fence_{v}')
    for kind in ('grass','forest'):
        write(out,'world/drive/'+kind,terrain(r,kind=='forest'),
              dict(loop='true',volume_db=-9.0),rms=.2)
    r = np.random.default_rng(94262)
    for kind in ('hover','hover_tree','hover_shrub','hover_rock'):
        for v in range(1,5):
            write(out,'ui/'+kind,hover(r,kind),
                  dict(volume_db=-17.0,pitch_semitones=.45,max_voices=2,cooldown_ms=40),
                  peak=.55,name=f'{kind}_{v}')


if __name__ == '__main__':
    main(sys.argv[1])
