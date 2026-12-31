"""Synthesize the short film's mechanical effects. Requires NumPy."""
import sys
import wave
import numpy as np

rate = 48000
rng = np.random.default_rng(223)
mix = np.zeros((11 * rate, 2))


def add(start, signal, pan=0.0):
    first = round(rate * start)
    n = min(len(signal), len(mix) - first)
    if n <= 0:
        return
    mix[first:first+n] += signal[:n, None] * np.sqrt([1 - pan, 1 + pan])


def band(t, low, high):
    """Band-limited random pressure for air, metal, fire and hydraulic sounds."""
    freq = np.fft.rfftfreq(len(t), 1 / rate)
    spectrum = np.fft.rfft(rng.normal(size=len(t)))
    spectrum *= np.minimum(1, freq / low)**2 / (1 + (freq / high)**6)
    x = np.fft.irfft(spectrum, n=len(t))
    return x / (x.std() + 1.e-9)


def burst(start, gain, low, high, decay, pan=0):
    t = np.arange(round(rate * 6 * decay)) / rate
    add(start, gain * band(t, low, high) * np.exp(-t / decay) * np.minimum(1, 900*t), pan)


def motor(hz, t):
    """A spinning armature, slightly off centre, with a chattering commutator."""
    phase = np.cumsum(hz * (1 + .018*np.sin(97*t))) * (2*np.pi/rate)
    brush = np.sin(phase*4.02 + 1.35*np.sin(phase*1.02))
    return np.tanh(1.6*np.sin(phase) + .66*brush + .32*np.sin(phase*2.01))


def servo(start, length, gain, pan):
    t = np.arange(round(rate * length)) / rate
    run = np.minimum(1, t*18) * np.minimum(1, (length-t)*12)
    lift = np.sin(np.pi*t/length)
    hz = 103 + 131*lift + 42*run
    add(start, gain*run*(.59*motor(hz, t) + .66*band(t, 460, 1810)), pan)
    burst(start+length-.035, gain*1.4, 880, 3810, .035, pan)


def impact(start, strength, pan):
    """Sole first, then the mechanical stop and a short ringing casing."""
    t = np.arange(rate) / rate
    ring = np.sin(2*np.pi * (43*t + 2.6*(1-np.exp(-t*36))))
    add(start, .48 * strength * ring * np.exp(-t*10), pan)
    burst(start, strength * .29, 38, 142, .132, pan)
    burst(start, strength * .14, 540, 4100, .035, pan)
    burst(start+.066, strength * .15, 260, 1340, .056, pan)
    for hz, decay in ((216, 12), (536, 17), (871, 21), (1936, 27)):
        clang = np.sin(2*np.pi*hz*t) * np.exp(-decay*t)
        add(start+.066, .068*strength*clang, pan)


# All cues follow the 120 Hz rig clock. Leave a pocket of silence at lock.
clock = np.arange(len(mix)) / rate
for side in (-1, 1):
    add(0, .029*band(clock, 32, 126)+.008*band(clock, 300, 1200), .8*side)

for i, contact in enumerate((1.03, 1.79, 2.617, 3.542, 4.433, 4.683, 6.16, 6.88)):
    pan = (.26 if i % 2 else -.26)
    servo(contact-.49, .48, .047, pan)
    impact(contact, .44 if i in (1, 5) else .85, pan)

# Incoming shot, collar rupture and the helmet spinning away to the right.
t = np.arange(round(.21*rate)) / rate
add(1.59, .2*(t/.21)**2*motor(1870-6200*t, t), -.6)
burst(1.8, .77, 230, 6400, .057)
burst(1.8, .59, 42, 170, .29)
burst(1.81, .22, 450, 2600, .22, .41)
t = np.arange(rate) / rate
add(1.83, .16*motor(146+760*np.exp(-7*t), t)*np.exp(-4*t), .58)
impact(4.36, .49, .84)
for _ in range(76):
    start = 1.83 + rng.exponential(2.3)
    if start < 7.85:
        burst(start, rng.uniform(.02, .09), 2100, 7100, rng.uniform(.003, .018), .24)

# Loaded shoulder motor, wrist latch, then a short rising electrical whine.
servo(5.62, .94, .073, -.42)
impact(6.56, .21, -.4)
servo(6.92, 1.15, .094, -.42)
impact(8.07, .33, -.32)
t = np.arange(round(.64*rate)) / rate
add(7.62, .105*(t/.64)**2*motor(224+2380*t*t, t), -.22)
mix *= (1-.96*np.clip((clock-8.18)/.09, 0, 1))[:, None]

# A high-speed rotor winds down against a noisy arc. The upper sideband
# falls faster than the body of the sound. No samples or music are used.
t = np.arange(round(rate*1.61)) / rate
hz = 124 + 1240*np.exp(-4.55*t) + 620*np.exp(-48*t)
whip = motor(hz, t) + .59*motor(hz*(1.03+.92*np.exp(-8*t)), t)
plasma = band(t, 560, 3440) * (.64+.36*np.sin(2*np.pi*(61*t+4*np.exp(-10*t))))
gate = np.minimum(1, t*700) * np.clip((1.56-t)*4, 0, 1)
add(8.4, gate*((.38*np.exp(-3.1*t)+.052)*whip + .105*plasma), -.18)
burst(8.4, .47, 400, 5500, .071, -.22)
burst(8.41, .64, 30, 145, .39)
burst(8.63, .18, 82, 484, .49, .29)
burst(9.84, .14, 117, 724, .2)

# Each return loses treble, like a short tape loop in a steel enclosure.
echo = mix.copy()
for delay, gain in ((.086, .25), (.101, .57), (.119, .55), (.152, .48)):
    offset = round(delay*rate)
    echo[1:] = .5*(echo[1:] + echo[:-1])
    echo[offset:] = gain * echo[:-offset, ::-1].copy()
    echo[:offset] = 0
    mix += echo
mix *= np.clip(np.minimum(clock*5, (11-clock)*2.4), 0, 1)[:, None]
with wave.open(sys.argv[1], 'wb') as out:
    out.setparams((2, 2, rate, 0, 'NONE', ''))
    out.writeframes((np.tanh(mix*1.54)*17500).astype('<i2').tobytes())
