"""Smoke-test each camera without a graphics context or external media tools."""
import subprocess
import sys


def render(frame, count=1):
    result = subprocess.check_output([sys.argv[1], str(frame), str(frame + count), '160'])
    if len(result) != count * 160 * 120 * 3:
        raise ValueError(f'Invalid 4:3 RGB24 stream at frame {frame}')
    return result


def average(rgb):
    return sum(rgb) / len(rgb)


for frame in (12, 44, 68, 104, 132, 174, 223, 265):
    rgb = render(frame)
    if min(rgb) >= 70 or max(rgb) <= 180:
        raise ValueError(f'Missing dark backdrop or bright armor at frame {frame}')
    if frame == 12 and average(rgb[2::3]) <= average(rgb[0::3]):
        raise ValueError('Missing cool hangar light')
    if frame == 265 and average(rgb[0::3]) <= average(rgb[2::3]):
        raise ValueError('Missing fire behind the beam')

# Selecting a range must produce the same cut as rendering through it.
if render(245, 2)[160*120*3:] != render(246):
    raise ValueError('Frame selection changed the shot')

# A held drawing can begin before the requested range. The blast still
# gets every exposure and must not accidentally reuse the preceding pose.
if render(172) != render(173) or render(173) == render(174):
    raise ValueError('Expected a two-frame hold followed by a new pose')
if render(54) == render(55) or render(252) == render(253):
    raise ValueError('Missing individual impact or firing exposure')
