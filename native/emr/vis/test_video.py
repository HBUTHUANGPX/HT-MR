#!/usr/bin/env python3
"""Test-only decode checks. Usage: test_video.py TEST_VIDEO_BINARY [FFMPEG]."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

binary = Path(sys.argv[1]).resolve()
ffmpeg = sys.argv[2] if len(sys.argv) > 2 else os.environ.get('IMAGEIO_FFMPEG_EXE', 'ffmpeg')
ffprobe = shutil.which('ffprobe')
if not ffprobe:
    raise RuntimeError('ffprobe is required for video decode tests')

def run(*args, **kwargs):
    return subprocess.run(args, check=True, capture_output=True, timeout=60, **kwargs)

def probe(path):
    return json.loads(run(ffprobe, '-v', 'error', '-count_frames', '-select_streams', 'v:0',
                          '-show_streams', '-of', 'json', str(path)).stdout)['streams'][0]

def decode(path):
    return run(ffmpeg, '-v', 'error', '-i', str(path), '-vsync', '0', '-threads', '1',
               '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-').stdout

with tempfile.TemporaryDirectory(prefix='htmr-video-') as tmp:
    root = Path(tmp)
    env = {**os.environ, 'IMAGEIO_FFMPEG_EXE': ffmpeg}
    run(str(binary), str(root), env=env)
    mp4 = root/'odd ; literal.mp4'
    info = probe(mp4)
    assert (info['width'], info['height']) == (18, 16), info
    assert info['codec_name'] == 'h264' and info['pix_fmt'] == 'yuv420p', info
    assert int(info['nb_read_frames']) == 3 and info['avg_frame_rate'] == '25/2', info
    # libx264 records its effective configuration in the bitstream's SEI.
    assert b'crf=10.0' in mp4.read_bytes(), 'quality 8 did not select CRF 10'
    # Swapped RGB/BGR, dropped/reordered frames, scaling, and zero-padded edges fail.
    raw = decode(mp4)
    stride = 18*16*3
    assert len(raw) == 3*stride
    for k in range(3):
        frame = raw[k*stride:(k+1)*stride]
        for i in range(0, stride, 3):
            assert frame[i+k] >= 240 and all(frame[i+c] <= 15 for c in range(3) if c != k)
    joined = probe(root/'joined.mp4')
    assert int(joined['nb_read_frames']) == 6 and (joined['width'],joined['height']) == (18,16), joined
    assert decode(root/'joined.mp4') == raw + raw, 'concat must preserve decoded frames'
    assert (root/'joined.txt').is_file()
    assert int(probe(root/'destructor.mp4')['nb_read_frames']) == 1
    png = root/'odd.png'
    info = probe(png)
    assert (info['width'], info['height']) == (17,15), info
    assert decode(png) == bytes([255,0,0])*(17*15)
    assert decode(root/'pattern.png') == bytes(
        v for y in range(15) for x in range(17) for v in (x*13, y*17, x+y))
    gif = root/'odd.gif'
    info = probe(gif)
    assert (info['width'], info['height'], int(info['nb_read_frames'])) == (17,15,3), info
    assert decode(gif) == b''.join(bytes(c)*(17*15) for c in [(255,0,0),(0,255,0),(0,0,255)])
    data = gif.read_bytes()
    # NETSCAPE loop extension: two repeats; 12.5 fps gives 8 centiseconds.
    assert b'NETSCAPE2.0\x03\x01\x02\x00\x00' in data
    assert data.count(b'\x21\xf9\x04') == 3
    for chunk in data.split(b'\x21\xf9\x04')[1:]:
        assert int.from_bytes(chunk[1:3], 'little') == 8
print('MP4/PNG/GIF decode, odd edges, frame count, RGB order, FPS and loop passed')
