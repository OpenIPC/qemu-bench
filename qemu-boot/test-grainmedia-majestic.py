#!/usr/bin/env python3
"""Majestic on the Grain Media twin: mirror/flip, microphone, speaker
(OpenIPC/majestic#498).

Boots an OpenIPC GM813x release (fetch-openipc-lite.sh's uImage and rootfs)
with an OV2715 and checks, over HTTP and RTSP as a client would:
  - image.mirror and image.flip, each and both, saved through the config API,
    turn /image.jpg over: the picture correlates with the one taken first,
    turned the same way, and with no other;
  - /audio.pcm carries the codec model's 1 kHz tone in real time, and
    audio.volume moves its level;
  - RTSP offers an audio track that keeps the video's clock;
  - /play_audio's 440 Hz reaches the DAC (a wav audiodev), and
    audio.outputVolume moves its level;
  - all of it again after a SIGHUP has rebuilt the pipeline.

    python3 -I qemu-boot/test-grainmedia-majestic.py --dir qemu-boot
        [--soc gm8135] [--majestic BIN] [--audio-drv KO] [--srate 8000] [--work DIR]
        [--qemu ./qemu-src/build/qemu-system-arm] [--timeout 240]

Needs ffmpeg, ffprobe, unsquashfs, mksquashfs, openssl and numpy."""
import argparse
import base64
import json
import os
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('--soc', default='gm8135')
ap.add_argument('--dir', default='qemu-boot')
ap.add_argument('--majestic')
ap.add_argument('--srate', type=int, default=8000)
ap.add_argument('--only', choices=('mic', 'speaker'),
                help='one direction alone, up to its first sound')
ap.add_argument('--icount', action='store_true')
ap.add_argument('--audio-drv', help='an audio_drv.ko in place of the release\'s')
ap.add_argument('--work')
ap.add_argument('--qemu', default='./qemu-src/build/qemu-system-arm')
ap.add_argument('--timeout', type=int, default=240)
a = ap.parse_args()

MACHINE, MEM = {'gm8135': ('gm8135s', 'mem=64M gmmem=34M'),
                'gm8136': ('gm8136', 'mem=128M gmmem=90M')}[a.soc]
work = os.path.abspath(a.work or tempfile.mkdtemp())
os.makedirs(work, exist_ok=True)
fails = 0


def check(what, ok, detail=''):
    global fails
    fails += not ok
    print('  %s: %s%s' % ('PASS' if ok else 'FAIL', what,
                          ' (%s)' % detail if detail else ''), flush=True)
    return ok


# ---- the image -------------------------------------------------------------

rfs = work + '/rfs'
shutil.rmtree(rfs, ignore_errors=True)
subprocess.run(['unsquashfs', '-q', '-d', rfs,
                '%s/rootfs.squashfs.%s' % (a.dir, a.soc)],
               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
if a.majestic:
    shutil.copy(a.majestic, rfs + '/usr/bin/majestic')
    os.chmod(rfs + '/usr/bin/majestic', 0o755)
if a.audio_drv:
    shutil.copy(a.audio_drv,
                rfs + '/lib/modules/3.3.0/grainmedia/audio_drv.ko')
open(rfs + '/etc/majestic.yaml', 'w').write("""system:
  logLevel: debug
video0:
  enabled: true
  size: 1280x720
jpeg:
  enabled: true
audio:
  enabled: %s
  outputEnabled: %s
  srate: %d
  codec: alaw
""" % (str(a.only != 'speaker').lower(), str(a.only != 'mic').lower(),
       a.srate))
pw = subprocess.check_output(['openssl', 'passwd', '-1', '12345'],
                             text=True).strip()
sh = open(rfs + '/etc/shadow').read()
sh, n = re.subn(r'^root:[^:]*:', lambda m: 'root:%s:' % pw, sh, flags=re.M)
assert n == 1
open(rfs + '/etc/shadow', 'w').write(sh)
rc = open(rfs + '/etc/rc.local').read()
assert re.search(r'^exit 0$', rc, re.M)
rc = re.sub(r'^exit 0$', 'logread -f > /dev/console 2>&1 &\nexit 0', rc,
            flags=re.M)
open(rfs + '/etc/rc.local', 'w').write(rc)
subprocess.run(['mksquashfs', rfs, work + '/root.sq', '-comp', 'xz',
                '-noappend', '-quiet', '-all-root'], check=True,
               stdout=subprocess.DEVNULL)
shutil.rmtree(rfs)

kernel = '%s/uImage.%s' % (a.dir, a.soc)
img = bytearray(b'\xff' * (8 << 20))
for path, off, room in ((kernel, 0x50000, 0x200000),
                        (work + '/root.sq', 0x250000, 0x500000)):
    d = open(path, 'rb').read()
    assert len(d) <= room, '%s: %d bytes in %d' % (path, len(d), room)
    img[off:off + len(d)] = d
open(work + '/nor.bin', 'wb').write(img)

# ---- the machine -----------------------------------------------------------

socks = [socket.socket() for _ in range(2)]
for s in socks:
    s.bind(('127.0.0.1', 0))
HTTP, RTSP = (s.getsockname()[1] for s in socks)
for s in socks:
    s.close()
con, wav = work + '/console.log', work + '/dac.wav'
open(con, 'w').close()
q = subprocess.Popen(
    [a.qemu, '-M', '%s,flash-file=%s/nor.bin,sensor=ov2715,audiodev=snd' %
     (MACHINE, work), '-audiodev', 'wav,id=snd,path=' + wav,
     '-global', 'gm-ssp.tone-hz=1000', '-kernel', kernel, '-append',
     MEM + ' console=ttyS0,115200 panic=20 root=/dev/mtdblock3 '
     'rootfstype=squashfs init=/init ignore_loglevel mtdparts=nor-flash:256k(boot),64k(env),'
     '2048k(kernel),5120k(rootfs),-(rootfs_data)',
     *(['-icount', 'shift=0,sleep=on'] if a.icount else []),
     '-display', 'none', '-monitor', 'none', '-serial', 'file:' + con, '-nic',
     'user,hostfwd=tcp:127.0.0.1:%d-:80,hostfwd=tcp:127.0.0.1:%d-:554' %
     (HTTP, RTSP)], stdin=subprocess.DEVNULL, stderr=open(work + '/qemu.err',
                                                          'w'))


def http(path, data=None, timeout=20, ctype='application/json'):
    r = urllib.request.Request('http://127.0.0.1:%d%s' % (HTTP, path), data)
    r.add_header('Authorization',
                 'Basic ' + base64.b64encode(b'root:12345').decode())
    if data is not None:
        r.add_header('Content-Type', ctype)
    return urllib.request.urlopen(r, timeout=timeout)


def config(**kv):
    http('/api/v1/config', json.dumps(kv).encode()).read()


def picture():
    """/image.jpg as a 160x90 float luma array, or None."""
    try:
        jpg = http('/image.jpg').read()
    except (OSError, urllib.error.URLError):
        return None
    open(work + '/last.jpg', 'wb').write(jpg)
    p = subprocess.run(['ffmpeg', '-v', 'error', '-i', '-', '-vf',
                        'scale=160:90,format=gray', '-f', 'rawvideo', '-'],
                       input=jpg, stdout=subprocess.PIPE,
                       stderr=subprocess.DEVNULL)
    if len(p.stdout) != 160 * 90:
        return None
    return np.frombuffer(p.stdout, np.uint8).reshape(90, 160).astype(float)


TURNS = {'as it was': lambda p: p, 'mirrored': lambda p: p[:, ::-1],
         'flipped': lambda p: p[::-1], 'both': lambda p: p[::-1, ::-1]}


def turned(ref, pic):
    c = {k: np.corrcoef(f(ref).ravel(), pic.ravel())[0, 1]
         for k, f in TURNS.items()}
    k = max(c, key=c.get)
    rest = max(v for n, v in c.items() if n != k)
    # the scene moves, so even an unturned picture correlates about 0.6
    return (k if c[k] > 0.5 and c[k] - rest > 0.15 else 'unclear',
            ' '.join('%s %.2f' % kv for kv in c.items()))


def orientation(ref, mirror, flip, want, when=''):
    config(image={'mirror': mirror, 'flip': flip})
    got = how = None
    end = time.time() + 12
    while time.time() < end and got != want:
        p = picture()
        if p is not None:
            got, how = turned(ref, p)
        time.sleep(0.3)
    shutil.copy(work + '/last.jpg', '%s/%s%s.jpg' %
                (work, when[:5].strip(), want.replace(' ', '-')))
    check('%smirror %s, flip %s: the picture is %s' %
          (when, mirror, flip, want),
          got == want, how or 'no picture')


def tone(x, rate):
    """(peak Hz, RMS of the middle) of int16 samples."""
    x = x[len(x) // 4: 3 * len(x) // 4].astype(float)
    if len(x) < 256:
        return 0, 0
    s = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    return np.argmax(s) * rate / len(x), float(np.sqrt(np.mean(x * x)))


def mic(seconds=2):
    """/audio.pcm for so long: Hz, RMS, seconds of sound a second."""
    d, t0 = b'', None
    try:
        r = http('/audio.pcm', timeout=8)
        while t0 is None or time.time() - t0 < seconds:
            c = r.read1(65536)
            if not c:
                break
            if t0 is None:
                t0, skip = time.time(), len(c) + 1 & ~1  # gathered before
            d += c
        r.close()
        d = d[skip:]
    except urllib.error.HTTPError as e:
        return 0, 0, 'HTTP %d' % e.code
    except OSError as e:
        return 0, 0, str(e)
    open(work + '/mic.pcm', 'wb').write(d)
    hz, rms = tone(np.frombuffer(d[:len(d) & ~1], '<i2'), a.srate)
    return hz, rms, '%.2f' % (len(d) / 2 / a.srate / (time.time() - t0))


def dac():
    """All the wav audiodev has recorded: (samples, rate)."""
    d = open(wav, 'rb').read() if os.path.exists(wav) else b''
    if len(d) < 44:
        return np.zeros(0, '<i2'), 44100
    ch, rate = int.from_bytes(d[22:24], 'little'), \
        int.from_bytes(d[24:28], 'little')
    d = d[44:]
    return np.frombuffer(d[:len(d) // (2 * ch) * 2 * ch], '<i2')[::ch], rate


def play(what, seconds=1.5):
    """A 440 Hz clip through /play_audio; the DAC's (Hz, RMS, seconds)."""
    n = len(dac()[0])
    t = np.arange(int(a.srate * seconds)) / a.srate
    pcm = (8000 * np.sin(2 * np.pi * 440 * t)).astype('<i2').tobytes()
    try:
        http('/play_audio', pcm, ctype='application/octet-stream').read()
    except OSError as e:
        return 0, 0, str(e)
    time.sleep(seconds + 2.5)
    x, rate = dac()
    x = x[n:]
    loud = np.flatnonzero(np.abs(x.astype(int)) > 20)
    if not len(loud):
        return 0, 0, 'silence'
    x = x[loud[0]:loud[-1] + 1]
    return tone(x, rate) + ('%.2f s' % (len(x) / rate),)


def rtsp_tracks(seconds=4):
    """What the main stream carries, and by how much audio and video part."""
    p = subprocess.run(
        ['ffprobe', '-v', 'error', '-rtsp_transport', 'tcp', '-read_intervals',
         '%%+%d' % seconds, '-show_entries',
         'packet=codec_type,pts_time:stream=codec_type,codec_name,sample_rate',
         '-of', 'json', 'rtsp://root:12345@127.0.0.1:%d/stream=0' % RTSP],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=60)
    j = json.loads(p.stdout or b'{}')
    last, first = {}, {}
    for k in j.get('packets', []):
        if 'pts_time' in k:
            first.setdefault(k['codec_type'], float(k['pts_time']))
            last[k['codec_type']] = float(k['pts_time'])
    names = [s['codec_name'] for s in j.get('streams', [])
             if s['codec_type'] == 'audio']
    if not {'audio', 'video'} <= set(last):
        return names, None, 'tracks with packets: %s' % sorted(last)
    spans = {k: last[k] - first[k] for k in last}
    return names, abs(last['audio'] - last['video']), \
        'audio %.2f s, video %.2f s' % (spans['audio'], spans['video'])


def log():
    return open(con, 'rb').read().decode('latin-1')


def panicked():
    return 'Kernel panic' in log()


def wait_log(what, seconds=15):
    end = time.time() + seconds
    while time.time() < end and what not in log():
        time.sleep(0.2)


def sound(when):
    hz, rms, speed = mic()
    check('%s: /audio.pcm carries the 1 kHz tone' % when,
          abs(hz - 1000) < 10 and rms > 1000, '%.0f Hz, RMS %.0f, %s s/s' %
          (hz, rms, speed) if hz else str(speed))
    if hz:
        check('%s: in real time' % when, 0.85 < float(speed) < 1.15,
              speed + ' s of sound a second')
    names, apart, how = rtsp_tracks()
    check('%s: RTSP has an audio track on the video\'s clock' % when,
          names == ['pcm_alaw'] and apart is not None and apart < 0.5, how)
    phz, prms, secs = play(when)
    check('%s: /play_audio\'s 440 Hz reaches the DAC' % when,
          abs(phz - 440) < 5 and prms > 500,
          '%.0f Hz, RMS %.0f, %s' % (phz, prms, secs))
    return rms, prms


try:
    end = time.time() + a.timeout
    ref = None
    while ref is None and time.time() < end and q.poll() is None \
            and not panicked():
        ref = picture()
        time.sleep(0.5)
    up = check('/image.jpg answers', ref is not None)
    if up and a.only == 'mic':
        hz, rms, speed = mic()
        check('the microphone alone', abs(hz - 1000) < 10,
              '%.0f Hz, RMS %.0f, %s' % (hz, rms, speed))
    elif up and a.only:
        check('the speaker alone', abs(play('alone')[0] - 440) < 5)
    elif up:
        print('%s on %s at %d Hz' % (a.soc, MACHINE, a.srate))
        orientation(ref, True, False, 'mirrored')
        orientation(ref, False, True, 'flipped')
        orientation(ref, True, True, 'both')
        rms, prms = sound('first start')
        config(audio={'volume': 40})
        wait_log('microphone level set to 40')
        low = mic(1)[1]
        check('audio.volume 40 is quieter than 50', 0 < low < 0.7 * rms,
              'RMS %.0f, was %.0f' % (low, rms))
        config(audio={'outputVolume': 40})
        wait_log('speaker level set to 40')
        low = play('quiet')[1]
        check('audio.outputVolume 40 is quieter than 50', 0 < low < 0.7 * prms,
              'RMS %.0f, was %.0f' % (low, prms))
        starts = log().count('GrainMedia SDK started')
        config(audio={'volume': 50, 'outputVolume': 50},
               video0={'bitrate': 1500})        # a pipeline-class key
        t = time.time() + 30
        while time.time() < t and \
                log().count('GrainMedia SDK started') == starts:
            time.sleep(0.5)
        check('the pipeline was rebuilt',
              log().count('GrainMedia SDK started') > starts)
        orientation(ref, True, True, 'both', 'after a rebuild: ')
        sound('after a rebuild')
        orientation(ref, False, False, 'as it was')
    text = log()
    bad = re.findall(r'.*(?:Oops|BUG:|Kernel panic|Segmentation|damnit).*', text)
    check('no crash on the console', not bad, '; '.join(bad[:2]))
finally:
    q.terminate()
    q.wait()
print('%s; console: %s' % ('FAILED' if fails else 'all passed', con))
sys.exit(1 if fails else 0)
