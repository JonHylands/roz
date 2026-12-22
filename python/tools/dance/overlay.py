import sys, subprocess, numpy as np, cv2
sys.path.insert(0, __import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '..', '..'))
import tempfile
from roz import log
log.configure(log_dir=tempfile.mkdtemp(), echo=False)
from roz.robot import Roz
from roz.dances import ImRozNavigator
# usage (from the work folder holding video/pts.txt): overlay.py in.mp4 out.mp4 SONG_IN_VIDEO_S [FRAME_RATE]
#   FRAME_RATE: exactly the source's avg_frame_rate from ffprobe (a near value drifts the picture)
SRC, OUT, SIV = sys.argv[1], sys.argv[2], float(sys.argv[3])
BEAT, FIRST = 60 / 110, 0.213
nav = ImRozNavigator(Roz(urc_port_name=None), clock=lambda: 0)
keys = [(t, label) for t, p, label, how in nav.timeline.keys if label]
pts = np.array([float(l) for l in open('video/pts.txt')])
W, H = 960, 540
dec = subprocess.Popen(['ffmpeg', '-v', 'error', '-i', SRC, '-fps_mode', 'passthrough', '-vf', 'scale=%d:%d' % (W, H),
                        '-pix_fmt', 'bgr24', '-f', 'rawvideo', '-'], stdout=subprocess.PIPE)
enc = subprocess.Popen(['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'bgr24', '-s', '%dx%d' % (W, H),
                        '-r', sys.argv[4] if len(sys.argv) > 4 else '30', '-i', '-', '-i', SRC, '-map', '0:v', '-map', '1:a', '-c:v', 'libx264',
                        '-crf', '20', '-pix_fmt', 'yuv420p', '-c:a', 'aac', '-shortest', OUT], stdin=subprocess.PIPE)
for i, t in enumerate(pts):
    buf = dec.stdout.read(W * H * 3)
    if len(buf) < W * H * 3: break
    f = np.frombuffer(buf, np.uint8).reshape(H, W, 3).copy()
    s = t - SIV                                     # song time of this frame
    if s >= 0:
        b = (s - FIRST) / BEAT
        since = (b - np.floor(b)) * BEAT            # seconds since the last beat
        n = int(np.floor(b))
        bar, beat = n // 4, n % 4 + 1
        if since < 0.07:                            # the beat: about 2 frames
            cv2.circle(f, (70, 70), 45, (0, 0, 255) if beat == 1 else (0, 200, 255), -1)
        else:
            cv2.circle(f, (70, 70), 45, (80, 80, 80), 3)
        label = max([k for k in keys if k[0] <= s + 1e-6] or [(0, '')])[1]
        cv2.putText(f, 'bar %d beat %d   song %.2f s' % (bar, beat, s), (130, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
        cv2.putText(f, label, (130, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 0), 2)
    enc.stdin.write(f.tobytes())
enc.stdin.close(); enc.wait()
print('done')
