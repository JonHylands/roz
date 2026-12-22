import json, numpy as np, scipy.signal as ss
# usage (from the work folder holding video/): sync.py run.jsonl TAP_MS SONG_IN_VIDEO_S
#   TAP_MS: the robot ms of 'Got URC command - resuming' in the main log; SONG_IN_VIDEO_S: from align.py
import sys
TAP_MS, SONG_IN_VIDEO = int(sys.argv[2]), float(sys.argv[3])
rows = [json.loads(l) for l in open(sys.argv[1])]
cyc = [r for r in rows if r['k'] == 'c']
t_run = np.array([(c['ms'] - TAP_MS) / 1000 for c in cyc])
goal = np.array([c['goal'] for c in cyc], float)
cmd = np.r_[0, np.abs(np.diff(goal, axis=0)).sum(1)]                 # commanded motion
ax = np.array([[a[0] if a else np.nan for a in c['ax']] for c in cyc], float)
act = np.r_[0, np.nansum(np.abs(np.diff(ax, axis=0)), 1)]             # measured motion (7 servos)
cmd7 = np.r_[0, np.abs(np.diff(goal[:, [0,1,6,7,12,13,14]], axis=0)).sum(1)]
pts = np.array([float(l) for l in open('video/pts.txt')])
m = np.load('video/motion.npy')[:, 1]
vt = pts[:len(m)]
vt_mid = vt - np.r_[0, np.diff(vt)] / 2                                 # flow between frames: their midpoint
grid = np.arange(0, 58, 0.005)
def on(t, x):
    return np.interp(grid, t, x)
V = on(vt_mid - SONG_IN_VIDEO, m)                                       # video motion on the song clock (s)
def lag(sig_t, sig):
    S = on(sig_t, sig)
    a, b = (V - V.mean()) / V.std(), (S - S.mean()) / S.std()
    lags = np.arange(-120, 121)                                          # +-600 ms
    c = [np.dot(a[max(0, k):len(a) + min(0, k)], b[max(0, -k):len(b) - max(0, k)]) / len(a) for k in lags]
    k = lags[int(np.argmax(c))]
    return k * 5, max(c)
print('video motion behind, on the song clock (+ = the video later):')
for name, x in (('commanded (all 16 goals)', cmd), ('commanded (7 read servos)', cmd7), ('measured (7 read servos)', act)):
    l, c = lag(t_run, x)
    print('   %-26s %+4d ms   (correlation %.2f)' % (name, l, c))
# per stretch of the song
print('commanded vs video, by part of the song:')
for t0 in range(0, 56, 8):
    sel = (grid >= t0) & (grid < t0 + 8)
    S = on(t_run, cmd)
    best = None
    for k in range(-60, 61):
        a = V[sel]; idx = np.nonzero(sel)[0] - k
        if idx.min() < 0 or idx.max() >= len(S): continue
        b = S[idx]
        c = np.corrcoef(a, b)[0, 1]
        if best is None or c > best[1]: best = (k * 5, c)
    print('   %2d-%2d s  %+4d ms  (%.2f)' % (t0, t0 + 8, *best))
