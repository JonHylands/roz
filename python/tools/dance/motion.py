import sys, subprocess, numpy as np, cv2
src, out = sys.argv[1], sys.argv[2]
W, H = 480, 270
p = subprocess.Popen(['ffmpeg', '-v', 'error', '-i', src, '-fps_mode', 'passthrough', '-vf', 'scale=%d:%d' % (W, H), '-pix_fmt', 'gray', '-f', 'rawvideo', '-'], stdout=subprocess.PIPE)
prev, rows = None, []
while True:
    buf = p.stdout.read(W * H)
    if len(buf) < W * H: break
    f = np.frombuffer(buf, np.uint8).reshape(H, W)
    if prev is not None:
        flow = cv2.calcOpticalFlowFarneback(prev, f, None, 0.5, 3, 15, 3, 5, 1.2, 0)
        # camera motion: the median flow of the frame's border (the floor); the robot: what moves
        # differently from it, anywhere
        border = np.concatenate([flow[:40].reshape(-1, 2), flow[-40:].reshape(-1, 2), flow[:, :60].reshape(-1, 2), flow[:, -60:].reshape(-1, 2)])
        cam = np.median(border, axis=0)
        rel = np.linalg.norm(flow - cam, axis=2)
        moving = rel > 0.5
        rows.append((np.linalg.norm(cam), rel[moving].sum() / (W * H), moving.mean()))
    else:
        rows.append((0, 0, 0))
    prev = f
np.save(out, np.array(rows))
print(len(rows), 'frames')
