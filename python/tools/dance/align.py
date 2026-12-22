import sys, numpy as np, librosa, scipy.signal as ss
# usage: align.py recording.wav song.mp3   (prints where the song starts in the recording)
song, sr = librosa.load(sys.argv[2], sr=22050)
rec, _ = librosa.load(sys.argv[1], sr=22050)
# onset strength envelopes are robust to the phone speaker's colouring
hop = 64
es = librosa.onset.onset_strength(y=song, sr=sr, hop_length=hop)
er = librosa.onset.onset_strength(y=rec, sr=sr, hop_length=hop)
c = ss.correlate(er - er.mean(), es - es.mean(), mode='full', method='fft')
lag = np.argmax(c) - (len(es) - 1)
coarse = lag * hop / sr
# refine on raw audio around the coarse lag
i = int(coarse * sr)
seg_s = song[int(5*sr):int(25*sr)]
seg_r = rec[max(0, i + int(5*sr) - 2205): i + int(25*sr) + 2205]
cc = ss.correlate(seg_r, seg_s, mode='valid', method='fft')
fine = (max(0, i + int(5*sr) - 2205) + np.argmax(np.abs(cc)) - int(5*sr)) / sr
peak = np.max(np.abs(cc)) / (np.linalg.norm(seg_s) * np.sqrt(np.convolve(seg_r**2, np.ones(len(seg_s)), 'valid').max()))
print('song starts in the video at %.4f s (coarse %.3f s), match %.2f' % (fine, coarse, peak))
# check stability: align different parts separately (detects drift or speed difference)
for t0 in (5, 20, 35, 50):
    ss_ = song[int(t0*sr):int((t0+5)*sr)]
    j = int((fine + t0) * sr)
    sr_ = rec[j - 2205: j + int(5*sr) + 2205]
    if len(sr_) < len(ss_): continue
    k = np.argmax(np.abs(ss.correlate(sr_, ss_, mode='valid', method='fft'))) - 2205
    print('  at song %2d s: %+5.1f ms' % (t0, 1000 * k / sr))
