import sys, itertools, tempfile
sys.path.insert(0, __import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '..', '..'))
from unittest import mock
from roz import log
log.configure(log_dir=tempfile.mkdtemp(), echo=False)
from roz.robot import Roz
from roz.sim import SimInterface
from roz.dances import ImRozNavigator
from roz.navigators import BodyPose
r=Roz(urc_port_name=None); r.interface=SimInterface(r)
ticks=itertools.count()
nav=ImRozNavigator(r, clock=lambda: next(ticks)*0.02)
keys=nav.timeline.keys
applied=[]
with mock.patch('roz.navigators.log'):
    while not nav.finished:
        r.update(); nav.update()
        applied.append((nav.song_s, getattr(nav,'applied',None)))
F=BodyPose.FIELDS
def dist(a,b): return max(abs(getattr(a,n)-getattr(b,n)) for n in F)
short=[]
for i in range(1,len(keys)):
    t, pose, label, how = keys[i]; t0, prev = keys[i-1][0], keys[i-1][1]
    size=dist(prev,pose)
    if size<3: continue
    # applied pose at the key's time
    a=min(applied, key=lambda x: abs(x[0]-t))[1]
    if a is None: continue
    missed=dist(a,pose)
    short.append((missed/size, label, round(t,2), how, round(size), round(missed)))
cut=[s for s in short if s[0]>0.1]
print('moves: %d, cut short by more than 10%%: %d'%(len(short), len(cut)))
for s in sorted(cut, reverse=True)[:15]: print('  %3.0f%% short  %-18s at %5.2f s (%s) move %d, missed by %d'%(100*s[0],s[1],s[2],s[3],s[4],s[5]))
