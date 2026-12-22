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
gap=lambda a,b: max(abs(getattr(a,n)-getattr(b,n)) for n in BodyPose.FIELDS)
lags=[]; behind=0; worst=(0,None)
with mock.patch('roz.navigators.log'):
    while not nav.finished:
        r.update(); nav.update()
        tgt=nav.timeline.pose_at(nav.song_s)
        if tgt and getattr(nav,'applied',None) is not None:
            g=gap(nav.applied,tgt[0])
            if g>2: behind+=1
            if g>worst[0]: worst=(g,(tgt[1],round(nav.song_s,2)))
print('cycles more than 2 mm/deg behind the timeline: %d of %d'%(behind, int(nav.song_s/0.02)))
print('worst gap', worst)
# how long after each key time does the applied pose reach the key (within 2)
