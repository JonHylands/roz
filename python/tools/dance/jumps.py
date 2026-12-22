import sys, itertools, tempfile
sys.path.insert(0, __import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), '..', '..'))
from unittest import mock
from roz import log, bodylimits
log.configure(log_dir=tempfile.mkdtemp(), echo=False)
from roz.robot import Roz
from roz.sim import SimInterface
from roz.dances import ImRozNavigator
r=Roz(urc_port_name=None); r.interface=SimInterface(r)
ticks=itertools.count()
nav=ImRozNavigator(r, clock=lambda: next(ticks)*0.02)
last=r.standing_pose(); worst={}
with mock.patch('roz.navigators.log'):
    while not nav.finished:
        r.update(); now=[s.desired_position for s in r.servos]
        mv=[abs(a-b) for a,b in zip(now,last)]
        leg=max(mv[:12]); oth=max(mv[12:]); w=worst.get(nav.label,(0,0,0,0))
        worst[nav.label]=(max(w[0],leg),max(w[1],oth),nav.song_s if leg>w[0] else w[2], mv.index(leg)+1 if leg>w[0] else w[3])
        last=now; nav.update()
for k,v in sorted(worst.items(), key=lambda kv:-kv[1][0])[:12]: print('%-20s legs %2d (servo %d) head/tail %2d at %.2f'%(k,v[0],v[3],v[1],v[2]))
