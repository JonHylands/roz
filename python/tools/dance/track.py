import json, sys, collections
def load(f):
    rows=[json.loads(l) for l in open(f)]
    return rows[0]['servos'], [r for r in rows if r['k']=='c']
ids=[1,2,7,8,13,14,15]
for f in sys.argv[1:]:
    names,cyc=load(f)
    per=collections.defaultdict(list); bigstep=collections.Counter()
    for i in range(3,len(cyc)):
        c=cyc[i]
        if not c.get('ax'): continue
        for j,sid in enumerate(ids):
            a=c['ax'][j]
            if a is None: continue
            err=abs(a[0]-cyc[i-2]['goal'][sid-1])   # 40 ms behind is normal
            per[c['nav']].append(err)
        steps=[abs(c['goal'][k]-cyc[i-1]['goal'][k]) for k in range(16)]
        if max(steps[:12])>=28: bigstep[c['nav']]+=1
    print(f.split('/')[-1])
    worst=sorted(((max(v), sum(e>15 for e in v), k) for k,v in per.items()), reverse=True)[:10]
    for m,n,k in worst: print('   %-20s worst lag %3d units, cycles over 15: %3d, leg steps >=28/cycle: %d'%(k,m,n,bigstep[k]))
