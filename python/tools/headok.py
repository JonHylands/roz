# Head read failures in cycle logs: count, spells, error messages. python3 tools/headok.py logs/runs/*.jsonl
import json, sys, glob
for path in sys.argv[1:]:
    cyc = []; errs = []; hdr = None
    for line in open(path):
        r = json.loads(line)
        if r['k'] == 'run': hdr = r
        elif r['k'] == 'c': cyc.append(r)
        elif r['k'] == 'ev' and 'sensor group' in r.get('msg', ''): errs.append(r)
    if not cyc: continue
    bad = [c for c in cyc if c.get('head_ok') is False]
    t0 = cyc[0]['ms']
    # bad spells: runs of consecutive bad cycles
    spells = []; cur = None
    for c in cyc:
        if c.get('head_ok') is False:
            if cur is None: cur = [c['ms'], c['ms'], 0]
            cur[1] = c['ms']; cur[2] += 1
        elif cur: spells.append(cur); cur = None
    if cur: spells.append(cur)
    msgs = {}
    for e in errs:
        m = e['msg'].split(' - ')[-1][:70]; msgs[m] = msgs.get(m, 0) + 1
    print('{}: {} cycles, {} head fails ({:.1f}%), {} spells, longest {} cycles'.format(
        path.split('/')[-1], len(cyc), len(bad), 100 * len(bad) / len(cyc), len(spells), max((s[2] for s in spells), default=0)))
    for s in sorted(spells, key=lambda s: -s[2])[:4]:
        print('   spell at {:.1f}-{:.1f} s: {} cycles'.format((s[0] - t0) / 1000, (s[1] - t0) / 1000, s[2]))
    for m, n in sorted(msgs.items(), key=lambda x: -x[1])[:3]:
        print('   {} x {}'.format(n, m))
