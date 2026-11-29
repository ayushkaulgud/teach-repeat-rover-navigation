"""Same hazard, start pose moved. The original question, asked on its own."""
import sys, csv
sys.path.insert(0, 'src')
import numpy as np
from crevice_world import load_demonstrations, crossing_offsets
from crevice_transfer import Library, run_method
from crevice_transfer_study import displace_start, crossing_error

METHODS = ("local_astar", "raw_waypoints", "dmp_crevice_frame",
           "guided_waypoints", "guided_crevice_frame")
demos = [d for d in load_demonstrations('data/crevice/demos_v2.json')
         if any(c.has_neck for c in d.layout.crevices)]
rows = []
for demo in demos:
    lib = Library.learn(demo)
    for lateral, heading in ((0.0, 0.0), (0.5, 8.0), (1.0, 15.0),
                             (2.0, 25.0), (3.0, 40.0)):
        rng = np.random.default_rng(int(1000 * lateral) + 7)
        for trial in range(8 if lateral else 1):
            L = displace_start(demo.layout, rng, lateral_m=max(lateral, 1e-9),
                               heading_deg=max(heading, 1e-9))
            if L.clearance(*L.start) <= 0:
                continue
            offset = float(np.linalg.norm(L.start - demo.layout.start))
            for m in METHODS:
                r = run_method(m, lib, L)
                rows.append(dict(demo=demo.index, lateral=lateral,
                                 heading=heading, offset_m=round(offset, 3),
                                 method=m, success=int(r.success),
                                 crossing_error=round(crossing_error(demo, L, r.path), 4)))
    print('demo', demo.index, 'done', flush=True)
with open('results/crevice/displaced_starts.csv', 'w', newline='') as h:
    w = csv.DictWriter(h, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print('\n%-22s %s' % ('method', '  '.join('%5.1fm' % l for l in (0.0,0.5,1.0,2.0,3.0))))
for m in METHODS:
    cells = []
    for lateral in (0.0, 0.5, 1.0, 2.0, 3.0):
        sub = [r for r in rows if r['method'] == m and r['lateral'] == lateral]
        cells.append('%4.0f%%' % (100*np.mean([r['success'] for r in sub])) if sub else '   -')
    print('%-22s %s' % (m, '   '.join(cells)))
