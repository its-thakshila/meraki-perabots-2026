"""Compare two test_s1_vhw.py outputs:  python tools/compare_s1.py base.txt new.txt"""
import re, statistics, sys

def load(p):
    rows = {}
    for l in open(p).read().split("SUMMARY")[-1].splitlines():
        if "@" not in l:
            continue
        tag = l.split()[0]
        m = re.search(r"DONE\s+([\d.]+) s", l)
        rows[tag] = (float(m.group(1)) if m else None, int(re.search(r"collisions=(\d+)", l).group(1)))
    return rows

a, b = load(sys.argv[1]), load(sys.argv[2])
for name, r in (("base", a), ("new", b)):
    t = [v[0] for v in r.values() if v[0] is not None]
    print(f"{name:5s} done {len(t)}/{len(r)}  collisions {sum(v[1] for v in r.values())}  "
          f"median {statistics.median(t):.1f} s  mean {sum(t)/len(t):.1f} s")
both = [k for k in a if a[k][0] and b.get(k, (None,))[0]]
print(f"on the {len(both)} runs both finished: median time change "
      f"{statistics.median(b[k][0] - a[k][0] for k in both):+.1f} s")
for k in sorted(set(a) | set(b)):
    x, y = a.get(k, (None, 0)), b.get(k, (None, 0))
    if (x[0] is None) != (y[0] is None) or x[1] != y[1]:
        f = lambda v: f"{v[0]:.1f} s" if v[0] else "FAIL"
        print(f"  {k:14s} {f(x):>8s} c{x[1]}  ->  {f(y):>8s} c{y[1]}")
