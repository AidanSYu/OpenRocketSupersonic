#!/usr/bin/env python3
"""Combine the harness CSVs of both programs: headline stock option, per-benchmark table,
per-Mach tables, regime highlights, ORP-worse list."""
import csv, sys, collections, math, os

res = sys.argv[1]
progs = {'orp': 'openrocket-plus', 'stock': 'openrocket-24.12'}
rows = []
summ = []
for p in progs.values():
    with open(os.path.join(res, p, 'aero_benchmarks_long.csv')) as f:
        rows += list(csv.DictReader(f))
    with open(os.path.join(res, p, 'aero_benchmarks_summary.csv')) as f:
        summ += list(csv.DictReader(f))

def num(x):
    try:
        return float(x)
    except Exception:
        return float('nan')

# ---- headline option per (benchmark, quantity, metric) for stock: lowest metric value
groups = collections.defaultdict(list)
for s in summ:
    groups[(s['benchmark'], s['quantity'], s['metric'])].append(s)

headline = {}  # (bench, qty) -> stock option (by the first metric listed for that quantity)
out = []
for key, ss in groups.items():
    orp = [s for s in ss if s['program'] == progs['orp']]
    st = [s for s in ss if s['program'] == progs['stock']]
    stv = [(num(s['value']), s['option'], s) for s in st]
    finite = [t for t in stv if not math.isnan(t[0])]
    best = min(finite) if finite else (stv[0] if stv else None)
    if (key[0], key[1]) not in headline and best is not None:
        headline[(key[0], key[1])] = best[1]
    out.append((key, orp, stv, best))

print('\n=== Per-benchmark metrics ===')
print(f"{'benchmark':14s} {'quantity':24s} {'metric':22s} {'n':>3s} {'Mach':>11s} {'ORP':>9s} {'stock(best)':>11s} {'opt':8s} alternates")
for key, orp, stv, best in sorted(out):
    o = orp[0] if orp else None
    alts = ' '.join(f"{opt}={v:.3g}" for v, opt, s in sorted(stv, key=lambda t: t[1]) if best is None or opt != best[1])
    n = o['n'] if o else (best[2]['n'] if best else '')
    mr = f"{num(o['mach_min']):.2f}-{num(o['mach_max']):.2f}" if o else ''
    print(f"{key[0]:14s} {key[1]:24s} {key[2]:22s} {n:>3s} {mr:>11s} {num(o['value']) if o else float('nan'):9.3f} "
          f"{best[0] if best else float('nan'):11.3f} {best[1] if best else '':8s} {alts}")

# ---- per-point join
def pts(bench, qty, prog, opt=None):
    r = [x for x in rows if x['benchmark'] == bench and x['quantity'] == qty and x['program'] == prog]
    if opt is not None:
        r = [x for x in r if x['option'] == opt]
    return r

def per_mach(bench, qty):
    o = pts(bench, qty, progs['orp'])
    sopts = sorted({x['option'] for x in pts(bench, qty, progs['stock'])})
    head = headline.get((bench, qty))
    print(f"\n=== {bench} {qty} per point (stock headline {head}; other stock options shown) ===")
    print(f"{'case':16s} {'Mach':>6s} {'alpha':>5s} {'ref':>9s} {'ORP':>9s} {'err%':>7s} | " +
          ' | '.join(f"{so:>8s} {'err%':>7s}" for so in sopts))
    for i, x in enumerate(o):
        line = f"{x['case'][:16]:16s} {num(x['mach']):6.3f} {num(x['alpha_deg']):5.2f} {num(x['reference_value']):9.4f} {num(x['value']):9.4f} {num(x['err_pct']):+7.1f} | "
        cells = []
        for so in sopts:
            s = pts(bench, qty, progs['stock'], so)
            y = s[i] if i < len(s) else None
            cells.append(f"{num(y['value']):8.4f} {num(y['err_pct']):+7.1f}" if y else ' ' * 16)
        print(line + ' | '.join(cells))

for b, q in [('BF_CD', 'CD'), ('BF_CNA', 'CNa_zero_alpha'), ('BF_CNA', 'CNa_at_range_yaw'), ('BF_CNA', 'CNa_transonic_shot'),
             ('ARCAS_STAB', 'CNa_per_deg'), ('ARCAS_STAB', 'xCP_pct_length'), ('ARCAS_CA', 'CA_alpha0'),
             ('HYPER_CONE', 'CD'), ('RM10_TN3320', 'CD_fore'), ('RM10_TN3320', 'CD_total'), ('TMX653', 'fin_CNa_increment'),
             ('BUNESCU_CFD', 'C_X'), ('BUNESCU_CFD', 'C_N'), ('TN3393_BASE', 'Cpb_turbulent_function'),
             ('TN3393_BASE', 'Cpb_laminar_function'), ('TN3393_BASE', 'Cpb_turbulent_vehicle'), ('TN3393_BASE', 'Cpb_laminar_vehicle'),
             ('AGARD_B', 'CD_wing_ref'), ('A52H28', 'CD_fore'), ('TN3650_WING', 'wing_CD_6pct'),
             ('RM10_R1160', 'fin_foredrag_increment'), ('RM10_R1160', 'finned_total'), ('RM10_R1160', 'body_total'),
             ('HART_L52E06', 'CDB_configA'), ('HART_L52E06', 'CDB_configC'), ('HART_L52E06', 'CD_total_configA'),
             ('HART_L52E06', 'CD_total_configE'), ('ACKERET', 'fin_pressure_CD'), ('BODY_CNA', 'Landrum_growth_2_to_4')]:
    per_mach(b, q)

# ---- regime highlights over total-drag benchmarks (stock at its per-quantity headline option)
DRAG = [('BF_CD', 'CD'), ('ARCAS_CA', 'CA_alpha0'), ('RM10_TN3320', 'CD_total'), ('RM10_R1160', 'body_total'),
        ('RM10_R1160', 'finned_total'), ('HYPER_CONE', 'CD'), ('A52H28', 'CD_fore'), ('BUNESCU_CFD', 'C_X'),
        ('HART_L52E06', 'CD_total_configA'), ('HART_L52E06', 'CD_total_configE'), ('AGARD_B', 'CD_wing_ref')]

def pooled(lo, hi=99.0, qtys=DRAG, worst=False):
    acc = {'orp': [], 'stock': []}
    for b, q in qtys:
        o = [x for x in pts(b, q, progs['orp']) if x['in_metric'] == 'true']
        sopts = sorted({x['option'] for x in pts(b, q, progs['stock'])})
        if worst and len(sopts) > 1:
            # stock option with the highest MAPE over the same subset
            def mape(opt):
                s = [x for x in pts(b, q, progs['stock'], opt) if x['in_metric'] == 'true' and lo < num(x['mach']) <= hi]
                return sum(abs(num(x['err_pct'])) for x in s) / max(1, len(s))
            so = max(sopts, key=mape)
        else:
            so = headline.get((b, q), sopts[0] if sopts else None)
        s = [x for x in pts(b, q, progs['stock'], so) if x['in_metric'] == 'true']
        for x in o:
            if lo < num(x['mach']) <= hi:
                acc['orp'].append(abs(num(x['err_pct'])))
        for x in s:
            if lo < num(x['mach']) <= hi:
                acc['stock'].append(abs(num(x['err_pct'])))
    return {k: (sum(v) / len(v) if v else float('nan'), len(v)) for k, v in acc.items()}

print('\n=== Regime highlights: pooled total-drag MAPE (stock at its headline option per benchmark) ===')
for lo, hi, name in [(0, 1.0, 'M <= 1'), (1.0, 99, 'M > 1'), (3.0, 99, 'M > 3'), (5.0, 99, 'M > 5'), (1.0, 3.0, '1 < M <= 3')]:
    r = pooled(lo, hi)
    print(f"{name:10s} ORP {r['orp'][0]:6.2f}% (n={r['orp'][1]})   stock {r['stock'][0]:6.2f}% (n={r['stock'][1]})")
# per benchmark M>1 / M>3
print('\n per benchmark (M>1 | M>3):')
for b, q in DRAG:
    r1 = pooled(1.0, 99, [(b, q)])
    r3 = pooled(3.0, 99, [(b, q)])
    print(f"  {b:12s} {q:18s} M>1 ORP {r1['orp'][0]:6.2f} stock {r1['stock'][0]:6.2f} (n={r1['orp'][1]}) | M>3 ORP {r3['orp'][0]:6.2f} stock {r3['stock'][0]:6.2f} (n={r3['orp'][1]})")

STAB = [('BF_CNA', 'CNa_zero_alpha'), ('BF_CNA', 'CNa_at_range_yaw'), ('ARCAS_STAB', 'CNa_per_deg'), ('TMX653', 'fin_CNa_increment'),
        ('BODY_CNA', 'CNa_cone_cylinder'), ('BUNESCU_CFD', 'C_N')]
print('\n=== Normal-force slope, pooled MAPE (supersonic) ===')
for lo, name in [(1.0, 'M > 1'), (3.0, 'M > 3'), (5.0, 'M > 5')]:
    r = pooled(lo, 99, STAB)
    print(f"{name:6s} ORP {r['orp'][0]:6.2f}% (n={r['orp'][1]})  stock {r['stock'][0]:6.2f}% (n={r['stock'][1]})")
for b, q in STAB:
    r = pooled(1.0, 99, [(b, q)])
    r3 = pooled(3.0, 99, [(b, q)])
    print(f"  {b:12s} {q:18s} M>1 ORP {r['orp'][0]:6.2f} stock {r['stock'][0]:6.2f} (n={r['orp'][1]}) | M>3 ORP {r3['orp'][0]:6.2f} stock {r3['stock'][0]:6.2f} (n={r3['orp'][1]})")

print('\n=== Arcas xCP abs error (%L), M>=1.8 and M>3 ===')
for lo, name in [(1.79, 'M>=1.8'), (3.0, 'M>3')]:
    for prog in ('orp', 'stock'):
        b, q = 'ARCAS_STAB', 'xCP_pct_length'
        so = None if prog == 'orp' else headline.get((b, q))
        s = [x for x in pts(b, q, progs[prog], so) if num(x['mach']) > lo]
        print(f"  {name} {prog}: {sum(abs(num(x['err_pct'])) for x in s)/len(s):.2f} %L (n={len(s)}) opt={so}")

# ---- ORP worse than stock: per summary metric and per point
print('\n=== Metrics where ORP is worse than stock (stock headline option) ===')
for key, orp, stv, best in sorted(out):
    if not orp or best is None:
        continue
    ov = num(orp[0]['value'])
    if not math.isnan(best[0]) and not math.isnan(ov) and ov > best[0]:
        print(f"  {key[0]:14s} {key[1]:24s} {key[2]:22s} ORP {ov:.3f} > stock {best[0]:.3f} ({best[1]})")
print('\n=== Metrics where ORP is worse than at least one stock option ===')
for key, orp, stv, best in sorted(out):
    if not orp:
        continue
    ov = num(orp[0]['value'])
    worse = [(v, o) for v, o, s in stv if not math.isnan(v) and v < ov]
    if worse and not (best and best[0] < ov):
        print(f"  {key[0]:14s} {key[1]:24s} {key[2]:22s} ORP {ov:.3f}; stock options better: {worse}")

print('\n=== Points where |ORP err| > |stock headline err| (in-metric points) ===')
cnt = collections.Counter(); tot = collections.Counter()
for (b, q), so in sorted(headline.items()):
    o = [x for x in pts(b, q, progs['orp'])]
    s = [x for x in pts(b, q, progs['stock'], so)]
    for x, y in zip(o, s):
        if x['in_metric'] != 'true' or math.isnan(num(y['err_pct'])) or math.isnan(num(x['err_pct'])):
            continue
        tot[(b, q)] += 1
        if abs(num(x['err_pct'])) > abs(num(y['err_pct'])):
            cnt[(b, q)] += 1
            print(f"  {b:12s} {q:22s} {x['case'][:18]:18s} M {num(x['mach']):5.2f} a {num(x['alpha_deg']):4.1f} ref {num(x['reference_value']):9.4f} ORP {num(x['value']):9.4f} ({num(x['err_pct']):+6.1f}%) stock[{so}] {num(y['value']):9.4f} ({num(y['err_pct']):+6.1f}%)")
print('\n counts ORP-worse/total per quantity:')
for k in sorted(tot):
    print(f"  {k[0]:12s} {k[1]:24s} {cnt[k]}/{tot[k]}")
