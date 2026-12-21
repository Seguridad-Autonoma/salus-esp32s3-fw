import bisect
import gzip
import json
import math
import statistics as st
import sys

candidate = '/hardware/imu_bmi088/data'
reference = '/salus/imu/data'
rows = {candidate: [], reference: []}
with gzip.open(sys.argv[1], 'rt') as stream:
    for line in stream:
        row = json.loads(line)
        if row.get('topic') in rows:
            rows[row['topic']].append((row['stamp'], row['v'][2]))
c, r = (rows[key] for key in (candidate, reference))
ct = [t for t, _ in c]
assert all(a < b for a, b in zip(ct, ct[1:]))
active = [(t,z) for t,z in r if abs(z)>=.03]

def metrics(shift):
    x, y = [], []
    for t,z in active:
        t += shift
        i = bisect.bisect_left(ct,t)
        if i == 0 or i == len(ct):
            continue
        a,u = c[i-1]
        b,v = c[i]
        if b-a > .06:
            continue
        x.append(z)
        y.append(u+(v-u)*(t-a)/(b-a))
    result = dict(candidate_later_s=shift,pairs=len(x),positive=sum(z>0 for z in x),negative=sum(z<0 for z in x))
    if len(x)<10 or not st.pstdev(x) or not st.pstdev(y):
        return result
    fit=st.linear_regression(x,y)
    result.update(sign_agreement=st.mean((a>0)==(b>0) for a,b in zip(x,y)),
                  rmse_rad_s=math.sqrt(st.mean((a-b)**2 for a,b in zip(x,y))),
                  gain=fit.slope,bias_rad_s=fit.intercept,correlation=st.correlation(x,y))
    return result

results=[metrics(i*.005) for i in range(-50,51)]
eligible=[m for m in results if 'correlation' in m and m['pairs']>=.95*max(n['pairs'] for n in results)]
def span(rows):
    z=[v for _,v in rows]
    return [min(z),max(z)]
print(json.dumps(dict(candidate_count=len(c),reference_count=len(r),reference_active=len(active),
                      reference_range_rad_s=span(r),candidate_range_rad_s=span(c),
                      active_threshold_rad_s=.03,max_candidate_interpolation_gap_s=.06,
                      zero_shift=metrics(0),best_correlation=max(eligible,key=lambda m:m['correlation']) if eligible else None),indent=2))
