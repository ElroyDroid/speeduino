#!/usr/bin/env python3
"""Offline MAP calibration from TunerStudio tab-separated text MSL/CSV logs. No ECU writes."""
import argparse,csv,math,statistics,collections,pathlib
RPM=[800,1200,1800,2500,3500,4500,5500,7000]
TPS=[0,2,5,10,20,35,60,100]
def read_log(path):
    with open(path,encoding='utf-8-sig',errors='replace',newline='') as f:
        for line in f:
            delim='\t' if '\t' in line else ','
            fields=next(csv.reader([line],delimiter=delim)); names=[x.strip().lower() for x in fields]
            if {'time','rpm','map','tps'}.issubset(names): break
        else: raise ValueError(f'{path}: no text log header with Time, RPM, MAP, TPS. Export binary MLG as text first.')
        reader=csv.DictReader(f,fieldnames=names,delimiter=delim)
        required=['time','rpm','map','tps','baro pressure','clt','dfco']
        if not all(x in names for x in required): raise ValueError(f'{path}: missing columns {set(required)-set(names)}')
        for row in reader:
            try:
                d={k:float(row[k]) for k in required}
                for k in ['map calibration eligible','vvt1 angle','iac value','map prediction state','prediction tps rate','engine']:
                    if k in names: d[k]=float(row[k])
                if all(math.isfinite(x) for x in d.values()): yield d
            except (TypeError,ValueError,KeyError): continue

def near(v,axis,cap):
    i=min(range(len(axis)),key=lambda i:abs(axis[i]-v))
    widths=[abs(axis[i]-axis[j]) for j in (i-1,i+1) if 0<=j<len(axis)]
    return i if abs(v-axis[i])<=min(cap,min(widths)*.4) else None

def collect(paths):
    cells=collections.defaultdict(list)
    for path in paths:
        q=collections.deque(); last=None; last_accepted=-1e9
        for a in read_log(path):
            t=a['time']; bar=a['baro pressure']; eligible=(70<=a['clt']<110 and 60<=bar<=110 and 10<=a['map']<=bar+2 and a['dfco']==0 and a.get('map calibration eligible',1)==1 and a.get('map prediction state',0)==0 and int(a.get('engine',1))&1)
            if last is not None and (t<=last or t-last>.20): q.clear(); last_accepted=-1e9
            last=t
            if not eligible: q.clear(); continue
            q.append(a)
            while len(q)>1 and t-q[1]['time']>=.5: q.popleft()
            if t-q[0]['time']<.5 or len(q)<6 or t-last_accepted<.2: continue
            def spread(key):
                vals=[p[key] for p in q if key in p]; return max(vals)-min(vals) if vals else 0
            if spread('rpm')>max(100,a['rpm']*.03) or spread('tps')>1 or spread('map')>2.5 or spread('vvt1 angle')>3 or spread('iac value')>3: continue
            if any(abs(p.get('prediction tps rate',0))>10 for p in q): continue
            x=near(statistics.median(p['rpm'] for p in q),RPM,200); y=near(statistics.median(p['tps'] for p in q),TPS,4)
            if x is None or y is None: continue
            cells[y,x].append(statistics.median(min(100,100*p['map']/p['baro pressure']) for p in q)); last_accepted=t
    return cells

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('logs',nargs='+');p.add_argument('--out',default='map_calibration');p.add_argument('--minimum',type=int,default=5);a=p.parse_args()
    if a.minimum<3: p.error('minimum must be at least 3')
    cells=collect(a.logs); base=pathlib.Path(a.out)
    with open(str(base)+'_paste.tsv','w',newline='') as f, open(str(base)+'_coverage.csv','w',newline='') as g:
        w=csv.writer(f,delimiter='\t',lineterminator='\n'); c=csv.writer(g);c.writerow(['TPS %','RPM','accepted windows','MAP % baro median','spread','status'])
        count=0
        for y in reversed(range(8)):
            row=[]
            for x in range(8):
                values=cells[y,x]; mid=statistics.median(values) if values else 0; spread=max(values)-min(values) if values else 0; valid=len(values)>=a.minimum and spread<=8
                row.append(round(mid) if valid else 0);count+=valid
                c.writerow([TPS[y],RPM[x],len(values),round(mid,1),round(spread,1),'review' if valid else 'insufficient/variable'])
            w.writerow(row)
    print(f'{count}/64 cells have usable samples. Zero means uncalibrated, not zero manifold pressure. Review coverage before pasting.')
if __name__=='__main__':main()
