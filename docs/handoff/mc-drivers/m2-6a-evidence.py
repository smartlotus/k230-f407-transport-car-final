import json
OUT='evidence/m2/m2-6a'
summ=json.load(open(f'{OUT}/mc-summary.json'))
old=json.load(open('evidence/m2/m2-4b.json'))['montecarlo']['variants']
def row(v):
    c=v['counts']; pf=v['pose_fault_via']; de=v['drive_error_mm']
    return dict(clean=c.get('clean'),stopped=c.get('stopped'),violation=c.get('violation'),
        hold_to=pf.get('HOLD_TIMEOUT'),reloc_to=pf.get('RELOC_TIMEOUT'),
        p50=de.get('p50'),p95=de.get('p95'),mx=de.get('max'),
        pt=v['point_accepts_total'],ed=v['edge_accepts_total'],
        susp=v['suspicious_accepts'],susp_edge=v['suspicious_edge_events'])
new={k:row(v) for k,v in summ['variants'].items()}
oldr={k:row({'counts':v['counts'],'pose_fault_via':v['pose_fault_via'],'drive_error_mm':v['drive_error_mm'],'point_accepts_total':sum(x.get('fix',{}).get('accepts',0) for x in []),'edge_accepts_total':0,'suspicious_accepts':v.get('suspicious_accepts'),'suspicious_edge_events':0}) for k,v in old.items()}
# old stats lack per-run fix sums; pull from m2-4b mc files
import glob
for k in oldr:
    f=f'evidence/m2/m2-4b/mc-{k}.json'
    try:
        res=json.load(open(f)); recs=res['results']
        oldr[k]['pt']=sum((r.get('fix') or {}).get('accepts') or 0 for r in recs)
        oldr[k]['ed']=0
        oldr[k]['susp']=sum(len(r.get('suspicious_events') or []) for r in recs)
    except Exception as e: oldr[k]['err']=str(e)
for k in 'ABCDEFGHIJKLMN':
    v=oldr.get(k) or new.get(k)
    print(k, json.dumps(v)[:400])
