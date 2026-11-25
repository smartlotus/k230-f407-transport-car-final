import json
OUT='evidence/m2/m2-6a'
summ=json.load(open(f'{OUT}/mc-summary.json'))
def stats(v):
    c=v['counts']; pf=v['pose_fault_via']; de=v['drive_error_mm']; dd=v.get('dock_error_mm',{})
    return {"clean":c.get('clean'),"stopped":c.get('stopped'),"violation":c.get('violation'),
      "hold_timeout":pf.get('HOLD_TIMEOUT'),"reloc_timeout":pf.get('RELOC_TIMEOUT'),
      "pose_direct":pf.get('POSE_DIRECT'),
      "drive_err_mm":{"p50":de.get('p50'),"p95":de.get('p95'),"max":de.get('max')},
      "dock_err_mm":{"p50":dd.get('p50'),"p95":dd.get('p95'),"max":dd.get('max')} if dd else None,
      "point_accepts_total":v['point_accepts_total'],"edge_accepts_total":v['edge_accepts_total'],
      "point_accepts_per_run":v['point_accepts_per_run'],
      "suspicious_accepts":v['suspicious_accepts'],"suspicious_edge_events":v['suspicious_edge_events'],
      "digest":v['digest']}
GN={k:stats(v) for k,v in summ['variants'].items()}
# A-F from m2-4b evidence + their mc files for accept counts
old=json.load(open('evidence/m2/m2-4b.json'))['montecarlo']['variants']
AF={}
for k,v in old.items():
    res=json.load(open(f'evidence/m2/m2-4b/mc-{k}.json'))
    recs=res['results']
    s=stats({'counts':v['counts'],'pose_fault_via':v['pose_fault_via'],'drive_error_mm':v['drive_error_mm'],
             'dock_error_mm':v.get('dock_error_mm',{}),'point_accepts_total':sum((r.get('fix') or {}).get('accepts') or 0 for r in recs),
             'edge_accepts_total':0,'point_accepts_per_run':v.get('fix_frames',{}).get('accepts_per_run'),
             'suspicious_accepts':v.get('suspicious_accepts'),
             'suspicious_edge_events':0,'digest':v.get('digest','')})
    AF[k]=s
json.dump({"G-N":GN,"A-F":AF},open('/tmp/m26a-table.json','w'),indent=1)
print('G-N:'); [print(' ',k,json.dumps(GN[k])[:230]) for k in GN]
print('A-F spot:', json.dumps(AF['B'])[:230])
