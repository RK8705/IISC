"""Run locally once; copies no private snapshot metadata into deployment assets."""
import json, shutil, argparse
from pathlib import Path
import numpy as np
from cad_flight import DT

def read(p):
    with p.open('rb') as f:
        h=f.read(84); n=int.from_bytes(h[80:84],'little')
        if len(h)!=84 or not n or p.stat().st_size!=84+50*n: raise ValueError(str(p))
        v=np.fromfile(f,dtype=DT,count=n)['vertices'].reshape(-1,3).astype(float)
    if not np.isfinite(v).all(): raise ValueError(str(p))
    return v

def pack(source,out):
    source=Path(source).resolve(); out=Path(out); out.mkdir(parents=True,exist_ok=True)
    d=json.loads((source/'cad_snapshot.json').read_text(encoding='utf-8'))
    def path(m):
        p=(source/m['file'].replace('\\','/')).resolve()
        if not p.is_relative_to(source/'geometry'): raise ValueError('Invalid path')
        return p
    c=np.array([d['center_of_mass_mm'][k] for k in 'xyz'])
    def sim(v): return ((v-c)[:,[0,2,1]]*np.array([1,-1,1])/1000).astype('float32')
    entries={(m['occurrence'],m['body']):m for s in ('geometry','geometry_repair') for m in d.get(s,{}).get('meshes',[])}
    checks={(m['occurrence'],m['body']):m for m in d['coordinate_validation']['results']}
    groups={'fixed':[],'nozzle':[]}; report=[]
    for key,m in entries.items():
        v=read(path(m)); T=np.array(m['occurrence_transform_mm']); inv=np.linalg.inv(T)
        candidates={'raw':v,'forward':v@T[:3,:3].T+T[:3,3],'inverse':v@inv[:3,:3].T+inv[:3,3]}
        ref=np.array(checks[key]['cad_bounds_mm']); scores={k:float(np.max(np.abs(np.array([a.min(0),a.max(0)])-ref))) for k,a in candidates.items()}
        best=min(scores,key=scores.get)
        if scores['raw']<=scores[best]+0.1: best='raw'
        group='nozzle' if 'Nozzle (1):1' in key[0] else 'fixed'
        groups[group].append(sim(candidates[best])); report.append(dict(occurrence=key[0],body=key[1],candidate=best,bounds_error_mm=scores[best]))
    data={}
    for k,parts in groups.items():
        v,f=np.unique(np.concatenate(parts),axis=0,return_inverse=True); data[k+'_v']=v; data[k+'_f']=f.reshape(-1,3).astype('int32')
    np.savez_compressed(out/'articulated.npz',**data)
    shutil.copyfile(path(d['geometry']['assembly_reference']),out/'Hopper_Complete.stl')
    (out/'cad_snapshot.json').write_text(json.dumps({'mass_kg':d['mass_kg'],'center_of_mass_mm':d['center_of_mass_mm'],'geometry':{'assembly_reference':{'file':'geometry/Hopper_Complete.stl'}}}),encoding='utf-8')
    (out/'geometry').mkdir(exist_ok=True); (out/'Hopper_Complete.stl').replace(out/'geometry'/'Hopper_Complete.stl')
    (out/'alignment_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(f'Packed {len(report)} bodies; {sum(r["bounds_error_mm"]>3 for r in report)} exceed 3 mm bounds residual. Articulation is provisional.')
if __name__=='__main__':
    p=argparse.ArgumentParser(); p.add_argument('--source',default=str(Path.home()/'FusionMCP')); p.add_argument('--out',default='assets'); a=p.parse_args(); pack(a.source,a.out)
