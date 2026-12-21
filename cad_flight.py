from pathlib import Path
import json
import numpy as np
import plotly.graph_objects as go
from lander_core import quat_to_R

DT=np.dtype([('normal','<f4',(3,)),('vertices','<f4',(3,3)),('attribute','<u2')])

def load_mesh(folder):
    folder=Path(folder).expanduser().resolve()
    d=json.loads((folder/'cad_snapshot.json').read_text(encoding='utf-8'))
    p=(folder/d['geometry']['assembly_reference']['file'].replace('\\','/')).resolve()
    if not p.is_relative_to(folder/'geometry') or p.suffix.lower()!='.stl': raise ValueError('Invalid geometry path')
    with p.open('rb') as f:
        h=f.read(84)
        if len(h)!=84: raise ValueError('Invalid STL header')
        n=int.from_bytes(h[80:84],'little')
        if p.stat().st_size!=84+50*n: raise ValueError('Invalid STL length')
        a=np.fromfile(f,dtype=DT,count=n)['vertices'].reshape(-1,3)
    if not len(a) or not np.isfinite(a).all(): raise ValueError('Invalid vertices')
    c=np.array([d['center_of_mass_mm'][k] for k in 'xyz'])
    a=(a-c)[:,[0,2,1]]*np.array([1,-1,1])/1000
    v,inv=np.unique(a,axis=0,return_inverse=True)
    return v,inv.reshape(-1,3),d['mass_kg']

def pose(v,row,close=False):
    p=np.zeros(3) if close else np.array([row[k] for k in ('x','y','z')])
    return v@quat_to_R(np.asarray(row['q'])).T+p,p

def figure(v,f,rows,index,close=False):
    r=rows[index]; w,p=pose(v,r,close); R=quat_to_R(np.asarray(r['q']))
    fig=go.Figure(go.Mesh3d(x=w[:,0],y=w[:,1],z=w[:,2],i=f[:,0],j=f[:,1],k=f[:,2],color='#9bb8cf',lighting=dict(ambient=.55,diffuse=.85,specular=.25),name='CAD assembly',showlegend=True))
    for i,c in enumerate(['red','green','royalblue']):
        a=np.vstack([p,p+R[:,i]*.13]);fig.add_scatter3d(x=a[:,0],y=a[:,1],z=a[:,2],mode='lines',line=dict(color=c,width=6),name='Body '+ 'XYZ'[i])
    fig.add_scatter3d(x=[p[0]],y=[p[1]],z=[p[2]],mode='markers',marker=dict(size=5,color='orange'),name='CoM')
    if not close:
        path=np.array([[s[k] for k in ('x','y','z')] for s in rows]);fig.add_scatter3d(x=path[:,0],y=path[:,1],z=path[:,2],mode='lines',name='CoM path',line=dict(color='cyan',width=3))
    u=np.array([np.tan(np.deg2rad(r['dx'])),np.tan(np.deg2rad(r['dy'])),1]);u=R@u/np.linalg.norm(u);a=np.vstack([p,p+.22*u]);fig.add_scatter3d(x=a[:,0],y=a[:,1],z=a[:,2],mode='lines',line=dict(color='orange',width=5,dash='dash'),name='Simulated thrust direction (at CoM)')
    fig.update_layout(height=700,scene=dict(aspectmode='data',xaxis_title='X (m)',yaxis_title='Y (m)',zaxis_title='Z (m)'),uirevision='cad-flight',margin=dict(l=0,r=0,t=20,b=0))
    return fig

def nozzle_rotation(dx,dy):
    u=np.array([np.tan(np.deg2rad(dx)),np.tan(np.deg2rad(dy)),1.]); u/=np.linalg.norm(u)
    k=np.cross([0.,0.,1.],u); K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]])
    return np.eye(3)+K+K@K/(1+u[2])

def articulated_figure(data,rows,index,close,pivot):
    r=rows[index]; R=quat_to_R(r['q']); p=np.zeros(3) if close else np.array([r[k] for k in 'xyz']); pivot=np.asarray(pivot)
    fig=go.Figure()
    for name,color,opacity in [('fixed','#9bb8cf',.32),('nozzle','#f59e0b',1.)]:
        v=data[name+'_v']; f=data[name+'_f']
        if name=='nozzle': v=(v-pivot)@nozzle_rotation(r['dx'],r['dy']).T+pivot
        w=v@R.T+p
        fig.add_mesh3d(x=w[:,0],y=w[:,1],z=w[:,2],i=f[:,0],j=f[:,1],k=f[:,2],color=color,opacity=opacity,name=name,showlegend=True)
    for i,color in enumerate(['red','green','blue']):
        a=np.vstack([p,p+.13*R[:,i]]); fig.add_scatter3d(x=a[:,0],y=a[:,1],z=a[:,2],mode='lines',line=dict(color=color,width=5),name='Body '+'XYZ'[i])
    a=np.vstack([p,p+.22*R@nozzle_rotation(r['dx'],r['dy'])[:,2]])
    fig.add_scatter3d(x=a[:,0],y=a[:,1],z=a[:,2],mode='lines',name='Thrust direction at CoM',line=dict(color='orange',width=5))
    if not close:
        path=np.array([[s[k] for k in 'xyz'] for s in rows]); fig.add_scatter3d(x=path[:,0],y=path[:,1],z=path[:,2],mode='lines',name='CoM path')
    fig.update_layout(height=650,scene=dict(aspectmode='data'),uirevision='articulated',margin=dict(l=0,r=0,t=20,b=0)); return fig
