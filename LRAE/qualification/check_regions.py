#!/usr/bin/env python3
"""只读抽查：输出栅格代价及相邻实测点云的独立几何统计，不替代 fitplane。"""
import argparse
import csv
import json
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

p=argparse.ArgumentParser(); p.add_argument('directory'); a=p.parse_args()
root=Path(a.directory); z=np.load(root/'grid.npz')
g=z['data']; origin=z['origin']; res=float(z['resolution'])
cloud=np.load(root/'registered_point_cloud.npz')['points'][:,:3]
tree=cKDTree(cloud[:,:2]); rows=[]
for iy,ix in zip(*np.where(g>=0)):
    xy=origin[:2]+res*(np.array([ix,iy])+0.5)
    ids=tree.query_ball_point(xy,0.36)
    pts=cloud[ids]
    pts=pts[np.all(np.abs(pts[:,:2]-xy)<=0.25,axis=1)]
    if len(pts)<10: continue
    centered=pts-pts.mean(axis=0)
    _,_,v=np.linalg.svd(centered,full_matrices=False)
    normal=v[-1]
    slope=float(np.degrees(np.arccos(np.clip(abs(normal[2]),0,1))))
    flatness=float(np.mean((centered@normal)**2))
    rows.append(dict(x=float(xy[0]),y=float(xy[1]),ix=int(ix),iy=int(iy),cost=int(g[iy,ix]),
                     points=len(pts),raw_pca_slope_deg=slope,raw_pca_flatness_m2=flatness,
                     z_span=float(np.ptp(pts[:,2])),z_mean=float(pts[:,2].mean())))
with (root/'region_candidates.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=rows[0]); w.writeheader(); w.writerows(rows)
flat=[r for r in rows if r['cost']<15 and r['raw_pca_slope_deg']<6]
slope=[r for r in rows if 10<=r['cost']<90 and 10<r['raw_pca_slope_deg']<38 and r['raw_pca_flatness_m2']<0.003]
obs=[r for r in rows if r['cost']==100 and (r['raw_pca_slope_deg']>40 or r['raw_pca_flatness_m2']>=0.01)]
selected={}
for name,candidates,key in [('A_flat',flat,lambda r:r['points']),('B_slope',slope,lambda r:r['raw_pca_slope_deg']),('C_obstacle',obs,lambda r:r['z_span'])]:
    selected[name]=max(candidates,key=key) if candidates else None
(root/'region_checks.json').write_text(json.dumps(selected,indent=2)+'\n')
print(json.dumps(selected,indent=2))
print('candidate_counts',len(rows),len(flat),len(slope),len(obs))
