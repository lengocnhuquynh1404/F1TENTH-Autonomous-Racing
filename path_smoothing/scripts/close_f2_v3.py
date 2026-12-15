#!/usr/bin/env python3
"""Offline local C2-style closure search for an F2 open path. No ROS commands."""
import argparse
import csv
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt


def arc(p):
    return np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]


def wrap(t):
    return np.arctan2(np.sin(t), np.cos(t))


def signed_curvature(d, dd):
    speed = np.linalg.norm(d, axis=-1)
    return (d[...,0]*dd[...,1]-d[...,1]*dd[...,0])/np.maximum(speed, 1e-12)**3


class MapCheck:
    def __init__(self, path):
        cfg = yaml.safe_load(path.read_text())
        self.res = float(cfg['resolution'])
        self.ox, self.oy, rot = map(float,cfg['origin'])
        if abs(rot)>1e-8 or str(cfg.get('mode','trinary')).lower()!='trinary':
            raise ValueError('Expected an unrotated trinary map')
        im=np.asarray(Image.open(path.parent/cfg['image']).convert('L'),dtype=float)
        prob=im/255 if cfg.get('negate',0) else 1-im/255
        free=prob<float(cfg.get('free_thresh',0.196))
        self.h,self.w=free.shape
        self.edt=distance_transform_edt(np.pad(free,1,constant_values=False))[1:-1,1:-1]*self.res
        x,y=np.meshgrid(np.linspace(-.08,.42,31),np.linspace(-.135,.135,19))
        self.lx,self.ly=x.ravel(),y.ravel()

    def lookup(self,x,y):
        col=np.floor((x-self.ox)/self.res).astype(int)
        row=self.h-1-np.floor((y-self.oy)/self.res).astype(int)
        good=(col>=0)&(col<self.w)&(row>=0)&(row<self.h)
        return np.where(good,self.edt[np.clip(row,0,self.h-1),np.clip(col,0,self.w-1)],0.)

    def body(self,p,yaw):
        out=[]
        for i in range(0,len(p),128):
            a=p[i:i+128]; t=yaw[i:i+128,None]
            x=a[:,0,None]+np.cos(t)*self.lx-np.sin(t)*self.ly
            y=a[:,1,None]+np.sin(t)*self.lx+np.cos(t)*self.ly
            out.extend(self.lookup(x,y).min(axis=1))
        return np.asarray(out)


def bridge(a,b,da,db,ka,kb,l0,l1):
    # Quintic Hermite: matches position, tangent direction, signed curvature.
    n0=np.array([-da[1],da[0]]); n1=np.array([-db[1],db[0]])
    c0=a; c1=l0*da; c2=.5*ka*l0*l0*n0
    rhs=np.vstack([b-c0-c1-c2,l1*db-c1-2*c2,kb*l1*l1*n1-2*c2])
    c3,c4,c5=np.linalg.solve([[1,1,1],[3,4,5],[6,12,20]],rhs)
    c=np.vstack([c0,c1,c2,c3,c4,c5])
    t=np.linspace(0,1,max(301,int(np.ceil(max(l0,l1)/.005))+1))
    p=np.polynomial.polynomial.polyval(t,c).T
    d=np.polynomial.polynomial.polyval(t,c[1:]*np.arange(1,6)[:,None]).T
    dd=np.polynomial.polynomial.polyval(t,c[2:]*(np.arange(2,6)*np.arange(1,5))[:,None]).T
    if np.linalg.norm(d,axis=1).min()<.05*min(l0,l1):
        return None
    k=np.abs(signed_curvature(d,dd))
    return p,np.arctan2(d[:,1],d[:,0]),k


def uniform(p,yaw,step):
    s=arc(p)
    if np.any(np.diff(s)<1e-9):
        raise ValueError('Repeated interior point')
    q=np.linspace(0,s[-1],int(np.ceil(s[-1]/step))+1)
    return np.column_stack([np.interp(q,s,p[:,0]),np.interp(q,s,p[:,1])]),np.interp(q,s,np.unwrap(yaw))


def cyclic_curvature(p,offset=1):
    p=p[:-1]  # explicit repeated endpoint
    v=p-np.roll(p,offset,axis=0); w=np.roll(p,-offset,axis=0)-p
    return 2*np.abs(v[:,0]*w[:,1]-v[:,1]*w[:,0])/np.maximum(np.linalg.norm(v,axis=1)*np.linalg.norm(w,axis=1)*np.linalg.norm(v+w,axis=1),1e-12)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--workspace',type=Path,default=Path.home()/'autodrive_ws')
    ap.add_argument('--input',type=Path)
    args=ap.parse_args(); root=args.workspace
    inp=args.input or root/'waypoints_f2_v3_smooth/candidate_r0.30_s0.120.csv'
    out=root/'waypoints_f2_v3_closed'; dest=out/'closed_path.csv'
    # Avoid accidentally reusing stale output after a failed run.
    if dest.exists():
        print('Output already exists; move it aside before rerunning:',dest); return 2
    with inp.open() as f:
        p=np.asarray([[float(r['x']),float(r['y'])] for r in csv.DictReader(f)])
    if len(p)<10 or not np.isfinite(p).all(): raise ValueError('Invalid input')
    s=arc(p)
    if np.any(np.diff(s)<1e-8) or np.linalg.norm(p[-1]-p[0])<.10: raise ValueError('Expected open path without duplicate points')
    cs=CubicSpline(s,p,axis=0)
    mp=MapCheck(root/'F1tenth_Map/f2.yaml')
    min_body=.10; min_center=.20; max_k=1.40
    # Sample the original spline densely; keep the exact start in every candidate.
    q=np.linspace(0,s[-1],int(np.ceil(s[-1]/.01))+1)
    orig=cs(q); d=cs(q,1); dd=cs(q,2)
    yaw=np.arctan2(d[:,1],d[:,0]); k=np.abs(signed_curvature(d,dd))
    body=mp.body(orig,yaw); center=mp.lookup(orig[:,0],orig[:,1])
    if abs(wrap(yaw[0]-np.pi))>.25: raise ValueError('Start heading exceeds 0.25 rad from pi')
    print('Input:',inp,flush=True)
    print(f'Open spline: body={body.min():.3f} center={center.min():.3f} curvature={k.max():.3f}',flush=True)
    def endpoint(t):
        d=cs(t,1); dd=cs(t,2)
        return cs(t),d/np.linalg.norm(d),float(signed_curvature(d,dd))
    b,db,kb=endpoint(0.)
    possible=[]; tested=0
    for trim in np.arange(0,2.51,.10):
        t=s[-1]-trim; a,da,ka=endpoint(t)
        gap=np.linalg.norm(b-a)
        if gap<.1: continue
        ix=np.searchsorted(q,t,side='left')
        if min(body[:ix].min(),mp.body(a[None,:],np.array([np.arctan2(da[1],da[0])])).min())<min_body-1e-9 or center[:ix].min()<min_center-1e-9 or k[:ix].max()>max_k: continue
        for f0 in [.65,.85,1.,1.2,1.45]:
            for f1 in [.65,.85,1.,1.2,1.45]:
                tested+=1
                result=bridge(a,b,da,db,ka,kb,gap*f0,gap*f1)
                if result is None: continue
                bp,by,bk=result
                if bk.max()>max_k or arc(bp)[-1]>1.6*gap: continue
                bc=mp.lookup(bp[:,0],bp[:,1]); bb=mp.body(bp,by)
                if bc.min()<min_center-1e-9 or bb.min()<min_body-1e-9: continue
                score=(min(body[:ix].min(),bb.min()),-max(k[:ix].max(),bk.max()),-trim)
                possible.append((score,trim,ix,bp,by,float(bk.max())))
    print(f'Bridges tested: {tested}; passed local checks: {len(possible)}',flush=True)
    for _,trim,ix,bp,by,bk in sorted(possible,key=lambda v:v[0],reverse=True):
        joined=np.vstack([orig[:ix],bp]); jy=np.r_[yaw[:ix],by]
        export,ey=uniform(joined,jy,.05)
        export[-1]=export[0]; ey[-1]=ey[0]+2*np.pi*round((ey[-1]-ey[0])/(2*np.pi))
        dense,dy=uniform(export,ey,.01)
        eb=mp.body(dense,dy); ec=mp.lookup(dense[:,0],dense[:,1])
        k1=cyclic_curvature(export,1).max()
        k30=cyclic_curvature(dense,max(1,round(.15/(arc(dense)[-1]/(len(dense)-1))))).max()
        # Controller V2 removes duplicate endpoint and recreates the last tiny segment.
        # A zero-trim straight bridge will preserve XY; verify its endpoint kinks.
        h0=np.arctan2(*(export[1]-export[0])[::-1]); hlast=np.arctan2(*(export[-1]-export[-2])[::-1]); hprev=np.arctan2(*(export[-2]-export[-3])[::-1]); kink=max(abs(wrap(h0-hlast)),abs(wrap(hlast-hprev)))
        if eb.min()<min_body-1e-9 or ec.min()<min_center-1e-9 or max(k1,k30)>max_k or kink>.44: continue
        out.mkdir(parents=True,exist_ok=True)
        with dest.open('x',newline='') as f:
            wr=csv.writer(f); wr.writerow(['index','x','y','yaw_rad'])
            wr.writerows((i,f'{x:.9f}',f'{y:.9f}',f'{wrap(t):.9f}') for i,((x,y),t) in enumerate(zip(export,ey)))
        print('PASS CLOSED GEOMETRY:',dest)
        print(f'Tail trimmed: {trim:.2f} m; bridge length: {arc(bp)[-1]:.3f} m')
        print(f'Waypoints (including repeated start): {len(export)}; length: {arc(export)[-1]:.3f} m')
        print(f'Body clearance: {eb.min():.3f} m; center clearance: {ec.min():.3f} m; collision samples: {np.sum(eb<=0)}')
        print(f'Curvature local: {k1:.3f}; 30cm: {k30:.3f}; bridge analytic: {bk:.3f} 1/m; seam kink: {kink:.3f} rad')
        print('Offline geometry only; not a driving safety certification.')
        return 0
    print('NO PASS: no new closed path exported. Keep motion disabled.')
    return 1

if __name__=='__main__':
    raise SystemExit(main())
