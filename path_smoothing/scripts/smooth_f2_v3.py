#!/usr/bin/env python3
"""Offline spline candidate search. Does not start ROS or drive the car."""
import argparse
import csv
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from scipy.interpolate import splprep, splev
from scipy.ndimage import distance_transform_edt


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def arclength(p):
    return np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]


def load_xy(path):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    p = np.array([[float(r['x']), float(r['y'])] for r in rows])
    p = p[np.r_[True, np.linalg.norm(np.diff(p, axis=0), axis=1) > 1e-8]]
    if len(p) < 4 or not np.isfinite(p).all():
        raise ValueError(f'Invalid path: {path}')
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--workspace', type=Path, default=Path.home()/'autodrive_ws')
    args = ap.parse_args()
    root = args.workspace
    mp = root/'F1tenth_Map/f2.yaml'
    cfg = yaml.safe_load(mp.read_text())
    res = float(cfg['resolution'])
    ox, oy, rot = cfg['origin']
    if abs(rot) > 1e-8:
        raise ValueError('Rotated maps not supported')
    im = np.asarray(Image.open(mp.parent/cfg['image']).convert('L'), dtype=float)
    prob = im/255 if cfg.get('negate', 0) else 1-im/255
    free = prob < float(cfg.get('free_thresh', 0.196))
    h,w = free.shape
    edt = distance_transform_edt(np.pad(free, 1, constant_values=False))[1:-1,1:-1]*res
    # Same assumed rear-axle footprint as the previous comparison.
    lx,ly = np.meshgrid(np.linspace(-0.08,0.42,31),np.linspace(-0.135,0.135,19))
    lx,ly = lx.ravel(),ly.ravel()

    def body_check(p,yaw):
        ds=[]
        for i in range(0,len(p),128):
            a=p[i:i+128]; t=yaw[i:i+128,None]
            bx=a[:,0,None]+np.cos(t)*lx-np.sin(t)*ly
            by=a[:,1,None]+np.sin(t)*lx+np.cos(t)*ly
            col=np.floor((bx-ox)/res).astype(int)
            row=h-1-np.floor((by-oy)/res).astype(int)
            valid=(col>=0)&(col<w)&(row>=0)&(row<h)
            d=edt[np.clip(row,0,h-1),np.clip(col,0,w-1)]
            ds.extend(np.where(valid,d,0).min(axis=1))
        return np.asarray(ds)

    def fit(p,sigma):
        s=arclength(p); u=s/s[-1]
        tck,_=splprep(p.T,u=u,s=len(p)*sigma**2,k=3)
        # Preserve exact start and goal by applying an affine correction to the spline.
        ends=np.asarray(splev([0.,1.],tck)).T
        a,b=p[0]-ends[0],p[-1]-ends[1]
        q=np.linspace(0,1,max(1000,int(np.ceil(s[-1]/0.01))+1))
        xy=np.asarray(splev(q,tck)).T+(1-q[:,None])*a+q[:,None]*b
        d1=np.asarray(splev(q,tck,der=1)).T+b-a
        d2=np.asarray(splev(q,tck,der=2)).T
        speed=np.linalg.norm(d1,axis=1)
        if speed.min()<1e-6:
            raise ValueError('Degenerate spline derivative')
        kappa=np.abs(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/speed**3
        yaw=np.unwrap(np.arctan2(d1[:,1],d1[:,0]))
        ss=arclength(xy)
        se=np.linspace(0,ss[-1],int(np.ceil(ss[-1]/0.05))+1)
        export=np.column_stack([np.interp(se,ss,xy[:,0]),np.interp(se,ss,xy[:,1])])
        eyaw=np.interp(se,ss,yaw)
        # Check the actual exported polyline as well as the smooth spline.
        sd=np.linspace(0,ss[-1],int(np.ceil(ss[-1]/0.02))+1)
        dense=np.column_stack([np.interp(sd,se,export[:,0]),np.interp(sd,se,export[:,1])])
        dyaw=np.interp(sd,se,eyaw)
        d=body_check(dense,dyaw)
        dspline=body_check(xy,yaw)
        k=max(1,round(0.15/(sd[1]-sd[0])))
        v=dense[k:-k]-dense[:-2*k]; z=dense[2*k:]-dense[k:-k]; c=v+z
        kc=2*np.abs(v[:,0]*z[:,1]-v[:,1]*z[:,0])/np.maximum(np.linalg.norm(v,axis=1)*np.linalg.norm(z,axis=1)*np.linalg.norm(c,axis=1),1e-12)
        return export,eyaw,float(min(d.min(),dspline.min())),float(kappa.max()),float(kc.max()),int(np.sum(d<0.15)),int(np.sum(d<=0)),float(abs(wrap(eyaw[0]-np.pi)))

    out=root/'waypoints_f2_v3_smooth'
    candidates=[]
    report=[]
    print('radius sigma_m clearance kappa_spline kappa_30cm below15cm collision start_err status',flush=True)
    for radius in ['0.25','0.30']:
        p=load_xy(root/f'waypoints_f2_v3_r{radius}_f1/smoothed_path.csv')
        for sigma in [0.005,0.01,0.02,0.03,0.04,0.05,0.07,0.09,0.12,0.15,0.20,0.25]:
            try:
                xy,yaw,d,k1,k2,near,coll,err=fit(p,sigma)
            except (ValueError,TypeError) as e:
                print(radius,sigma,'FAILED',e,flush=True)
                continue
            ok=d>=0.10-1e-9 and max(k1,k2)<=1.40 and coll==0 and err<=0.25
            row=[radius,sigma,d,k1,k2,near,coll,err,ok]
            report.append(row)
            print(f'{radius} {sigma:.3f} {d:.3f} {k1:.3f} {k2:.3f} {near} {coll} {err:.3f} {"PASS" if ok else "FAIL"}',flush=True)
            if ok:
                candidates.append(((d,-near,-max(k1,k2)),radius,sigma,xy,yaw))
    out.mkdir(parents=True,exist_ok=True)
    with (out/'candidate_report.csv').open('w',newline='') as f:
        wr=csv.writer(f);wr.writerow(['radius','sigma_m','clearance_m','kappa_spline','kappa_30cm','samples_below_15cm','collision_samples','start_error_rad','pass']);wr.writerows(report)
    if not candidates:
        print('NO PASS: no new path exported. Do not use an older output from this directory.')
        return
    _,radius,sigma,xy,yaw=max(candidates,key=lambda item:item[0])
    # Use a separate, candidate-specific name. Never overwrite the original inputs.
    dest=out/f'candidate_r{radius}_s{sigma:.3f}.csv'
    with dest.open('w',newline='') as f:
        wr=csv.writer(f);wr.writerow(['index','x','y','yaw_rad'])
        wr.writerows((i,f'{x:.7f}',f'{y:.7f}',f'{wrap(t):.7f}') for i,((x,y),t) in enumerate(zip(xy,yaw)))
    print('BEST OPEN PATH:',dest)
    print('Waypoints:',len(xy),'Length:',round(arclength(xy)[-1],3))
    print('WARNING: closing bridge not checked; not approved for driving.')

if __name__=='__main__':
    main()
