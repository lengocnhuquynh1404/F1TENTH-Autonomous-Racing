# Path smoothing — source code walkthrough

**Files:** [smooth_f2_v3.py](scripts/smooth_f2_v3.py) and [close_f2_v3.py](scripts/close_f2_v3.py). These archived development scripts perform offline geometry processing. The reported workflow selects the R0.30, sigma 0.120 candidate and produces a closed CSV for the controller.

## A. Open-path smoothing

### 1. Read and clean waypoint coordinates

[Source: lines 17–28](scripts/smooth_f2_v3.py#L17-L28)

```python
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
```

arclength builds cumulative Euclidean distance from consecutive points. load_xy parses x and y, removes consecutive duplicate points and rejects invalid/non-finite paths with fewer than four points.

### 2. Fit a parametric cubic spline

[Source: lines 64–79](scripts/smooth_f2_v3.py#L64-L79)

```python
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
```

Normalized arc length u parameterizes the input. splprep fits a degree-three spline using smoothing budget N*sigma². The affine correction forces the exact original endpoints. First and second derivatives determine tangent heading and curvature; a nearly zero derivative invalidates the candidate.

### 3. Resample and evaluate the exported geometry

[Source: lines 80–94](scripts/smooth_f2_v3.py#L80-L94)

```python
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
```

The continuous spline is sampled approximately every 0.05 m in arc length. The exported polyline is sampled more densely and checked with body_check, which rotates footprint samples and queries the occupancy-map distance transform. A three-point curvature estimate checks the exported geometry as well as analytic spline curvature.

### 4. Select and save the best candidate

[Source: lines 98–126](scripts/smooth_f2_v3.py#L98-L126)

```python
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
```

The two reported planning radii are 0.25 and 0.30; the loop evaluates twelve smoothing strengths. Candidates pass only if sampled body clearance is at least 0.10 m, curvature at most 1.40 1/m, no sampled collision and start-heading error at most 0.25 rad. The tuple score prioritizes clearance, fewer near-wall samples and lower curvature. A CSV report is written; the chosen path remains OPEN and is not approved for driving.

## B. Closed-loop construction

### 5. Construct the quintic Hermite joining segment

[Source: lines 57–71](scripts/close_f2_v3.py#L57-L71)

```python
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
```

The bridge represents a fifth-degree polynomial. c0–c2 encode the initial position, tangent and signed curvature; the linear system solves c3–c5 from the corresponding endpoint conditions. Derivatives give heading and curvature. A small derivative norm rejects a degenerate bridge.

### 6. Search closure candidates

[Source: lines 119–136](scripts/close_f2_v3.py#L119-L136)

```python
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
```

The script varies the amount removed from the open path tail and the endpoint tangent scales. It checks retained-path clearance, candidate bridge length, curvature, centre clearance and body clearance. Passing candidates are scored by clearance, curvature and amount trimmed.

### 7. Check and export the complete closed trajectory

[Source: lines 137–159](scripts/close_f2_v3.py#L137-L159)

```python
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
```

The selected bridge is joined to the retained path, uniformly resampled and forced to end at the start coordinate. The complete output is checked for sampled footprint clearance, centre clearance, cyclic curvature and heading kink. It is written as index,x,y,yaw_rad only when those tests pass. The repeated endpoint is intentionally preserved for the V3 controller.

## Reproducibility

The original planner CSVs and F2 map are prerequisites. The final closed_path.csv and original candidate report are not included in this documentation update. The existing screenshot in the section README is preserved; its correspondence to the exact experiment CSV has not been independently verified.
