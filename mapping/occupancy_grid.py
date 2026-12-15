#!/usr/bin/env python3
"""Offline map loading and clearance queries.

MapCheck extracted without algorithm changes from
path_smoothing/scripts/close_f2_v3.py. CLI added for inspection.
This loads an existing map; it does not perform SLAM.
"""
import argparse
from pathlib import Path
import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map_yaml", type=Path)
    parser.add_argument("--point", nargs=2, type=float, metavar=("X", "Y"))
    args = parser.parse_args()
    grid = MapCheck(args.map_yaml.expanduser())
    print(f"Grid: {grid.w} x {grid.h} cells")
    print(f"Resolution: {grid.res:.6f} m/cell")
    print(f"Origin: ({grid.ox}, {grid.oy})")
    print(f"Traversable cells: {np.count_nonzero(grid.edt > 0)}")
    if args.point is not None:
        x, y = map(np.asarray, args.point)
        print(f"Sampled clearance: {float(grid.lookup(x, y)):.3f} m")


if __name__ == "__main__":
    main()
