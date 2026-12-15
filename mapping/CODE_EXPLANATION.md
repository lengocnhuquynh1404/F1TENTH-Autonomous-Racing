# Mapping — source code walkthrough

**File:** [occupancy_grid.py](occupancy_grid.py). **Input:** existing map YAML and its grayscale image. **Output:** traversable-cell mask, metric clearance grid and sampled vehicle-footprint clearance. The MapCheck class is extracted from the project's closure script; the CLI is new. It is not SLAM or original map acquisition code.

### 1. Load the map and classify pixels

[Source: lines 17–26](occupancy_grid.py#L17-L26)

```python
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
```

The constructor reads metadata, resolution and origin. It rejects rotated or non-trinary maps. Pillow converts the map image to grayscale; NumPy converts intensity to occupancy probability according to negate. The free mask is true only below free_thresh, so other cells are conservatively blocked.

### 2. Compute clearance and vehicle sample points

[Source: lines 27–29](occupancy_grid.py#L27-L29)

```python
        self.edt=distance_transform_edt(np.pad(free,1,constant_values=False))[1:-1,1:-1]*self.res
        x,y=np.meshgrid(np.linspace(-.08,.42,31),np.linspace(-.135,.135,19))
        self.lx,self.ly=x.ravel(),y.ravel()
```

Padding with blocked cells accounts for the map edges. The Euclidean distance transform gives distance in cells, then multiplication by resolution converts to metres. meshgrid samples the assumed rear-axle-relative footprint over x = -0.08 to 0.42 m and y = -0.135 to 0.135 m.

### 3. Convert coordinates and query the map

[Source: lines 31–35](occupancy_grid.py#L31-L35)

```python
    def lookup(self,x,y):
        col=np.floor((x-self.ox)/self.res).astype(int)
        row=self.h-1-np.floor((y-self.oy)/self.res).astype(int)
        good=(col>=0)&(col<self.w)&(row>=0)&(row<self.h)
        return np.where(good,self.edt[np.clip(row,0,self.h-1),np.clip(col,0,self.w-1)],0.)
```

Floor maps world coordinates to a cell. Subtracting the y index from h-1 converts the upward world axis to downward image rows. The good mask tests bounds; clipped indexing avoids invalid array access and out-of-map locations receive zero clearance.

### 4. Check vehicle body clearance

[Source: lines 37–45](occupancy_grid.py#L37-L45)

```python
    def body(self,p,yaw):
        out=[]
        for i in range(0,len(p),128):
            a=p[i:i+128]; t=yaw[i:i+128,None]
            x=a[:,0,None]+np.cos(t)*self.lx-np.sin(t)*self.ly
            y=a[:,1,None]+np.sin(t)*self.lx+np.cos(t)*self.ly
            out.extend(self.lookup(x,y).min(axis=1))
        return np.asarray(out)

```

The body method processes batches of up to 128 poses. The rotation and translation transform every footprint point into world coordinates. lookup evaluates each sample; min(axis=1) returns one minimum clearance per pose. This is sampled geometric clearance, not a swept-volume guarantee.

### 5. Command-line inspection

[Source: lines 47–63](occupancy_grid.py#L47-L63)

```python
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
```

main parses the YAML path and optional world point, constructs MapCheck and prints the grid dimensions, resolution, origin, number of traversable cells and point clearance. It does not modify the map or publish vehicle commands.

## Connection to the project

The offline smoothing and runtime controller use the original occupancy map for clearance checks. The planning-only virtual wall is separate. The original F2 map image, YAML file and acquisition procedure must still be supplied to reproduce the mapping stage.
