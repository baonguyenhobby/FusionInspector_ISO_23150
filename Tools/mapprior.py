"""Drivable-area prior from nuScenes semantic_prior raster (0.1 m/px), cropped around the scene."""
import os, numpy as np, cv2
class MapPrior:
    def __init__(self,fn=os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','map_crop.npz')):
        z=np.load(fn); m=z['m']>0; self.x0=float(z['x0']); self.y1=float(z['y1'])
        k=lambda r: cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*r+1,2*r+1))
        self.road=cv2.dilate(m.astype(np.uint8),k(10))>0      # drivable + 1 m
        self.near=cv2.dilate(m.astype(np.uint8),k(60))>0      # within 6 m (sidewalks)
        self.raw=m
    def _ix(self,xy):
        xy=np.atleast_2d(xy); c=((xy[:,0]-self.x0)*10).astype(int); r=((self.y1-xy[:,1])*10).astype(int)
        ok=(r>=0)&(r<self.raw.shape[0])&(c>=0)&(c<self.raw.shape[1]); return r.clip(0,self.raw.shape[0]-1),c.clip(0,self.raw.shape[1]-1),ok
    def on_road(self,xy): r,c,ok=self._ix(xy); return self.road[r,c]&ok
    def raw_on(self,xy): r,c,ok=self._ix(xy); return bool((self.raw[r,c]&ok)[0])
    def near_road(self,xy): r,c,ok=self._ix(xy); return self.near[r,c]&ok
