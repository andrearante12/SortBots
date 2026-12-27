"""Render stl/*.stl to a PNG, for a look at the bracket without FreeCAD.

    python3 hardware/camera_mount/preview.py [tilt_deg]   (or: make cam-preview)

System python3 with numpy + matplotlib, NOT hardware/.venv: this reads the
exported STL triangles, so it needs no CAD kernel. Written because the parts
are decided by numbers in params.py and a wrong one is only obvious in a
picture (2026-12-12).
"""
import struct, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LightSource
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

def load(p):
    with open(p,'rb') as f:
        f.read(80); n=struct.unpack('<I',f.read(4))[0]; d=f.read(n*50)
    t=np.zeros((n,3,3))
    for i in range(n):
        v=struct.unpack('<12f',d[i*50:(i+1)*50][:48]); t[i]=np.array(v[3:12]).reshape(3,3)
    return t

def rot_x(t, a, pz):
    a=np.radians(a); c,s=np.cos(a),np.sin(a)
    o=t.copy(); y=t[...,1]; z=t[...,2]-pz
    o[...,1]=y*c+z*s; o[...,2]=(-y*s+z*c)+pz
    return o

def boxtris(cx,cy,cz,w,d,h):
    x0,x1=cx-w/2,cx+w/2; y0,y1=cy-d/2,cy+d/2; z0,z1=cz,cz+h
    v=np.array([[x0,y0,z0],[x1,y0,z0],[x1,y1,z0],[x0,y1,z0],[x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1]])
    f=[(0,1,2),(0,2,3),(4,5,6),(4,6,7),(0,1,5),(0,5,4),(2,3,7),(2,7,6),(1,2,6),(1,6,5),(0,3,7),(0,7,4)]
    return np.array([[v[a],v[b],v[c]] for a,b,c in f])

import pathlib
import matplotlib.colors as mc
LIGHT=np.array([0.4,-0.6,0.8]); LIGHT=LIGHT/np.linalg.norm(LIGHT)
def shade(t,col):
    n=np.cross(t[:,1]-t[:,0],t[:,2]-t[:,0])
    ln=np.linalg.norm(n,axis=1,keepdims=True); ln[ln==0]=1; n=n/ln
    lam=0.45+0.55*np.clip(n@LIGHT,0,1)
    base=np.array(mc.to_rgb(col))
    return np.clip(base[None,:]*lam[:,None],0,1)

HERE=pathlib.Path(__file__).resolve().parent
d=str(HERE/"stl")
sys.path.insert(0,str(HERE))
from params import DEFAULT as P
base=load(d+"/d435_base.stl"); cr=load(d+"/d435_cradle.stl")
TILT=float(sys.argv[1]) if len(sys.argv)>1 else 20.0
PZ=P.hinge.pivot_z
crt=rot_x(cr,TILT,PZ)
_top=P.hinge.pivot_z+P.cradle.pivot_to_plate+P.cradle.plate_t
cam=rot_x(boxtris(0,0,_top,P.cam.body_w,P.cam.body_d,P.cam.body_h),TILT,PZ)

# azim=0 looks along -X (the side view, where tilt shows); azim=-90 is the
# front. Getting those two the wrong way round hides the tilt entirely.
views=[(22,-55,f"iso, {TILT:+.0f} deg tilt"),(4,0,"from the left, +Y (lens) to the right"),(88,-90,"from above")]
fig=plt.figure(figsize=(15,5.4),facecolor="white")
for i,(el,az,title) in enumerate(views):
    ax=fig.add_subplot(1,3,i+1,projection="3d")
    ax.add_collection3d(Poly3DCollection(boxtris(0,0,-3.3,80,64,3.3),facecolors="#dddddd",alpha=0.6,edgecolors="none"))
    for t,col,al in ((base,"#8d8d8d",1.0),(crt,"#3f72af",1.0),(cam,"#c0392b",0.3)):
        ax.add_collection3d(Poly3DCollection(t,facecolors=shade(t,col),edgecolors="none",alpha=al))
    R=52
    ax.set_xlim(-R,R); ax.set_ylim(-R,R); ax.set_zlim(-8,2*R-8)
    ax.set_box_aspect((1,1,1))
    ax.view_init(elev=el,azim=az); ax.set_title(title,fontsize=10); ax.set_axis_off()
out=HERE/"build"/"preview.png"
out.parent.mkdir(exist_ok=True)
plt.tight_layout(); plt.savefig(out,dpi=120,bbox_inches="tight")
print("wrote",out)
