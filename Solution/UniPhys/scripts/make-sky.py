"""星空の表 src/UniPhys.Rendering/Sky/sky.bin.gz を作る。

使い方: python3 scripts/make-sky.py <stars.14.json> <sky.bin.gz>
stars.14.json は npm の d3-celestial 0.7.35（BSD 3-Clause）の data フォルダにある。numpy と scipy が要る。

星は、向き（銀河座標）、等級、色指数 B−V をそのまま入れる。
天の川は、星と塵の知られている分布（円盤、厚い円盤、渦巻きの腕、中心のふくらみ）を、太陽の位置から視線に沿って足し合わせて作る。
塵と若い星の細かいむらは乱数なので、天の川の濃淡の形は、実際の空とは一致しない。
"""
import gzip
import json
import struct
import sys

import numpy as np
from scipy.ndimage import map_coordinates
f=json.load(open(sys.argv[1]))['features']
ra=np.radians([s['geometry']['coordinates'][0] for s in f]);de=np.radians([s['geometry']['coordinates'][1] for s in f])
mag=np.array([float(s['properties']['mag']) for s in f]);
def bv(s):
    try:return float(s['properties']['bv'])
    except:return 0.6
bv=np.clip([bv(s) for s in f],-.4,2.2)
v=np.stack([np.cos(de)*np.cos(ra),np.cos(de)*np.sin(ra),np.sin(de)],1)
R=np.array([[-0.0548755604,-0.8734370902,-0.4838350155],[0.4941094279,-0.4448296300,0.7469822445],[-0.8676661490,-0.1980763734,0.4559837762]])
g=v@R.T
W,H=1536,768
l=(np.arange(W)+.5)/W*2*np.pi-np.pi; b=np.pi/2-(np.arange(H)+.5)/H*np.pi
L,B=np.meshgrid(l,b); d=np.stack([np.cos(B)*np.cos(L),np.cos(B)*np.sin(L),np.sin(B)],-1).astype(np.float32)
rng=np.random.default_rng(7); vol=rng.standard_normal((64,64,64)).astype(np.float32)
def noise(p,scale):
    return map_coordinates(vol,[p[...,k].ravel()*scale+k*17.3 for k in range(3)],order=1,mode='grid-wrap').reshape(p.shape[:-1])
def fbm(p,scale,n):
    s=0;a=1
    for i in range(n): s=s+a*noise(p,scale*2.03**i);a*=.6
    return s
edges=np.geomspace(.05,22,90); tau=np.zeros((H,W),np.float32); out=np.zeros((H,W,3),np.float32)
ext=np.array([.75,1.0,1.4],np.float32)   # R,G,B
for a,c in zip(edges[:-1],edges[1:]):
    s=(a+c)/2;ds=c-a
    p=d*s; q=p-np.array([8.2,0,-.02],np.float32); r=np.hypot(q[...,0],q[...,1]); z=q[...,2]
    n=fbm(q,2.6,6 if s<4 else 5)
    arm=1+.6*np.cos(2*(np.arctan2(q[...,1],q[...,0])-np.log(np.maximum(r,.3)/3)/np.tan(np.radians(13))))
    disk=np.exp(-r/2.6)*np.exp(-np.abs(z)/.3)*4
    thick=np.exp(-r/3.)*np.exp(-np.abs(z)/.9)*.25
    young=np.exp(-r/3.)*np.exp(-np.abs(z)/.08)*np.clip(arm,0,None)*np.exp(.6*n-.2)*1.2
    bulge=22*np.exp(-np.sqrt((q[...,0]/1.)**2+(q[...,1]/.7)**2+(z/.45)**2)*2.)
    dust=np.exp(-r/4.)*np.exp(-np.abs(z)/.14)*np.clip(arm,.25,None)*np.exp(1.9*n-1.6)*np.clip((r-1.2)/2,0,1)*8.0
    j=(disk+thick)[...,None]*np.array([1.,.86,.68])+young[...,None]*np.array([.62,.78,1.15])+bulge[...,None]*np.array([1.,.78,.52])
    half=np.exp(-(tau+dust*ds*.5)[...,None]*ext)
    out+=(j*half*ds).astype(np.float32); tau+=(dust*ds).astype(np.float32)
m=np.percentile(out.max(-1),99.7);im=np.clip(out/m,0,1.5)/1.5
img=np.round(np.sqrt(im)*255).astype(np.uint8)
raw=struct.pack('<iii',len(f),W,H)
u=np.round(g*32767).astype('<i2').tobytes()+np.round((mag+2)*1000).astype('<u2').tobytes()+np.round((bv+.5)*80).astype(np.uint8).tobytes()
# 隣との差にすると、よく縮む。
e=img.astype(np.int16);e=np.concatenate([e[:,:1],np.diff(e,axis=1)],1).astype(np.uint8).tobytes()
open(sys.argv[2], 'wb').write(gzip.compress(raw + u + e, 9))
