"""RAM trial protocol. No hardware access on import."""
from pathlib import Path
import sys, struct, binascii
import numpy as np
HERE=Path(__file__).resolve().parent
REPO=HERE.parents[2]
ROOT=REPO/'host'
DATA=REPO/'data'/'replay'
sys.path.insert(0,str(ROOT))
from routes import build, config
NAMES=['point','circle','eight','u']
def packet(op,seq,x=0,y=0):
    data=struct.pack('<2sHHhh',b'BP',op,seq&65535,int(x),int(y))
    return data+struct.pack('<H',binascii.crc_hqx(data,65535))
def unpack(b):
    if len(b)!=22 or b[:2]!=b'C1' or binascii.crc_hqx(b[:-2],65535)!=int.from_bytes(b[-2:],'little'):
        raise ValueError('invalid status')
    return struct.unpack('<HHHHhhHHH',b[2:20])
def path(name,stroke=None):
    _,plan=build(name,stroke)
    return np.rint([plan.at(i*.08)*10 for i in range(int(np.ceil((plan.period+6)/.08))+1)]).astype(int)
def upload(paths):
    count=sum(len(p) for _,p in paths)
    if not 14<=count<=1400 or not 1<=len(paths)<=4:raise ValueError('capacity')
    frames=[packet(1,0,count)]
    for k,a in paths:
        if len(a)<14 or a.shape[1]!=2 or a[0].any() or a[-13:].any() or abs(a).max()>840 or (np.linalg.norm(np.diff(a,axis=0),axis=1)>34).any():
            raise ValueError('route guard')
        frames.append(packet(2,len(frames),k))
        for x,y in a:frames.append(packet(3,len(frames),x,y))
    return frames
