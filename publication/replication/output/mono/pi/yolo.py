"""Same native YOLOv8n weights on Windows, Linux x86-64 and Pi. Input is RGB, 320x240."""
import numpy as np
import onnxruntime as ort

class Person:
    def __init__(self,path,threads=1):
        o=ort.SessionOptions();o.intra_op_num_threads=threads;o.inter_op_num_threads=1
        o.add_session_config_entry("session.intra_op.allow_spinning","0")
        self.net=ort.InferenceSession(str(path),sess_options=o,providers=['CPUExecutionProvider'])
        self.key=self.net.get_inputs()[0].name
        if self.net.get_inputs()[0].shape!=[1,3,256,320]:raise ValueError('wrong model input size')
    def detect(self,rgb):
        if rgb.shape!=(240,320,3):raise ValueError('need 320x240 RGB')
        inp=np.full((1,3,256,320),114,dtype=np.float32)
        inp[0,:,8:248]=rgb.transpose(2,0,1)
        inp/=255.
        preds=self.net.run(None,{self.key:inp})[0][0].T
        a=preds[preds[:,4]>.25]
        a=a[a[:,4:].argmax(axis=1)==0]
        if not len(a):return []
        xy=a[:,:2].copy();xy[:,1]-=8
        lo=np.maximum(xy-a[:,2:4]/2,0);hi=np.minimum(xy+a[:,2:4]/2,[320,240])
        area=np.prod(np.maximum(hi-lo,0),axis=1)
        keep=[]
        for i in np.argsort(-a[:,4]):
            if area[i]<=0:continue
            if keep:
                inter=np.maximum(np.minimum(hi[i],hi[keep])-np.maximum(lo[i],lo[keep]),0).prod(axis=1)
                if (inter/(area[i]+area[keep]-inter)>.7).any():continue
            keep.append(int(i))
        return [[*map(float,lo[i]),*map(float,hi[i]),float(a[i,4])] for i in keep]
