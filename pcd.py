"""PCD XYZ reader: ASCII, interleaved binary and PCL binary_compressed (LZF)."""
from pathlib import Path
import struct
import numpy as np


def lzf_decode(data, expected):
    out=bytearray(); i=0
    while i<len(data):
        control=data[i]; i+=1
        if control<32:
            size=control+1
            if i+size>len(data): raise ValueError('PCD 压缩数据不完整')
            out.extend(data[i:i+size]); i+=size
        else:
            size=control>>5; offset=(control&31)<<8
            if size==7:
                if i>=len(data): raise ValueError('PCD 压缩数据不完整')
                size+=data[i]; i+=1
            if i>=len(data): raise ValueError('PCD 压缩数据不完整')
            offset+=data[i]+1; i+=1
            if offset>len(out): raise ValueError('无效的 PCD 压缩引用')
            for _ in range(size+2): out.append(out[-offset])
        if len(out)>expected: raise ValueError('PCD 解压长度不符')
    if len(out)!=expected: raise ValueError('PCD 解压长度不符')
    return bytes(out)


def read_xyz(path):
    with Path(path).open('rb') as f:
        header={}
        while True:
            line=f.readline()
            if not line: raise ValueError('PCD 缺少 DATA 字段')
            line=line.decode('ascii').strip()
            if not line or line.startswith('#'): continue
            key,*values=line.split(); header[key.upper()]=values
            if key.upper()=='DATA': break
        fields=header.get('FIELDS',header.get('FIELD',[]))
        if not all(k in fields for k in ('x','y','z')): raise ValueError('PCD 必须包含 x、y、z')
        sizes=list(map(int,header['SIZE'])); types=header['TYPE']
        counts=list(map(int,header.get('COUNT',['1']*len(fields))))
        if not len(fields)==len(sizes)==len(types)==len(counts) or any(c<1 for c in counts):
            raise ValueError('PCD 字段定义不一致')
        count=int(header.get('POINTS',[str(int(header.get('WIDTH',['0'])[0])*int(header.get('HEIGHT',['1'])[0]))])[0])
        if count<=0: raise ValueError('PCD 没有点')
        dtypes=[np.dtype('<'+{'F':'f','I':'i','U':'u'}[t]+str(s)) for t,s in zip(types,sizes)]
        encoding=header['DATA'][0].lower()
        if encoding=='ascii':
            values=np.loadtxt(f,dtype=np.float64,ndmin=2)
            if values.shape!=(count,sum(counts)): raise ValueError('PCD 点数或字段数量不符')
            offsets=np.cumsum([0]+counts[:-1])
            xyz=values[:,[offsets[fields.index(k)] for k in ('x','y','z')]]
        elif encoding=='binary':
            dtype=np.dtype([(name,dt,(c,)) for name,dt,c in zip(fields,dtypes,counts)])
            payload=f.read()
            if len(payload)!=count*dtype.itemsize: raise ValueError('PCD 二进制长度不符')
            values=np.frombuffer(payload,dtype=dtype,count=count)
            xyz=np.column_stack([values[k][:,0] for k in ('x','y','z')])
        elif encoding=='binary_compressed':
            lengths=f.read(8)
            if len(lengths)!=8: raise ValueError('PCD 压缩头不完整')
            compressed,raw_size=struct.unpack('<II',lengths)
            if raw_size!=count*sum(s*c for s,c in zip(sizes,counts)): raise ValueError('PCD 压缩字段长度不符')
            packed=f.read(compressed)
            if len(packed)!=compressed: raise ValueError('PCD 压缩数据不完整')
            raw=lzf_decode(packed,raw_size); offset=0; columns={}
            for name,dt,c in zip(fields,dtypes,counts):
                size=count*c*dt.itemsize
                if name in ('x','y','z'):
                    columns[name]=np.frombuffer(raw,dtype=dt,count=count*c,offset=offset).reshape(count,c)[:,0]
                offset+=size
            xyz=np.column_stack([columns[k] for k in ('x','y','z')])
        else: raise ValueError('不支持的 PCD DATA 格式：'+encoding)
    xyz=np.asarray(xyz,dtype=np.float32)
    xyz=xyz[np.isfinite(xyz).all(axis=1)]
    if not len(xyz): raise ValueError('PCD 没有有效 XYZ 点')
    return xyz,encoding,count
