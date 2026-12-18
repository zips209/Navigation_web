"""Read official map bundles and keep imported preview PCDs separately."""
from collections import OrderedDict
import json
import os
from pathlib import Path
import tempfile
import threading
import uuid
import numpy as np
from backend.robot.perception.pcd import read_xyz
from backend.robot.perception.ground import above_floor, floor_plane


class Library:
    def __init__(self,maps_root,data_root):
        self.maps_root=Path(maps_root)
        self.imports=Path(data_root)/'imports'; self.imports.mkdir(parents=True,exist_ok=True)
        self.lock=threading.RLock(); self.cache=OrderedDict(); self.entries={}
        self._prepared = None

    def catalog(self,metas=()):
        entries=[]; sources=[]
        for root,kind in [(self.maps_root,'official'),(self.imports,'import')]:
            try:
                files=sorted(root.glob('*/map.pcd')) if kind=='official' else sorted(root.glob('*.pcd'))
                sources.append(dict(path=str(root),readable=True,count=len(files)))
                for path in files:
                    if not path.resolve().is_relative_to(root.resolve()):continue
                    stat=path.stat(); map_id=path.parent.name if kind=='official' else path.stem
                    metadata=next((m for m in metas if m['id']==map_id),{}) if kind=='official' else {}
                    if kind=='import':
                        try: metadata=json.loads(path.with_suffix('.json').read_text())
                        except (OSError,ValueError):pass
                    entries.append(dict(id=kind+'_'+map_id,map_id=map_id if kind=='official' else None,
                        name=metadata.get('name',map_id),filename=path.name,bytes=stat.st_size,modified=stat.st_mtime,
                        readable=True,navigable=kind=='official' and bool(metadata.get('available',False)),
                        fingerprint=f'{stat.st_mtime_ns}:{stat.st_size}',kind=kind,_path=str(path),
                        _revision=(stat.st_dev,stat.st_ino,stat.st_size,stat.st_mtime_ns,stat.st_ctime_ns)))
            except OSError as exc:sources.append(dict(path=str(root),readable=False,error=str(exc),count=0))
        with self.lock:self.entries={m['id']:m for m in entries}
        return dict(maps=[{k:v for k,v in m.items() if not k.startswith('_')} for m in entries],sources=sources,complete=all(s['readable'] for s in sources))

    def cloud(self,identifier,quality='normal'):
        budgets={'thumbnail':3000,'low':30000,'normal':120000,'high':300000}
        if quality not in budgets:raise ValueError('未知预览密度')
        with self.lock:
            entry=self.entries.get(identifier)
            if not entry: raise ValueError('未找到地图，请刷新地图库')
            version = (identifier, entry['_revision'])
            key = (version, quality)
            if key in self.cache:
                self.cache.move_to_end(key);return self.cache[key]
            if self._prepared is None or self._prepared[0] != version:
                xyz, encoding, count = read_xyz(entry['_path'])
                bounds = np.column_stack([xyz.min(axis=0), xyz.max(axis=0)]).tolist()
                plane = floor_plane(xyz)
                details = dict(point_count=count, valid_points=len(xyz), bounds=bounds,
                               encoding=encoding, fingerprint=entry['fingerprint'], floor_plane=plane)
                self._prepared = (version, above_floor(xyz, plane), details)
            _, visible, details = self._prepared
            step = max(1, int(np.ceil(len(visible) / budgets[quality])))
            sampled = visible[::step]
            result = dict(points=sampled.astype(float).round(4).tolist(), displayed=len(sampled), **details)
            self.cache[key]=result
            while len(self.cache)>12:self.cache.popitem(last=False)
            return result

    def import_pcd(self,stream,length,filename):
        filename=Path(filename).name
        if not filename.lower().endswith('.pcd'):raise ValueError('请选择 PCD 文件')
        fd,tmp=tempfile.mkstemp(prefix='.upload-',dir=self.imports)
        path=Path(tmp)
        try:
            with os.fdopen(fd,'wb') as out:
                left=length
                while left:
                    part=stream.read(min(left,1024*1024))
                    if not part:raise ValueError('文件上传不完整')
                    out.write(part);left-=len(part)
                out.flush();os.fsync(out.fileno())
            xyz,encoding,count=read_xyz(path)
            identifier=uuid.uuid4().hex[:16];target=self.imports/(identifier+'.pcd')
            metadata=dict(name=filename[:-4],filename=filename,point_count=count,encoding=encoding)
            target.with_suffix('.json').write_text(json.dumps(metadata,ensure_ascii=False))
            os.replace(path,target)
            return dict(id='import_'+identifier,name=metadata['name'],point_count=count,preview_only=True)
        finally:path.unlink(missing_ok=True)
