"""Complete per-row input validity in this task's existing NPZ outputs.
Only the validity member changes: no state, covariance, or raw data changes.
New replay.run calls already write the member directly.
"""
import argparse,io,json,zipfile
from pathlib import Path
import numpy as np
from data import load,Slots,OfflineInterpolator
from synthetic import make


def main(root):
    root=Path(root);stats=json.loads((root/'initialization.json').read_text())
    for name,methods in json.loads((root/'comparison.json').read_text()).items():
        if name.startswith('synthetic'):
            truth=np.load(root/name/'truth.npz');seconds=(truth['stamp_ns'][-1]-truth['stamp_ns'][0])*1e-9+.005
            data,*_=make(stats,seconds=seconds,stress=name=='synthetic',base_motion=name=='synthetic')
        else:data=load(json.loads((root/name/'input_metadata.json').read_text())['source'])
        first=next((root/name).glob('*/states.npz'));stamp=np.load(first)['stamp_ns']
        mode=json.loads((first.parent/'metadata.json').read_text())['mode']
        interp=OfflineInterpolator(data) if mode!='causal' else None;slots=Slots();events=sorted([(r['monotonic_ns'],'B',r) for r in data.base]+[(r['monotonic_ns'],'P',r) for r in data.platform],key=lambda r:(r[0],r[1]))
        k=0;flags=[]
        for t in stamp:
            # replay emits after Base, before Platform at an identical stamp.
            while k<len(events) and (events[k][0]<t or (events[k][0]==t and events[k][1]=='B')):
                slots.ingest(events[k][1],events[k][2]);k+=1
            raw,_,_=slots.sample(int(t)) if interp is None else interp.sample(int(t))
            flags.append([raw[key] is not None for key in ['gB','gP','aB','aP']])
        flags=np.asarray(flags,bool)
        for method in methods:
            path=root/name/method/'states.npz'
            if not path.exists():continue
            with np.load(path) as z:
                np.testing.assert_array_equal(stamp,z['stamp_ns'])
                recent=np.isfinite(z['data_age_ms'][:,-1])&(z['data_age_ms'][:,-1]<=150)
                array=np.column_stack([flags,recent])
                exists='measurement_validity' in z
                if exists and np.array_equal(array,z['measurement_validity']):continue
            buffer=io.BytesIO();np.lib.format.write_array(buffer,array,allow_pickle=False)
            if not exists:
                with zipfile.ZipFile(path,'a',compression=zipfile.ZIP_DEFLATED) as archive:archive.writestr('measurement_validity.npy',buffer.getvalue())
            else:
                temporary=path.with_suffix('.validity.tmp')
                with zipfile.ZipFile(path) as old,zipfile.ZipFile(temporary,'w',compression=zipfile.ZIP_DEFLATED) as new:
                    for member in old.infolist():
                        new.writestr(member,buffer.getvalue() if member.filename=='measurement_validity.npy' else old.read(member))
                temporary.replace(path)
        print('Added input validity:',root.name,name,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('root',type=Path);a=p.parse_args();main(a.root)
