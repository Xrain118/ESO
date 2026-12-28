"""Recompute all cases in memory from a separately built library and compare."""
import sys
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import numpy as np
from .model import Library
from .run import read,run_one,encode

def match(path):
    original=read(path)
    record,d=run_one(lib,original['spec'])
    original.pop('sha256')
    assert encode(record)==encode(original),path
    if d is not None:
        with np.load(path.with_suffix('.npz')) as got:
            assert set(got.files)==set(d)
            for key,v in d.items():
                assert np.array_equal(v,got[key],equal_nan=True),(path,key)
    return d is not None

if __name__=='__main__':
    lib=Library(sys.argv[1])
    folder=Path(sys.argv[2])
    for stage in ('smoke','pilot','standard','formal','review'):
        files=sorted((folder/stage).glob('*/*.json'))
        with ProcessPoolExecutor(10) as pool:
            count=sum(pool.map(match,files,chunksize=5))
        print(stage,len(files),'matching records,',count,'matching raw traces',flush=True)
