"""Existing read-only prompts in a separate process, outside Parent's GIL."""
from adapter import *
import run_stage_e as retained
import argparse,signal

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--tracking',type=Path,required=True);p.add_argument('--stop-at',type=float,required=True);a=p.parse_args()
    stop=[False]
    for sig in [signal.SIGTERM,signal.SIGINT]:signal.signal(sig,lambda *_:stop.__setitem__(0,True))
    prompts=retained.Prompts(a.tracking,a.stop_at)
    try:
        while not stop[0]:time.sleep(.05)
    finally:prompts.close()
