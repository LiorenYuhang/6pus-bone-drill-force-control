"""Single native Stage E1 hardware entry, no hardware retries."""
from adapter import *
import run_stage_e as retained
import subprocess,signal

E1=Path(__file__).resolve().parent
class ProcessPrompts:
    def __init__(self,path,stop_at):self.proc=subprocess.Popen([sys.executable,str(E1/'operator_prompts.py'),'--tracking',str(path),'--stop-at',str(stop_at)])
    def close(self):
        if self.proc.poll() is None:self.proc.send_signal(signal.SIGTERM);self.proc.wait(timeout=5.)

retained.E=E1;retained.StageEPlan=StageE1Plan;retained.STAGE='E1';retained.FIXED_PARENT_CADENCE=True;retained.COMPACT_REFERENCE_DIAGNOSTICS=True;retained.Prompts=ProcessPrompts
if __name__=='__main__':raise SystemExit(retained.main())
