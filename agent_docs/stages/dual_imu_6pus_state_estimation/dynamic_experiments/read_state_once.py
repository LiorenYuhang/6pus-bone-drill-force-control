"""Explicit one-shot read-only snapshot. Never imported by planning/collection.
Uses the existing whitelisted diagnostic session: ONLY 0x31 reads, no initialization,
mode switch, HOME, Pause or exit recovery. Exclusive serial ownership required.
"""
import argparse,json,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[3]
sys.path.insert(0,str(ROOT/'bone_ws/src/pus6_motor_driver'))
from pus6_motor_driver.j14_process_uart import ReadOnlyDiagnosticSession

def main():
    p=argparse.ArgumentParser();p.add_argument('--port',default='/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0');p.add_argument('--out',required=True);a=p.parse_args();out=Path(a.out)
    if out.exists():raise FileExistsError(out)
    occupied=subprocess.run(['fuser','-s',str(Path(a.port).resolve())],capture_output=True)
    if occupied.returncode!=1:raise RuntimeError('UART occupied or occupancy unknown; no connection attempted')
    report=dict(started_wall_time_ns=time.time_ns(),motor_register_write_count=0,allowed_tx_command='0x31 register READ only',port=a.port,rows=[],errors=[],physical_estop='requires human confirmation; not testable through UART',live_device_limits='unavailable: diagnostic whitelist excludes 0x23/0x24')
    try:
        with ReadOnlyDiagnosticSession(port=a.port,retries=0,allowed_registers={0x25,0x2A,0x2B,0x2C,0x2F}) as session:
            for mid in range(1,7):
                for addr in [0x25,0x2A,0x2B,0x2C,0x2F]:
                    r=session.read_register(mid,addr);r.pop('raw_req',None);r.pop('raw_resp',None);report['rows'].append(r)
                    if not r['success']:report['errors'].append(f"ID{mid} register {addr:#x}: {r['error']}")
    except Exception as exc:report['errors'].append(str(exc))
    report['ended_wall_time_ns']=time.time_ns();out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
if __name__=='__main__':main()
