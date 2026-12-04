"""Pinned stock single-threaded ROS 2 A06 with a bounded independent subscriber."""
import argparse
import gc
import json
import math
import os
from pathlib import Path
from queue import Full, Queue
import sys
from threading import Thread
import time

sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
STAGE=HERE.parent
for name in ("ccsv_online_v2_1_a061","ccsv_online_v2_1_a06","ccsv_online_v2_acceptance"):
    sys.path.insert(0,str(STAGE/name))
import ros2_a06 as contract
from run_a061 import affinities, analyze_stages


class Spool:
    """Write only compact metadata and opaque ROS payloads off the callback."""
    def __init__(self,path):
        self.queue=Queue(maxsize=16)
        self.chunk=[]
        self.dropped=0
        self.error=None
        self.thread=Thread(target=self._write,args=(path,),daemon=True)
        self.thread.start()

    def _write(self,path):
        try:
            if os.environ.get("CCSV_A062_PIN")=="1":
                os.sched_setaffinity(0,{5})
            with path.open("x",buffering=1024*1024) as f:
                while (chunk:=self.queue.get()) is not None:
                    for meta,payload in chunk:
                        f.write(json.dumps(meta,separators=(",",":"))+"\t"+payload+"\n")
        except Exception as exc:
            self.error=exc

    def append(self,row):
        self.chunk.append(row)
        if len(self.chunk)>=128:
            try:
                self.queue.put_nowait(self.chunk)
            except Full:
                self.dropped+=len(self.chunk)
            self.chunk=[]

    def close(self):
        self.queue.put(self.chunk,timeout=3)
        self.queue.put(None,timeout=3)
        self.thread.join(5)
        if self.thread.is_alive() or self.error is not None or self.dropped:
            raise RuntimeError(f"subscriber spool loss: {self.dropped}, writer error: {self.error}")


def unpack(meta,payload):
    row=json.loads(payload)
    for key in ("sequence","stamp_ns","anchor_ns","hardware_write_count"):
        if type(row[key]) is not int:
            raise ValueError(key)
    for key,n in (("p_BP_m",3),("quat_BP_xyzw",4),("q_pred_m",6)):
        if len(row[key])!=n or not all(math.isfinite(x) for x in row[key]):
            raise ValueError(key)
    return row|meta|dict(hardware_writes=row["hardware_write_count"])


def sink_worker(args):
    import rclpy
    from rclpy.impl.implementation_singleton import rclpy_implementation
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    from runtime import Single,timing_metadata

    streamed=os.environ.get("CCSV_A062_SINK")!="accumulate"
    tmp=args.out/"opaque_receive.log"
    spool=Spool(tmp) if streamed else None
    rows=[]
    collections=[]
    wait_boundary=(0,0)
    original_wait=rclpy_implementation.WaitSet.wait

    def wait(handle, timeout):
        nonlocal wait_boundary
        begin=time.monotonic_ns()
        try:
            return original_wait(handle,timeout)
        finally:
            wait_boundary=begin,time.monotonic_ns()

    def on_gc(phase,info):
        collections.append((phase,info["generation"],time.monotonic_ns(),time.thread_time_ns()))

    gc.callbacks.append(on_gc)
    rclpy_implementation.WaitSet.wait=wait
    rclpy.init(args=[])
    node=rclpy.create_node(f"ccsv_a062_sink_{args.token}")

    def receive(msg,info):
        at=time.monotonic_ns()
        cpu=time.thread_time_ns()
        meta=timing_metadata(info,at)
        meta.update(receive_ns=at,waitset_start_ns=wait_boundary[0],waitset_return_ns=wait_boundary[1])
        if spool is not None:
            meta["sink_callback_ns"]=time.monotonic_ns()-at
            meta["sink_callback_cpu_ns"]=time.thread_time_ns()-cpu
            spool.append((meta,msg.data))
        else:
            try:
                row=unpack(meta,msg.data)
            except (ValueError,TypeError,KeyError) as exc:
                row=meta|dict(error=str(exc))
            row["sink_callback_ns"]=time.monotonic_ns()-at
            row["sink_callback_cpu_ns"]=time.thread_time_ns()-cpu
            rows.append(row)

    node.create_subscription(String,contract.topic(args.token,"state"),receive,qos_profile_sensor_data)
    executor=Single()
    try:
        rclpy.spin(node,executor=executor)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        gc.callbacks.remove(on_gc)
        rclpy_implementation.WaitSet.wait=original_wait
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    with (args.out/"sink_gc.json").open("x") as f:
        json.dump(dict(mode="stream" if streamed else "accumulate",events=collections,
                       spool_drops=0 if spool is None else spool.dropped),f)
    if spool is None:
        contract.dump_rows(args.out/"received.jsonl",rows)
    else:
        spool.close()
        with tmp.open() as source,(args.out/"received.jsonl").open("x") as final:
            for line in source:
                metadata,payload=line.split("\t",1)
                meta=json.loads(metadata)
                try:
                    row=unpack(meta,payload)
                except (ValueError,TypeError,KeyError) as exc:
                    row=meta|dict(error=str(exc))
                final.write(json.dumps(row,allow_nan=False,separators=(",",":"))+"\n")
    return 0


def role_worker(args):
    if not args.token or not args.out.is_dir() or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE")!="LOCALHOST":
        raise RuntimeError("isolated local ROS 2 harness required")
    if affinity:=os.environ.get("CCSV_A06_AFFINITY"):
        os.sched_setaffinity(0,{int(cpu) for cpu in affinity.split(",")})
    if args.role=="load":
        return contract.load_worker()
    if args.role=="sink":
        return sink_worker(args)
    if args.role=="source":
        if os.environ.get("CCSV_A073_REPLAY"):
            from replay_ros import historical_source
            return historical_source(args)
        return contract.source_worker(args)
    from runtime import node_worker
    if recipe:=os.environ.get("CCSV_A073_GEOMETRY"):
        sys.path.insert(0,str(args.candidate))
        import ccsv_online_ros2_node_v2 as impl
        impl.bootstrap_v2.DEFAULT_GEOMETRY=Path(recipe)
        emit=impl.CcsvOnlineBypassNodeV2._emit_pkt

        def tagged_emit(node,pkt):
            pkt["replay_imu_source_ids"]=node.est._last_imu_source.copy()
            return emit(node,pkt)

        impl.CcsvOnlineBypassNodeV2._emit_pkt=tagged_emit
    return node_worker(args,contract)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--candidate",type=Path,default=STAGE/"ccsv_online_v2_1_a072")
    parser.add_argument("--seconds",type=int,default=60)
    parser.add_argument("--warmup",type=int,default=5)
    parser.add_argument("--profile",choices=contract.PROFILES,default="nominal")
    parser.add_argument("--load",type=int,default=4)
    parser.add_argument("--pin-runtime",action="store_true")
    parser.add_argument("--sink-mode",choices=("stream","accumulate"),default="stream")
    parser.add_argument("--role",choices=("source","sink","node","load"))
    parser.add_argument("--token")
    args=parser.parse_args()
    args.candidate=args.candidate.resolve()
    if args.role:
        return role_worker(args)
    if args.seconds<contract.POLICY["measurement_s"] or args.warmup<contract.POLICY["warmup_s"]:
        parser.error("frozen duration and warmup apply")
    os.environ.update(CCSV_A061_MODE="single",CCSV_A062_SINK=args.sink_mode,CCSV_A062_PIN=str(int(args.pin_runtime)))
    contract.__file__=__file__
    contract.runtime_affinities=affinities
    result=contract.orchestrate(args)
    analyze_stages(args.out)
    return result


if __name__=="__main__":
    raise SystemExit(main())
