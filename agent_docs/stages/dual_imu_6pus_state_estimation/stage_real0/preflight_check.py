"""Stage Real-0: Read-Only Pre-Flight Readiness & Safety Verification Tool.

STRICTLY READ-ONLY:
- NEVER opens any physical serial port (/dev/ttyUSB*, /dev/ttyACM*, /dev/serial/*).
- NEVER starts ROS2 sensor/motor drivers or sends UART frames.
- NEVER modifies calibration files, source code, or historical experiment data.
"""
from __future__ import annotations

import argparse
import ast
import grp
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import yaml

import bootstrap_real0
from profiles import REAL_PROFILES, validate_profile_safety

FORBIDDEN_IMPORTS_IN_DEPLOY = {
    "sim_plant_physics",
    "sim_uart_emulator",
    "sim_hardware_daemon",
    "pyrealsense2",
    "apriltag",
    "pupil_apriltags",
    "cv2",
}


def _sha256_short(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16]


def _check_ast_boundary() -> dict:
    targets = [
        bootstrap_real0.STAGE_SIM3 / "deploy_core.py",
        bootstrap_real0.STAGE_SIM3 / "deploy_plan.py",
        bootstrap_real0.STAGE_REAL0 / "profiles.py",
        bootstrap_real0.STAGE_REAL0 / "run_real_deploy.py",
    ]
    violations = []
    checked = []
    for path in targets:
        if not path.exists():
            violations.append(f"missing:{path}")
            continue
        checked.append(path.name)
        tree = ast.parse(path.read_text(), filename=str(path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    root_mod = alias.name.split(".")[0]
                    if root_mod in FORBIDDEN_IMPORTS_IN_DEPLOY:
                        violations.append(f"{path.name}: import {alias.name}")
            elif isinstance(node, ast.ImportFrom) and node.module:
                root_mod = node.module.split(".")[0]
                if root_mod in FORBIDDEN_IMPORTS_IN_DEPLOY:
                    violations.append(f"{path.name}: from {node.module} import ...")
    return {
        "name": "code_boundary_and_zero_truth_leakage",
        "status": "PASS" if not violations else "FAIL",
        "checked_files": checked,
        "violations": violations,
    }


def _check_config_artifacts() -> dict:
    required = {
        "calibration": bootstrap_real0.DEFAULT_CALIBRATION,
        "attitude_yaml": bootstrap_real0.DEFAULT_ATTITUDE_YAML,
        "geometry_yaml": bootstrap_real0.DEFAULT_GEOMETRY_YAML,
        "execution_model": bootstrap_real0.DEFAULT_EXECUTION_MODEL,
    }
    details = {}
    errors = []
    for key, path in required.items():
        if not path.exists():
            errors.append(f"missing {key}: {path}")
            continue
        details[key] = {"path": str(path), "sha256_16": _sha256_short(path)}
        if key == "calibration":
            cal = json.loads(path.read_text())
            for req_k in ("C_B_IB", "l_B_m", "C_P_IP", "l_P_m", "biases"):
                if req_k not in cal:
                    errors.append(f"calibration missing key {req_k}")
        elif key == "attitude_yaml":
            att = yaml.safe_load(path.read_text())["attitude"]
            if att.get("max_base_imu_age_s") != 0.1 or att.get("max_platform_imu_age_s") != 0.1:
                errors.append("attitude_yaml 100ms IMU freshness limit altered!")
            details["imu_age_limits_s"] = {
                "base": att.get("max_base_imu_age_s"),
                "platform": att.get("max_platform_imu_age_s"),
            }
            details["ladrc_b0"] = [att.get("ladrc_b0_roll"), att.get("ladrc_b0_pitch"), att.get("ladrc_b0_yaw")]
        elif key == "execution_model":
            em = json.loads(path.read_text())
            if len(em.get("rates_per_s", [])) != 6:
                errors.append("execution_model missing 6 rates_per_s")
            details["rates_per_s"] = [round(x, 3) for x in em["rates_per_s"]]
    return {
        "name": "calibration_and_safety_configs",
        "status": "PASS" if not errors else "FAIL",
        "details": details,
        "errors": errors,
    }


def _check_safety_invariants() -> dict:
    errors = []
    from pus6_force_control.mode3_process_policy import RATED_AXIAL_FORCE_N
    if RATED_AXIAL_FORCE_N != 50.0:
        errors.append(f"RATED_AXIAL_FORCE_N changed to {RATED_AXIAL_FORCE_N} (expected 50.0)")
    for name, prof in REAL_PROFILES.items():
        try:
            validate_profile_safety(prof)
        except Exception as exc:
            errors.append(f"profile {name}: {exc}")
    # Verify Stage Real-0 hard lock is engaged in run_real_deploy.py
    import run_real_deploy
    if run_real_deploy.REAL_HARDWARE_EXECUTION_UNLOCKED is not False:
        errors.append("REAL_HARDWARE_EXECUTION_UNLOCKED must remain False during Stage Real-0!")
    return {
        "name": "safety_invariants_and_fail_closed_gate",
        "status": "PASS" if not errors else "FAIL",
        "rated_axial_force_n": RATED_AXIAL_FORCE_N,
        "real_profiles_validated": sorted(REAL_PROFILES.keys()),
        "real_hardware_execution_unlocked": run_real_deploy.REAL_HARDWARE_EXECUTION_UNLOCKED,
        "errors": errors,
    }


def _check_serial_metadata_readonly() -> dict:
    """Strictly read-only os.path/stat/fuser inspection — NEVER opens serial ports."""
    ports = {
        "motor_uart": bootstrap_real0.REAL_MOTOR_UART_BY_ID,
        "base_imu": bootstrap_real0.REAL_BASE_IMU_BY_ID,
        "platform_imu": bootstrap_real0.REAL_PLATFORM_IMU_BY_ID,
    }
    info = {}
    errors = []
    warnings = []

    # Check dialout group membership
    user_groups = {grp.getgrgid(g).gr_name for g in os.getgroups()}
    in_dialout = "dialout" in user_groups
    if not in_dialout:
        errors.append("current user not in dialout group")

    # Check stale /var/lock/LCK* files
    lock_files = [str(p) for p in Path("/var/lock").glob("LCK*")] if Path("/var/lock").exists() else []
    if lock_files:
        warnings.append(f"existing serial lock files: {lock_files}")

    for role, path in ports.items():
        exists = os.path.exists(path)
        target = os.path.realpath(path) if exists else None
        if not exists:
            errors.append(f"{role} by-id symlink missing: {path}")
            info[role] = {"by_id": path, "exists": False}
            continue
        st = os.stat(target)
        # fuser returns 1 when NO process holds the device open (idle)
        fu = subprocess.run(["fuser", "-s", target], capture_output=True)
        idle = fu.returncode == 1
        if not idle:
            errors.append(f"{role} device OCCUPIED ({target}); refuse second owner")
        driver = None
        tty_name = Path(target).name
        drv_link = Path(f"/sys/class/tty/{tty_name}/device/driver")
        if drv_link.exists():
            driver = Path(os.path.realpath(drv_link)).name
        info[role] = {
            "by_id": path,
            "target": target,
            "exists": True,
            "idle": idle,
            "driver": driver,
            "mtime": int(st.st_mtime),
        }

    status = "FAIL" if errors else ("WARN" if warnings else "PASS")
    return {
        "name": "serial_ports_readonly_metadata",
        "status": status,
        "in_dialout_group": in_dialout,
        "stale_lock_files": lock_files,
        "ports": info,
        "warnings": warnings,
        "errors": errors,
    }


def _check_residual_processes() -> dict:
    patterns = (
        "j14_uart_child_main",
        "mode3_process_bridge",
        "h30_imu_node",
        "stage_g/estimator.py",
        "collect_dynamic.py",
        "sim_hardware_daemon.py",
        "run_deploy.py",
        "run_real_deploy.py",
    )
    out = subprocess.check_output(["ps", "-eo", "pid,pcpu,comm,args"], text=True)
    found = []
    my_pid = str(os.getpid())
    for line in out.splitlines()[1:]:
        parts = line.strip().split(None, 3)
        if len(parts) < 4 or parts[0] == my_pid:
            continue
        if any(pat in parts[3] for pat in patterns):
            found.append(line.strip())
    return {
        "name": "zero_residual_control_processes",
        "status": "PASS" if not found else "FAIL",
        "residual": found,
    }


def _check_host_realtime_and_load() -> dict:
    warnings = []
    gov_path = Path("/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor")
    epp_path = Path("/sys/devices/system/cpu/cpu0/cpufreq/energy_performance_preference")
    pstate_path = Path("/sys/devices/system/cpu/intel_pstate/status")
    governor = gov_path.read_text().strip() if gov_path.exists() else "unknown"
    epp = epp_path.read_text().strip() if epp_path.exists() else "unknown"
    pstate = pstate_path.read_text().strip() if pstate_path.exists() else "unknown"
    if governor != "performance":
        warnings.append(
            f"CPU scaling_governor='{governor}' (intel_pstate={pstate}, epp={epp}); "
            "run 'sudo cpupower frequency-set -g performance' from operator shell before real hardware test"
        )

    freqs = []
    for fp in sorted(Path("/sys/devices/system/cpu").glob("cpu[0-9]*/cpufreq/scaling_cur_freq")):
        try:
            freqs.append(int(fp.read_text().strip()) / 1000.0)
        except Exception:
            pass
    freq_mhz = (
        {"min": round(min(freqs), 1), "avg": round(sum(freqs) / len(freqs), 1), "max": round(max(freqs), 1)}
        if freqs
        else None
    )
    pkg_temp_c = None
    for tz in sorted(Path("/sys/class/thermal").glob("thermal_zone*")):
        try:
            if (tz / "type").read_text().strip() == "x86_pkg_temp":
                pkg_temp_c = round(int((tz / "temp").read_text().strip()) / 1000.0, 1)
        except Exception:
            pass
    th_core = Path("/sys/devices/system/cpu/cpu0/thermal_throttle/core_throttle_count")
    th_pkg = Path("/sys/devices/system/cpu/cpu0/thermal_throttle/package_throttle_count")
    throttle = {
        "core": int(th_core.read_text().strip()) if th_core.exists() else None,
        "package": int(th_pkg.read_text().strip()) if th_pkg.exists() else None,
    }

    load1, load5, load15 = os.getloadavg()
    ncpu = os.cpu_count() or 1
    out = subprocess.check_output(["ps", "-eo", "pid,pcpu,comm,args", "--sort=-pcpu"], text=True)
    heavy = []
    my_pid = os.getpid()
    for line in out.splitlines()[1:20]:
        parts = line.strip().split(None, 3)
        if len(parts) < 4:
            continue
        try:
            pid = int(parts[0])
            cpu = float(parts[1])
        except ValueError:
            continue
        if pid == my_pid or parts[2] == "ps":
            continue
        if cpu >= 15.0:
            heavy.append({"pid": pid, "pcpu": cpu, "cmd": parts[3][:100]})
    if heavy:
        warnings.append(
            f"{len(heavy)} high-CPU background process(es) active (>=15% CPU) — MUST stop before real hardware test to prevent 100ms IMU stale!"
        )

    disk = shutil.disk_usage(bootstrap_real0.ROOT)
    shm = shutil.disk_usage("/dev/shm")
    disk_free_gb = round(disk.free / (1024**3), 1)
    shm_used_pct = round(100.0 * shm.used / max(shm.total, 1), 1)
    if disk_free_gb < 5.0:
        warnings.append(f"Low disk space: {disk_free_gb} GB free")
    if shm_used_pct > 50.0:
        warnings.append(f"/dev/shm high usage: {shm_used_pct}%")

    return {
        "name": "nuc13_cpu_governor_load_and_io",
        "status": "WARN" if warnings else "PASS",
        "cpu_count": ncpu,
        "governor": governor,
        "intel_pstate_status": pstate,
        "epp": epp,
        "freq_mhz": freq_mhz,
        "pkg_temp_c": pkg_temp_c,
        "thermal_throttle_counts": throttle,
        "load_avg": [round(load1, 2), round(load5, 2), round(load15, 2)],
        "heavy_processes": heavy,
        "disk_free_gb": disk_free_gb,
        "shm_used_pct": shm_used_pct,
        "warnings": warnings,
    }


def _check_ros2_and_deps() -> dict:
    errors = []
    warnings = []
    deps = {}
    for mod in ("numpy", "scipy", "serial", "yaml", "rclpy"):
        try:
            m = __import__(mod)
            deps[mod] = getattr(m, "__version__", "ok")
        except Exception as exc:
            errors.append(f"missing python module {mod}: {exc}")

    h30_exe = None
    try:
        from ros2run.api import get_executable_path
        h30_exe = get_executable_path(package_name="h30_imu", executable_name="h30_imu_node")
        if not h30_exe:
            errors.append("h30_imu_node executable not found in ROS2 workspace")
    except Exception as exc:
        errors.append(f"ros2run lookup failed (source ROS2 + bone_ws first): {exc}")

    blas_env = {k: os.environ.get(k) for k in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS")}
    ros_env = {
        "ROS_DISTRO": os.environ.get("ROS_DISTRO"),
        "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID"),
        "ROS_AUTOMATIC_DISCOVERY_RANGE": os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE"),
    }
    if any(v != "1" for v in blas_env.values()):
        warnings.append(f"Non-1 BLAS thread env: {blas_env}")

    return {
        "name": "ros2_packages_and_python_deps",
        "status": "FAIL" if errors else ("WARN" if warnings else "PASS"),
        "deps": deps,
        "h30_imu_node": h30_exe,
        "blas_env": blas_env,
        "ros_env": ros_env,
        "warnings": warnings,
        "errors": errors,
    }


def run_all_checks() -> dict:
    checks = [
        _check_ast_boundary(),
        _check_config_artifacts(),
        _check_safety_invariants(),
        _check_serial_metadata_readonly(),
        _check_residual_processes(),
        _check_host_realtime_and_load(),
        _check_ros2_and_deps(),
    ]
    n_fail = sum(1 for c in checks if c["status"] == "FAIL")
    n_warn = sum(1 for c in checks if c["status"] == "WARN")
    overall = "FAIL" if n_fail else ("PASS_WITH_WARNINGS" if n_warn else "PASS")
    return {
        "stage": "Stage Real-0",
        "readonly_guarantee": True,
        "physical_serial_opened": False,
        "overall_status": overall,
        "fail_count": n_fail,
        "warn_count": n_warn,
        "checks": checks,
    }


def main() -> int:
    p = argparse.ArgumentParser(description="Stage Real-0 Read-Only Pre-Flight Safety & Environment Checker")
    p.add_argument("--json-out", type=Path, default=None, help="Optional path to write full JSON check report")
    a = p.parse_args()

    report = run_all_checks()
    if a.json_out is not None:
        a.json_out.parent.mkdir(parents=True, exist_ok=True)
        a.json_out.write_text(json.dumps(report, indent=2) + "\n")

    print("=== Stage Real-0 Pre-Flight Check (READ-ONLY; ZERO PHYSICAL SERIAL ACCESS) ===")
    for c in report["checks"]:
        tag = f"[{c['status']:4s}]"
        print(f"  {tag} {c['name']}")
        for e in c.get("errors", []):
            print(f"         ERROR: {e}")
        for w in c.get("warnings", []):
            print(f"         WARN : {w}")
    print(f"OVERALL: {report['overall_status']} (fails={report['fail_count']}, warns={report['warn_count']})")
    return 0 if report["fail_count"] == 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
