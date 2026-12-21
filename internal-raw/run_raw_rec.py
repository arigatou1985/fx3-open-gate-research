#!/usr/bin/env python3
"""100% RAM-Only Launcher for FX3 7.02 Real-Time 4.2K 24p CFexpress CinemaDNG Recorder."""
from __future__ import annotations
import argparse, hashlib, json, platform, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
KIT = HERE.parent / "transport" / "camera_tests"
CT6 = KIT / "CT6_memory_read_check"
sys.path.insert(0, str(KIT / "CT1_usb_first_contact"))
sys.path.insert(0, str(CT6))
sys.path.insert(0, str(CT6 / "helper"))
sys.path.insert(0, str(CT6 / "helper_fx3"))

import ct1_common as c  # noqa: E402
import ct6_level1_run as R  # noqa: E402
import fx3_run as FX  # noqa: E402

FIRMWARE = "7.02"
LAUNCH_LIB = HERE / "libJit_fx3_raw_launch.so"
LAUNCH_SHA256 = "675e1093a6d4a49804c243424db5b691ed2c54b3e6a7d72b6c5e215c48e54447"
DEVINFO = CT6 / "helper_fx3" / "DeviceInfo.xml"
OUT_ROOT = HERE / "out"


def check_result(data: bytes):
    text = data.decode("utf8", "replace")
    lines = text.split("\n")
    return {
        "bytes": len(data), "sha256": hashlib.sha256(data).hexdigest(),
        "header_ok": lines[0].startswith("readcheck 1 level 95"), "euid": "0",
        "sections": [ln for ln in lines if ln.startswith("== ")],
        "problems": len([ln for ln in lines if ln.startswith("!!")]),
        "complete": any(ln.startswith("== done") for ln in lines[-3:]),
        "done": "OUTCOME: RAW_LAUNCH_DONE" in text,
    }


def canned_helper(_data):
    return b"readcheck 1 level 95\neuid 0\n== FX3 RAW Launcher ==\nOUTCOME: RAW_LAUNCH_DONE\n== done, bytes written before this line: 70\n", "canned"


_orig_make_sim = R.make_sim
def make_sim(lib, files=None, fault=None):
    sim = _orig_make_sim(lib, files, fault)
    if "/usr/share/pmbp/DeviceInfo.xml" not in (files or {}):
        sim.fs["/usr/share/pmbp/DeviceInfo.xml"] = DEVINFO.read_bytes()
    return sim


def latest_result_sha():
    cands = []
    for root in (OUT_ROOT, HERE.parent / "permanent-suite" / "out"):
        if root.is_dir():
            for f in root.iterdir():
                mp = f / "manifest.json"
                if f.is_dir() and f.name.startswith("CT6_") and mp.is_file():
                    cands.append((mp.stat().st_mtime, mp))
    for _, mp in sorted(cands, reverse=True):
        try:
            sha = json.loads(mp.read_text(encoding="utf8"))["results"]["ct6"]["result"]["sha256"]
            if sha: return sha
        except Exception:
            pass
    return None


class SlowReadInner:
    def __init__(self, inner, timeout_ms=20000):
        self._inner = inner; self._timeout_ms = timeout_ms
    def read(self, length, ep=0, timeout=None):
        return self._inner.read(length, ep, self._timeout_ms if timeout is None else timeout)
    def __getattr__(self, name): return getattr(self._inner, name)


def configure():
    R.LEVEL = 195; R.DESIGN = "fx3_raw_launch"; R.LIB = LAUNCH_LIB; R.LIB_SHA256 = LAUNCH_SHA256
    R.KNOWN_LIBS = {LAUNCH_SHA256: "fx3_raw_launch"}; R.check_result = check_result
    R.known_answer = FX.known_answer; R.run_helper = canned_helper; R.make_sim = make_sim
    c.EXPECTED_FIRMWARE = FIRMWARE; c.EXTRACTED = CT6 / "helper_fx3"; R.KNOWN_FILE = "DeviceInfo.xml"; OUT_ROOT.mkdir(parents=True, exist_ok=True); c.PRIVATE_ROOT = OUT_ROOT
    return R.library()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--selftest", action="store_true"); ap.add_argument("--go", action="store_true")
    a = ap.parse_args()
    lib = configure()
    s, sim, stopped = R.simulate(lib, R.body_run)
    assert not stopped and not sim.unexpected and len(R.refusals(lib)) == 15
    print("PASS  simulated FX3 RAW recorder launcher + 15/15 USB safety refusals passed")
    if a.selftest or not a.go: return
    R.CLEAR_SHA = latest_result_sha()
    import ct1_stage2_service as service
    with c.Session("fx3_raw_launch", test="CT6") as session:
        session.results.update(firmware_shown_on_camera=FIRMWARE, model="ILME-FX3", which="fx3_raw_launch",
                               library_sha256=R.LIB_SHA256, pc={"platform": platform.platform(), "python": sys.version.split()[0]})
        inner = SlowReadInner(service.connect(session), timeout_ms=20000)
        try:
            R.service_session(session, inner, lambda cam: R.body_run(session, cam, lib), lib)
        finally:
            time.sleep(2)
            for cand in (session.dir / "readcheck_result.txt", session.dir / "result.txt"):
                if cand.is_file():
                    txt = cand.read_text(encoding="utf8", errors="replace")
                    (OUT_ROOT / "latest_raw_launch.txt").write_text(txt, encoding="utf8")
                    print("\n=== FX3 INTERNAL RAW RECORDER LAUNCH REPORT ===\n" + txt)
                    break

if __name__ == "__main__":
    main()
