#!/usr/bin/env python3
"""Multi-clip unpacker for FX3 v3.1 FX3POOL3 (exFAT or FAT32) -> DaVinci Resolve CinemaDNG + Synced 24-bit WAV!

Automatically scans mounted Slot-1 SD cards (/Volumes/*/M4ROOT/CLIP/*.MP4) and extracts matching
48 kHz 24-bit PCM AUDIO.wav (2ch or 4ch XLR Top Handle!) straight into each CLIP_XXXX/ folder!
"""
import datetime, os, re, shutil, struct, subprocess, sys
from pathlib import Path

def cli_args() -> list[str]:
    return [a for a in sys.argv[1:] if not a.startswith("--")]

def find_pool() -> Path:
    args = cli_args()
    if args:
        p = Path(args[0])
        if p.is_file():
            return p
        if (p / "FX3_RAW" / "RAW_POOL.FX3").is_file():
            return p / "FX3_RAW" / "RAW_POOL.FX3"
    for vol in sorted(Path("/Volumes").iterdir()):
        cand = vol / "FX3_RAW" / "RAW_POOL.FX3"
        if cand.is_file():
            return cand
    raise SystemExit("ERROR: Could not find /Volumes/*/FX3_RAW/RAW_POOL.FX3 — mount your CFexpress card first.")

def probe_mp4(mp4: Path) -> tuple[float, str]:
    ffprobe = shutil.which("ffprobe")
    if not ffprobe:
        return (0.0, "")
    try:
        out = subprocess.check_output(
            [ffprobe, "-v", "error", "-show_entries", "format=duration:format_tags=timecode",
             "-of", "default=noprint_wrappers=1", str(mp4)],
            stderr=subprocess.DEVNULL, text=True
        )
        dur, tc = 0.0, ""
        for ln in out.splitlines():
            if ln.startswith("duration="):
                dur = float(ln.split("=", 1)[1])
            elif ln.startswith("TAG:timecode="):
                tc = ln.split("=", 1)[1].strip()
        return (dur, tc)
    except Exception:
        return (0.0, "")

def audio_search_roots(pool_vol: Path) -> list[Path]:
    """Where to look for the Slot-1 MP4s (for audio): every mounted card, plus any
    folder you pass explicitly with --audio-dir=/path. For a single-reader workflow,
    copy the MP4s (and their M01.XML) somewhere and point --audio-dir at it. There is
    no hidden default location."""
    roots = []
    try:
        for vol in sorted(Path("/Volumes").iterdir()):
            if vol != pool_vol:
                roots.append(vol)
    except OSError:
        pass
    for a in sys.argv[1:]:
        if a.startswith("--audio-dir="):
            roots.append(Path(a.split("=", 1)[1]).expanduser())
    return roots

def find_slot1_mp4s(pool_vol: Path) -> list[tuple[Path, float, str]]:
    mp4s, seen = [], set()
    for root in audio_search_roots(pool_vol):
        # the card layout (M4ROOT/CLIP) or a plain folder of copied MP4s
        for cand in (root, root / "M4ROOT" / "CLIP", root / "PRIVATE" / "M4ROOT" / "CLIP"):
            if not cand.is_dir():
                continue
            for m in sorted(cand.glob("*.MP4"), key=lambda x: x.stat().st_mtime):
                if m.name.startswith("._") or m.resolve() in seen:
                    continue
                seen.add(m.resolve())
                dur, tc = probe_mp4(m)
                if dur > 0.2:
                    mp4s.append((m, dur, tc))
    return mp4s

# Authoritative Sony ILME-FX3 camera->XYZ color matrix (D65 / CalibrationIlluminant1=21),
# scaled x10000. Identical for ILCE-7SM3 (A7S III) and ZV-E1 (same sensor); sourced from
# darktable rawspeed data/cameras.xml and LibRaw src/tables/colordata.cpp.
FX3_COLOR_MATRIX1 = (6912, -2127, -469, -4470, 12175, 2587, -398, 1478, 6492)

def fix_dng_colormatrix(data: bytes) -> bytes:
    """Overwrite ColorMatrix1 (tag 50721) with the authoritative FX3 matrix.

    The camera daemon bakes an approximate matrix; replacing it with the real
    FX3/A7S III values (denominator kept at 10000) gives Resolve/ACR a correct
    camera->XYZ transform so colors decode accurately instead of looking generic.
    """
    if len(data) < 8 or data[:4] != b"II*\x00":
        return data
    ifd = struct.unpack_from("<I", data, 4)[0]
    if ifd + 2 > len(data):
        return data
    ne = struct.unpack_from("<H", data, ifd)[0]
    if ifd + 2 + ne * 12 > len(data):
        return data
    for i in range(ne):
        eoff = ifd + 2 + i * 12
        tag, typ, cnt = struct.unpack_from("<HHI", data, eoff)
        if tag == 50721 and typ == 10 and cnt == 9:   # ColorMatrix1, SRATIONAL[9]
            off = struct.unpack_from("<I", data, eoff + 8)[0]  # out-of-line (72 bytes > 4)
            if off + 72 > len(data):
                return data
            buf = bytearray(data)
            for k, num in enumerate(FX3_COLOR_MATRIX1):
                struct.pack_into("<ii", buf, off + k * 8, num, 10000)
            return bytes(buf)
    return data

def fix_dng_scale_tag(data: bytes) -> bytes:
    """Correct the camera's mis-numbered DefaultScale tag in a DNG header.

    The FX3 daemon writes the vertical-desqueeze RATIONAL[2] under tag 50720
    (DefaultCropSize) instead of 50718 (DefaultScale). Read as DefaultCropSize
    the {1,1} value means a 1x1-pixel crop, which crashes DaVinci Resolve on
    import. Rewriting the tag id to 50718 turns it into a valid DefaultScale
    (1:1 for 16:9, 2848/2408 for 3:2 Open Gate) with no bogus crop left behind.
    """
    if len(data) < 8 or data[:4] != b"II*\x00":
        return data
    ifd = struct.unpack_from("<I", data, 4)[0]
    if ifd + 2 > len(data):
        return data
    ne = struct.unpack_from("<H", data, ifd)[0]
    if ifd + 2 + ne * 12 > len(data):
        return data
    for i in range(ne):
        eoff = ifd + 2 + i * 12
        tag, typ, cnt = struct.unpack_from("<HHI", data, eoff)
        if tag == 50720 and typ == 5 and cnt == 2:   # DefaultCropSize -> DefaultScale
            buf = bytearray(data)
            struct.pack_into("<H", buf, eoff, 50718)
            return bytes(buf)
    return data

def parse_sony_xml(mp4: Path) -> dict:
    """Read the Sony companion NRT-metadata XML (e.g. FX3_2158M01.XML) next to an MP4.
    Returns real capture time, start timecode, lens, serial, gamma/primaries — the
    camera's user-clock values, which (unlike the daemon's unset Linux clock) are real."""
    meta = {}
    xml = mp4.with_name(mp4.stem + "M01.XML")
    if not xml.is_file():
        cands = sorted(mp4.parent.glob(mp4.stem + "M*.XML"))
        if not cands:
            return meta
        xml = cands[0]
    try:
        t = xml.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return meta
    def grab(pat):
        m = re.search(pat, t)
        return m.group(1) if m else None
    meta["creation"]  = grab(r'<CreationDate value="([^"]+)"')
    meta["lens"]      = grab(r'<Lens modelName="([^"]+)"')
    meta["serial"]    = grab(r'serialNo="([^"]+)"')
    meta["gamma"]     = grab(r'CaptureGammaEquation" value="([^"]+)"')
    meta["primaries"] = grab(r'CaptureColorPrimaries" value="([^"]+)"')
    v = grab(r'<LtcChange[^>]*value="(\d{8})"')   # Sony packs TC reversed: FFSSMMHH
    if v:
        meta["tc"] = f"{v[6:8]}:{v[4:6]}:{v[2:4]}:{v[0:2]}"
    meta["xml_name"] = xml.name
    return meta

def fix_dng_datetime(data: bytes, dt_colons: str) -> bytes:
    """Overwrite DNG DateTime (tag 306) with 'YYYY:MM:DD HH:MM:SS'. Only if the tag
    already exists (the daemon writes it, often with a bogus 1970 from the unset clock)."""
    if len(data) < 8 or data[:4] != b"II*\x00":
        return data
    ifd = struct.unpack_from("<I", data, 4)[0]
    if ifd + 2 > len(data):
        return data
    ne = struct.unpack_from("<H", data, ifd)[0]
    if ifd + 2 + ne * 12 > len(data):
        return data
    for i in range(ne):
        eoff = ifd + 2 + i * 12
        tag, typ, cnt = struct.unpack_from("<HHI", data, eoff)
        if tag == 306 and typ == 2 and cnt == 20:
            off = struct.unpack_from("<I", data, eoff + 8)[0]
            if off + 20 > len(data):
                return data
            s = dt_colons.encode("ascii", "replace")[:19]
            buf = bytearray(data)
            buf[off:off + 20] = s + b"\x00" * (20 - len(s))
            return bytes(buf)
    return data

def extract_wav(mp4: Path, out_wav: Path) -> bool:
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        return False
    r = subprocess.run(
        [ffmpeg, "-y", "-v", "error", "-i", str(mp4), "-vn", "-c:a", "pcm_s24le", str(out_wav)],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
    )
    return r.returncode == 0 and out_wav.is_file() and out_wav.stat().st_size > 1000

def clip_folder_name(cid: int, sv_n: int, raw_dur: float, info: str, real_dt=None) -> str:
    """Build the export folder name. Prefer a real capture time (real_dt, from the
    paired MP4's Sony XML); else the daemon's t=<epoch> if plausible; else a plain
    clip name. No dots or colons so it is never mistaken for an extension or broken
    on macOS. e.g. 2026-12-21_175807_CLIP0005_16-9_5s  or  CLIP0005_16-9_5s
    """
    asp = "3-2OG" if sv_n == 2848 else "16-9"
    dur_s = max(1, round(raw_dur))
    if real_dt is not None:
        return f"{real_dt:%Y-%m-%d_%H%M%S}_CLIP{cid:04d}_{asp}_{dur_s}s"
    m = re.search(r"t=(\d+)", info)
    # Only use the stamp if it is a plausible real epoch (>= 2020-01-01). The camera's
    # Linux clock is often unset (counts from boot, e.g. t=63 -> 1970), which is useless
    # for naming, so fall back to the dateless name in that case.
    if m and int(m.group(1)) >= 1577836800:
        ts = datetime.datetime.fromtimestamp(int(m.group(1)))
        return f"{ts:%Y-%m-%d_%H%M%S}_CLIP{cid:04d}_{asp}_{dur_s}s"
    return f"CLIP{cid:04d}_{asp}_{dur_s}s"

def clear_pool_index(pool: Path, pool_sz: int, trimmed: int) -> None:
    """Reset the FX3POOL3 index to empty so the pool is ready to record again.

    Zeroes the 64 KB index (num_clips=0, next_write_off=65536) while keeping
    FX3POOL3/version/pool_size/trimmed, so the daemon reuses the same prepared
    pool without a re-prep. The clip frame data is not erased, just marked free
    to overwrite. Only called after every clip extracted without error.
    """
    POOL_DATA_START = 65536
    idx = bytearray(POOL_DATA_START)
    idx[0:8] = b"FX3POOL3"
    struct.pack_into("<IIQQI", idx, 8, 3, 0, pool_sz, POOL_DATA_START, trimmed)
    with pool.open("r+b") as f:
        f.seek(0)
        f.write(idx)
        f.flush()
        os.fsync(f.fileno())

def main():
    pool = find_pool()
    want_clear = "--clear" in sys.argv[1:]
    all_ok = True
    pool_vol = pool.parents[1]
    print(f"Pool: {pool} ({pool.stat().st_size / 1e9:.2f} GB)")
    # Output base: ~/Desktop/FX3_RAW_Exports by default, or --out=/path to override.
    # Each run still gets its own date-time session subfolder (Mac clock) so re-exports
    # or new shoots never overwrite — clip ids restart at 1 for every fresh pool.
    export_base = Path.home() / "Desktop" / "FX3_RAW_Exports"
    for a in sys.argv[1:]:
        if a.startswith("--out="):
            export_base = Path(a.split("=", 1)[1]).expanduser()
    out_root = export_base / datetime.datetime.now().strftime("%Y-%m-%d_%H%M%S")
    out_root.mkdir(parents=True, exist_ok=True)

    slot1_mp4s = find_slot1_mp4s(pool_vol)
    if slot1_mp4s:
        print(f"Found {len(slot1_mp4s)} Slot-1 MP4(s) for automatic 48kHz 24-bit WAV audio sync!")
    used_mp4s = set()

    with pool.open("rb") as f:
        hdr = f.read(65536)

    if hdr[:8] == b"FX3POOL3":
        ver, num_clips, pool_sz, next_off, trimmed = struct.unpack_from("<IIQQI", hdr, 8)
        print(f"FX3POOL3 v{ver}: {num_clips} clip(s), used={next_off/1e9:.2f}/{pool_sz/1e9:.2f} GB, trimmed={trimmed}")
        if num_clips == 0:
            print("No clips recorded in pool yet.")
            return
        clip_fmt = "<10IQff72s"
        clip_sz = struct.calcsize(clip_fmt)
        off0 = 64
        for i in range(num_clips):
            vals = struct.unpack_from(clip_fmt, hdr, off0 + i * clip_sz)
            cid, w, h, act_w, fbytes, frames, dropped, sv_n, sv_d, w_err, start_off, fps, mbs, info_b = vals
            info = info_b.split(b"\x00", 1)[0].decode("ascii", "replace")
            aspect = "3:2 Open Gate" if sv_n == 2848 else "16:9"
            raw_dur = frames / 23.976
            print(f"  CLIP_{cid:04d}: {frames} frames ({raw_dur:.2f}s) | {act_w}x{h} {aspect} | "
                  f"avg_fps={fps:.2f} dropped={dropped} ({mbs:.1f} MB/s) w_err={w_err} [{info}]")
            # Match the Slot-1 MP4 (REC clips) first and read its Sony XML, so the
            # camera's REAL clock can name the folder and stamp the DNGs.
            matched_mp4 = mp4_dur = None
            xmeta = {}
            if "REC" in info and slot1_mp4s:
                best = None
                for m, mdur, mtc in reversed(slot1_mp4s):
                    if m in used_mp4s:
                        continue
                    diff = abs(mdur - raw_dur)
                    if diff <= 0.8 and (best is None or diff < best[0]):
                        best = (diff, m, mdur, mtc)
                if best:
                    _, matched_mp4, mp4_dur, _ = best
                    xmeta = parse_sony_xml(matched_mp4)
            real_dt = None
            if xmeta.get("creation"):
                try:
                    real_dt = datetime.datetime.fromisoformat(xmeta["creation"])
                except ValueError:
                    real_dt = None
            dng_dt = f"{real_dt:%Y:%m:%d %H:%M:%S}" if real_dt else None

            cdir = out_root / clip_folder_name(cid, sv_n, raw_dur, info, real_dt)
            cdir.mkdir(parents=True, exist_ok=True)
            with pool.open("rb") as pf:
                pf.seek(start_off)
                ok = 0
                for fi in range(1, frames + 1):
                    data = pf.read(fbytes)
                    if len(data) != fbytes or data[:4] != b"II*\x00":
                        print(f"    Stopped early at frame {fi}")
                        all_ok = False
                        break
                    data = fix_dng_scale_tag(data)
                    data = fix_dng_colormatrix(data)
                    if dng_dt:
                        data = fix_dng_datetime(data, dng_dt)
                    (cdir / f"FX3_RAW_{fi:06d}.dng").write_bytes(data)
                    ok = fi

            audio_note = "no Slot-1 MP4 matched"
            if matched_mp4:
                if extract_wav(matched_mp4, cdir / "AUDIO.wav"):
                    used_mp4s.add(matched_mp4)
                    audio_note = f"AUDIO.wav synced from {matched_mp4.name} (dur={mp4_dur:.2f}s)"
                    print(f"    + {audio_note}")
                else:
                    audio_note = f"matched {matched_mp4.name} but audio extract failed"

            mode = "Dual-slot REC (Red REC, synced)" if "REC" in info else "Standalone (Trash)"
            drop_pct = (100.0 * dropped / (ok + dropped)) if (ok + dropped) else 0.0
            cap_time = real_dt.strftime("%Y-%m-%d %H:%M:%S %z") if real_dt else "(unknown — no paired MP4 / camera clock not set)"
            info_lines = [
                f"FX3 Internal RAW  —  CLIP_{cid:04d}",
                f"Exported: {datetime.datetime.now():%Y-%m-%d %H:%M:%S} (Mac clock)",
                "",
                "[Source]",
                "  Camera      : Sony ILME-FX3, firmware 7.02",
                f"  Trigger     : {mode}",
                f"  Capture time: {cap_time}",
                "",
                "[Recording]",
                f"  Frames      : {ok}   Duration: {ok / 23.976:.2f} s @ 23.976 fps",
                f"  Measured fps: {fps:.2f}   Dropped: {dropped} ({drop_pct:.1f}%)   w_err: {w_err}",
                f"  Write speed : {mbs:.0f} MB/s   Frame size: {fbytes} B",
                f"  Aspect      : {aspect}  (DefaultScale {sv_n}/{sv_d})",
                "",
                "[Image]",
                f"  Resolution  : {w}x{h} full, {act_w} active width, 16-bit linear",
                "  CFA / levels: RGGB, BlackLevel 512, WhiteLevel 65535, Photometric=CFA",
                "  ColorMatrix1: authoritative Sony FX3 (D65) injected on export",
                "  DefaultScale: tag corrected (daemon writes DefaultCropSize) — safe for Resolve",
            ]
            if xmeta:
                info_lines += [
                    "",
                    "[Camera metadata (from paired MP4 / Sony XML)]",
                    f"  Timecode    : {xmeta.get('tc', 'n/a')}",
                    f"  Lens        : {xmeta.get('lens', 'n/a')}",
                    f"  Body serial : {xmeta.get('serial', 'n/a')}",
                    f"  MP4 gamma   : {xmeta.get('gamma', 'n/a')} / {xmeta.get('primaries', 'n/a')}",
                    f"  Source XML  : {xmeta.get('xml_name', 'n/a')}",
                ]
            info_lines += [
                "",
                "[Audio]",
                f"  {audio_note}",
                "",
                "[DaVinci Resolve]",
                "  Linear sensor RAW (NOT S-Log3). Camera Raw: Decode Using = Clip,",
                "  pick output Color Space/Gamma, set white balance with the eyedropper",
                "  (in-DNG WB is a fixed placeholder). Import the DNG folder as a sequence;",
                "  if AUDIO.wav is present, add it on the timeline aligned to the clip start.",
                "",
                f"[Daemon stats]  {info}",
                "",
            ]
            (cdir / "CLIP_INFO.txt").write_text("\n".join(info_lines))
            print(f"    -> extracted {ok} DNGs into {cdir}")
        print(f"\nDONE! Open {out_root} in DaVinci Resolve.")
        if want_clear:
            if all_ok:
                clear_pool_index(pool, pool_sz, trimmed)
                print(f"--clear: pool index reset — {num_clips} clip(s) cleared, "
                      f"{pool_sz/1e9:.0f} GB free to record again (data left to be overwritten).")
            else:
                print("--clear: NOT clearing — a clip stopped early, so the pool is kept. "
                      "Re-run the export and check the clips first.")
        return

    raise SystemExit("RAW_POOL.FX3 does not start with FX3POOL3 header.")

if __name__ == "__main__":
    main()
