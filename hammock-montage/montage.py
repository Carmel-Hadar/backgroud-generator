#!/usr/bin/env python3
"""Hammock lamp build montage: find the action in each clip, cut it fast.

Stdlib-only, needs ffmpeg + ffprobe. Runs on Windows, macOS or Linux.

    python montage.py all     "C:/path/to/Hammock project"   # everything below, in order
    python montage.py analyze <media_dir>   # probe + motion scores  -> montage/analysis.json (cached)
    python montage.py select  <media_dir>   # pick action windows    -> montage/edl.json
    python montage.py sheets  <media_dir>   # 4-frame strip per shot -> montage/sheets/
    python montage.py fcpxml  <media_dir>   # Resolve timeline       -> montage/montage.fcpxml
    python montage.py preview <media_dir>   # low-res check video    -> montage/preview.mp4

montage/edl.json is the source of truth for the edit. Re-running `select` keeps
every shot already in it (and any hand edits) and only adds files that are new,
so a later batch of build footage costs only the analysis of the new files.
Set "enabled": false on a shot to drop it, or change "in"/"dur" to re-cut it.
"""
import json, os, re, shutil, subprocess, sys
from datetime import datetime, timezone
from fractions import Fraction
from pathlib import Path, PureWindowsPath
from xml.sax.saxutils import quoteattr

# ---- edit settings -------------------------------------------------------
SHOT_LEN = 2.0      # seconds of action taken from each video
MIN_SHOT = 1.2      # never squeeze a shot below this when fitting MAX_TOTAL
PHOTO_LEN = 0.5     # stills flash by
MAX_TOTAL = 45.0    # target upper bound for the whole montage
EDGE = 0.25         # skip this much at clip start/end (shaky start/stop taps)
SAMPLE_HZ = 4       # motion samples per second
TL_W, TL_H, TL_FPS = 1080, 1920, 30
PREVIEW_W, PREVIEW_H = 540, 960

VIDEO_EXT = {".mp4", ".mov", ".m4v", ".avi", ".mkv", ".3gp", ".mts"}
IMAGE_EXT = {".jpg", ".jpeg", ".png", ".webp", ".heic", ".heif"}
KDENLIVE_BIN = Path(r"C:\kdenlive-26.08.3_standalone\bin")


# ---- helpers -------------------------------------------------------------
def tool(name):
    env = os.environ.get(name.upper())
    if env:
        return env
    found = shutil.which(name)
    if found:
        return found
    for cand in (KDENLIVE_BIN / f"{name}.exe",):
        if cand.exists():
            return str(cand)
    sys.exit(f"{name} not found: install it or set the {name.upper()} env var")


def run(args, **kw):
    return subprocess.run(args, capture_output=True, check=False, **kw)


def out_dir(media):
    d = Path(media) / "montage"
    d.mkdir(exist_ok=True)
    return d


def load(path, default):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return default


def save(path, data):
    tmp = Path(str(path) + ".tmp")
    tmp.write_text(json.dumps(data, indent=1, ensure_ascii=False), encoding="utf-8")
    tmp.replace(path)


def media_files(media):
    files = []
    for p in sorted(Path(media).iterdir()):
        ext = p.suffix.lower()
        if p.is_file() and (ext in VIDEO_EXT or ext in IMAGE_EXT):
            files.append(p)
    return files


def parse_rate(s):
    try:
        f = Fraction(s)
        return f if 1 <= f <= 240 else None
    except (ValueError, ZeroDivisionError):
        return None


FNAME_TS = re.compile(r"(20\d\d)[-_]?([01]\d)[-_]?([0-3]\d)[-_ T]?([0-2]\d)[-_.]?([0-5]\d)[-_.]?([0-5]\d)")


def capture_time(path, probe):
    """Best guess at when the shot was taken, as an ISO string."""
    tags = {}
    tags.update((probe.get("format") or {}).get("tags") or {})
    for s in probe.get("streams") or []:
        for k, v in (s.get("tags") or {}).items():
            tags.setdefault(k, v)
    for key in ("com.apple.quicktime.creationdate", "creation_time", "DateTimeOriginal", "date"):
        v = tags.get(key)
        if v and not v.startswith("1970") and not v.startswith("1904"):
            return v.replace(" ", "T"), "metadata"
    m = FNAME_TS.search(path.name)
    if m:
        y, mo, d, h, mi, s = m.groups()
        return f"{y}-{mo}-{d}T{h}:{mi}:{s}", "filename"
    ts = datetime.fromtimestamp(path.stat().st_mtime, timezone.utc)
    return ts.isoformat(), "mtime"


def sort_key(iso):
    try:
        dt = datetime.fromisoformat(iso.replace("Z", "+00:00"))
        if dt.tzinfo is None:          # local wall-clock from a filename
            dt = dt.replace(tzinfo=timezone.utc)
        return dt.timestamp()
    except ValueError:
        return 0.0


# ---- analyze -------------------------------------------------------------
def probe(path):
    r = run([tool("ffprobe"), "-v", "error", "-print_format", "json",
             "-show_format", "-show_streams", str(path)])
    return json.loads(r.stdout or b"{}")


def stream_info(path, pr):
    v = next((s for s in pr.get("streams", []) if s.get("codec_type") == "video"), None)
    a = next((s for s in pr.get("streams", []) if s.get("codec_type") == "audio"), None)
    info = {"has_audio": a is not None}
    if not v:
        return None
    w, h = int(v.get("width") or 0), int(v.get("height") or 0)
    rot = 0
    for sd in v.get("side_data_list") or []:
        if "rotation" in sd:
            rot = int(float(sd["rotation"]))
    rot = rot or int((v.get("tags") or {}).get("rotate", 0) or 0)
    if abs(rot) % 180 == 90:
        w, h = h, w
    info.update(width=w, height=h, rotation=rot, codec=v.get("codec_name"))
    if path.suffix.lower() in VIDEO_EXT:
        rate = parse_rate(v.get("r_frame_rate", "")) or parse_rate(v.get("avg_frame_rate", "")) or Fraction(30)
        info["fps"] = f"{rate.numerator}/{rate.denominator}"
        dur = v.get("duration") or (pr.get("format") or {}).get("duration") or 0
        info["duration"] = float(dur)
    return info


def motion(path):
    """Mean absolute frame difference at SAMPLE_HZ on a 64x64 grey thumbnail."""
    S = 64
    r = run([tool("ffmpeg"), "-v", "error", "-i", str(path), "-an", "-vf",
             f"fps={SAMPLE_HZ},scale={S}:{S},format=gray", "-f", "rawvideo", "-"])
    raw, n = r.stdout, S * S
    frames = [raw[i:i + n] for i in range(0, len(raw) - n + 1, n)]
    mot, bright = [], []
    prev = None
    for f in frames:
        bright.append(round(sum(f) / n, 1))
        mot.append(0.0 if prev is None else round(sum(abs(a - b) for a, b in zip(f, prev)) / n, 2))
        prev = f
    return mot, bright


def cmd_analyze(media):
    out = out_dir(media)
    cache = load(out / "analysis.json", {})
    files = media_files(media)
    for i, p in enumerate(files, 1):
        st = p.stat()
        key = f"{st.st_size}:{int(st.st_mtime)}"
        if cache.get(p.name, {}).get("key") == key:
            continue
        print(f"[{i}/{len(files)}] {p.name}", flush=True)
        pr = probe(p)
        info = stream_info(p, pr)
        entry = {"key": key, "kind": "video" if p.suffix.lower() in VIDEO_EXT else "photo"}
        if info is None:
            entry["error"] = "unreadable (cloud-only OneDrive file, or unsupported format)"
        else:
            entry.update(info)
            entry["time"], entry["time_src"] = capture_time(p, pr)
            if entry["kind"] == "video":
                entry["motion"], entry["bright"] = motion(p)
        cache[p.name] = entry
        save(out / "analysis.json", cache)
    gone = set(cache) - {p.name for p in files}
    for g in gone:
        del cache[g]
    save(out / "analysis.json", cache)
    bad = [k for k, v in cache.items() if "error" in v]
    print(f"analyzed {len(cache)} files" + (f"; unreadable: {', '.join(bad)}" if bad else ""))


# ---- select --------------------------------------------------------------
def best_window(a, length):
    mot, bright, dur = a["motion"], a["bright"], a["duration"]
    length = min(length, max(0.3, dur - 2 * EDGE))
    win = max(1, round(length * SAMPLE_HZ))
    lo = max(1, round(EDGE * SAMPLE_HZ))
    hi = max(lo, len(mot) - win - round(EDGE * SAMPLE_HZ))
    best, best_i = -1.0, lo
    for i in range(lo, hi + 1):
        seg = sorted(mot[i:i + win])
        if not seg:
            break
        med = seg[len(seg) // 2]            # median: one camera whip doesn't win
        dark = sum(1 for b in bright[i:i + win] if b < 18) / len(seg)
        score = med * (1 - dark)
        if score > best:
            best, best_i = score, i
    start = min(best_i / SAMPLE_HZ, max(0.0, dur - length))
    return round(start, 3), round(length, 3), round(max(best, 0.0), 2)


def cmd_select(media, reset=False):
    out = out_dir(media)
    an = load(out / "analysis.json", {})
    edl = {} if reset else load(out / "edl.json", {})
    shots = {s["file"]: s for s in edl.get("shots", [])}
    for name, a in an.items():
        if name in shots or "error" in a:
            continue
        s = {"file": name, "kind": a["kind"], "time": a["time"], "enabled": True, "note": ""}
        if a["kind"] == "video":
            s["in"], s["dur"], s["score"] = best_window(a, SHOT_LEN)
        else:
            s["in"], s["dur"], s["score"] = 0.0, PHOTO_LEN, None
        s["new"] = True
        shots[name] = s
    ordered = sorted((s for s in shots.values() if s["file"] in an),
                     key=lambda s: (sort_key(s["time"]), s["file"]))
    fit_length(ordered)
    for n, s in enumerate(ordered, 1):
        s["shot"] = n
    edl = {"settings": {"timeline": f"{TL_W}x{TL_H}@{TL_FPS}", "max_total": MAX_TOTAL},
           "shots": ordered}
    save(out / "edl.json", edl)
    on = [s for s in ordered if s["enabled"]]
    print(f"{len(on)}/{len(ordered)} shots enabled, total {sum(s['dur'] for s in on):.1f}s")


def fit_length(shots):
    """Shrink new video shots, then drop the weakest, until under MAX_TOTAL."""
    on = lambda: [s for s in shots if s["enabled"]]
    total = lambda: sum(s["dur"] for s in on())
    if total() <= MAX_TOTAL:
        return
    vids = [s for s in on() if s["kind"] == "video" and s.get("new")]
    fixed = total() - sum(s["dur"] for s in vids)
    if vids:
        scale = max(MIN_SHOT / SHOT_LEN, (MAX_TOTAL - fixed) / sum(s["dur"] for s in vids))
        for s in vids:
            if scale < 1:
                mid = s["in"] + s["dur"] / 2
                s["dur"] = round(max(MIN_SHOT, s["dur"] * scale), 3)
                s["in"] = round(max(0.0, mid - s["dur"] / 2), 3)
    for s in sorted((s for s in on() if s.get("new") and s["kind"] == "video"),
                    key=lambda s: s["score"] or 0):
        if total() <= MAX_TOTAL:
            break
        s["enabled"], s["note"] = False, "auto-dropped to fit length (low motion)"


# ---- contact sheets ------------------------------------------------------
def cmd_sheets(media, only_new=False):
    out = out_dir(media)
    sd = out / "sheets"
    sd.mkdir(exist_ok=True)
    edl = load(out / "edl.json", {"shots": []})
    for s in edl["shots"]:
        if s["kind"] != "video" or (only_new and not s.get("new")):
            continue
        dst = sd / f"{s['shot']:02d}.jpg"
        fps = 4 / max(s["dur"], 0.1)
        run([tool("ffmpeg"), "-v", "error", "-y", "-ss", str(s["in"]), "-t", str(s["dur"]),
             "-i", str(Path(media) / s["file"]), "-frames:v", "1", "-vf",
             f"fps={fps:.4f},scale=-2:200,tile=4x1", "-q:v", "5", str(dst)])
    print(f"sheets in {sd}")


# ---- FCPXML for DaVinci Resolve ------------------------------------------
def t(x):
    """Fraction seconds -> FCPXML rational time string."""
    x = Fraction(x).limit_denominator(1_000_000)
    return f"{x.numerator}/{x.denominator}s" if x.denominator != 1 else f"{x.numerator}s"


def file_uri(path, win_root=None, media=None):
    if win_root:
        rel = Path(path).relative_to(media)
        return PureWindowsPath(win_root, *rel.parts).as_uri()
    return Path(path).resolve().as_uri()


def cmd_fcpxml(media, win_root=None):
    out = out_dir(media)
    an = load(out / "analysis.json", {})
    shots = [s for s in load(out / "edl.json", {"shots": []})["shots"] if s["enabled"]]
    tl_fd = Fraction(1, TL_FPS)
    res, spine, fmt_ids, offset = [], [], {}, 0
    res.append(f'<format id="r0" name="FFVideoFormat1080x1920p{TL_FPS}" '
               f'frameDuration="{t(tl_fd)}" width="{TL_W}" height="{TL_H}"/>')

    def fmt(w, h, fd):
        k = (w, h, fd)
        if k not in fmt_ids:
            fid = f"r{len(fmt_ids) + 1}"
            fmt_ids[k] = fid
            fd_attr = f' frameDuration="{t(fd)}"' if fd else ""
            res.append(f'<format id="{fid}" name="FFVideoFormatRateUndefined"{fd_attr} width="{w}" height="{h}"/>')
        return fmt_ids[k]

    for i, s in enumerate(shots, 1):
        a = an[s["file"]]
        aid = f"a{i}"
        name = f'{s["shot"]:02d} - {Path(s["file"]).stem}'
        uri = file_uri(Path(media) / s["file"], win_root, Path(media))
        tl_frames = max(1, round(s["dur"] * TL_FPS))
        if s["kind"] == "video":
            sfd = 1 / Fraction(a["fps"])
            f_id = fmt(a["width"], a["height"], sfd)
            total = int(a["duration"] / sfd)
            start = round(s["in"] / sfd) * sfd
            audio = ' hasAudio="1" audioSources="1" audioChannels="2" audioRate="48000"' if a["has_audio"] else ""
            res.append(f'<asset id="{aid}" name={quoteattr(name)} start="0s" duration="{t(total * sfd)}" '
                       f'hasVideo="1" format="{f_id}"{audio}>'
                       f'<media-rep kind="original-media" src={quoteattr(uri)}/></asset>')
            spine.append(f'<asset-clip ref="{aid}" name={quoteattr(name)} offset="{t(offset * tl_fd)}" '
                         f'start="{t(start)}" duration="{t(tl_frames * tl_fd)}" format="{f_id}" tcFormat="NDF"/>')
        else:
            f_id = fmt(a["width"], a["height"], None)
            res.append(f'<asset id="{aid}" name={quoteattr(name)} start="0s" duration="0s" hasVideo="1" '
                       f'format="{f_id}"><media-rep kind="original-media" src={quoteattr(uri)}/></asset>')
            spine.append(f'<video ref="{aid}" name={quoteattr(name)} offset="{t(offset * tl_fd)}" '
                         f'start="0s" duration="{t(tl_frames * tl_fd)}"/>')
        offset += tl_frames
    xml = ('<?xml version="1.0" encoding="UTF-8"?>\n<!DOCTYPE fcpxml>\n<fcpxml version="1.9">\n'
           '<resources>\n' + "\n".join(res) + '\n</resources>\n'
           '<library><event name="Hammock lamp"><project name="Hammock build montage">'
           f'<sequence format="r0" duration="{t(offset * tl_fd)}" tcStart="0s" tcFormat="NDF" '
           'audioLayout="stereo" audioRate="48k"><spine>\n' + "\n".join(spine) +
           '\n</spine></sequence></project></event></library>\n</fcpxml>\n')
    (out / "montage.fcpxml").write_text(xml, encoding="utf-8")
    print(f"{len(shots)} clips, {offset / TL_FPS:.1f}s -> {out / 'montage.fcpxml'}")


# ---- preview render ------------------------------------------------------
def cmd_preview(media):
    out = out_dir(media)
    tmp = out / "preview_parts"
    tmp.mkdir(exist_ok=True)
    an = load(out / "analysis.json", {})
    shots = [s for s in load(out / "edl.json", {"shots": []})["shots"] if s["enabled"]]
    W, H = PREVIEW_W, PREVIEW_H
    vf = (f"scale={W}:{H}:force_original_aspect_ratio=increase,crop={W}:{H},setsar=1,"
          f"fps={TL_FPS},format=yuv420p")
    enc = ["-c:v", "libx264", "-preset", "veryfast", "-crf", "26",
           "-c:a", "aac", "-b:a", "128k", "-ar", "48000", "-ac", "2", "-shortest"]
    parts = []
    for s in shots:
        src = str(Path(media) / s["file"])
        dst = tmp / f"{s['shot']:03d}.mp4"
        has_audio = s["kind"] == "video" and an[s["file"]].get("has_audio")
        if s["kind"] == "video":
            inp = ["-ss", str(s["in"]), "-t", str(s["dur"]), "-i", src]
        else:
            inp = ["-loop", "1", "-t", str(s["dur"]), "-i", src]
        if not has_audio:
            inp += ["-f", "lavfi", "-t", str(s["dur"]), "-i", "anullsrc=r=48000:cl=stereo"]
        r = run([tool("ffmpeg"), "-v", "error", "-y", *inp, "-map", "0:v:0",
                 "-map", "0:a:0" if has_audio else "1:a:0", "-vf", vf, *enc, str(dst)])
        if r.returncode == 0:
            parts.append(dst)
        else:
            print(f"skip shot {s['shot']}: {r.stderr.decode(errors='replace')[-200:]}")
    lst = tmp / "list.txt"
    lst.write_text("".join(f"file '{p.name}'\n" for p in parts), encoding="utf-8")
    run([tool("ffmpeg"), "-v", "error", "-y", "-f", "concat", "-safe", "0", "-i", str(lst),
         "-c", "copy", str(out / "preview.mp4")])
    shutil.rmtree(tmp, ignore_errors=True)
    print(f"preview -> {out / 'preview.mp4'}")


def main():
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    cmd, media = sys.argv[1], sys.argv[2]
    flags = sys.argv[3:]
    win_root = next((f.split("=", 1)[1] for f in flags if f.startswith("--win-root=")), None)
    if cmd in ("analyze", "all"):
        cmd_analyze(media)
    if cmd in ("select", "all"):
        cmd_select(media, reset="--reset" in flags)
    if cmd in ("sheets", "all"):
        cmd_sheets(media, only_new="--new" in flags)
    if cmd in ("fcpxml", "all"):
        cmd_fcpxml(media, win_root)
    if cmd in ("preview", "all"):
        cmd_preview(media)


if __name__ == "__main__":
    main()
