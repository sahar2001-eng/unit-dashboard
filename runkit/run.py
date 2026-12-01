#!/usr/bin/env python3
"""run.py -- make runs for the site's Runs page, and upload them.

  python3 run.py video clip.mp4 --tile 2
        The camera's own code (gridcam, the version in kit.json) over every
        frame of the video. Turns: --turn FRAME L|R and --drive FRAME, as if
        the STM32 had sent them (V 20 1/2 and V 20 0).
  python3 run.py record --cam 192.168.4.1
        Saves the camera's live stream while the robot drives. Ctrl+C stops.
  python3 run.py upload runs/<folder>
        Sends a run folder to the site. Asks for the upload password
        (or set it once in the terminal: export RUNS_TOKEN=...).

Add --upload to video/record to upload right after.

'video' and 'record' need Docker Desktop (the camera code is built for
Intel-type x64 chips; Docker runs it on an M-chip Mac). Only Python 3 is
needed on the Mac itself, nothing to pip install.
"""

import argparse
import getpass
import hashlib
import http.client
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.parse
import urllib.request
import uuid
import zipfile

KIT = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(KIT, "runs")
SITE = "https://unit-rotation-analytics.onrender.com"
RUN_FILES = ("info.json", "frames.csv", "video.mp4", "log.txt")


def say(*a):
    print(*a, flush=True)


def die(msg):
    say("STOP: " + msg)
    sys.exit(1)


def slug(s):
    s = re.sub(r"[^A-Za-z0-9._-]+", "-", s).strip("-")
    return s[:60] or "run"


def new_folder(name):
    os.makedirs(RUNS, exist_ok=True)
    d = os.path.join(RUNS, time.strftime("%Y%m%d-%H%M%S-") + slug(name))
    os.makedirs(d)
    return d


# ------------------------------------------------------------------ docker
def kit_hash():
    h = hashlib.sha1()
    for base in ("Dockerfile", "engine.py", "kit.json"):
        h.update(open(os.path.join(KIT, base), "rb").read())
    for root, dirs, files in os.walk(os.path.join(KIT, "cam")):
        dirs[:] = sorted(d for d in dirs if d != "__pycache__")
        for f in sorted(files):
            p = os.path.join(root, f)
            h.update(os.path.relpath(p, KIT).encode())
            h.update(open(p, "rb").read())
    return h.hexdigest()[:10]


DOCKER = "docker"
# where Docker Desktop puts its command on a Mac; a Terminal opened before the
# install (or a per-user install) may not have it on PATH yet
DOCKER_PLACES = ("/usr/local/bin/docker", "/opt/homebrew/bin/docker",
                 os.path.expanduser("~/.docker/bin/docker"),
                 "/Applications/Docker.app/Contents/Resources/bin/docker")


def find_docker():
    global DOCKER
    p = shutil.which("docker")
    if not p:
        p = next((x for x in DOCKER_PLACES if os.path.isfile(x) and os.access(x, os.X_OK)), None)
    if not p:
        return False
    DOCKER = p
    # its helpers (docker-credential-desktop, buildx) sit next to it
    d = os.path.dirname(os.path.realpath(p))
    path = os.environ.get("PATH", "").split(os.pathsep)
    for extra in (os.path.dirname(p), d):
        if extra not in path:
            path.append(extra)
    os.environ["PATH"] = os.pathsep.join(path)
    return True


def image():
    """The kit's Docker image, built the first time (and after a kit change)."""
    if os.environ.get("RUNKIT_LOCAL"):      # testing on a Linux x64 PC: no Docker
        return None
    if not find_docker():
        die("Docker is not installed (no 'docker' command found). Install Docker Desktop "
            "(docker.com), open it once, open a NEW Terminal window, then run this again.")
    if subprocess.run([DOCKER, "info"], capture_output=True).returncode:
        die("Docker is installed but not running. Open Docker Desktop, wait until it says it is running, then try again.")
    tag = "gridcam-runkit:" + kit_hash()
    if subprocess.run([DOCKER, "image", "inspect", tag], capture_output=True).returncode:
        say("building the run kit image (first time only, a few minutes) ...")
        r = subprocess.run([DOCKER, "build", "--platform", "linux/amd64", "-t", tag, KIT])
        if r.returncode:
            die("the Docker build failed (see above)")
    return tag


def in_docker(tag, mounts, args):
    if tag is None:                         # RUNKIT_LOCAL: same engine, here
        for host, inside, _ in mounts:
            args = [host + x[len(inside):] if x.startswith(inside) else x for x in args]
        r = subprocess.run([sys.executable, os.path.join(KIT, "engine.py")] + args)
        if r.returncode:
            die("the run kit stopped with an error (see above)")
        return
    cmd = [DOCKER, "run", "--rm", "--platform", "linux/amd64"]
    for host, inside, ro in mounts:
        cmd += ["-v", "%s:%s%s" % (host, inside, ":ro" if ro else "")]
    r = subprocess.run(cmd + [tag] + args)
    if r.returncode:
        die("the run kit stopped with an error (see above)")


# ------------------------------------------------------------------ video
def cmd_video(a):
    clip = os.path.abspath(a.clip)
    if not os.path.isfile(clip):
        die("no such file: " + a.clip)
    cmds = []
    for f, d in a.turn or []:
        d = d.upper()
        if d not in ("L", "R"):
            die("--turn FRAME L|R (L = left, R = right)")
        cmds.append([int(f), "V 20 %d" % (1 if d == "L" else 2)])
    for f in a.drive or []:
        cmds.append([int(f), "V 20 0"])
    for f, line in a.cmd or []:
        cmds.append([int(f), line])
    cmds.sort(key=lambda c: c[0])
    name = a.name or os.path.splitext(os.path.basename(clip))[0]
    tag = image()
    out = new_folder(name)
    args = ["video", "/in/" + os.path.basename(clip), "/out", "--tile", str(a.tile),
            "--name", name, "--quality", "0" if a.no_quality else "1"]
    if a.notes:
        args += ["--notes", a.notes]
    for f, line in cmds:
        args += ["--cmd", str(f), line]
    in_docker(tag, [(os.path.dirname(clip), "/in", True), (out, "/out", False)], args)
    say("run folder: " + out)
    if a.upload:
        upload(out, a.site, a.case)


# ------------------------------------------------------------------ record
def get_json(url, timeout=3):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return json.loads(r.read().decode())
    except Exception:                       # noqa: BLE001
        return None


def drive_window(L, fps):
    """(first, last) picture of the DRIVE itself in a recording: after a turn
    (the longest stretch > 20 pictures with no fix or |angle| > 8 deg), from
    when X starts moving toward the first junction pass, to when X is within
    3 mm of where the robot finally parks; padded by 0.3 s. So: no turn, no
    standing, no slow parking crawl.
    L = the meta.jsonl entries. None when no drive is found."""
    def num(e, k):
        try:
            return float(e["kv"].get(k, ""))
        except (TypeError, ValueError):
            return None
    xs = [num(e, "x") for e in L]
    th = [num(e, "th") for e in L]
    start = 0
    # the turn: while turning the stream carries no fix at all (or a large
    # angle) -- the longest such stretch, if it is long
    turn = [i for i, v in enumerate(th) if v is None or abs(v) > 8]
    if turn:
        runs, cur = [], [turn[0]]
        for i in turn[1:]:
            if i - cur[-1] <= 5:
                cur.append(i)
            else:
                runs.append(cur)
                cur = [i]
        runs.append(cur)
        big = max(runs, key=len)
        if len(big) > 20:
            start = big[-1] + 1
    # junction passes: X jumps by > 25 mm between two near pictures (the
    # next junction comes into view); X moves one way between passes
    v = [i for i in range(start, len(L)) if xs[i] is not None]
    jumps = [v[k] for k in range(1, len(v))
             if v[k] - v[k - 1] <= 8 and abs(xs[v[k]] - xs[v[k - 1]]) > 25]
    if not jumps:
        return None
    steps = [xs[v[k]] - xs[v[k - 1]] for k in range(1, len(v))
             if jumps[0] <= v[k] <= jumps[-1] and abs(xs[v[k]] - xs[v[k - 1]]) <= 25]
    sgn = 1 if sum(1 for d in steps if d > 0) >= len(steps) / 2 else -1
    # start: walk back from the first pass while X still moves the drive's way
    k = v.index(jumps[0]) - 1
    while k > 0 and sgn * (xs[v[k]] - xs[v[k - 1]]) >= 0.15 and v[k] - v[k - 1] <= 8:
        k -= 1
    a = v[max(k, 0)]
    # end: the robot parks on the last junction; stop from when X stays
    # within 3 mm of where it finally stands (crawl + standing are cut)
    tail = [xs[i] for i in v[-15:]]
    rest = sorted(tail)[len(tail) // 2]
    k = len(v) - 1                       # back from the end while settled
    while k > 0 and abs(xs[v[k - 1]] - rest) < 3.0:
        k -= 1
    b = v[k]
    pad = int(round(0.3 * fps))
    return max(0, a - pad), min(len(L) - 1, b + pad)


def trim(rawd, first, last):
    """Keep pictures first..last of a recording (meta.jsonl order); the rest
    goes to <run>/trimmed/. Run 'pack' again afterwards."""
    meta = os.path.join(rawd, "meta.jsonl")
    L = [json.loads(l) for l in open(meta)]
    keep = L[first:last + 1]
    if len(keep) < 2:
        die("nothing left after trimming")
    out = os.path.join(os.path.dirname(rawd), "trimmed")
    os.makedirs(out, exist_ok=True)
    if not os.path.exists(meta + ".full"):
        shutil.copy(meta, meta + ".full")
    for e in L[:first] + L[last + 1:]:
        p = os.path.join(rawd, e["file"])
        if os.path.exists(p):
            os.rename(p, os.path.join(out, e["file"]))
    with open(meta, "w") as f:
        for e in keep:
            f.write(json.dumps(e) + "\n")
    say("trimmed to pictures %d-%d of %d (%.1f s cut at the start, %.1f s at the end)" % (
        first, last, len(L), keep[0]["pc_t"] - L[0]["pc_t"], L[-1]["pc_t"] - keep[-1]["pc_t"]))


def cmd_trim(a):
    """run.py trim <folder> [FROM TO]: cut a recording to the drive only
    (auto: no turn, no parking) or to pictures FROM..TO, then re-pack."""
    folder = os.path.abspath(a.folder)
    rawd = os.path.join(folder, "raw")
    L = [json.loads(l) for l in open(os.path.join(rawd, "meta.jsonl"))]
    if a.range:
        first, last = int(a.range[0]), int(a.range[1])
    else:
        dur = (L[-1]["pc_t"] - L[0]["pc_t"]) or 1
        w = drive_window(L, len(L) / dur)
        if not w:
            die("no drive found in this recording")
        first, last = w
    trim(rawd, first, last)
    in_docker(image(), [(folder, "/out", False)], ["pack", "/out"])
    say("run folder: " + folder)


def drop_stale(rawd):
    """The camera re-sends its LAST live-view picture to a new viewer, so a
    recording can start with a picture from the previous one (seen
    2026-12-01: 27438 frames old). Drop leading pictures whose camera frame
    number is more than 50 frames from the next one."""
    meta = os.path.join(rawd, "meta.jsonl")
    L = [json.loads(l) for l in open(meta)]

    def fr(e):
        try:
            return int(e["kv"].get("frame", ""))
        except ValueError:
            return None
    k = 0
    while k + 1 < len(L) and fr(L[k]) is not None and fr(L[k + 1]) is not None \
            and abs(fr(L[k + 1]) - fr(L[k])) > 50:
        k += 1
    if not k:
        return
    os.rename(meta, meta + ".orig")
    with open(meta, "w") as f:
        for e in L[k:]:
            f.write(json.dumps(e) + "\n")
    for e in L[:k]:
        p = os.path.join(rawd, e["file"])
        if os.path.exists(p):
            os.rename(p, os.path.join(os.path.dirname(rawd), "stale_" + e["file"]))
    say("dropped %d stale picture(s) from before this recording" % k)


def cmd_record(a):
    host = a.cam
    if not host.startswith("http"):
        host = "http://" + host
    host = host.rstrip("/")
    tel = get_json(host + "/telemetry") or {}
    ver = ""
    if isinstance(tel, dict):
        ver = str(tel.get("version") or (tel.get("app") or {}).get("version") or "")
    name = a.name or "drive"
    out = new_folder(name)
    rawd = os.path.join(out, "raw")
    os.makedirs(rawd)
    hdr = {"name": name, "cam": host, "created": time.time(), "app_version": ver,
           "tile": a.tile or 0, "notes": a.notes or ""}
    json.dump(hdr, open(os.path.join(rawd, "header.json"), "w"), indent=1)
    say("connecting to %s/stream ..." % host)
    try:
        resp = urllib.request.urlopen(host + "/stream", timeout=10)
    except Exception as e:                  # noqa: BLE001
        shutil.rmtree(out, ignore_errors=True)
        die("cannot open the camera stream: %s" % e)
    say("recording. Press Ctrl+C to stop.")
    meta = open(os.path.join(rawd, "meta.jsonl"), "w")
    n, t_end = 0, (time.time() + a.seconds) if a.seconds else None
    try:
        while t_end is None or time.time() < t_end:
            line = resp.readline()
            if not line:
                say("the camera closed the stream")
                break
            if not line.startswith(b"--"):
                continue
            heads = {}
            while True:
                h = resp.readline()
                if not h or h in (b"\r\n", b"\n"):
                    break
                k, _, v = h.decode("latin-1").partition(":")
                heads[k.strip().lower()] = v.strip()
            ln = int(heads.get("content-length", "0"))
            if ln <= 0:
                continue
            jpg = resp.read(ln)
            t = time.time()
            kv = dict(p.split("=", 1) for p in heads.get("x-gridcam", "").split() if "=" in p)
            fn = "%06d.jpg" % n
            with open(os.path.join(rawd, fn), "wb") as f:
                f.write(jpg)
            meta.write(json.dumps({"file": fn, "pc_t": t, "kv": kv}) + "\n")
            n += 1
            if n % 50 == 0:
                say("  %d pictures" % n)
    except KeyboardInterrupt:
        pass
    finally:
        meta.close()
        try:
            resp.close()
        except Exception:                   # noqa: BLE001
            pass
    say("stopped: %d pictures" % n)
    if not n:
        shutil.rmtree(out, ignore_errors=True)
        die("nothing was recorded")
    drop_stale(rawd)
    in_docker(image(), [(out, "/out", False)], ["pack", "/out"])
    say("run folder: " + out)
    if a.upload:
        upload(out, a.site, a.case)


# ------------------------------------------------------------------ upload
def token():
    t = os.environ.get("RUNS_TOKEN", "")
    if not t:
        t = getpass.getpass("Upload password (nothing shows while you type): ")
    return t.strip()


def auto_clip(folder):
    """Find the event (obstacle, glare, ...) in the camera's own numbers:
    pictures where it found nothing, flagged a suspect fix, or where Y or the
    angle jump away from their usual value. The biggest cluster, padded by
    1 s each side. Returns (from, to) picture numbers or None."""
    import csv
    import statistics as st
    rows = list(csv.DictReader(open(os.path.join(folder, "frames.csv"))))
    try:
        vfps = float(json.load(open(os.path.join(folder, "info.json"))).get("video_fps") or 30)
    except (OSError, ValueError):
        vfps = 30.0

    def num(v):
        try:
            return float(v)
        except (TypeError, ValueError):
            return None
    ys = [num(r.get("y_mm")) for r in rows]
    ths = [num(r.get("theta_deg")) for r in rows]
    ym = st.median([v for v in ys if v is not None] or [0])
    tm = st.median([v for v in ths if v is not None] or [0])
    # the robot standing at the start/end is not the event: only moving pictures
    xs = [num(r.get("x_mm")) for r in rows]
    moving = [False] * len(rows)
    for i in range(1, len(rows)):
        if xs[i] is not None and xs[i - 1] is not None and abs(xs[i] - xs[i - 1]) > 0.3:
            moving[i] = True
    idx = [i for i, m in enumerate(moving) if m]
    if not idx:
        return None
    lo, hi = idx[0], idx[-1]
    bad = []
    for i in range(lo, hi + 1):
        r = rows[i]
        tier = (r.get("tier") or "").strip()
        if tier in ("", "-", "none") or r.get("suspect") in ("1", "True", "true") \
                or (ys[i] is not None and abs(ys[i] - ym) > 3.0) \
                or (ths[i] is not None and abs(ths[i] - tm) > 3.0):
            bad.append(i)
    if not bad:
        return None
    gap = max(2, int(vfps * 0.5))
    groups, cur = [], [bad[0]]
    for i in bad[1:]:
        if i - cur[-1] <= gap:
            cur.append(i)
        else:
            groups.append(cur)
            cur = [i]
    groups.append(cur)
    g = max(groups, key=len)
    pad = int(round(vfps))
    return max(0, g[0] - pad), min(len(rows) - 1, g[-1] + pad)


def upload(folder, site, case=None, name=None, clip=None, clip_label=""):
    folder = os.path.abspath(folder)
    miss = [f for f in RUN_FILES[:3] if not os.path.isfile(os.path.join(folder, f))]
    if miss:
        die("%s is not a run folder (missing %s)" % (folder, ", ".join(miss)))
    tok = token()
    zpath = os.path.join(tempfile.mkdtemp(), os.path.basename(folder) + ".zip")
    with zipfile.ZipFile(zpath, "w", zipfile.ZIP_STORED) as z:   # mp4 is compressed already
        for f in RUN_FILES:
            p = os.path.join(folder, f)
            if os.path.isfile(p):
                z.write(p, f)
    size = os.path.getsize(zpath)
    say("uploading %s (%.1f MB) to %s ..." % (os.path.basename(folder), size / 1e6, site))
    b = uuid.uuid4().hex
    fields = []
    if case:
        fields.append(("case", case))
    if name:
        fields.append(("name", name))
    if clip and clip[0] == "auto":
        clip = auto_clip(folder)
        say("event clip (auto): " + ("pictures %d-%d" % clip if clip else "nothing found, no clip"))
    if clip:
        fields += [("clip_from", str(int(clip[0]))), ("clip_to", str(int(clip[1]))),
                   ("clip_label", clip_label or "event")]
    pre = b"".join(("--%s\r\nContent-Disposition: form-data; name=\"%s\"\r\n\r\n%s\r\n" % (b, k, v)).encode()
                   for k, v in fields)
    pre += ("--%s\r\nContent-Disposition: form-data; name=\"run\"; filename=\"%s\"\r\n"
            "Content-Type: application/zip\r\n\r\n" % (b, os.path.basename(zpath))).encode()
    post = ("\r\n--%s--\r\n" % b).encode()
    u = urllib.parse.urlparse(site)
    C = http.client.HTTPSConnection if u.scheme == "https" else http.client.HTTPConnection
    c = C(u.netloc, timeout=600)
    c.putrequest("POST", (u.path.rstrip("/") or "") + "/api/runs/upload")
    c.putheader("Content-Type", "multipart/form-data; boundary=" + b)
    c.putheader("Content-Length", str(len(pre) + size + len(post)))
    c.putheader("X-Runs-Token", tok)
    c.endheaders()
    c.send(pre)
    sent = 0
    with open(zpath, "rb") as f:
        while True:
            chunk = f.read(1 << 20)
            if not chunk:
                break
            c.send(chunk)
            sent += len(chunk)
            sys.stdout.write("\r  %d%%" % (100 * sent // size))
            sys.stdout.flush()
    c.send(post)
    say("")
    r = c.getresponse()
    body = r.read().decode("utf-8", "replace")
    try:
        j = json.loads(body)
    except ValueError:
        die("the site answered %d: %s" % (r.status, body[:300]))
    if j.get("error"):
        die("the site said: " + j["error"])
    say("uploaded: %s/runs?run=%s" % (site.rstrip("/"), j["id"]))


def cmd_upload(a):
    upload(a.folder, a.site, a.case, a.name, a.clip, a.clip_label)


def main():
    ap = argparse.ArgumentParser(prog="run.py", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="what", required=True)

    def common(p, up=True):
        p.add_argument("--site", default=os.environ.get("RUNS_SITE", SITE), help="the site (default %(default)s)")
        p.add_argument("--case", help="use case id to tag the run with (e.g. 2.3)")
        if up:
            p.add_argument("--upload", action="store_true", help="upload right after")
            p.add_argument("--notes", help="a note saved with the run")

    v = sub.add_parser("video", help="the camera code over a video")
    v.add_argument("clip")
    v.add_argument("--tile", type=int, choices=(1, 2), required=True)
    v.add_argument("--turn", nargs=2, action="append", metavar=("FRAME", "L|R"),
                   help="turn command at this frame (V 20 1 = L, V 20 2 = R)")
    v.add_argument("--drive", type=int, action="append", metavar="FRAME",
                   help="back to drive at this frame (V 20 0)")
    v.add_argument("--cmd", nargs=2, action="append", metavar=("FRAME", "LINE"),
                   help='any V command at this frame, e.g. --cmd 300 "V 5 vision.tile 2"')
    v.add_argument("--name")
    v.add_argument("--no-quality", action="store_true", help="quality score off")
    common(v)

    r = sub.add_parser("record", help="save the live stream of a robot drive")
    r.add_argument("--cam", required=True, help="camera address, e.g. 192.168.4.1")
    r.add_argument("--name")
    r.add_argument("--tile", type=int, choices=(1, 2))
    r.add_argument("--seconds", type=float, help="stop after this many seconds")
    common(r)

    u = sub.add_parser("upload", help="send a run folder to the site")
    u.add_argument("folder")
    u.add_argument("--name")
    u.add_argument("--clip", nargs="+", metavar="auto|FROM TO",
                   help="event clip: 'auto' (found in the camera's numbers) or picture numbers FROM TO")
    u.add_argument("--clip-label", default="", help="what happens in the clip, e.g. 'obstacle'")
    common(u, up=False)

    t = sub.add_parser("trim", help="cut a recording to the drive only (no turn, no parking), then re-pack")
    t.add_argument("folder")
    t.add_argument("range", nargs="*", metavar="FROM TO", help="picture numbers to keep (default: found automatically)")

    a = ap.parse_args()
    {"video": cmd_video, "record": cmd_record, "upload": cmd_upload, "trim": cmd_trim}[a.what](a)


if __name__ == "__main__":
    main()
