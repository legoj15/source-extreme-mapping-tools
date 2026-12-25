"""Do VRAD builds make the same transfer lists (visibility matrix and form factors), bit for bit?

Lights copies of BSPs with VRAD_TRANSFER_HASH=1 on each build and compares the digests of
every patch's transfer list, pass by pass (LDR and HDR of a -both run). Prints per map the digest,
the matrix seconds and the whole run's seconds, and which bspwalk / vrad / vvis processes of
other sessions were running beside a leg. Exit 0 when every build agrees, 2 when one does not,
1 when a run failed. "none": the map has no vis data, so VRAD makes no matrix.

  vrad_transfer_check.py --out DIR --build base=<bin dir> --build new=<bin dir>[,arg...]
      [--suite] [--jobs 4] [--both] [--cpu] [--timing] [--keep] [map.bsp[@game dir][,arg...]]...

--suite adds the fixture maps of vrad_tests.psd1 that bounce, with their options, run --jobs
at a time. The maps named on the command line run one at a time, builds in turn (they are
timed). A build's arguments come after its folder: "new=<dir>,-threads,4". Without --timing the
work after the matrix is cut short with -bounce 1 and no -final.
"""
import argparse, concurrent.futures, os, pathlib, re, shutil, subprocess, sys, time

REPO = pathlib.Path(__file__).resolve().parents[2]
MAPS = REPO / "game/bin/x64/tests/maps"
SDK = pathlib.Path(r"E:\Steam\steamapps\common\Source SDK Base 2013 Multiplayer")
TS = ["-textureshadows", "-StaticPropPolys", "-StaticPropLighting"]
SUITE = [  # map, options: what decides the matrix in each vrad_tests.psd1 entry
    ("validation", []), ("validation_vrad_quick", []), ("validation_radiosity", []),
    ("validation_props", TS + ["-largeDispSampleRadius"]), ("validation_props", ["-hdr"] + TS),
    ("validation_vrad_supersampling_indoors", []), ("validation_vrad_supersampling_outdoors", []),
    ("validation_vrad_proptextureshadows", TS), ("validation_vrad_localtextureshadows", TS),
    ("validation_vrad_namedlights", []), ("validation_vrad_gridlines", []),
    ("validation_vrad_bounceshadow", []), ("validation_vrad_bumpsky", []),
    ("validation_vrad_skybox3d", []), ("validation_vrad_dispbump", []),
    ("validation_vrad_barrel", []), ("validation_vrad_staticpropbounce", TS + ["-StaticPropBouncePrecise"]),
]


def others(mine):
    out = subprocess.run(["tasklist", "/fo", "csv", "/nh"], capture_output=True, text=True).stdout
    found = re.findall(r'"((?:bspwalk|vrad|vrad_rtx|vvis|vvis_optix)\.exe)","(\d+)"', out, re.I)
    return sorted(n for n, pid in found if int(pid) not in mine)


def run(args, label, bindir, extra, bsp, game, opts, tag, sample):
    folder = pathlib.Path(args.out) / f"{tag}_{label}"
    folder.mkdir(parents=True, exist_ok=True)
    copy = folder / bsp.name
    shutil.copyfile(bsp, copy)
    cmd = [str(pathlib.Path(bindir) / "vrad_rtx.exe"), *([] if args.cpu else ["-cuda"]), *opts, *extra,
           "-binroot", str(SDK), "-game", str(game), str(copy)]
    env = dict(os.environ, VRAD_TRANSFER_HASH="1")
    t0 = time.time()
    beside = set()
    with open(folder / "console.log", "wb") as log:
        p = subprocess.Popen(cmd, cwd=bindir, stdout=log, stderr=subprocess.STDOUT, env=env)
        while True:
            try:
                p.wait(5)
                break
            except subprocess.TimeoutExpired:
                if sample:
                    beside.update(others({p.pid}))
                if time.time() - t0 > args.timeout:
                    p.kill()
    wall = time.time() - t0
    text = (folder / "console.log").read_text(errors="replace").replace("\r", "\n")
    copy.unlink(missing_ok=True) if not args.keep else None
    return dict(novis="No vis information, direct lighting only" in text, rc=p.returncode, wall=wall, beside=sorted(beside),
                hashes=re.findall(r"Transfer hash: (\w+)", text),
                matrix=[float(x) for x in re.findall(r"^Visibility Matrix:\s+([\d.]+)", text, re.M)],
                rays=[int(x) for x in re.findall(r"Total Rays Traced:\s+(\d+)", text)])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True)
    ap.add_argument("--build", action="append", required=True)
    ap.add_argument("--suite", action="store_true")
    ap.add_argument("--cpu", action="store_true", help="light on the CPU path (no -cuda)")
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--both", action="store_true", help="run the named maps with -both")
    ap.add_argument("--timing", action="store_true", help="named maps: only the options given, nothing cut short")
    ap.add_argument("--keep", action="store_true", help="keep the lit BSPs")
    ap.add_argument("--timeout", type=float, default=1200)
    ap.add_argument("maps", nargs="*")
    args = ap.parse_args()
    args.out = str(pathlib.Path(args.out).resolve())
    builds = []
    for b in args.build:
        label, rest = b.split("=", 1)
        bindir, *extra = rest.split(",")
        builds.append((label, str(pathlib.Path(bindir).resolve()), extra))
    bad = failed = 0

    def report(name, rs):
        nonlocal bad, failed
        first = rs[0]["hashes"]
        for (label, _, _), r in zip(builds, rs):
            ok = r["rc"] == 0 and (r["hashes"] or r["novis"])
            same = r["hashes"] == first
            failed += not ok
            bad += bool(ok and not same)
            print(f"{name:42} {label:8} {'none' if ok and r['novis'] else 'ok  ' if ok and same else 'DIFF' if ok else 'FAIL'} "
                  f"matrix {'+'.join('%.2f' % m for m in r['matrix']):>14} s  run {r['wall']:7.1f} s  "
                  f"{' '.join(r['hashes'])}{'  beside: ' + ','.join(r['beside']) if r['beside'] else ''}", flush=True)

    if args.suite:
        game = SDK / "hl2mp"
        with concurrent.futures.ThreadPoolExecutor(args.jobs) as ex:
            jobs = []
            for i, (m, opts) in enumerate(SUITE):
                bsp = MAPS / f"{m}.bsp"
                if not bsp.exists():
                    sys.exit(f"missing fixture {bsp}")
                jobs.append((m + (" -hdr" if "-hdr" in opts else ""),
                             [ex.submit(run, args, l, d, e, bsp, game, ["-bounce", "1", *opts], f"s{i:02}", False)
                              for l, d, e in builds]))
            for name, fs in jobs:
                report(name, [f.result() for f in fs])
    for i, spec in enumerate(args.maps):
        first, *opts = spec.split(",")
        path, _, game = first.partition("@")
        base = [] if args.timing else ["-bounce", "1"]
        base += ["-both"] if args.both else []
        report(pathlib.Path(path).stem,
               [run(args, l, d, e, pathlib.Path(path).resolve(), game or SDK / "hl2mp", base + opts, f"m{i:02}", True)
                for l, d, e in builds])
    sys.exit(1 if failed else 2 if bad else 0)


if __name__ == "__main__":
    main()
