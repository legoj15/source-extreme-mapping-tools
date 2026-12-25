#!/usr/bin/env python3
r"""Compile maps under several VBSP block-grid settings and compare what the PVS costs.

For any question about the block grid (-blocksize, a grid rule, a default):
each (map, variant) is compiled with vbsp_lmo, run through vvis_optix and
measured with game/bin/x64/scripts/pvs_cost.py. One table per map, the first variant
being the reference the percentages are against.

Usage:
  python -I .agents/scripts/blockgrid_sweep.py --game <dir> --out <workdir> \
      --variant 1024= --variant "2048=-blocksize 2048" [--variant label=args ...] \
      [--vis="<vvis arguments>"] [--bin <dir>] [--strip-visclusters] [--strip-hints] \
      [--reuse | --remeasure] \
      [--json <file>] map.vmf [map.vmf ...]

  --variant  label=<vbsp arguments>; an empty argument list is the stock grid
  --vis      extra vvis arguments (none: the default, merged-window flow). Write
             it with "=", as in --vis=-nomergeflow (the exact flow, which may not
             finish on open maps) or --vis="-nomergeflow -threads 8"; a value
             that starts with a dash is otherwise taken for an option
  --bin      directory with vbsp_lmo.exe and vvis_optix.exe (default: this
             checkout's game/bin/x64)
  --strip-visclusters  compile a copy of the VMF without its func_viscluster
             entities, so the grid alone decides the clusters
  --strip-hints  compile a copy of the VMF without its hint brushes: every solid
             (in the world or in any entity, func_detail included) whose sides are
             all tools/toolshint or tools/toolsskip, so the question "what do the
             mapper's hints buy" has a compile to compare with. It prints how many
             hint solids (and hint sides) it removed and fails a map that had none;
             solids that mix a hint side with another material are kept and
             counted (they still split like a hint). Run the map twice into
             different --out folders, with and without the flag: it applies to
             every variant of a run
  --reuse    keep a (map, variant) whose result is already in --out
  --json     also write every row to this file

Columns: clusters and portals from the .prt, vvis wall seconds (on a shared
box only a 2x difference means anything), the map's world triangle count, and
from pvs_cost.py, for a viewpoint uniform over the floor, the share of the
floor in the PVS and the expected world triangles and static props in it.
"volume tris" is the older volume-weighted triangle number of the #96 and #105
tables (pvs_cost.py says why it misleads). Read triangles against "map tris":
a coarser grid cuts fewer faces, so it can show fewer triangles while the PVS
itself got looser; floor seen and props do not move with the face count.
--remeasure re-runs pvs_cost.py on the BSPs a previous run left in --out, and
compiles any variant that has no result there yet. A stored result is only
used when its vbsp arguments, vis arguments, --strip-visclusters and
--strip-hints match this run's; otherwise that variant is compiled again. A row ending in
[areaportal leak] compiled, but vbsp reported that leak: a grid line can cut
an areaportal brush so it no longer seals. The PVS numbers do not depend on
areas; the BSP is still not one to ship.
Needs numpy. Exit code 1 if any compile failed.
"""
import argparse
import json
import re
import shlex
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

sys.path[:0] = [str(Path(__file__).resolve().parents[2] / 'game' / 'bin' / 'x64' / 'scripts' / p) for p in ('lib', '.')]  # python -I drops the script's folder
import binpaths  # noqa: E402
import pvs_cost  # noqa: E402


VMF_TOKEN = re.compile(r'"[^"]*"|[{}]|[^\s{}"]+')  # a quoted string, a brace, a bare word
# vbsp finishes with exit code 0 on these; the BSP is still not what the map meant
VBSP_WARNINGS = (("Areaportal leak", "areaportal leak"),)
HINT_MATERIALS = ("tools/toolshint", "tools/toolsskip")  # lower case


def strip_visclusters(text):
    """The VMF without its top-level func_viscluster entity blocks.

    A top-level block is a bare word and its braces: `entity { ... }`. Braces
    inside quoted values are text, not structure, and the classname counts only
    as the entity's own key, not inside a nested block. A VMF with an unclosed
    quote is refused: every later brace would be read as text.
    """
    if text.count('"') % 2:
        raise ValueError("the VMF has an odd number of quote characters (one is not closed)")
    out, last, depth, start, name, key, viscluster = [], 0, 0, None, None, None, False
    for m in VMF_TOKEN.finditer(text):
        token = m.group()
        if token == "{":
            depth += 1
            key = None
        elif token == "}":
            depth -= 1
            key = None
            if depth == 0:
                if start is not None and name == "entity" and viscluster:
                    out.append(text[last:start])
                    last = m.end()
                start, viscluster = None, False
        elif depth == 0 and start is None:
            start, name = m.start(), token
        elif depth == 1:
            if key is None and token.startswith('"'):
                key = token.lower()  # the first of a "key" "value" pair
            else:
                if key == '"classname"' and token.lower() == '"func_viscluster"':
                    viscluster = True
                key = None  # a value, or the bare name of a nested block
    out.append(text[last:])
    return "".join(out)


def strip_hints(text):
    """The VMF without its hint brushes, and what was removed: (text, stats).

    A hint brush is a solid, in the world or inside any entity (func_detail
    too), whose sides are all tools/toolshint or tools/toolsskip, compared
    without regard to case. Both kinds have no contents in VBSP (map.cpp), so
    the removed solids were never solid space. stats: "removed" solids, of
    which "hint_solids" carry at least one toolshint side ("hint_sides" of
    them) and "skip_only" carry none (a brush of toolsskip alone is no hint:
    VBSP never splits on it, so it is inert either way). Solids with a hint
    side next to some other material are kept and counted in "mixed": they are
    not the mapper's hint brushes (a drawn face may be on them) but they
    still split like one. Solids under a `hidden` block are not compiled and
    are left alone. A brush entity that loses all its solids is dropped with
    them ("entities"), so no empty brush entity reaches VBSP. Same tokenizer
    and quote refusal as strip_visclusters; unlike it, this also refuses an
    unmatched brace and a block still open at the end of the file.
    """
    if text.count('"') % 2:
        raise ValueError("the VMF has an odd number of quote characters (one is not closed)")
    stats = {"removed": 0, "hint_solids": 0, "hint_sides": 0, "skip_only": 0, "mixed": 0, "entities": 0}
    cuts = []        # (start, end) spans of text to drop
    stack = []       # (block name, start of its name) for every open block
    name, name_at, key = None, 0, None
    block_cuts, block_solids = [], 0   # of the open top-level block
    mats = None      # materials of the open solid's sides, when one is open
    sides = 0        # side blocks of the open solid
    for m in VMF_TOKEN.finditer(text):
        token = m.group()
        if token == "{":
            stack.append((name, name_at))
            if len(stack) == 3 and name == "side" and mats is not None:
                sides += 1
            if len(stack) == 2 and name == "solid" and stack[0][0] != "hidden":
                sides = 0
                mats = []
                block_solids += 1
            key = None
        elif token == "}":
            key = None
            if not stack:
                raise ValueError("the VMF closes a block that was never opened")
            closed, closed_at = stack.pop()
            if len(stack) == 1 and closed == "solid" and mats is not None:
                hints = mats.count(HINT_MATERIALS[0])
                # a side with no material key is not a hint side
                if mats and len(mats) == sides and all(mat in HINT_MATERIALS for mat in mats):
                    block_cuts.append((closed_at, m.end()))
                    stats["removed"] += 1
                    stats["hint_sides"] += hints
                    stats["hint_solids" if hints else "skip_only"] += 1
                elif hints:
                    stats["mixed"] += 1
                mats = None
            elif not stack:
                # a hidden solid of the entity goes with it: VBSP never compiled it
                if closed == "entity" and block_cuts and len(block_cuts) == block_solids:
                    cuts.append((closed_at, m.end()))
                    stats["entities"] += 1
                else:
                    cuts.extend(block_cuts)
                block_cuts, block_solids = [], 0
        elif not token.startswith('"'):
            name, name_at, key = token, m.start(), None
        elif mats is not None and len(stack) == 3 and stack[2][0] == "side":
            if key is None:
                key = token.lower()
            else:
                if key == '"material"':
                    mats.append(token[1:-1].lower().replace(chr(92), "/"))
                key = None
    if stack:
        raise ValueError(f"the VMF ends inside an open block ({stack[-1][0]})")
    out, last = [], 0
    for start, end in cuts:
        out.append(text[last:start])
        last = end
    out.append(text[last:])
    return "".join(out), stats


def settings(vbsp_args, opts):
    """What decides a row's result besides the map; stored with it and checked before a reuse."""
    return {"vbsp_args": list(vbsp_args), "vis_args": list(opts.vis),
            "strip_visclusters": bool(opts.strip_visclusters),
            "strip_hints": bool(opts.strip_hints)}


def run(cmd, log):
    t0 = time.perf_counter()
    with open(log, "w", encoding="utf-8", errors="replace") as f:
        rc = subprocess.call([str(c) for c in cmd], cwd=str(Path(cmd[0]).parent),
                             stdout=f, stderr=subprocess.STDOUT)
    return rc, time.perf_counter() - t0


def compile_variant(vmf, work, vbsp_args, opts):
    work.mkdir(parents=True, exist_ok=True)
    name = vmf.stem
    target = work / vmf.name
    row = {"map": name, **settings(vbsp_args, opts)}
    if opts.strip_visclusters or opts.strip_hints:
        # latin-1 maps every byte to one character and back, so nothing else changes
        text, flag = vmf.read_bytes().decode("latin-1"), None
        try:
            if opts.strip_visclusters:
                flag, text = "--strip-visclusters", strip_visclusters(text)
            if opts.strip_hints:
                flag = "--strip-hints"
                text, row["hints"] = strip_hints(text)
        except ValueError as e:
            row["error"] = f"{flag}: {e}"
            return row
        if opts.strip_hints and not row["hints"]["hint_solids"]:
            row["error"] = "--strip-hints: no hint brush found (0 solids with a toolshint side removed)"
            return row
        target.write_bytes(text.encode("latin-1"))
    else:
        shutil.copyfile(vmf, target)
    for ext in (".bsp", ".prt", ".lin"):
        (work / (name + ext)).unlink(missing_ok=True)

    rc, row["vbsp_s"] = run([opts.bin / "vbsp_lmo.exe", "-game", opts.game] + vbsp_args + [target],
                            work / "vbsp.log")
    prt = work / (name + ".prt")
    if rc != 0 or not prt.is_file():
        row["error"] = f"vbsp rc={rc}" + ("" if prt.is_file() else ", no .prt (leak?)")
        return row
    log = (work / "vbsp.log").read_text(encoding="utf-8", errors="replace")
    row["warnings"] = [label for needle, label in VBSP_WARNINGS if needle in log]
    header = prt.read_text(errors="replace").split("\n", 3)
    row["clusters"], row["portals"] = int(header[1]), int(header[2])

    rc, row["vvis_s"] = run([opts.bin / "vvis_optix.exe", "-game", opts.game] + opts.vis
                            + [work / name], work / "vvis.log")
    if rc != 0:
        row["error"] = f"vvis rc={rc}"
        return row
    return measure_into(row, work / (name + ".bsp"))


def measure_into(row, bsp):
    """Adds the pvs_cost.py numbers to the row; one unreadable BSP is that row's error."""
    try:
        row.update(pvs_cost.measure(str(bsp)))
    except (OSError, ValueError, IndexError, struct.error) as e:
        row["error"] = f"pvs_cost: {e}"
    return row


COLUMNS = (("clusters", "clusters", "d"), ("portals", "portals", "d"), ("vvis_s", "vvis s", ".0f"),
           ("triangles", "map tris", "d"), ("floor_seen_pct", "floor seen %", ".2f"),
           ("floor_expected_triangles", "floor tris", ".1f"),
           ("floor_expected_props", "floor props", ".1f"),
           ("expected_triangles", "volume tris", ".1f"))
PERCENT = ("floor_seen_pct", "floor_expected_triangles", "floor_expected_props", "expected_triangles")


def print_table(name, rows):
    print(f"\n{name}")
    width = max(len(label) for label, _ in rows)
    print("  " + "variant".ljust(width) + "".join(title.rjust(19 if key in PERCENT else 12)
                                                  for key, title, _ in COLUMNS))
    ref = rows[0][1]
    for label, row in rows:
        if "error" in row:
            print("  " + label.ljust(width) + "  FAILED: " + row["error"])
            continue
        cells = []
        for key, _title, fmt in COLUMNS:
            if row.get(key) is None:  # a result an older version of the tools wrote
                cells.append("-".rjust(19 if key in PERCENT else 12))
                continue
            cell = format(row[key], fmt)
            if key in PERCENT:
                base = ref.get(key)
                cell += f" ({100.0 * (row[key] / base - 1):+5.1f}%)" if base else " " * 9
                cells.append(cell.rjust(19))
            else:
                cells.append(cell.rjust(12))
        notes = "".join(f"  [{w}]" for w in row.get("warnings", ()))
        print("  " + label.ljust(width) + "".join(cells) + notes)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("maps", nargs="+", type=Path)
    ap.add_argument("--game", required=True)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--variant", action="append", required=True)
    ap.add_argument("--vis", default="")
    ap.add_argument("--bin", type=Path, default=binpaths.BIN)
    ap.add_argument("--strip-visclusters", action="store_true")
    ap.add_argument("--strip-hints", action="store_true")
    ap.add_argument("--reuse", action="store_true")
    ap.add_argument("--remeasure", action="store_true")
    ap.add_argument("--json", type=Path)
    opts = ap.parse_args()
    opts.vis = shlex.split(opts.vis)
    # the tools run from their own folder, so every path handed to them is absolute
    opts.out, opts.bin = opts.out.resolve(), opts.bin.resolve()
    opts.game = str(Path(opts.game).resolve())
    for exe in ("vbsp_lmo.exe", "vvis_optix.exe"):
        if not (opts.bin / exe).is_file():
            sys.exit(f"no {exe} in {opts.bin}")

    variants = []
    for spec in opts.variant:
        label, sep, args = spec.partition("=")
        if not sep or not label:
            sys.exit(f"--variant wants label=<vbsp arguments>, got {spec!r}")
        variants.append((label, shlex.split(args)))

    failed, everything = False, []
    for vmf in opts.maps:
        if not vmf.is_file():
            sys.exit(f"no such map: {vmf}")
        rows = []
        for label, vbsp_args in variants:
            work = opts.out / vmf.stem / label
            result = work / "result.json"
            row = None
            if (opts.reuse or opts.remeasure) and result.is_file():
                row = json.loads(result.read_text())
                wanted = settings(vbsp_args, opts)
                if "vbsp_args" not in row and (opts.strip_hints or opts.strip_visclusters):
                    # written before the settings were stored, so from the map as it is
                    print(f"[{vmf.stem} / {label}] stored result has no settings and is not a stripped "
                          f"compile; compiling again", flush=True)
                    row = None
                elif "vbsp_args" not in row:
                    # written before the settings were stored: cannot be checked
                    row["warnings"] = sorted(set(row.get("warnings", [])) | {"settings not recorded"})
                # a row from before --strip-hints existed was compiled with the hints in
                elif any(row.get(k, False if k == "strip_hints" else None) != v for k, v in wanted.items()):
                    print(f"[{vmf.stem} / {label}] stored result used other settings; compiling again",
                          flush=True)
                    row = None
            if row is None:
                row = compile_variant(vmf.resolve(), work, vbsp_args, opts)
                result.write_text(json.dumps(row, indent=1))
            elif opts.remeasure and "error" not in row:
                measure_into(row, work / (vmf.stem + ".bsp"))
                result.write_text(json.dumps(row, indent=1))
            row["variant"] = label
            failed |= "error" in row
            rows.append((label, row))
            everything.append(row)
            hints = row.get("hints")
            print(f"[{vmf.stem} / {label}] " + (row.get("error") or
                  f"{row['clusters']} clusters, vvis {row['vvis_s']:.0f} s, "
                  f"{row.get('floor_seen_pct', '?')} % of the floor seen")
                  + (f"; stripped {hints['hint_solids']} hint solids ({hints['hint_sides']} hint sides) "
                     f"and {hints['skip_only']} skip-only solids, dropped {hints['entities']} emptied "
                     f"entities, kept {hints['mixed']} mixed solids" if hints else ""), flush=True)
        print_table(vmf.stem, rows)
    if opts.json:
        opts.json.write_text(json.dumps(everything, indent=1))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
