"""--drop-hidden: which sides get removed (#102).

A side no reachable eye can see — every BSP face of it in the tiers
--bspwalk-tiers selected — has TOOLS/TOOLSNODRAW written on it, so VBSP emits
no face for it. Never removed: texlight sides, cubemap-only sides (#149),
sides already on a TOOLS/ material, displacement sides and sides of brush
entities other than func_detail. A change to those exclusion rules, or to what
the report records about a removal, breaks this.
"""
import os as _os
import sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
import _testkit  # puts scripts and scripts/lib on sys.path
from _testkit import check

import contextlib
import io
import types
from pathlib import Path

import lmoptimizer
from vmf_parser import VMFParser

# One side per rule. Tier A is the PVS proof, tier B the ray search; which
# tier hid a side decides only what the report attributes it to.
DROPPED = {1, 3}          # a hidden world side and a hidden func_detail side
CUBEMAP_ONLY = {6}        # seen only from cubemap viewpoints: not hidden
TEXLIGHT = {5, 9}         # 5: its material is a texlight; 9: listed as a texlight side
HIDDEN = {1, 3, 4, 5, 6, 7, 8, 9}   # every side the check found never visible
# (6 is in both on purpose, so only the cubemap rule keeps it.)

DROP_VMF = """world
{
"id" "1"
"classname" "worldspawn"
solid
{
"id" "10"
side
{
"id" "1"
"plane" "(0 0 0) (128 0 0) (128 128 0)"
"material" "BRICK/WALL01"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
}
side
{
"id" "2"
"plane" "(0 0 64) (128 128 64) (128 0 64)"
"material" "CONCRETE/FLOOR01"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
}
}
solid
{
"id" "11"
side
{
"id" "5"
"plane" "(256 0 0) (384 0 0) (384 128 0)"
"material" "lights/white001"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
}
side
{
"id" "6"
"plane" "(256 0 64) (384 128 64) (384 0 64)"
"material" "METAL/GRATE01"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
}
}
solid
{
"id" "12"
side
{
"id" "7"
"plane" "(512 0 0) (640 0 0) (640 128 0)"
"material" "NATURE/GRASS01"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
dispinfo
{
"power" "3"
"startposition" "[512 0 0]"
"flags" "0"
"elevation" "0"
"subdiv" "0"
}
}
}
solid
{
"id" "13"
side
{
"id" "8"
"plane" "(768 0 0) (896 0 0) (896 128 0)"
"material" "TOOLS/TOOLSSKYBOX"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
}
}
solid
{
"id" "14"
side
{
"id" "9"
"plane" "(1024 0 0) (1152 0 0) (1152 128 0)"
"material" "METAL/LAMP01"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
}
}
}
entity
{
"id" "20"
"classname" "func_detail"
solid
{
"id" "21"
side
{
"id" "3"
"plane" "(0 256 0) (128 256 0) (128 384 0)"
"material" "PLASTER/WALL02"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
}
}
}
entity
{
"id" "22"
"classname" "func_brush"
solid
{
"id" "23"
side
{
"id" "4"
"plane" "(256 256 0) (384 256 0) (384 384 0)"
"material" "WOOD/PLANK01"
"uaxis" "[1 0 0 0] 0.25"
"vaxis" "[0 -1 0 0] 0.25"
"lightmapscale" "16"
}
}
}
"""

_ORIGINALS = {1: 'BRICK/WALL01', 2: 'CONCRETE/FLOOR01', 3: 'PLASTER/WALL02',
              4: 'WOOD/PLANK01', 5: 'lights/white001', 6: 'METAL/GRATE01',
              7: 'NATURE/GRASS01', 8: 'TOOLS/TOOLSSKYBOX', 9: 'METAL/LAMP01'}
_ENTITY_OF = {1: '', 2: '', 3: 'func_detail', 4: 'func_brush', 5: '', 6: '',
              7: '', 8: '', 9: ''}
_KEPT_WHYS = {2: 'a visible side', 4: 'on a func_brush', 5: 'a texlight material',
              6: 'cubemap-only', 7: 'a displacement', 8: 'already a tool side',
              9: 'a texlight side'}


class _FakeArgs:
    bsp = 'lit.bsp'


class _FakeBsp:
    """Only what the drop asks of the BSP: its side-id lump version."""
    def __init__(self, version):
        self.version = version

    def face_side_ids_version(self):
        return self.version


def _tree():
    return VMFParser().parse_string(DROP_VMF)


def _vis_result(side_ids_version=1):
    """The result dict _run_visibility_check hands the drop step: the hidden
    sides, the classes it keeps apart, and the per-tier split. Side 5 is a
    texlight only by its material and side 9 only by the side list, so each
    texlight rule is pinned on its own."""
    return {
        'bsp': _FakeBsp(side_ids_version),
        'raw_nv_sides': set(HIDDEN),
        'never_visible_sides': HIDDEN - TEXLIGHT,
        'cubemap_only_sides': set(CUBEMAP_ONLY),
        'texlight_sides': {9},
        'texlight_mats': {'LIGHTS/WHITE001'},
        'nv_tier_sides': {'A': {1, 8}, 'B': {3, 4, 5, 6, 7, 9}},
        'report_data': {},
    }


def test_only_unexcluded_hidden_sides_become_nodraw():
    root = _tree()
    counts = lmoptimizer._drop_hidden_sides(root, _vis_result())
    side = {int(s.get_property('id')): s
            for s in root.get_all_recursive('side')}
    check("the hidden world side becomes TOOLSNODRAW",
          side[1].get_property('material') == 'TOOLS/TOOLSNODRAW',
          side[1].get_property('material'))
    check("the hidden func_detail side becomes TOOLSNODRAW",
          side[3].get_property('material') == 'TOOLS/TOOLSNODRAW',
          side[3].get_property('material'))
    for sid in sorted(set(_ORIGINALS) - DROPPED):
        check(f"side {sid} ({_KEPT_WHYS[sid]}) keeps its material",
              side[sid].get_property('material') == _ORIGINALS[sid],
              f"got {side[sid].get_property('material')!r}")
    check("no lightmapscale moved (the drop writes materials only)",
          {s.get_property('lightmapscale') for s in side.values()} == {'16'})
    check("the count comes back per tier", counts == {'A': 1, 'B': 1},
          f"got {counts}")


def test_the_report_lists_the_dropped_sides_and_their_materials():
    root = _tree()
    result = _vis_result()
    lmoptimizer._drop_hidden_sides(root, result)
    data = result['report_data']
    check("the report data records the removals per tier",
          data['dropped_hidden'] == {'A': {1}, 'B': {3}},
          f"got {data['dropped_hidden']}")
    check("the original materials are kept, for a hand restore",
          data['pre_vis_debug_materials']
          == {1: _ORIGINALS[1], 3: _ORIGINALS[3]},
          f"got {data['pre_vis_debug_materials']}")

    data['face_extents'] = [
        types.SimpleNamespace(side_id=sid, material=_ORIGINALS[sid],
                              extent_s=64.0, extent_t=64.0,
                              brush_entity=_ENTITY_OF[sid],
                              has_displacement=sid == 7)
        for sid in sorted(_ORIGINALS)]
    report = lmoptimizer._build_scale_report(
        root, result, _FakeArgs(), Path('in.vmf'), Path('out.vmf'), False,
        {sid: 16 for sid in _ORIGINALS}, None)
    check("the run header lists the dropped side ids per tier",
          report['run']['dropped_hidden'] == {'A': [1], 'B': [3]},
          f"got {report['run']['dropped_hidden']}")
    for sid in DROPPED:
        rec = report['sides'][sid]
        check(f"side {sid} is flagged dropped_hidden",
              rec['flags'].get('dropped_hidden') is True, f"got {rec['flags']}")
        check(f"side {sid}'s record keeps the material it had",
              rec['material'] == _ORIGINALS[sid], f"got {rec['material']!r}")
    for sid in sorted(set(_ORIGINALS) - DROPPED):
        check(f"side {sid} is not flagged dropped_hidden",
              not report['sides'][sid]['flags'].get('dropped_hidden'),
              f"got {report['sides'][sid]['flags']}")


def test_an_old_side_id_bsp_drops_nothing():
    root = _tree()
    with contextlib.redirect_stderr(io.StringIO()):
        counts = lmoptimizer._drop_hidden_sides(root, _vis_result(0))
    mats = {int(s.get_property('id')): s.get_property('material')
            for s in root.get_all_recursive('side')}
    check("side-id lumps older than version 1: refused (None), nothing dropped",
          mats == _ORIGINALS and counts is None,
          f"got {counts}, {mats}")


def test_a_side_carries_the_weakest_tier_of_its_faces():
    nv = {10, 11, 12, 13}
    tier_of = {10: 'A', 11: 'B', 12: 'A', 13: 'A', 30: 'visible'}
    face_data = {sid: types.SimpleNamespace(bsp_face_indices=idx)
                 for sid, idx in {1: [10],        # tier A only
                                  2: [10, 11],    # one tier B face
                                  3: [12, 13],    # all tier A
                                  4: [10, 30],    # a visible face
                                  5: []}.items()}  # no BSP faces
    got = lmoptimizer._never_visible_tier_sides(face_data, nv, tier_of, ('A', 'B'))
    check("one tier per side, the weakest of its faces' tiers",
          got == {'A': {1, 3}, 'B': {2}}, f"got {got}")


def test_drop_hidden_needs_a_check_and_refuses_vis_debug():
    def _code(argv):
        """_main's outcome: 2 for a usage error, else its return value."""
        try:
            with contextlib.redirect_stderr(io.StringIO()):
                return lmoptimizer._main(list(argv))
        except SystemExit as e:
            return e.code

    check("--drop-hidden without a visibility check is a usage error",
          _code(['nonexistent.vmf', '--drop-hidden']) == 2)
    check("--drop-hidden with --vis-debug is a usage error",
          _code(['nonexistent.vmf', '--visibility-check', '--vis-debug',
                 '--drop-hidden']) == 2)
    check("--drop-hidden with --visibility-check passes the option checks "
          "(and stops at the missing input, not the options)",
          _code(['nonexistent.vmf', '--visibility-check', '--drop-hidden']) == 1)
    check("--drop-hidden with --vis-only passes them too",
          _code(['nonexistent.vmf', '--vis-only', '--drop-hidden']) == 1)


if __name__ == '__main__':
    raise SystemExit(_testkit.run_all("test_drop_hidden", [
        test_only_unexcluded_hidden_sides_become_nodraw,
        test_the_report_lists_the_dropped_sides_and_their_materials,
        test_an_old_side_id_bsp_drops_nothing,
        test_a_side_carries_the_weakest_tier_of_its_faces,
        test_drop_hidden_needs_a_check_and_refuses_vis_debug,
    ]))
