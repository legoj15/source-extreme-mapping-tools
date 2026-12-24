# VRAD-RTX Test Manifest
# Each entry defines a test case for the three-way validation harness.
#
# Keys:
#   MapName             - BSP filename (without extension) in tests\maps\ (or tests\compare\maps\)
#   ExtraArgs           - Additional vrad arguments (array of strings). They go to all three legs, the SDK's stock vrad.exe included,
#                         which stops on an option it does not know: only stock options here.
#   OurArgs             - Options only our vrad_rtx.exe knows (optional). They go to the cpu and gpu legs only.
#   NoReference         - Why the SDK's vrad.exe cannot light this test (optional): the test then has no ref-cpu leg and
#                         needs no RefCpu limits.
#   SourceBsp           - Path of the BSP to light when it is not a fixture (optional): a map of an installed game, lit in a copy.
#   TimeoutMultiplier   - GPU timeout = ControlTime * Multiplier (+ extension)
#   RefCpuTolerance    - Max visual diff % for ref-cpu vs cpu
#   CpuGpuTolerance   - Max visual diff % for cpu vs gpu (GPU)
#                         The screenshots are compared only when a lightmap limit below is passed and
#                         -SkipVisualCheck is not given, for the record of the failure: the lightmap
#                         limits decide the test, in both modes (#184; until then an over-limit
#                         difference only printed a warning under -SkipVisualCheck).
#   RefCpuLightmapThreshold - image_compare.py lightmaps --threshold for the SDK reference against our CPU build
#   CpuGpuLightmapThreshold - the same for our CPU build against -cuda
#                         Both are the percent of decoded light that may differ, set 2026-11-28 from
#                         vrad_noise_floor.ps1 (-Runs 2). Since #174 our CPU and GPU builds give the same
#                         lightmap on every run (their noise is 0.0000 on every map), so CPU vs GPU is one
#                         number per map on a given machine: the limit is 0.005 to 0.01 where the two
#                         agree, and where a known difference stands, its figure plus a margin, so the
#                         test still fails when it gets worse. The reference limits are known-difference
#                         limits: since the owner's decision of 2026-11-28 our CPU (and so -cuda) differs
#                         from the SDK's vrad.exe on purpose where the stock compiler is wrong (#182 the
#                         near-patch form factor, #172 a transparent triangle's alpha counted twice,
#                         #180 the patch's first-bounce light, #173 the ray-triangle test; the list is
#                         docs/known_issues/vrad_rtx_active_bugs.md section 3). Each such limit is the
#                         figure measured after the change plus a quarter, and the comment of the test
#                         names the fix that moved it. The stock reference still differs a little from run
#                         to run (it has the uninitialised reads #174 removed here), which a quarter covers
#                         at these figures; where there is no known difference the limit is still about
#                         three times the largest figure seen. A limit that trips after a change to the code
#                         is a result to look at (the list above, then the per-face comparison, see
#                         section 2 of the same document), not a number to raise.
#   ArchiveSuffix       - Subfolder suffix in tests\out\logs\
#   Groups              - Array of group tags for -Group selection (optional)

@{
    full                   = @{
        MapName           = "validation"
        ExtraArgs         = @()
        TimeoutMultiplier = 1.5
        RefCpuTolerance  = 1.0
        CpuGpuTolerance = 15.0
        RefCpuLightmapThreshold = 0.005
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "full"
        Groups            = @("core")
    }
    quick                  = @{
        MapName           = "validation_vrad_quick"
        ExtraArgs         = @()
        TimeoutMultiplier = 2.5
        RefCpuTolerance  = 1.0
        CpuGpuTolerance = 8.0
        # Reference against CPU: 0.0074 before the series; 0.0253 with the near-patch form factor (#182), 0.0234
        # (#172), 0.0368 with the patch's mean light (#180), 0.0300 with the watertight ray test (#173).
        # CPU against GPU stands at 0.0060 (0.0014 before #173): the tie rule of the new edge test (docs section 3,
        # item 4) matches the hardware on every tie of validation_radiosity but not on all of this map's; with the
        # opposite convention this map is at 0.0000 and radiosity at 0.0918. The owner decided on 2026-11-29 (#190) to keep
        # the rule: 0.0060 is a known tie difference.
        RefCpuLightmapThreshold = 0.04
        CpuGpuLightmapThreshold = 0.01
        ArchiveSuffix     = "quick"
        Groups            = @("core")
    }
    props                  = @{
        MapName           = "validation_props"
        ExtraArgs         = @("-largeDispSampleRadius", "-textureshadows", "-StaticPropPolys", "-StaticPropLighting", "-final", "-lights", "E:\lights_custom.rad")
        TimeoutMultiplier = 2.0
        RefCpuTolerance  = 0.5
        CpuGpuTolerance = 0.5
        # Reference against CPU: 0.0125 before the series; 0.0562 with the near-patch form factor (#182), 0.0571 (#172),
        # 0.1228 with the patch's mean light (#180), 0.1694 to 0.1724 with the watertight ray test (#173: the sky
        # leak of the stock tracer is gone), 0.1736 to 0.1774 once the CPU's bounce visibility takes the props' alpha test (#190; docs
        # section 3, item 7). CPU against GPU: 0.0741 before #173, 0.0173 with the watertight test; that remainder was the
        # bounce (0.0000 with -bounce 0): the GPU's patch-to-patch visibility let rays through the transparent texels of the
        # props and the CPU's did not (16,045,376 transfers against 15,940,495). Now the CPU's does too: 0.0010, the GPU still
        # 518 patch pairs more of 16.0 million (radiosity and quick: 13 and 19), probably the tie rule of docs section 3,
        # item 4; not traced pair by pair.
        RefCpuLightmapThreshold = 0.23
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "props"
        Groups            = @("props")
    }
    radiosity              = @{
        MapName           = "validation_radiosity"
        ExtraArgs         = @()
        TimeoutMultiplier = 1.5
        RefCpuTolerance  = 0.5
        CpuGpuTolerance = 0.5
        # Reference against CPU: 0.0133 before the series; 0.2942 with the near-patch form factor (#182), 0.2905 (#172),
        # 0.7124 with the patch's mean light (#180: the stock rule sends 2 to 3 % too much light out of shadow edges,
        # validation_radiosity has hard shadows everywhere), 0.7413 to 0.7419 with the watertight ray test (#173).
        # CPU against GPU: 0.0403 before #173 (the stock tracer let the 45-degree sun through the sky's seams), 0.0000 now.
        RefCpuLightmapThreshold = 0.93
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "radiosity"
        Groups            = @("core")
    }
    supersampling_indoors  = @{
        MapName           = "validation_vrad_supersampling_indoors"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 1.0
        CpuGpuTolerance = 0.2
        # Reference against CPU: 0.0001 before the series; 0.0036 with the near-patch form factor (#182), 0.1555 with the
        # patch's mean light (#180: bounce light out of the shadow edges of this indoor map).
        RefCpuLightmapThreshold = 0.2
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "supersampling_indoors"
        Groups            = @("supersampling")
    }
    supersampling_outdoors = @{
        MapName           = "validation_vrad_supersampling_outdoors"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 5
        RefCpuLightmapThreshold = 0.01
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "supersampling_outdoors"
        Groups            = @("supersampling")
    }
    props_textureshadows = @{
        MapName           = "validation_vrad_proptextureshadows"
        ExtraArgs         = @("-textureshadows", "-StaticPropPolys", "-StaticPropLighting", "-lights", "E:\lights_custom.rad")
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 5
        # Reference against CPU: 0.0073 before the series; 0.0939 once a transparent triangle's alpha counts once per ray (#172:
        # the stock compiler's texture shadows are the darker ones). CPU against GPU: 0.0998 before #172, 0.0003 with
        # it, 0.0002 with the watertight ray test (#173).
        RefCpuLightmapThreshold = 0.12
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "props_textureshadows"
        Groups            = @("props")
    }
    local_textureshadows = @{
        MapName           = "validation_vrad_localtextureshadows"
        ExtraArgs         = @("-textureshadows", "-StaticPropPolys", "-StaticPropLighting", "-lights", "E:\lights_custom.rad")
        TimeoutMultiplier = 8.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 5
        # A small room (a 1536 square floor under a sky box) with the three alpha-tested props of props_textureshadows, its sun
        # and six point and two spot lights among them (validation_vrad_localtextureshadows.vmf; the BSP is a git-ignored fixture
        # like the others: vbsp_lmo -game <sourcetest> on the VMF, into tests\maps). The only test with a local light and
        # -textureshadows; the sun-only maps cannot show what a light that stands among the props does (#190). Two defects
        # made CPU against GPU 4.9599 here: the CPU counted a transparent triangle that lies beyond the end of the ray (past
        # the light) when the ray visited its leaf (stock too: reference against CPU 0.1689 -> 4.7873), and the GPU's any-hit
        # program, which adds a triangle's alpha to the ray's coverage, could be called more than once for one triangle
        # (OPTIX_GEOMETRY_FLAG_REQUIRE_SINGLE_ANYHIT_CALL). With both fixed CPU against GPU is 0.0653: one lightmap step
        # on about 1,900 luxels, only with the sky ambient on (0.0001 with the sun alone), a rounding of the 162-direction sum.
        # Reference against CPU is the deliberate difference of docs section 3, item 6 (the limit is the figure plus a quarter).
        RefCpuLightmapThreshold = 6.0
        CpuGpuLightmapThreshold = 0.1
        ArchiveSuffix     = "local_textureshadows"
        Groups            = @("props")
    }
    named_lights = @{
        MapName           = "validation_vrad_namedlights"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 5
        RefCpuLightmapThreshold = 0.02
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "named_lights"
        Groups            = @("props")
    }
    gridlines        = @{
        MapName           = "validation_vrad_gridlines"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 0.2
        # Reference against CPU: 0.0000 before the series; 0.0010 with the near-patch form factor (#182), 0.2121 with the
        # patch's mean light (#180: the grid's shadow lines make hard shadow edges everywhere).
        RefCpuLightmapThreshold = 0.27
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "gridlines"
        Groups            = @("core")
    }
    many_styles      = @{
        # Six narrow spotlights of six light styles on two faces of a pillar, three on each, and no
        # bounce: every cluster's light list holds six styles while no face is lit by more than
        # three. A sample has four style slots, so the GPU must give them to the lights that reach
        # the sample (#175: handing them to the list's first four lost two whole lights on one
        # face, which the comparison reports as a structural difference).
        MapName           = "validation_vrad_manystyles"
        ExtraArgs         = @("-bounce", "0")
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 0.2
        RefCpuLightmapThreshold = 0.005
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "many_styles"
        Groups            = @("core")
    }
    bounce_shadow    = @{
        # A room built on the grid (768 x 512 x 256, every face bump-lit: 18 of 18) with a
        # floor-to-ceiling pillar and one point light, bounced. Many of its patch edges lie exactly
        # on luxel edges, and there which patch a touching sample lights is a tie that falls on the
        # last float bit (#178): with polylib.cpp compiled /fp:fast with fused multiply-adds, our
        # build left dark a column of patches at the edge of the pillar's shadow that the stock
        # compiler lights, 1 % of the first bounce's light and 0.134 % of the lightmaps. With strict
        # arithmetic there every patch has the stock compiler's light (0.0041 %), and with the
        # form factor no longer dropped at a right angle (#181) the lightmaps are at 0.0015 %.
        # #175's two bump-face items were measured here as well: our CPU and -cuda agree exactly.
        MapName           = "validation_vrad_bounceshadow"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 0.2
        # Reference against CPU: 0.0015 before the series; 0.1243 with the near-patch form factor (#182: a room built
        # on the grid is all corners), 0.4379 with the patch's mean light (#180: the pillar's shadow edge, the case the
        # stock rule gets most wrong).
        RefCpuLightmapThreshold = 0.55
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "bounce_shadow"
        Groups            = @("core")
    }
    bump_sky         = @{
        # The same kind of room under a sky: no brush ceiling, a light_environment with a 5-degree
        # sun (30 sun rays a sample, 29 of them jittered) and a sky ambient, a pillar and a low slab, every face
        # bump-lit. The GPU kernel counted a sky direction for a normal when its dot was over 1e-6,
        # the CPU when it is over 0.001: a direction between the two entered one bump normal's
        # count on the GPU only, and that bump lightmap came out 1.8 % darker on every wall of one
        # orientation (#175; 0.0167 % of the lightmaps, 0.159 % with the sky ambient alone and no
        # bounce). With the CPU's threshold in the kernel the two are at 0.0002 %. The stock
        # compiler against our CPU was 0.0261 % until #181 (form factors dropped at right angles)
        # and is 0.0002 % as well since (vrad_noise_floor.ps1, two runs of each).
        MapName           = "validation_vrad_bumpsky"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 0.2
        # Reference against CPU: 0.0002 before the series; 0.0292 with the near-patch form factor (#182), 0.0827 with the
        # patch's mean light (#180).
        RefCpuLightmapThreshold = 0.11
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "bump_sky"
        Groups            = @("core")
    }
    skybox3d         = @{
        # A room open to the sky with a 3D skybox (a sky_camera at scale 16) that holds one block:
        # in world scale it stands south-west of the room, 1,200 units tall, in the path of the
        # sun's rays to about half of the floor. The CPU follows a sun or sky ray that reaches the
        # sky into the 3D skybox (TestLine_DoesHitSky), so the block shadows the floor; the GPU
        # kernel did not, and lit all of it: 79 % of the decoded light between the two (#175 item
        # 5). With the same second trace in the kernel they are identical. -noskyboxrecurse
        # switches it off on both. The stock compiler against our CPU is 0.0012 % here (one
        # run of each); its limit is the manifest's smallest, 0.005.
        MapName           = "validation_vrad_skybox3d"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 0.2
        RefCpuLightmapThreshold = 0.005
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "skybox3d"
        Groups            = @("core")
    }
    disp_bump        = @{
        # A bump-mapped displacement hill (power 4, 96 units high) under a sun and a sky ambient,
        # with a pillar's shadow across it. On a displacement or a smoothed face the CPU builds the
        # three bump directions per sample, from that sample's own normal; the GPU used one set per
        # face: the hill's bump lightmaps were 42, 5 and 4 % off, 5.3 % of the decoded light
        # (#175). The kernel now builds them per sample, and applies the CPU's rule that a sky
        # direction lights the bump directions of every sample of a group of four when one of the
        # four faces it (0.043 % was left without that rule). The two are at 0.0005 %; the stock
        # compiler against our CPU is 0.0002 % (one run of each).
        MapName           = "validation_vrad_dispbump"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 0.2
        # Reference against CPU: 0.0001 before the series; 0.0050 with the near-patch form factor (#182), 0.0108 with the
        # patch's mean light (#180, worked out in the displacement's (u, v) square).
        RefCpuLightmapThreshold = 0.014
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "disp_bump"
        Groups            = @("core")
    }
    barrel_bump      = @{
        # A bump-mapped barrel vault under a sun and a sky ambient: half a cylinder built from eight
        # wedge brushes, its facets 22.5 degrees apart. VRAD smooths two faces that share an edge and
        # are under 45 degrees apart, so each facet is a "not flat" bump face like a displacement,
        # and unlike a displacement it is supersampled. The CPU gathers the four sky-ambient
        # sub-positions of a supersampled luxel as one group of four (a sky direction one of them
        # faces lights the bump directions of the others, a sub-position outside the face included);
        # the GPU lit each alone and the facets' bump lightmaps came out 0.03 to 0.47 % darker,
        # 0.0169 % of the decoded light here and 0.0319 % under the sky ambient alone (#175). With
        # the groups uploaded the two are at 0.0001 %. Any curved wall with a bump-mapped
        # material is this case.
        # The stock compiler against our CPU stood at 0.0233 % (two stock runs differ by 0.0001) until
        # the patch's first-bounce light became the mean over the patch (#180): on slanted faces a
        # sample's centre landed on a patch's edge or one float step past it, and the neighbouring
        # patch took or dropped the sample on that bit, differently in the two builds (#183; 2.9 % on
        # the slab's underside, which only bounced light reaches). Direct light is identical.
        MapName           = "validation_vrad_barrel"
        ExtraArgs         = @()
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 0.2
        # Reference against CPU: 0.0233 before the series; 0.0430 with the near-patch form factor (#182), 0.0653 with the
        # patch's mean light (#180: the sample-to-patch tie of #183 is gone, what stands is the rule's own difference
        # from the stock one), 0.0657 with the watertight ray test (#173).
        RefCpuLightmapThreshold = 0.083
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "barrel_bump"
        Groups            = @("core")
    }
    hdr_props        = @{
        # The props map with HDR lighting: another light environment and other world lights than the
        # LDR pass, and the HDR lumps. Nothing else in the core tests writes them (#201).
        MapName           = "validation_props"
        ExtraArgs         = @("-hdr", "-textureshadows", "-StaticPropPolys", "-StaticPropLighting")
        TimeoutMultiplier = 3.0
        RefCpuTolerance  = 3
        CpuGpuTolerance = 0.2
        # Reference against CPU: 0.1677, the known differences the "props" test lists.
        RefCpuLightmapThreshold = 0.21
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "hdr_props"
        Groups            = @("props")
    }
    prop_bounce      = @{
        # Light bounced off static props. The bounce started from random points on each prop triangle, drawn
        # by the worker threads from one shared generator that is not made for it: two runs of one build
        # differed by 0.36 to 0.51 %, CPU against GPU by 0.76 to 4.12 % (#202). Fixed points: 0.0000 for all.
        MapName           = "validation_vrad_staticpropbounce"
        ExtraArgs         = @("-textureshadows", "-StaticPropPolys", "-StaticPropLighting")
        OurArgs           = @("-StaticPropBouncePrecise")
        NoReference       = "vrad.exe has no -StaticPropBouncePrecise"
        TimeoutMultiplier = 3.0
        CpuGpuTolerance = 0.2
        CpuGpuLightmapThreshold = 0.005
        ArchiveSuffix     = "prop_bounce"
        Groups            = @("props")
    }
    real_coast       = @{
        # A whole Half-Life 2 map as Valve ships it (displacements, water, detail props, static props,
        # a 3D skybox), LDR and HDR: the other tests are rooms of a few brushes (#201).
        MapName           = "d2_coast_11"
        SourceBsp         = "E:\Steam\steamapps\common\Half-Life 2\hl2\maps\d2_coast_11.bsp"
        NoReference       = "vrad.exe refuses the static prop version of today's Half-Life 2 maps ('stale map version')"
        ExtraArgs         = @("-both", "-textureshadows", "-StaticPropPolys", "-StaticPropLighting")
        TimeoutMultiplier = 3.0
        CpuGpuTolerance = 0.2
        # CPU against GPU: 0.0083 LDR, 0.0087 HDR, the same on every run. A quarter of it is two 6x2
        # faces (907 and 837, the edges of a metal plate) that the CPU leaves black and the GPU lights,
        # an eighth a displacement (4389) that differs by 1.6 % of its light; neither traced ray by ray.
        CpuGpuLightmapThreshold = 0.011
        ArchiveSuffix     = "real_coast"
        Groups            = @("real")
    }
}
