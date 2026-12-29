"""The board rules KiCad's DSN export leaves out, for pcbroute-hard (pcbroute_hard.py --rules):
    python3 -I tools/hard_rules.py IN.kicad_pcb OUT.json     (a Python with pcbnew; the project files beside the board)
um, DSN axes. pads: those that ask for more clearance than their class, or have a hole; edges: every board edge and
cut-out; art: copper that is no pad, track or zone; areas: where the project's custom rules allow less clearance;
keepouts: the boxes of the rule areas, to which KiCad asks no clearance (to the holes among the DSN's keep-outs it does)."""
import json
import math
import os
import re
import sys

import pcbnew


def rules(pcb):
    b = pcbnew.LoadBoard(pcb)
    s = b.GetDesignSettings(); um = lambda v: v / 1000  # noqa: E731
    pads = []; base = s.m_NetSettings.GetDefaultNetclass().GetClearance()
    for f in b.GetFootprints():
        for p in f.Pads():
            own = p.GetLocalClearance() or f.GetLocalClearance() or 0
            d, c = p.GetDrillSize(), p.GetSize(); hole = max(d.x, d.y)
            if hole:      # what the hole asks for beyond the pad's copper
                own = max(own, s.m_HoleClearance - max(0, min(c.x - d.x, c.y - d.y)) // 2)
            if (net := p.GetOwnClearance(p.GetLayer())) > base:      # its netclass asks for more than the default one: the DSN may not say so (pour nets)
                own = max(own, net)
            if own or hole:
                q = p.GetPosition(); pads.append(dict(net=str(p.GetNetname()), x=um(q.x), y=-um(q.y), own=um(own), hole=um(hole)))
    edges = []       # every board edge and cut-out, footprints' too, as line pieces
    for d in [*b.GetDrawings(), *(g for f in b.GetFootprints() for g in f.GraphicalItems())]:
        if not isinstance(d, pcbnew.PCB_SHAPE) or not d.IsOnLayer(pcbnew.Edge_Cuts):
            continue
        t = d.GetShape(); pt = lambda v: (um(v.x), -um(v.y))  # noqa: E731
        if t == pcbnew.SHAPE_T_SEGMENT:
            P = [pt(d.GetStart()), pt(d.GetEnd())]
        elif t == pcbnew.SHAPE_T_RECT:
            P = [pt(v) for v in d.GetRectCorners()]; P.append(P[0])
        elif t in (pcbnew.SHAPE_T_CIRCLE, pcbnew.SHAPE_T_ARC):
            c, r = pt(d.GetCenter()), um(d.GetRadius()); full = t == pcbnew.SHAPE_T_CIRCLE
            a0 = 0 if full else math.atan2(-pt(d.GetStart())[1] + c[1], pt(d.GetStart())[0] - c[0]); w = 2 * math.pi if full else math.radians(d.GetArcAngle().AsDegrees())
            n = max(8, int(abs(w) * r / 200) + 1); P = [(c[0] + r * math.cos(a0 + w * k / n), c[1] - r * math.sin(a0 + w * k / n)) for k in range(n + 1)]
        elif t == pcbnew.SHAPE_T_POLY:
            o = d.GetPolyShape().Outline(0); P = [pt(o.CPoint(k)) for k in range(o.PointCount())]; P.append(P[0])
        else:
            P = [pt(v) for v in d.GetBezierPoints()] if hasattr(d, "GetBezierPoints") else []
        edges += [[*p, *q] for p, q in zip(P, P[1:])]
    # copper that is no pad, track or zone: logos, text, shapes on copper layers. Polygons, with their net if they have one
    art = []; cu = list(b.GetEnabledLayers().CuStack())
    for d in [*b.GetDrawings(), *(g for f in b.GetFootprints() for g in [*f.GraphicalItems(), f.Reference(), f.Value()])]:
        if not hasattr(d, "TransformShapeToPolySet") or (hasattr(d, "IsVisible") and not d.IsVisible()):
            continue
        for x in cu:
            if d.IsOnLayer(x):
                ps = pcbnew.SHAPE_POLY_SET(); d.TransformShapeToPolySet(ps, x, 0, 5000, pcbnew.ERROR_OUTSIDE)
                if hasattr(d, "TransformTextToPolySet"):          # the letters, not the text's box
                    ps = pcbnew.SHAPE_POLY_SET(); d.TransformTextToPolySet(ps, 0, 5000, pcbnew.ERROR_OUTSIDE)
                ps.Simplify(); ps.Fracture()
                for k in range(ps.OutlineCount()):
                    o = ps.Outline(k); art.append(dict(layer=b.GetLayerName(x), net=str(d.GetNetname()) if hasattr(d, "GetNetname") else "", pts=[[um(o.CPoint(j).x), -um(o.CPoint(j).y)] for j in range(o.PointCount())]))
    # areas where the project's custom rules (.kicad_dru) allow less: a chip's courtyard, a named rule area. Only rules whose whole
    # condition is that place: [{outer, clearance, width, pts}]
    areas = []; dru = pcb[:-len(".kicad_pcb")] + ".kicad_dru"
    for r in re.split(r"\(rule\b", re.sub(r"(?m)^\s*#.*$", "", open(dru).read()))[1:] if os.path.exists(dru) else []:
        c = re.search(r"\(constraint\s+clearance\s+\(min\s+([\d.]+)\s*(mm|mil|in)?", r); w = re.search(r"\(constraint\s+track_width\s+\(min\s+([\d.]+)\s*(mm|mil|in)?", r)
        q = re.search(r"\(condition\s+\"\s*A\.(inside|intersects)(Courtyard|Area)\('([^']+)'\)\s*\"", r)
        if not c or not q:
            continue
        f = lambda m: float(m[1]) * {"mil": 25.4, "in": 25400}.get(m[2], 1000)  # noqa: E731
        if q[2] == "Courtyard":
            P = [g.GetCourtyard(g.GetLayer()) for g in b.GetFootprints() if g.GetReference() == q[3]]
        else:
            P = [z.Outline() for z in b.Zones() if z.GetZoneName() == q[3]]
        for g in P:
            for k in range(g.OutlineCount()):
                o = g.Outline(k); areas.append(dict(outer="(layer outer)" in r, clearance=f(c), width=f(w) if w else 0, pts=[[um(o.CPoint(j).x), -um(o.CPoint(j).y)] for j in range(o.PointCount())]))
    keepouts = []
    for z in [*b.Zones(), *(z for f in b.GetFootprints() for z in f.Zones())]:
        if z.GetIsRuleArea() and (z.GetDoNotAllowTracks() or z.GetDoNotAllowVias()):
            for k in range(z.Outline().OutlineCount()):
                q = z.Outline().Outline(k).BBox(); keepouts.append([um(q.GetLeft()), -um(q.GetBottom()), um(q.GetRight()), -um(q.GetTop())])
    return dict(edges=edges, art=art, areas=areas, keepouts=keepouts, min_clearance=um(s.m_MinClearance), edge_clearance=um(s.m_CopperEdgeClearance), min_via=um(s.m_ViasMinSize), min_drill=um(s.m_MinThroughDrill), min_width=um(s.m_TrackMinWidth), hole_clearance=um(s.m_HoleClearance), hole_to_hole=um(s.m_HoleToHoleMin), pads=pads)


def main():
    out = rules(sys.argv[1])
    with open(sys.argv[2], "w") as f:
        json.dump(out, f)


if __name__ == "__main__":
    main()
