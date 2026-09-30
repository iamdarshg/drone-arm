#!/usr/bin/env python3
"""Preserve a hand placement, resize C1130, and place only J1103's five pads."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import random

import pcbnew


MM = pcbnew.ToMM
CLEARANCE = 0.30
BOUNDS = (0.6, 0.6, 49.4, 74.4)
CONNECTORS_WITHOUT_RIGID_BODY = {"J1101", "J1102", "J1103"}
CAP_LIBRARY = Path(r"C:\Program Files\KiCad\9.0\share\kicad\footprints\Capacitor_THT.pretty")
CAP_NAME = "CP_Radial_D12.5mm_P5.00mm"


def rect_from_box(box, expand=CLEARANCE):
    return (
        MM(box.GetX()) - expand,
        MM(box.GetY()) - expand,
        MM(box.GetRight()) + expand,
        MM(box.GetBottom()) + expand,
    )


def overlap(a, b):
    return min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])


def capture_cap(old):
    position = old.GetPosition()
    return {
        "position": pcbnew.VECTOR2I(position.x, position.y),
        "orientation": old.GetOrientation(),
        "layer": old.GetLayer(),
        "nets": {pad.GetNumber(): pad.GetNet() for pad in old.Pads()},
        "value": old.GetValue(),
    }


def cap_swap(board, old, state, new):
    position = state["position"]
    orientation = state["orientation"]
    layer = state["layer"]
    nets = state["nets"]
    value = state["value"]
    new.SetReference("C1130")
    new.SetValue(value)
    new.SetPosition(position)
    new.SetOrientation(orientation)
    if layer == pcbnew.B_Cu:
        new.Flip(position, False)
    for pad in new.Pads():
        if pad.GetNumber() in nets:
            pad.SetNet(nets[pad.GetNumber()])
    board.Remove(old)
    board.Add(new)
    return new


def collect_invalid_connector_courtyards(board):
    removals = []
    for fp in board.GetFootprints():
        if fp.GetReference() not in CONNECTORS_WITHOUT_RIGID_BODY:
            continue
        for item in fp.GraphicalItems():
            if item.GetLayer() in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
                removals.append((fp, item))
    return removals


def remove_collected_courtyards(removals):
    for fp, item in removals:
        fp.Remove(item)
    return len(removals)


def obstacles(board, excluded_pad_ids):
    result = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            if id(pad) in excluded_pad_ids or not pad.IsOnLayer(pcbnew.F_Cu):
                continue
            result.append(rect_from_box(pad.GetBoundingBox()))
        for item in fp.GraphicalItems():
            if item.GetLayer() == pcbnew.F_Cu:
                result.append(rect_from_box(item.GetBoundingBox()))
            elif item.GetLayer() == pcbnew.F_CrtYd and ref not in CONNECTORS_WITHOUT_RIGID_BODY:
                # One-way courtyard rule: moving connector copper may not enter it.
                result.append(rect_from_box(item.GetBoundingBox(), 0.0))
    return result


def amp_weight(netname):
    upper = netname.upper()
    if any(token in upper for token in ("BATP", "BATN", "PHASE")): return 60.0
    if any(token in upper for token in ("3V3", "5V", "VCC", "VDD")): return 2.0
    return 0.2


def candidate_box(pad, x, y):
    box = pad.GetBoundingBox()
    width = MM(box.GetWidth()) + 2 * CLEARANCE
    height = MM(box.GetHeight()) + 2 * CLEARANCE
    return (x-width/2, y-height/2, x+width/2, y+height/2)


def collision(candidate, barriers):
    count = 0; area = 0.0
    for barrier in barriers:
        ox, oy = overlap(candidate, barrier)
        if ox > 0 and oy > 0:
            count += 1; area += ox*oy
    return count, area


def net_targets(board, pad, excluded_refs):
    return [
        (MM(other.GetPosition().x), MM(other.GetPosition().y))
        for fp in board.GetFootprints() if fp.GetReference() not in excluded_refs
        for other in fp.Pads()
        if other.GetNetCode() == pad.GetNetCode() and other.GetNetCode() > 0
    ]


def net_cost(pad, x, y, targets):
    distance = min((math.dist((x,y), target) for target in targets), default=0.0)
    return 0.01 * amp_weight(pad.GetNetname()) * distance


def bounce(pad, barriers, targets, rng, starts, steps):
    xmin,ymin,xmax,ymax=BOUNDS
    box=pad.GetBoundingBox(); width=MM(box.GetWidth())+2*CLEARANCE; height=MM(box.GetHeight())+2*CLEARANCE
    best=None
    for _ in range(starts):
        pos=[rng.uniform(xmin+width/2,xmax-width/2),rng.uniform(ymin+height/2,ymax-height/2)]
        vel=[rng.uniform(-0.5,0.5),rng.uniform(-0.5,0.5)]
        for step in range(steps):
            fx=fy=0.0; candidate=candidate_box(pad,*pos)
            repulsion=4000.0+36000.0*step/max(1,steps-1)
            for barrier in barriers:
                ox,oy=overlap(candidate,barrier)
                if ox<=0 or oy<=0: continue
                bcx=(barrier[0]+barrier[2])/2; bcy=(barrier[1]+barrier[3])/2
                if ox<oy: fx += (-1 if pos[0]<bcx else 1)*repulsion*(ox+0.02)
                else: fy += (-1 if pos[1]<bcy else 1)*repulsion*(oy+0.02)
            if targets:
                tx,ty=min(targets,key=lambda target:math.dist(pos,target)); dx,dy=tx-pos[0],ty-pos[1]
                distance=max(0.001,math.hypot(dx,dy)); pull=min(80.0,amp_weight(pad.GetNetname())*math.sqrt(distance))
                fx+=pull*dx/distance; fy+=pull*dy/distance
            dt=0.0015; vel[0]=(vel[0]+fx*dt)*0.94; vel[1]=(vel[1]+fy*dt)*0.94
            speed=max(1.0,math.hypot(*vel)); scale=min(1.0,3.0/speed); vel[0]*=scale; vel[1]*=scale
            pos[0]=min(xmax-width/2,max(xmin+width/2,pos[0]+vel[0]*dt))
            pos[1]=min(ymax-height/2,max(ymin+height/2,pos[1]+vel[1]*dt))
        c=collision(candidate_box(pad,*pos),barriers); key=(c[0],c[1],net_cost(pad,*pos,targets))
        if best is None or key<best[0]: best=(key,tuple(pos))
        if c[0]==0: return tuple(pos),"bounce"
    return best[1],None


def optimize(pad, barriers, targets, rng, trials):
    xmin,ymin,xmax,ymax=BOUNDS; box=pad.GetBoundingBox()
    width=MM(box.GetWidth())+2*CLEARANCE; height=MM(box.GetHeight())+2*CLEARANCE; best=None
    for _ in range(trials):
        pos=(rng.uniform(xmin+width/2,xmax-width/2),rng.uniform(ymin+height/2,ymax-height/2))
        c=collision(candidate_box(pad,*pos),barriers); key=(c[0],c[1],net_cost(pad,*pos,targets))
        if best is None or key<best[0]: best=(key,pos)
        if c[0]==0: return pos,"optimizer"
    return best[1],None


def main():
    parser=argparse.ArgumentParser(); parser.add_argument("input",type=Path); parser.add_argument("output",type=Path)
    parser.add_argument("--seed",type=int,default=20260902); parser.add_argument("--starts",type=int,default=48)
    parser.add_argument("--steps",type=int,default=6000); parser.add_argument("--trials",type=int,default=300000)
    args=parser.parse_args(); board=pcbnew.LoadBoard(str(args.input))
    before={fp.GetReference():(MM(fp.GetPosition().x),MM(fp.GetPosition().y),fp.GetOrientationDegrees()) for fp in board.GetFootprints() if fp.GetReference() not in {"C1130","J1103"}}
    connector=next(fp for fp in board.GetFootprints() if fp.GetReference()=="J1103")
    old_cap=next(fp for fp in board.GetFootprints() if fp.GetReference()=="C1130")
    cap_state=capture_cap(old_cap)
    new_cap=pcbnew.FootprintLoad(str(CAP_LIBRARY),CAP_NAME)
    if new_cap is None: raise SystemExit(f"Could not load {CAP_NAME}")
    courtyard_removals=collect_invalid_connector_courtyards(board)
    pads=sorted(connector.Pads(),key=lambda p:int(p.GetNumber())); excluded={id(p) for p in pads}; barriers=obstacles(board,excluded)
    rng=random.Random(args.seed); positions=[]
    for pad in pads:
        targets=net_targets(board,pad,{"J1103"}); pos,method=bounce(pad,barriers,targets,rng,args.starts,args.steps)
        if method is None: pos,method=optimize(pad,barriers,targets,rng,args.trials)
        c=collision(candidate_box(pad,*pos),barriers)
        if c[0]: raise SystemExit(f"pad {pad.GetNumber()} blocked collisions={c[0]} overlap={c[1]:.6f}")
        pad.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(pos[0]),pcbnew.FromMM(pos[1])))
        barriers.append(candidate_box(pad,*pos)); positions.append(pos)
        print(f"J1103.{pad.GetNumber()} method={method} pos=({pos[0]:.4f},{pos[1]:.4f}) errors=0",flush=True)
    after={fp.GetReference():(MM(fp.GetPosition().x),MM(fp.GetPosition().y),fp.GetOrientationDegrees()) for fp in board.GetFootprints() if fp.GetReference() not in {"C1130","J1103"}}
    if before!=after: raise SystemExit("Hand-placement preservation check failed")
    if len(set((round(x,4),round(y,4)) for x,y in positions))!=5: raise SystemExit("Five-pad independence check failed")
    cap=cap_swap(board,old_cap,cap_state,new_cap); removed=remove_collected_courtyards(courtyard_removals)
    args.output.parent.mkdir(parents=True,exist_ok=True); pcbnew.SaveBoard(str(args.output),board)
    print(f"cap=C1130 value={cap.GetValue()} footprint={cap.GetFPID().GetUniStringLibId()} courtyards_removed={removed}")
    print("hand_placement_preserved=PASS five_independent_pads=PASS")
    print(f"saved={args.output}")


if __name__=="__main__": main()
