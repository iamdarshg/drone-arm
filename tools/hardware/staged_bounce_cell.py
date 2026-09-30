#!/usr/bin/env python3
"""Largest-first staged ESC-cell placement with bounce then optimizer fallback."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import random

import pcbnew


MM = pcbnew.ToMM
CLEARANCE = 0.30
BOUNDS = (0.6, 0.6, 49.4, 74.4)
FREE_PAD_REFS = {"J1101", "J1102", "J1103"}


@dataclass
class Rect:
    x1: float; y1: float; x2: float; y2: float

    @property
    def w(self): return self.x2 - self.x1
    @property
    def h(self): return self.y2 - self.y1
    @property
    def area(self): return self.w * self.h

    def moved(self, dx, dy): return Rect(self.x1 + dx, self.y1 + dy, self.x2 + dx, self.y2 + dy)


@dataclass
class Body:
    name: str
    item: object
    anchor: tuple[float, float]
    copper: Rect
    courtyard: Rect
    nets: list[tuple[int, float, float]]
    locked: bool


def union_rect(boxes) -> Rect:
    return Rect(min(MM(b.GetX()) for b in boxes), min(MM(b.GetY()) for b in boxes),
                max(MM(b.GetRight()) for b in boxes), max(MM(b.GetBottom()) for b in boxes))


def expanded(rect: Rect, clearance=CLEARANCE):
    return Rect(rect.x1-clearance, rect.y1-clearance, rect.x2+clearance, rect.y2+clearance)


def overlap(a: Rect, b: Rect):
    return min(a.x2,b.x2)-max(a.x1,b.x1), min(a.y2,b.y2)-max(a.y1,b.y1)


def net_amperage(name: str) -> float:
    upper = name.upper()
    if any(token in upper for token in ("PHASE", "BATP", "BATN")): return 60.0
    if any(token in upper for token in ("GH", "GL", "SH", "SL", "VSW")): return 8.0
    if any(token in upper for token in ("12V", "5V", "3V3", "VCC", "VDD")): return 2.0
    if "GND" in upper: return 3.0
    return 0.20


def make_bodies(board):
    bodies = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        # A locked connector is a rigid high-current body. Only unlocked debug
        # connectors may have their pads placed independently.
        if ref in FREE_PAD_REFS and not fp.IsLocked():
            for pad in fp.Pads():
                if not pad.IsOnLayer(pcbnew.F_Cu): continue
                p = pad.GetPosition(); anchor = (MM(p.x), MM(p.y))
                copper = expanded(union_rect([pad.GetBoundingBox()]))
                net = [(pad.GetNetCode(), 0.0, 0.0)] if pad.GetNetCode() > 0 else []
                bodies.append(Body(f"{ref}.{pad.GetNumber()}", pad, anchor, copper, copper, net, False))
            continue
        copper_boxes = [p.GetBoundingBox() for p in fp.Pads() if p.IsOnLayer(pcbnew.F_Cu)]
        copper_boxes += [g.GetBoundingBox() for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_Cu]
        if not copper_boxes: continue
        copper = expanded(union_rect(copper_boxes))
        courtyard_items = [g.GetBoundingBox() for g in fp.GraphicalItems() if g.GetLayer() == pcbnew.F_CrtYd]
        courtyard = expanded(union_rect(courtyard_items)) if courtyard_items else copper
        p = fp.GetPosition(); anchor = (MM(p.x), MM(p.y))
        nets = [(pad.GetNetCode(), MM(pad.GetPosition().x)-anchor[0], MM(pad.GetPosition().y)-anchor[1])
                for pad in fp.Pads() if pad.GetNetCode() > 0]
        bodies.append(Body(ref, fp, anchor, copper, courtyard, nets, fp.IsLocked()))
    return sorted(bodies, key=lambda body: body.copper.area, reverse=True)


def translated(body, position, rect):
    return rect.moved(position[0]-body.anchor[0], position[1]-body.anchor[1])


def errors(body, position, placed):
    moving_copper = translated(body, position, body.copper)
    count = 0; area = 0.0
    for other, other_pos in placed:
        barrier = translated(other, other_pos, other.courtyard)
        ox, oy = overlap(moving_copper, barrier)
        if ox > 0 and oy > 0:
            count += 1; area += ox*oy
    return count, area


def spring_force(board, body, position, net_points, strength):
    fx=fy=0.0
    for net, ox, oy in body.nets:
        targets = net_points.get(net, [])
        if not targets: continue
        px, py = position[0]+ox, position[1]+oy
        tx, ty = min(targets, key=lambda target: math.dist((px,py),target))
        dx,dy=tx-px,ty-py; distance=max(0.001,math.hypot(dx,dy))
        amps = net_amperage(board.FindNet(net).GetNetname())
        pull=min(180.0, strength*amps*math.sqrt(distance))
        fx += pull*dx/distance; fy += pull*dy/distance
    return fx,fy


def connection_cost(board, body, position, net_points):
    """Small ranking term: amperage-weighted residual same-net distance."""
    cost = 0.0
    for net, ox, oy in body.nets:
        targets = net_points.get(net, [])
        if not targets:
            continue
        px, py = position[0] + ox, position[1] + oy
        distance = min(math.dist((px, py), target) for target in targets)
        cost += 0.01 * net_amperage(board.FindNet(net).GetNetname()) * distance
    return cost


def bounce(board, body, placed, net_points, rng, attempts, steps, repulsion, spring):
    xmin,ymin,xmax,ymax=BOUNDS; width,height=body.copper.w,body.copper.h
    best=None
    for _ in range(attempts):
        pos=[rng.uniform(xmin+width/2,xmax-width/2),rng.uniform(ymin+height/2,ymax-height/2)]
        vel=[rng.uniform(-1,1),rng.uniform(-1,1)]
        for step in range(steps):
            fx,fy=spring_force(board,body,pos,net_points,spring)
            moving=translated(body,pos,body.copper)
            ramp=repulsion*(0.25+0.75*step/max(1,steps-1))
            for other,other_pos in placed:
                barrier=translated(other,other_pos,other.courtyard)
                ox,oy=overlap(moving,barrier)
                if ox<=0 or oy<=0: continue
                mcx=(moving.x1+moving.x2)/2; mcy=(moving.y1+moving.y2)/2
                bcx=(barrier.x1+barrier.x2)/2; bcy=(barrier.y1+barrier.y2)/2
                if ox<oy: fx += (-1 if mcx<bcx else 1)*ramp*(ox+0.05)
                else: fy += (-1 if mcy<bcy else 1)*ramp*(oy+0.05)
            dt=0.0015; vel[0]=(vel[0]+fx*dt)*0.94; vel[1]=(vel[1]+fy*dt)*0.94
            speed=max(1.0,math.hypot(*vel)); scale=min(1.0,4.0/speed)
            vel[0]*=scale; vel[1]*=scale; pos[0]+=vel[0]*dt; pos[1]+=vel[1]*dt
            pos[0]=min(xmax-width/2,max(xmin+width/2,pos[0])); pos[1]=min(ymax-height/2,max(ymin+height/2,pos[1]))
        score=errors(body,pos,placed)
        key=(score[0],score[1],connection_cost(board,body,pos,net_points))
        if best is None or key<best[0]: best=(key,tuple(pos))
        if score[0]==0: return tuple(pos),"bounce"
    return (best[1] if best else None),None


def optimize(body, placed, net_points, board, rng, trials):
    xmin,ymin,xmax,ymax=BOUNDS; width,height=body.copper.w,body.copper.h; best=None
    for _ in range(trials):
        pos=(rng.uniform(xmin+width/2,xmax-width/2),rng.uniform(ymin+height/2,ymax-height/2))
        collision=errors(body,pos,placed)
        key=(collision[0],collision[1],connection_cost(board,body,pos,net_points))
        if best is None or key<best[0]: best=(key,pos)
        if collision[0]==0: return pos,"optimizer"
    return best[1],None


def set_position(body, pos):
    body.item.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(pos[0]),pcbnew.FromMM(pos[1])))


def main():
    parser=argparse.ArgumentParser(); parser.add_argument("input",type=Path); parser.add_argument("output",type=Path)
    parser.add_argument("--isolate-prefix",type=int)
    parser.add_argument("--seed",type=int,default=20260901); parser.add_argument("--bounce-attempts",type=int,default=24)
    parser.add_argument("--steps",type=int,default=5000); parser.add_argument("--optimizer-trials",type=int,default=120000)
    parser.add_argument("--repulsion",type=float,default=250000.0); parser.add_argument("--spring",type=float,default=1.0)
    parser.add_argument("--bounds",type=float,nargs=4,metavar=("XMIN","YMIN","XMAX","YMAX"))
    parser.add_argument("--continue-offboard",action="store_true")
    args=parser.parse_args(); board=pcbnew.LoadBoard(str(args.input)); bodies=make_bodies(board)
    global BOUNDS
    if args.bounds is not None: BOUNDS=tuple(args.bounds)
    if args.isolate_prefix is not None:
        for index, body in enumerate(bodies[args.isolate_prefix:]):
            set_position(body, (180.0 + (index % 8) * 20.0, 20.0 + (index // 8) * 20.0))
        args.output.parent.mkdir(parents=True,exist_ok=True)
        pcbnew.SaveBoard(str(args.output),board)
        print(f"isolated_prefix={args.isolate_prefix} saved={args.output}")
        return
    placed=[]; net_points={}; rng=random.Random(args.seed)
    locked = [body for body in bodies if body.locked]
    movable = [body for body in bodies if not body.locked]
    for body in locked:
        pos=body.anchor; placed.append((body,pos))
        for net,ox,oy in body.nets: net_points.setdefault(net,[]).append((pos[0]+ox,pos[1]+oy))
    print(f"frozen={len(locked)} movable={len(movable)}",flush=True)
    parked=[]
    for stage,body in enumerate(movable,1):
        pos,method=bounce(board,body,placed,net_points,rng,args.bounce_attempts,args.steps,args.repulsion,args.spring)
        if method is None:
            pos,method=optimize(body,placed,net_points,board,rng,args.optimizer_trials)
        count,area=errors(body,pos,placed)
        if count:
            if args.continue_offboard:
                park=(72.0 + (len(parked) % 8) * 18.0, 8.0 + (len(parked) // 8) * 14.0)
                set_position(body,park); parked.append(body.name)
                print(f"stage={stage}/{len(movable)} body={body.name} PARKED collisions={count} overlap={area:.4f}",flush=True)
                continue
            partial = args.output.with_name(args.output.stem + f"_partial_stage{stage-1}" + args.output.suffix)
            partial.parent.mkdir(parents=True,exist_ok=True)
            pcbnew.SaveBoard(str(partial),board)
            raise SystemExit(
                f"stage={stage} body={body.name} BLOCKED collisions={count} overlap={area:.4f} "
                f"saved_partial={partial}"
            )
        set_position(body,pos); placed.append((body,pos))
        for net,ox,oy in body.nets: net_points.setdefault(net,[]).append((pos[0]+ox,pos[1]+oy))
        print(f"stage={stage}/{len(movable)} body={body.name} area={body.copper.area:.3f} method={method} errors=0",flush=True)
    args.output.parent.mkdir(parents=True,exist_ok=True); pcbnew.SaveBoard(str(args.output),board)
    print(f"saved={args.output} placed={len(movable)-len(parked)} parked={len(parked)} parked_refs={','.join(parked)}")


if __name__=="__main__": main()
