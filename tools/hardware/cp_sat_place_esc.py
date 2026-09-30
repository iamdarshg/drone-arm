#!/usr/bin/env python3
"""Place ESC cells with CP-SAT non-overlap constraints and short-net alignment."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys
import tempfile


def solve(input_path: Path, output_path: Path) -> None:
    from ortools.sat.python import cp_model

    data = json.loads(input_path.read_text())
    result = {}
    for bin_data in data["bins"]:
        model = cp_model.CpModel()
        x_intervals, y_intervals, variables = [], [], {}
        for item in bin_data["items"]:
            x = model.NewIntVar(0, bin_data["width"] - item["w"], f'x_{item["ref"]}')
            y = model.NewIntVar(0, bin_data["height"] - item["h"], f'y_{item["ref"]}')
            xi = model.NewFixedSizeIntervalVar(x, item["w"], f'xi_{item["ref"]}')
            yi = model.NewFixedSizeIntervalVar(y, item["h"], f'yi_{item["ref"]}')
            x_intervals.append(xi); y_intervals.append(yi)
            variables[item["ref"]] = (x, y, item)
            model.AddHint(x, max(0, min(bin_data["width"] - item["w"], item["hint_x"])))
            model.AddHint(y, max(0, min(bin_data["height"] - item["h"], item["hint_y"])))
        model.AddNoOverlap2D(x_intervals, y_intervals)
        objective = []
        for ref, (x, y, item) in variables.items():
            dx = model.NewIntVar(0, bin_data["width"], f'dx_{ref}')
            dy = model.NewIntVar(0, bin_data["height"], f'dy_{ref}')
            model.AddAbsEquality(dx, x - item["hint_x"])
            model.AddAbsEquality(dy, y - item["hint_y"])
            objective.extend([dx, dy])
        for a, b in bin_data["short_edges"]:
            if a not in variables or b not in variables:
                continue
            xa, ya, ia = variables[a]; xb, yb, ib = variables[b]
            dx = model.NewIntVar(0, bin_data["width"], f'nx_{a}_{b}')
            dy = model.NewIntVar(0, bin_data["height"], f'ny_{a}_{b}')
            model.AddAbsEquality(dx, (xa + ia["w"] // 2) - (xb + ib["w"] // 2))
            model.AddAbsEquality(dy, (ya + ia["h"] // 2) - (yb + ib["h"] // 2))
            objective.extend([dx * 4, dy * 4])
        model.Minimize(sum(objective))
        solver = cp_model.CpSolver()
        solver.parameters.max_time_in_seconds = 25
        solver.parameters.num_search_workers = 8
        status = solver.Solve(model)
        if status not in (cp_model.FEASIBLE, cp_model.OPTIMAL):
            raise RuntimeError(f'CP-SAT failed for bin {bin_data["index"]}: {solver.StatusName(status)}')
        for ref, (x, y, _) in variables.items():
            result[ref] = [solver.Value(x), solver.Value(y), bin_data["index"]]
        print(f'bin={bin_data["index"]} status={solver.StatusName(status)} objective={solver.ObjectiveValue()}')
    output_path.write_text(json.dumps(result))


def place(board_path: Path, netlist: Path) -> None:
    import pcbnew
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from front_place_esc import body_bbox_mm, courtyard_bbox_mm, pad_bbox_mm
    from prepare_quilter_upload import schematic_groups

    scale = 10
    margin = 1  # 0.1 mm each side
    bins = [(0.25, 0.25, 49.5, 74.5), (50.25, 0.25, 49.5, 74.5),
            (100.25, 0.25, 49.5, 74.5), (0.25, 75.25, 49.5, 74.5),
            (50.25, 75.25, 49.5, 74.5), (100.25, 75.25, 49.5, 74.5)]
    board = pcbnew.LoadBoard(str(board_path))
    groups, _ = schematic_groups(netlist)
    fps = list(board.GetFootprints())
    allocations = {}
    for fp in fps:
        group = groups[fp.GetReference()]
        if group.startswith('motor_'):
            allocations[fp.GetReference()] = int(group.removeprefix('motor_')) - 1
        else:
            p = fp.GetPosition(); allocations[fp.GetReference()] = min(2, int((p.x / 1e6) // 50)) + (3 if p.y / 1e6 >= 75 else 0)

    members = {}
    for fp in fps:
        for pad in fp.Pads():
            if pad.GetNetCode() > 0:
                members.setdefault(pad.GetNetCode(), set()).add(fp.GetReference())
    edges = set()
    for refs in members.values():
        if 1 < len(refs) <= 6:
            ordered = sorted(refs)
            edges.update((ordered[i], ordered[i + 1]) for i in range(len(ordered) - 1))

    sources = {}
    data = {'bins': []}
    for index, (bx, by, bw, bh) in enumerate(bins):
        items = []
        refs = {fp.GetReference() for fp in fps if allocations[fp.GetReference()] == index}
        for fp in fps:
            ref = fp.GetReference()
            if ref not in refs:
                continue
            if ref.startswith(('U', 'Q')):
                box = courtyard_bbox_mm(board, fp)
            elif ref in {'L701', 'L702'} or (ref.startswith('C') and ref.endswith('30')):
                box = body_bbox_mm(board, fp)
            else:
                box = pad_bbox_mm(fp)
            sources[ref] = box
            items.append({'ref': ref, 'w': round(box.w * scale) + 2 * margin,
                          'h': round(box.h * scale) + 2 * margin,
                          'hint_x': round((box.x - bx) * scale), 'hint_y': round((box.y - by) * scale)})
        data['bins'].append({'index': index, 'x': bx, 'y': by, 'width': round(bw * scale),
                             'height': round(bh * scale), 'items': items,
                             'short_edges': [list(e) for e in edges if e[0] in refs and e[1] in refs]})

    with tempfile.TemporaryDirectory(prefix='esc-cpsat-') as temp:
        input_path, output_path = Path(temp) / 'in.json', Path(temp) / 'out.json'
        input_path.write_text(json.dumps(data))
        subprocess.run([r'C:\Program Files\Python312\python.exe', str(Path(__file__).resolve()),
                        '--solve', str(input_path), str(output_path)], check=True)
        result = json.loads(output_path.read_text())
    for ref, (x, y, index) in result.items():
        fp = board.FindFootprintByReference(ref); source = sources[ref]
        bx, by, _, _ = bins[index]
        target_x = bx + (x + margin) / scale; target_y = by + (y + margin) / scale
        p = fp.GetPosition()
        fp.SetPosition(pcbnew.VECTOR2I(p.x + round((target_x - source.x) * 1e6),
                                      p.y + round((target_y - source.y) * 1e6)))
    pcbnew.SaveBoard(str(board_path), board)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('board', type=Path, nargs='?')
    parser.add_argument('--netlist', type=Path)
    parser.add_argument('--solve', type=Path)
    parser.add_argument('output', type=Path, nargs='?')
    args = parser.parse_args()
    if args.solve:
        solve(args.solve, args.output)
    else:
        place(args.board, args.netlist)


if __name__ == '__main__':
    main()
