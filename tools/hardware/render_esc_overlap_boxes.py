#!/usr/bin/env python3
"""Render only F.Cu-plus-clearance footprint boxes and their overlaps."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import pcbnew
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bounce_place_esc


def intersects(a, b):
    return a.x < b.right and a.right > b.x and a.y < b.bottom and a.bottom > b.y


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('board', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--only-overlaps', action='store_true')
    args = parser.parse_args()
    board = pcbnew.LoadBoard(str(args.board))
    bounce_place_esc.MIN_CLEARANCE = (
        board.GetDesignSettings().GetSmallestClearanceValue() / bounce_place_esc.MM
    )
    fps = list(board.GetFootprints())
    boxes = {fp.GetReference(): bounce_place_esc.envelope(board, fp) for fp in fps}
    colliding = set()
    overlap_regions = []
    refs = sorted(boxes)
    for index, a_ref in enumerate(refs):
        a = boxes[a_ref]
        for b_ref in refs[index + 1:]:
            b = boxes[b_ref]
            if intersects(a, b):
                colliding.update((a_ref, b_ref))
                overlap_regions.append((max(a.x, b.x), max(a.y, b.y),
                                        min(a.right, b.right), min(a.bottom, b.bottom)))

    size, border = 1800, 45
    scale = (size - 2 * border) / 150.0
    image = Image.new('RGB', (size, size), '#10151c')
    draw = ImageDraw.Draw(image, 'RGBA')
    draw.rectangle((border, border, size - border, size - border),
                   fill='#182532', outline='#dce7f3', width=3)
    for ref, box in boxes.items():
        if args.only_overlaps and ref not in colliding:
            continue
        xy = (border + box.x * scale, border + box.y * scale,
              border + box.right * scale, border + box.bottom * scale)
        if ref in colliding:
            draw.rectangle(xy, fill=(255, 68, 68, 30), outline=(255, 82, 82, 220), width=2)
        else:
            draw.rectangle(xy, fill=(120, 145, 165, 18), outline=(135, 158, 177, 90), width=1)
    for x1, y1, x2, y2 in overlap_regions:
        draw.rectangle((border + x1 * scale, border + y1 * scale,
                        border + x2 * scale, border + y2 * scale),
                       fill=(255, 0, 0, 150))
    draw.text((border, 12),
              f'F.Cu + {bounce_place_esc.MIN_CLEARANCE:.3f} mm boxes | '
              f'{len(overlap_regions)} overlaps | {len(colliding)} footprints involved',
              fill='#ffffff', font=ImageFont.load_default(size=22))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    image.save(args.output)
    print(f'overlap_pairs={len(overlap_regions)} colliding_footprints={len(colliding)}')


if __name__ == '__main__':
    main()
