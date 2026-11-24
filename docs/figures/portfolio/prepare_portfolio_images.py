#!/usr/bin/env python3
"""Make web-sized copies of selected evidence figures for the README and portfolio pages.

The originals stay unchanged in their evidence folders (docs/figures/final_validation,
docs/figures/sim2real, docs/physical_deployment, docs/media). The copies here keep the original
pixel dimensions. Plots and drawings are re-encoded as an optimized 256-colour PNG palette
(no dithering), which roughly halves their size with no visible change; screenshots are
copied byte-for-byte. No content is added, removed or edited.

    python3 docs/figures/portfolio/prepare_portfolio_images.py
"""
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent

# (source relative to the repository root, output name, 'palette' or 'copy')
SELECTION = [
    ('docs/figures/final_validation/fig1_occupancy_map.png', 'occupancy_map.png', 'palette'),
    ('docs/figures/final_validation/fig2_reachable_space_coverage.png', 'reachable_space_coverage.png', 'palette'),
    ('docs/figures/final_validation/fig3_exploration_trajectory.png', 'exploration_trajectory.png', 'palette'),
    ('docs/figures/final_validation/fig4_saved_map_navigation.png', 'saved_map_navigation.png', 'palette'),
    ('docs/figures/final_validation/fig6_rviz_REPRODUCED_navigation_path.png',
     'rviz_REPRODUCED_navigation_path.png', 'copy'),
    ('docs/figures/sim2real/fig_s1_named_destinations.png', 'named_destinations.png', 'palette'),
    ('docs/figures/sim2real/fig_s3_static_obstacle.png', 'static_obstacle.png', 'palette'),
    ('docs/figures/sim2real/fig_s4_dynamic_obstacle.png', 'mid_mission_obstacle.png', 'palette'),
    ('docs/figures/sim2real/fig_s5_blocked_route.png', 'blocked_doorway.png', 'palette'),
    ('docs/physical_deployment/office_construction_drawing.png', 'office_construction_drawing.png', 'palette'),
    ('docs/media/gazebo_office_overview_2026-10-13.png', 'gazebo_office_overview.png', 'copy'),
]


def main():
    for source, name, mode in SELECTION:
        src = ROOT / source
        dst = OUT / name
        if mode == 'copy':
            dst.write_bytes(src.read_bytes())
        else:
            img = Image.open(src).convert('RGB')
            img.quantize(256, method=Image.MEDIANCUT, dither=Image.NONE).save(dst, optimize=True)
        print(f'{src.stat().st_size:>8} -> {dst.stat().st_size:>8}  {mode:7s} {name}')


if __name__ == '__main__':
    main()
