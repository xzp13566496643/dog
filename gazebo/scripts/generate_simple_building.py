#!/usr/bin/env python3
"""Generate a small two-storey Gazebo mapping course from box primitives.

Edit the dimensions and calls in build_boxes() to reshape the course, then run:
  python3 gazebo/scripts/generate_simple_building.py \
    gazebo/models/m20_simple_world/model.sdf
"""

import argparse
from pathlib import Path


WALL = (0.78, 0.80, 0.84, 1.0)
SECOND_FLOOR = (0.48, 0.58, 0.70, 1.0)
STAIR = (0.68, 0.50, 0.32, 1.0)
OBSTACLE = (0.70, 0.28, 0.20, 1.0)


def add_box(boxes, name, pose, size, color):
    boxes.append({"name": name, "pose": pose, "size": size, "color": color})


def build_boxes():
    boxes = []

    # First-floor outer walls: 19 m x 14 m, 2.5 m high.
    add_box(boxes, "west_wall", (-5.0, 0.0, 1.25), (0.20, 14.0, 2.5), WALL)
    add_box(boxes, "east_wall", (14.0, 0.0, 1.25), (0.20, 14.0, 2.5), WALL)
    add_box(boxes, "north_wall", (4.5, 7.0, 1.25), (19.0, 0.20, 2.5), WALL)
    add_box(boxes, "south_wall", (4.5, -7.0, 1.25), (19.0, 0.20, 2.5), WALL)

    # Interior walls have deliberate door gaps for mapping and navigation.
    add_box(boxes, "room_wall_left", (-2.0, 2.0, 1.25), (6.0, 0.20, 2.5), WALL)
    add_box(boxes, "room_wall_right", (3.0, 2.0, 1.25), (2.0, 0.20, 2.5), WALL)
    add_box(boxes, "divider_lower", (1.0, 3.0, 1.25), (0.20, 2.0, 2.5), WALL)
    add_box(boxes, "divider_upper", (1.0, 6.0, 1.25), (0.20, 2.0, 2.5), WALL)
    add_box(boxes, "short_wall", (-2.5, -2.0, 0.80), (0.20, 4.0, 1.6), WALL)

    # Fifteen climbable steps: 0.16 m rise, 0.35 m tread, 2.2 m wide.
    stair_count = 15
    stair_rise = 0.16
    stair_tread = 0.35
    stair_start_x = 1.50
    stair_y = -4.60
    for index in range(stair_count):
        height = stair_rise * (index + 1)
        x = stair_start_x + stair_tread * (index + 0.5)
        add_box(
            boxes,
            f"stair_{index + 1:02d}",
            (x, stair_y, height / 2.0),
            (stair_tread, 2.20, height),
            STAIR,
        )

    # Second-floor slab: its top is exactly 2.4 m, matching the last step.
    add_box(boxes, "second_floor", (10.325, 0.0, 2.30), (7.15, 12.0, 0.20), SECOND_FLOOR)

    # Second-floor guard walls. The west side leaves an opening at the stair top.
    add_box(boxes, "upper_east_wall", (13.80, 0.0, 3.00), (0.20, 12.0, 1.20), WALL)
    add_box(boxes, "upper_north_wall", (10.325, 5.82, 3.00), (6.95, 0.20, 1.20), WALL)
    add_box(boxes, "upper_south_wall", (10.325, -5.82, 3.00), (6.95, 0.20, 1.20), WALL)
    add_box(boxes, "upper_west_north", (6.85, 1.25, 3.00), (0.20, 9.0, 1.20), WALL)

    # Supports and asymmetric obstacles provide useful LiDAR landmarks.
    for x, y, name in (
        (7.4, 5.4, "column_nw"),
        (13.5, 5.4, "column_ne"),
        (13.5, -5.4, "column_se"),
    ):
        add_box(boxes, name, (x, y, 1.15), (0.40, 0.40, 2.30), SECOND_FLOOR)

    add_box(boxes, "obstacle_cube", (-1.0, -4.2, 0.50), (1.0, 1.0, 1.0), OBSTACLE)
    add_box(boxes, "obstacle_low", (4.5, -1.2, 0.35), (1.8, 0.8, 0.7), OBSTACLE)
    add_box(boxes, "obstacle_tall", (6.2, 4.8, 0.90), (0.8, 0.8, 1.8), OBSTACLE)
    return boxes


def surface(indent, mu):
    return f"""{indent}<surface>
{indent}  <friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction>
{indent}  <contact><ode><kp>1000000</kp><kd>1</kd></ode></contact>
{indent}</surface>"""


def write_model(path, boxes):
    lines = [
        '<?xml version="1.0"?>',
        '<sdf version="1.6">',
        '  <model name="m20_simple_world">',
        '    <static>true</static>',
        '    <link name="building_link">',
    ]
    for box in boxes:
        pose = " ".join(f"{value:.3f}" for value in box["pose"])
        size = " ".join(f"{value:.3f}" for value in box["size"])
        color = " ".join(f"{value:.2f}" for value in box["color"])
        lines.extend(
            [
                f'      <collision name="{box["name"]}_collision">',
                f'        <pose>{pose} 0 0 0</pose>',
                f'        <geometry><box><size>{size}</size></box></geometry>',
                surface("        ", 1.2 if box["name"].startswith("stair_")
                        or box["name"] == "second_floor" else 1.0),
                '      </collision>',
                f'      <visual name="{box["name"]}_visual">',
                f'        <pose>{pose} 0 0 0</pose>',
                f'        <geometry><box><size>{size}</size></box></geometry>',
                '        <material>',
                f'          <ambient>{color}</ambient>',
                f'          <diffuse>{color}</diffuse>',
                '        </material>',
                '      </visual>',
            ]
        )
    lines.extend(['    </link>', '  </model>', '</sdf>', ''])
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(lines), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    boxes = build_boxes()
    write_model(args.output, boxes)
    print(f"wrote {args.output}: {len(boxes)} box collision/visual pairs")


if __name__ == "__main__":
    main()
