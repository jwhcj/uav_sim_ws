#!/usr/bin/env python3
"""Convert a field-frame waypoint file into ego-planner (world = FAST_LIO origin = takeoff point) params.
usage: waypoints_to_ego.py <field_waypoints.yaml> <out_ego_params.yaml> <takeoff_x> <takeoff_y> <takeoff_z>"""
import sys
import yaml

src, dst = sys.argv[1], sys.argv[2]
ox, oy, oz = map(float, sys.argv[3:6])
wps = yaml.safe_load(open(src))["waypoints"]
fsm = {"waypoint_num": len(wps)}
for i, (x, y, z) in enumerate(wps):
    fsm["waypoint%d_x" % i] = float(x) - ox
    fsm["waypoint%d_y" % i] = float(y) - oy
    fsm["waypoint%d_z" % i] = float(z) - oz
yaml.safe_dump({"fsm": fsm}, open(dst, "w"), default_flow_style=False)
for i, (x, y, z) in enumerate(wps):
    print("  wp%d field(%.2f, %.2f, %.2f) -> world(%.2f, %.2f, %.2f)" % (i, x, y, z, x - ox, y - oy, z - oz))
