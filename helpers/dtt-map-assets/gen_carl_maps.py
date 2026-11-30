#!/usr/bin/env python
"""Precompute the CaRL / PlanT2 bird's-eye-view maps (``<map>.h5``).

The ``carl_*`` and ``plant2_*`` PCLA agents load preprocessed BEV maps from
their own ``birds_eye_view`` directories. For the RISE digital-twin maps
(e.g. BorasEkasv012) the files are not part of the PCLA Hugging Face asset
set, so they are generated here.

Usage:
    python gen_carl_maps.py [--map BorasEkasv012] [--port 2000] [--force]

Renders against an ALREADY-RUNNING CARLA server using the agent's own
``MapImage.draw_map_image`` (pure OpenDRIVE -> cv2 rasterization: no cameras,
no world ticking, no extra GPU). The upstream
``birds_eye_view/birdview_map_opencv.py`` instead spawns its own CARLA
server, which a stock boot would lack the imported DTT map for anyway
(importing the module is safe: that launch is ``__main__``-guarded).

Writes (skipping files that already exist with the matching
``pixels_per_meter`` unless ``--force`` is given):

  carl/birds_eye_view/maps_2ppm_cv/<map>.h5                ppm=2.0 (carl_carl_*, carl_carlv11)
  carl/birds_eye_view/maps_low_res/<map>.h5                ppm=5.0 (carl_roach_*)
  plant2/carla_garage/birds_eye_view/maps_2ppm_cv/<map>.h5 ppm=2.0 (plant2_*)
"""

import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, os.pardir, os.pardir))
AGENTS = os.path.join(REPO, "src", "rirun", "PCLA", "pcla_agents")
CARL = os.path.join(AGENTS, "carl")
BEV = os.path.join(CARL, "birds_eye_view")
PLANT2_BEV = os.path.join(
    AGENTS, "plant2", "carla_garage", "birds_eye_view", "maps_2ppm_cv"
)

# The vendored package needs BOTH path entries (upstream relied on
# PYTHONPATH=$CODE_ROOT for the package import and the script dir for the
# flat `from traffic_light import ...`):
sys.path.insert(0, BEV)  # flat: traffic_light, transforms, ...
# package import: birds_eye_view.transforms (used inside traffic_light.py)
sys.path.insert(1, CARL)

import carla  # noqa: E402
import h5py  # noqa: E402
import numpy as np  # noqa: E402
from birds_eye_view import birdview_map_opencv as bvmo  # noqa: E402

# (pixels_per_meter, save dir) - mirrors rl_config.py (maps_low_res = 5 ppm)
# and the maps_2ppm_cv naming; plant2 reuses the carl 2 ppm rendering.
JOBS = [
    (2.0, os.path.join(BEV, "maps_2ppm_cv")),
    (5.0, os.path.join(BEV, "maps_low_res")),
    (2.0, PLANT2_BEV),
]
DATASETS = [
    "road",
    "shoulder",
    "parking",
    "sidewalk",
    "stopline",
    "lane_marking_all",
    "lane_marking_yellow_broken",
    "lane_marking_yellow_solid",
    "lane_marking_white_broken",
    "lane_marking_white_solid",
]


def main():
    ap = argparse.ArgumentParser(description="Generate CaRL/PlanT2 BEV maps (<map>.h5)")
    ap.add_argument("--map", default="BorasEkasv012", help="CARLA world/map name")
    ap.add_argument("--port", type=int, default=2000, help="CARLA server port")
    ap.add_argument(
        "--force", action="store_true", help="regenerate even if the .h5 exists"
    )
    args = ap.parse_args()

    client = carla.Client("localhost", args.port)
    client.set_timeout(120)
    print(f"[gen] loading world {args.map} from running CARLA ...", flush=True)
    world = client.load_world(args.map, reset_settings=False)
    opendrive = world.get_map()

    for ppm, save_dir in JOBS:
        out = os.path.join(save_dir, args.map + ".h5")
        if os.path.exists(out) and not args.force:
            with h5py.File(out, "r") as hf:
                if np.isclose(float(hf.attrs["pixels_per_meter"]), ppm):
                    print(f"[gen] skip {out} (exists, ppm={ppm})")
                    continue
        print(f"[gen] rendering {out} (ppm={ppm}) ...", flush=True)
        masks = bvmo.MapImage.draw_map_image(opendrive, ppm)
        with h5py.File(out, "w") as hf:
            hf.attrs["pixels_per_meter"] = ppm
            hf.attrs["world_offset_in_meters"] = masks["world_offset"]
            hf.attrs["width_in_meters"] = masks["width_in_meters"]
            hf.attrs["width_in_pixels"] = masks["width_in_pixels"]
            for k in DATASETS:
                hf.create_dataset(
                    k, data=masks[k], compression="gzip", compression_opts=9
                )
        print(f"[gen] wrote {out} ({os.path.getsize(out)} bytes)")
    print("[gen] carl BEV maps done")


if __name__ == "__main__":
    main()
