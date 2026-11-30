#!/usr/bin/env python
"""Precompute the per-position speed-limit map for the plant/plant2 PCLA agents.

The agents load ``<map>_speed_limits.npy`` from their own
``carla_garage/speed_limits/`` directory. For the RISE digital-twin maps
(e.g. BorasEkasv012) the file is not part of the PCLA Hugging Face asset set,
so it is generated here against a running CARLA server.

Usage:
    python gen_speed_limits.py [--map BorasEkasv012] [--port 2000] [--force]

Reuses the plant agent's own ``compute_speed_limits.py`` (exec'ed without its
module-level town loop) and writes the result to both the plant and plant2
directories (identical content - same map). Idempotent: skips when the file
already exists unless ``--force`` is given.

Note: maps without speed-sign landmarks (like BorasEkasv012) yield the
generator's 50 km/h minimum clamp everywhere - this is the designed fallback.
"""

import argparse
import os
import shutil

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, os.pardir, os.pardir))
AGENTS = os.path.join(REPO, "src", "rirun", "PCLA", "pcla_agents")


def main():
    ap = argparse.ArgumentParser(
        description="Generate <map>_speed_limits.npy for plant/plant2"
    )
    ap.add_argument("--map", default="BorasEkasv012", help="CARLA world/map name")
    ap.add_argument("--port", type=int, default=2000, help="CARLA server port")
    ap.add_argument(
        "--force", action="store_true", help="regenerate even if the .npy exists"
    )
    args = ap.parse_args()

    src = os.path.join(
        AGENTS, "plant", "carla_garage", "speed_limits", "compute_speed_limits.py"
    )
    code = open(src).read()
    # cut off the module-level `for map_name in [...]` loop at the bottom
    cut = code.rindex("\nfor map_name in")
    ns = {}
    exec(compile(code[:cut], src, "exec"), ns)

    dirs = [
        os.path.join(AGENTS, "plant", "carla_garage", "speed_limits"),
        os.path.join(AGENTS, "plant2", "carla_garage", "speed_limits"),
    ]
    primary = os.path.join(dirs[0], f"{args.map}_speed_limits.npy")

    if os.path.isfile(primary) and not args.force:
        print(f"[gen] exists, skipping ({primary}); use --force to regenerate")
    else:
        os.chdir(dirs[0])
        print(
            f"[gen] computing {args.map} speed limits (CARLA port {args.port}) ...",
            flush=True,
        )
        ns["compute_speed_limit_map"](args.port, args.map)
        assert os.path.isfile(primary), f"expected {primary}"
        print(f"[gen] wrote {primary}")

    for d in dirs[1:]:
        dest = os.path.join(d, f"{args.map}_speed_limits.npy")
        if os.path.isfile(dest) and not args.force:
            continue
        shutil.copyfile(primary, dest)
        print(f"[gen] copied to {dest}")
    print("[gen] speed limits done")


if __name__ == "__main__":
    main()
