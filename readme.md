<img src="media/rirun.png" width="250" align="center"/>

# RISE-Carla-Runner

**RiRun** (RISE Carla Runner) is a tool for creating parametrizable driving scenarios in the [Carla](https://carla.org/) simulator from real-world automotive trajectory data. It supports multiple autonomous driving agents via the [PCLA](https://github.com/MasoudJTehrani/PCLA) framework, trajectory replay with different movement modes, and can export simulation results as `.parquet` files which can then be converted to [ASAM OSI](https://www.asam.net/standards/detail/osi/) using the [`osi-gen`](https://github.com/das-rise/osi-gen) tool.

> [!NOTE]
> This open source project is developed by [RISE Research Institutes of Sweden](https://ri.se/). See license file for open source license information.

## Table of Contents

- [Prerequisites](#prerequisites)
- [Setup](#setup)
- [Getting Carla set up in a container](#getting-carla-set-up-in-a-container)
  - [Building, starting and stopping the Carla container](#building-starting-and-stopping-the-carla-container)
  - [Running Digital Twin Tool maps](#running-digital-twin-tool-maps)
- [Example run](#example-run)
- [OmegaPrime input (`.mcap`)](#omegaprime-input-mcap)
- [Processing `.parquet` trajectories](#processing-parquet-trajectories)
- [PCLA agent route generation](#pcla-agent-route-generation)
- [PCLA addendum](#pcla-addendum)
- [Acknowledgments](#acknowledgments)

## Prerequisites

- **Python 3.8** (required — see `requires-python` in `pyproject.toml`)
- **conda** (Miniconda or Miniforge)
- **Docker** with [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html) and **NVIDIA GPU** with compatible drivers

## Setup

Optionally, first copy the example environment file and adjust it to your setup:

```bash
cp .env.example .env
```

Make sure you have `conda` installed. Then, install all required dependencies with

```bash
make rebuild
```

This will create a `conda` environment called `rirun` and install into that all required dependencies.

> [!IMPORTANT]
> Make sure that you activate the environment using `conda activate rirun` before running any experiments.

Alternatively, checkout

```bash
make help
```

for a custom installation.

## Getting Carla set up in a container

You will need a `Carla 0.9.15` server for the simulations. It is most portable to spin one up using Docker, as described in the following:

First, setup `Docker` for your user:

1. create the `docker` group:
   `sudo groupadd docker`

2. add your user to the group:
   `sudo usermod -aG docker $USER`

3. activate changes to groups:
   `newgrp docker`

4. verify you can run docker commands without `sudo`:
   `docker run hello-world`

Great! Now, we pull the `Carla` container (needs to download a few GBs of data). This is only needed for the official fallback image; if you build the [Digital Twin Tool image](#running-digital-twin-tool-maps) you can skip this:
`docker pull carlasim/carla:0.9.15`

Before running `Carla` in the container, we need to install the `nvidia-docker2` package. Follow the instructions from https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html#installation-guide.

### Building, starting and stopping the Carla container

_Build and start:_

```bash
bash docker/start-carla-docker.sh
```

To use a different runtime image (e.g. a custom build), set `CARLA_IMAGE` in `.env` to its image name.

_Stop:_

```bash
bash docker/stop-carla-docker.sh
```

### Running Digital Twin Tool maps

Maps cooked with Digital Twin Tool (DTT) crash on load with the prebuilt `carlasim/carla:0.9.15` image: the prebuilt binary ships stock Unreal Engine 4.26 distance-field code that does not support DTT-generated static meshes (see [carla-simulator/carla#8696](https://github.com/carla-simulator/carla/issues/8696)). The fix is in the CARLA-patched Unreal Engine fork (`CarlaUnreal/UnrealEngine`, branch `carla`, commit `a288ae07`), so a working image is built from source with that engine.

`docker/build-carla-docker.sh` produces a runtime-only image `carla-0.9.15:dtt-map-import` that contains **only the packaged CARLA** (server binary, engine binaries, content, Python API, `Import/`) — no Unreal Engine source, editor, or build toolchain.

**Requirements**

- Docker with [BuildKit](https://docs.docker.com/build/buildkit/) (default in modern Docker)
- ~150 GB of free disk space for the base image, ~60 GB for the packaging step
- First run only: a GitHub account that is a member of the Epic Games GitHub organization (for `CarlaUnreal/UnrealEngine`) and a token with access to that repository
- Time: hours for the engine build (phase 1), one to three hours for the package build (phase 2)

**Build:**

```bash
EPIC_USER="your-github-user" \
EPIC_PASS="your-github-token" \
bash docker/build-carla-docker.sh
```

Re-runs are fast: the base image is layer-cached, the third-party dependencies and the release tarball stay on the host in `docker/carla-build/` and `docker/carla-output/`, and no Epic credentials are needed once the base image exists. To pick up new commits of the engine `carla` branch, re-run with `--no-cache` (a cached shallow clone does not pull new commits). The image is labeled with the UE and CARLA git commits it was built from: `docker inspect --format '{{index .Config.Labels "carla_ue4_commit"}}' carla-0.9.15:dtt-map-import`.

**Start with a cooked DTT map:**

```bash
bash docker/start-carla-docker.sh path/to/cooked_map.tar.gz
```

`start-carla-docker.sh` automatically uses `carla-0.9.15:dtt-map-import` when it is present (override with `CARLA_IMAGE` in `.env`) and falls back to the official prebuilt image with a warning otherwise. The map archive is imported into the container on startup; the `[map-import] DONE` marker in the output confirms success, and you can then load the map from the Python client with, for example, `world.load_world("/Game/CustomMaps/<map_name>.<map_name>")`.

> [!NOTE]
> The CARLA source in this image is stock `0.9.15` plus the *runtime* C++ subset of the DTT patch (`docker/patches/carla-0.9.15-digital-twin.patch`), which is what makes single-level DTT maps simulatable.

> [!WARNING]
> Full compatibility is only granted for DTT maps created from an OpenDRIVE **1.4** file, not from a 1.8 file. Maps cooked from 1.8 exports can fail in two ways: 1.8-only features such as `type="virtual"` junctions crash the engine during world construction, and 1.8 exports with broken topology (undefined junction references, missing predecessor/successor links) load but leave the road graph unusable, so route planning fails even though the map is clearly navigable. Re-export the map as OpenDRIVE 1.4 before cooking if you can.

## Example run

Execute:

```bash
python src/rirun/run.py \
    15 \
    Town01 \
    --npc_trajectory_filepaths scenes/town01/npc_test_routes/vehicle1_straight.csv \
    --npc_movement teleport \
    --timestep 0.0333333333333333333 \
    --ego_agent neat_aim2ddepth \
    --ego_route_filepath scenes/town01/agent_routes/agent_turn.xml \
    --record_cameras ego_overhead
```

will use the `PCLA` agent `NEAT_AIM2DDEPTH`, primed to follow the route in agent_turn.xml, with the camera attached to the `ego_vehicle`.

Best to learn about usage of `run.py` by executing

```bash
python src/rirun/run.py --help
```

## OmegaPrime input (`.mcap`)

OmegaPrime recordings with OSI traces (e.g. from [COSMO](https://github.com/RI-SE/COSMO)) can be used as NPC trajectory input: the standalone [`omegaprime2rirun`](helpers/omegaprime2rirun/) tool converts a `.mcap` to one CSV per vehicle, which rirun then ingests like any other trajectory file.

> [!NOTE]
> The converter needs Python 3.10+ (omega-prime/betterosi) and runs in its own uv environment; the rirun conda environment (Python 3.8) is unaffected.

```bash
cd helpers/omegaprime2rirun && uv sync
uv run omegaprime2csv /path/OmegaPrime_xxx.mcap -o /tmp/omega_csvs

python src/rirun/run.py <duration> <map> -tf /tmp/omega_csvs/*.csv --npc_trajectory_offset <X> <Y>
```

CSVs are named `vehicle_{id}_{type}_{size}.csv` (size = vehicle length in m), so rirun automatically picks the closest CARLA vehicle model. Coordinates are written in the recording's geodetic frame (e.g. UTM); if the target map was cooked from the OpenDrive file embedded in the recording (e.g. DTT maps), pass `--apply-xodr-offset` to transform the CSVs into that map's local frame instead of using `--npc_trajectory_offset`. See `omegaprime2csv --help` for options.

## Processing `.parquet` trajectories

`make install` (which is run, for example, by `make rebuild`) will also install [`traj-convert`](https://github.com/das-rise/osi-gen), a python package that is used for creating `.parquet` files recording trajectories in the simulation for every simulation run. These `.parquet` files can then be exported to `OSI` files compatible with the `Omega Prime` file format used in the Synergies project.

> [!NOTE]
> The `traj_convert` *command-line utility* to convert from `.parquet` to `.osi` or `Omega Prime` requires Python 3.10+ and will not work inside the `rirun` conda environment (Python 3.8). Install it in a separate Python 3.10+ environment.

To convert a `.parquet` file to `OSI`, run the following (in a Python 3.10+ environment with `traj-convert` installed):

```bash
python -m traj_convert <<trajectory_file.parquet>> osi <<ISO_country_code>> <<version>> <<projection_string>> <<path_to_opendrive>> -o <<output_file.osi>>
```

For example:

```bash
python -m traj_convert traj.parquet osi 752 0.1.0 "" "Town01.xodr" -o output.osi
```

## PCLA agent route generation

To generate agent route `.xml` files, use the `xodr-plot` tool (installed into the `conda` environment with the project from `helpers/xodr_plot/`).
```bash
# with the activated `conda` environment
xodr-plot path/to/opendrive.xodr
# without the `conda environment`
cd helpers/xodr_plot
uv synv && uv run xodr-plot path/to/opendrive.xodr
```
Place waypoints by clicking on the map; all waypoints stay visible as numbered
markers with heading arrows and can be edited interactively: click a waypoint to
change its heading (slider in the bottom-left panel), drag it to move it,
right-click to delete it, or click on the route line to insert a waypoint
between two others. Add as many waypoints as required. Upon closing the plot
window, the entire `.xml` route is printed to `stdout` and can be copy-pasted
to some `agent-route.xml` file (with `--output <file>` it is also written
directly to that file; `--load <file>` opens an existing route for editing).

Before using a route in a simulation you can verify that it is drivable: the
`Test route` button in the plot window (or headless, `xodr-plot
path-to-opendrive.xodr --test-route route.xml`) traces the route through
CARLA's `GlobalRoutePlanner` — the same planner the PCLA agents use at
runtime — and reports per-segment success. For this the tool uses your
existing CARLA container (by default `CARLA-0.9.15`, the one created by
`bash docker/start-carla-docker.sh`; override with `--carla-container`),
starting it with `docker start` if it is stopped. Note that a test loads the
map into that container (replacing its world, exactly like the rirun flow),
and leaves the container running afterwards. Unroutable segments are flagged
so you can fix the route and test again.

## PCLA addendum

This repository vendors a full mirror of the `PCLA` [repository](https://github.com/MasoudJTehrani/PCLA) at commit `07d4d5d` (Aug 2026) under `src/rirun/PCLA/`, with a small set of RISE-specific patches on top (documented in [src/rirun/PCLA/README.md](src/rirun/PCLA/README.md#rise-addendum)).

- **Installation:** `make install` / `make rebuild` installs all PCLA dependencies and then downloads the pretrained agent weights (Hugging Face) and the large runtime assets (BEV maps, speed limits, town pickles) into `src/rirun/PCLA/pcla_agents/`. Nothing large is tracked in git. To download only a subset of the agent weights, run e.g. `conda run -n rirun bash build-scripts/install-weights.sh minddrive tfv4`.
- **DTT map assets:** the downloaded asset set only covers the original CARLA towns. For RISE digital-twin maps (e.g. `BorasEkasv012`), the preprocessed speed-limit and BEV-map assets needed by the `plant*` / `carl*` / `plant2*` agents are generated locally against a running CARLA server — see [helpers/dtt-map-assets/](helpers/dtt-map-assets/).
- **Agents:** 60 agent/seed combinations are exposed as `--ego_agent` CLI values (e.g. `tfv4_l6_0`, `minddrive_05b`, `simlingo_rirun`). See [src/rirun/PCLA/README.md](src/rirun/PCLA/README.md) for the full list and per-agent notes.
- **`simlingo_rirun`:** RISE-specific SimLingo agent that requires the `SIMLINGO_CUSTOM_PROMPT` and `SIMLINGO_USER_FLAG` environment variables.
- **Timestep:** PCLA agents step on every simulation tick and require a fresh frame from every sensor (including the 100 Hz speedometer pseudo-sensor) on each tick. Run them with `--timestep 0.0333333333333333333` (30 Hz); a timestep of `0.01` stalls the speedometer and deadlocks the agent.
- **Python 3.8 notes:** `flash-attn` is not available for Python 3.8, so the MindDrive/ORION configs fall back to standard attention (`flash_attn=False`). The `lav_*`, `tfv3_*` and `lmdrive_*` agents additionally require `torch-scatter`, and `orion_base` requires `sentencepiece` (Llama tokenizer) — all three are installed automatically by `make install` (declared in `pyproject.toml`; `torch-scatter` via a prebuilt PyG wheel whose URL must track the pinned `torch`/CUDA/Python versions).

## Acknowledgments

This software was developed as part of the [Synergies](https://synergies-ccam.eu/) project.

![Synergies-logo](media/synergies.png)

Funded by the European Union. Views and opinions expressed are however those of the author(s) only and do not necessarily reflect those of the European Union or European Climate, Infrastructure and Environment Executive Agency (CINEA). Neither the European Union nor the granting authority can be held responsible for them.
