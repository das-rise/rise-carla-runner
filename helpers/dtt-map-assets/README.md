# DTT map assets (speed limits, CaRL/PlanT2 BEV maps)

The PCLA Hugging Face asset set (`pcla_functions/download_assets.py`) only covers
the original CARLA towns. For RISE digital-twin (DTT) maps such as
`BorasEkasv012`, the `plant*`, `carl*` and `plant2*` agents additionally need
preprocessed map assets that these scripts generate **against a running CARLA
server**:

| Script | Output (gitignored, under `src/rirun/PCLA/pcla_agents/`) | Used by |
| --- | --- | --- |
| `gen_speed_limits.py` | `plant*/carla_garage/speed_limits/<map>_speed_limits.npy` | `plant_*`, `plant2_*` |
| `gen_carl_maps.py` | `carl/birds_eye_view/maps_2ppm_cv/<map>.h5` (2 ppm), `carl/birds_eye_view/maps_low_res/<map>.h5` (5 ppm), `plant2/carla_garage/birds_eye_view/maps_2ppm_cv/<map>.h5` (2 ppm) | `carl_carl_*` / `carl_carlv11` (2 ppm), `carl_roach_*` (5 ppm), `plant2_*` (2 ppm) |

## Requirements

- A running CARLA 0.9.15 server (default port 2000) in which the map is
  imported and available as a loadable world, e.g. the container created by
  `bash docker/start-carla-docker.sh` (see the root README).
- The `rirun` conda environment (`carla`, `numpy`, `h5py` are available there).

## Usage

```bash
# with the activated `rirun` conda environment
python helpers/dtt-map-assets/gen_speed_limits.py --map BorasEkasv012
python helpers/dtt-map-assets/gen_carl_maps.py --map BorasEkasv012
```

Both scripts are idempotent — files that already exist (with a matching
`pixels_per_meter` for the `.h5` files) are skipped; pass `--force` to
regenerate. They only need the running server:

- `gen_speed_limits.py` reuses the plant agent's own
  `compute_speed_limits.py` (exec'ed without its module-level town loop) and
  writes the identical `.npy` to both the `plant` and `plant2` directories.
- `gen_carl_maps.py` reuses CaRL's `MapImage.draw_map_image` — pure
  OpenDRIVE → OpenCV rasterization (no cameras, no world ticking, no extra
  GPU). It writes the same h5 layout as the upstream
  `birds_eye_view/birdview_map_opencv.py` (attrs + gzip datasets), which that
  script cannot do directly: it spawns its own second CARLA server, which a
  stock boot would lack the imported DTT map for anyway.

## Notes

- **The world is reset:** both scripts call `client.load_world(...)`, which
  replaces the world currently loaded in the CARLA container. Run nothing
  else against that container concurrently.
- **Maps without speed-sign landmarks** (e.g. `BorasEkasv012`) produce a
  uniform 50 km/h speed-limit map — that is the generator's designed minimum
  clamp, not a bug.
- The generated files are intentionally not tracked in git
  (`src/rirun/PCLA/.gitignore`); they are local runtime assets.
