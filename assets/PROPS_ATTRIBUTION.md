# Sim2real dressing assets: attribution

The tabletop props, the HDRI and the PBR textures used to dress the scenes of 02 (Bevy),
04 (Unreal) and 05 (Isaac Sim) are **not stored in this repository**. `just props`
(`tools/fetch_props.py`) downloads them from the pinned URLs in `tools/props_lock.json` into
`assets/props/` (git-ignored) and converts each model to `model.glb`. Where they are placed is
defined in `common/scene.yaml` (`dressing:`); the contract is in `common/SPEC.md`.

The converted files (`model.glb`, recentred, YCB textures downscaled to 2k) are adaptations of the
originals below; the untouched originals are kept next to them in `assets/props/<id>/original/`.

## YCB Object and Model Set (CC BY 4.0)

Google 16k textured scans, `http://ycb-benchmarks.s3-website-us-east-1.amazonaws.com/data/google/<id>_google_16k.tgz`,
licensed under [Creative Commons Attribution 4.0 International (CC BY 4.0)](https://creativecommons.org/licenses/by/4.0/).
Project page: <https://www.ycbbenchmarks.com/>.

| id | object | used as |
|---|---|---|
| `003_cracker_box` | cracker box | `cracker_box` |
| `005_tomato_soup_can` | tomato soup can | `soup_can` |
| `006_mustard_bottle` | mustard bottle | `mustard` |
| `011_banana` | banana | `banana` |
| `013_apple` | apple | `apple` |
| `025_mug` | mug | `mug` |

Changes: recentred to the bottom-centre of the bounding box, converted to glTF 2.0 binary (Y-up),
roughness/metallic factors added, colour texture downscaled from 4096 to 2048 px.

Required citation:

> B. Calli, A. Walsman, A. Singh, S. Srinivasa, P. Abbeel, and A. M. Dollar,
> "Benchmarking in Manipulation Research: Using the Yale-CMU-Berkeley Object and Model Set,"
> *IEEE Robotics & Automation Magazine*, vol. 22, no. 3, pp. 36-52, Sept. 2015.
> doi:10.1109/MRA.2015.2448951

## Poly Haven (CC0 1.0)

All Poly Haven assets are released under [CC0 1.0 Universal](https://creativecommons.org/publicdomain/zero/1.0/)
(public domain; attribution not required, given here anyway). Files: the 1k glTF / 1k JPG
textures / 2k HDR from `https://dl.polyhaven.org/...`, URLs and md5 pinned in `tools/props_lock.json`.

| id | type | author(s) | source | used as |
|---|---|---|---|---|
| `potted_plant_04` | model | James Ray Cock | <https://polyhaven.com/a/potted_plant_04> | `plant` (scale 0.8) |
| `screwdrivers_02` | model | BKS | <https://polyhaven.com/a/screwdrivers_02> | `screwdrivers` |
| `university_workshop` | HDRI (2k .hdr) | Savva Zakharov | <https://polyhaven.com/a/university_workshop> | environment lighting / backdrop |
| `oak_veneer_01` | PBR texture (1k) | Jenelle van Heerden | <https://polyhaven.com/a/oak_veneer_01> | visual desk top |
| `fine_grained_wood` | PBR texture (1k) | Rob Tuytel | <https://polyhaven.com/a/fine_grained_wood> | wood grain (normal/roughness) of the red cube |

Changes to the models: packed into one `.glb` with a recentring root node; meshes and materials
are unchanged.
