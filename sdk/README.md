# sdk/

Vendor SDK clones. They are **not committed** (gitignored). The exact commits are pinned in
[`versions.tsv`](versions.tsv) (committed). To re-create them:

```bash
scripts/fetch_sdks.sh            # shallow-clone each repo at its pinned commit
scripts/fetch_sdks.sh --record   # after deliberately updating a clone, re-pin
```

Clones are shallow (`--depth 1`), without submodules, and with Git LFS smudging disabled, so no
large model weights are pulled.

| Repo | Purpose | Runs natively on macOS arm64? |
|---|---|---|
| `unitree_sdk2_python` | Unitree DDS Python SDK (G1/H1/Go2…) | **Yes** (with local CycloneDDS 0.10.2 build) |
| `unitree_sdk2` | Unitree C++ SDK | **No**: ships Linux ELF `libunitree_sdk2.a` + `libddsc.so` only → Ubuntu container |
| `unitree_ros2` | Unitree ROS 2 msgs + examples | **No** (ROS 2 is Linux-first) → Ubuntu container |
| `unitree_mujoco` | Unitree MuJoCo sim (C++ & Python) + G1/H1/H2 MJCF | Python sim + MJCF models: **yes**. C++ sim: Linux only |
| `mujoco` | DeepMind MuJoCo source (reference/docs/examples) | Use the `mujoco` PyPI wheel; source only for reference |
| `cyclonedds` | Eclipse CycloneDDS C **0.10.2** (Unitree's version) | **Yes**: built to `.local/cyclonedds` by `scripts/build_cyclonedds.sh` |

Known quirk: `unitree_mujoco/unitree_robots/go2w/assets/terrain.{STL,stl}` collide on the
case-insensitive APFS filesystem; only one is checked out. Go2W is a quadruped and not needed here.
Another upstream quirk: `g1/scene_23dof.xml` currently loads the 29-DoF model.

Not downloaded (by design, to save disk): `mujoco_menagerie` (~640 MB), LimX and AgiBot repos,
and any policy weights. See `docs/COMPATIBILITY.md`.
