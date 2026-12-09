# A-LST1500x-E Onshape URDF export

Source: Onshape Assembly export, generated 2026-12-08. The archive contains the URDF, OBJ meshes, MTL materials, and launch file. Keep the package structure intact when importing it into Isaac Sim.

## Initial inspection

- 13 links and 12 joints: 10 continuous and 2 prismatic.
- The robot root is `root`; the main carriage slider appears as `slider_2`.
- The export contains no `<collision>` geometry and no `<mimic>` joint for the rack-and-pinion relation.
- All referenced OBJ mesh paths resolve inside the archive.
- The sum of exported link masses is about 0.105 kg; verify masses and inertias before using the model for dynamic or motor-load simulation.

## Run in Isaac Sim

Install Isaac Sim separately, then point `ISAAC_SIM_DIR` to its installation directory (the directory containing `python.sh`):

```bash
ISAAC_SIM_DIR="$HOME/.local/share/ov/pkg/isaac-sim" \
  ./scripts/isaac/run_a_lst1500x_e.sh
```

The scene launcher expects an already-extracted URDF package under `.isaac_sim/robots/a_lst1500x_e/`. It does not unzip the Onshape archive. On its first run it converts that URDF to USD, creates convex-hull collision shapes from the visual meshes, adds a collidable floor and Z-down gravity (9.81 m/s²), then saves the scene. Later runs open the cached scene USD. Set `REBUILD_SCENE=1` to rebuild it after changing the URDF. Generated files stay out of Git.

If the prepared URDF is missing, run `python3 scripts/isaac/prepare_a_lst1500x_e.py` once to extract the tracked archive and prepare the simulation mass estimate; this is a separate preparation step and is not called by the scene launcher. Set `TARGET_MASS_KG=15` or `TARGET_MASS_KG=20` before that command to choose another total (default: 17.5 kg).

The mass adjustment preserves the exported mass proportions, centers of mass, and inertia shapes by scaling each link's mass and inertia tensor by the same factor. It is only a placeholder until each link's real mass properties are known. The original ZIP is left unchanged.

The source URDF has no collision shapes and no mimic/coupling joint for the rack-and-pinion relation. The launcher generates approximate convex-hull colliders, but the rack coupling and measured per-link masses/inertias still need to be authored before contact or motor-load results are physically meaningful. Keep the photogrammetry environment as a separate scene asset.

## Mass properties

For a design or bill of materials that should represent the real machine, assign the correct material/density to each part in Onshape and verify the assembly mass properties there. Use measured per-link mass, center of mass, and inertia values as the simulation source of truth. If the Onshape CAD is only geometry or should retain its current material metadata, maintain those values as simulation overrides in URDF/USD instead of editing the source export. A total assembly mass override alone is not enough for accurate robot dynamics.

## Machine prerequisites

The Isaac Sim runtime detected on this machine is `/home/emilien/isaacsim/_build/linux-x86_64/release`. If it is elsewhere, set `ISAAC_SIM_DIR` to the directory containing `python.sh`.
