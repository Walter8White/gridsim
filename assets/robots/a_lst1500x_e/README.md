# A-LST1500x-E Onshape URDF export

Source: Onshape Assembly export, generated 2026-12-08. The archive contains the URDF, OBJ meshes, MTL materials, and launch file. Keep the package structure intact when importing it into Isaac Sim.

## Initial inspection

- 13 links and 12 joints: 10 continuous and 2 prismatic.
- The robot root is `root`; the main carriage slider appears as `slider_2`.
- The export contains no `<collision>` geometry and no `<mimic>` joint for the rack-and-pinion relation.
- All referenced OBJ mesh paths resolve inside the archive.
- The sum of exported link masses is about 0.105 kg; verify masses and inertias before using the model for dynamic or motor-load simulation.

This is a visual/kinematic starting point. Add simplified collision geometry and implement or export the rack-and-pinion coupling before using contact dynamics. The photogrammetry environment should be a separate scene asset, not part of this robot URDF.
