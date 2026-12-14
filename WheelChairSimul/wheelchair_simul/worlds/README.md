# Legacy scan-derived world

World ini arsip simulasi awal; world Tower 2 terbaru ada di [panduan utama](../../../docs/getting-started.md). Jalankan perintah dari akar repo.

`WheeChair_map.world.sdf` was generated from `map.yaml` + `map.pgm` and is a legacy WheelChairSimul world.

## Open in Gazebo

```bash
./WheelChairSimul/run-gazebo.sh
```

The world contains a ground plane, static wall collision geometry, and the Mysella KY123 robot. The robot starts at `(2.0, 0.8, 0.015)` in a free map cell with clearance from the walls. The run script adds the project's model directory to Gazebo's resource path.

## Geometry assumptions

- Map scale: 0.05 m/pixel; origin: (-2.288, -7.584, 0).
- Ground area: 33.70 × 14.90 m.
- Occupied cells are converted to 303 merged rectangular wall volumes.
- Wall height: 2.4 m, an assumed value that can be changed during regeneration.
- Small isolated occupied specks are removed, nearby laser returns are joined, and walls are thickened by about one pixel on each side. This is an approximate environment reconstructed from a 2D scan, not a measured CAD model.
- Unknown gray map cells have ground underneath them but no added collision wall. Review openings and obstacles before relying on this world for collision safety.
