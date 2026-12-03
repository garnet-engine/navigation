# Garnet Navigation

`garnet-navigation` provides standalone, deterministic pathfinding and crowd
simulation for Garnet:

- **`Navigation::Grid`:** 2D A* grid with admissible Manhattan/octile heuristics,
  optional diagonals, positive movement costs, and dynamic blocked cells.
- **`Navigation::NavMeshBaker` & `NavMesh`:** slope-filtered voxel heightfield
  baking from 3D triangle soup, `agent_radius` erosion, A* corridor search +
  line-of-sight string-pulling, area cost multipliers, off-mesh links, runtime
  `DynamicObstacle` avoidance, and `.navmesh.json` persistence.
- **`Navigation::Crowd`:** multi-agent path following with automatic dynamic
  obstacle replanning and pairwise local collision avoidance.
