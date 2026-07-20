# Collision architecture

The collision pipeline is operational. It cooks CPU collision geometry from
Assimp model meshes, uses sweep-and-prune over swept AABBs, confirms contacts
with GJK/EPA over convex hulls, and converts contacts into restitution/friction
impulses that are returned to `World` as equal and opposite forces.

## Simulation boundary

`World` owns pure `SimulationBody` values and publishes immutable snapshots.
Rendering assets and visual scales remain outside the physics core. A collision
implementation is injected through `ICollisionPipeline` before the simulation
starts. It produces contact forces before integration and snapshot publication.

```text
gravity -> polygon overlap -> contact forces -> integrate -> publish snapshot
```

Every body receives a stable `BodyId`. Collision shapes, renderer objects, and
gameplay state must refer to that ID rather than a vector address or display name.

## Pipeline stages

The built-in pipeline contains independent stages:

1. Build/update broad-phase proxies from conservative world-space AABBs.
2. Produce potentially overlapping `BodyId` pairs.
3. Run GJK against the convex hull implied by each cooked mesh's vertices.
4. Use EPA to obtain penetration depth, contact witnesses, and the separating normal.
5. Sample and refine the swept interval for fast-moving candidate pairs.
6. Convert penetration and relative velocity into equal/opposite impulses.
7. Return forces to `World`; only the integrator changes body state.

`World` deliberately knows none of these details.

`World` receives no surface geometry. The scene loader registers a
`CollisionSurfaceDescription` directly with the injected pipeline by `BodyId`.
Gravity remains independent from polygon storage.

The operational data path is:

```text
Body JSON -> CollisionSurfaceDescription -> AssimpMeshCooker
          -> CookedTriangleMesh -> SweepAndPruneBroadPhase
          -> ConvexHullCollisionDetector (GJK/EPA) -> OverlapRegion
          -> restitution/friction impulse solver -> World
```

## Broad phase

The current `SweepAndPruneBroadPhase` sorts swept AABBs on the X axis and tests
the remaining axes only while intervals overlap. Swept bounds include linear
motion over the integration step. Pair ordering is deterministic by `BodyId`.

## Future loose octree option

`IBroadPhase` remains the replacement boundary for broad-phase strategies. A
loose octree may outperform sweep-and-prune in very dense asteroid fields because
bodies are sparse in three-dimensional space
and move continuously. A loose octree implementation should account for:

- a dynamically growing root or a floating origin;
- loose node bounds to avoid reinserting orbiting objects every frame;
- conservative swept AABBs for CCD;
- maximum depth and minimum cell size expressed in simulation units;
- large bodies that span many nodes;
- deterministic pair ordering by `BodyId`;
- rebuilding when accumulated updates become more expensive than reconstruction.

Solar-system scale likely requires a two-level structure: body AABBs in a scene
loose octree, then a local tree over the polygons of each candidate body. Large
static meshes may use an octree or BVH internally. The interfaces allow either
choice without changing `World`.

## Polygon surfaces

`CookedTriangleMesh` is the planned authoritative physical surface:

- immutable vertices and triangle indices in body-local coordinates;
- a conservative local AABB and bounding radius;
- a source model path and mesh name for asset traceability;
- friction and restitution.

The collision mesh may originate from the visual model, but it must be an
independent CPU asset. Rendering scales must never affect its physical geometry.
The loader may also choose a simplified collision mesh to keep the tree compact.

`SurfaceSource` accepts a model mesh, spherical height map, or planar height map.
All sources must be cooked into the same watertight triangle representation. A
planar height map needs side walls and a bottom; a spherical map needs seam and
pole welding. `IMeshCooker` owns those future operations and manifold validation.

The cooker reduces imported model vertices to an explicit Bullet convex hull,
so support mapping cost depends on hull complexity rather than render-mesh
triangle count. GJK confirms intersection and EPA returns the minimum-translation normal,
penetration depth, and interpolated witness points. Conservative bounding
spheres are used only to construct broad-phase bounds; they never produce a
contact response. Concave objects should use convex decomposition or a future
triangle/BVH detector, which can replace this implementation through
`ICollisionDetector` without changing `World` or the impulse solver.

Cooked hulls are cached by canonical model path, selected mesh, physical scale,
and cooking options. Repeated instances share the immutable hull. Rendering has
a separate per-OpenGL-context model cache, so repeated bodies also share mesh
buffers, materials, and textures while retaining independent transforms.

## Continuous collision detection

At high time scales, broad-phase proxies cover the swept interval. Candidate
pairs are sampled according to relative travel, and the first intersecting
interval is refined before EPA creates the contact. Sampling is capped to keep
cost bounded; exact conservative advancement and split-step integration remain
future refinements.

## Proposed configuration

Body configuration may contain:

```json
{
  "collision": {
    "surface": {
      "type": "sphericalHeightMap",
      "path": "../textures/EarthHeight.png",
      "baseRadius": 1.0,
      "heightScale": 0.001,
      "longitudeSamples": 2048,
      "latitudeSamples": 1024
    },
    "material": {
      "restitution": 0.1,
      "friction": 0.7
    },
    "cooking": {
      "weldTolerance": 1e-9,
      "rejectNonManifold": true,
      "rejectSelfIntersections": true
    }
  }
}
```

`modelMesh` sources are implemented. Spherical and planar height-map cooking,
topology/manifold rejection, per-triangle acceleration structures, and exact
mesh manifolds are not yet implemented; selecting those source types fails with
a descriptive error instead of silently disabling collisions.
