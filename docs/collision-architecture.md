# Collision architecture

This document defines extension points only. No broad-phase, polygon intersection,
CCD, contact-force generation, or solver algorithm is implemented yet.

## Simulation boundary

`World` owns pure `SimulationBody` values and publishes immutable snapshots.
Rendering assets and visual scales remain outside the physics core. A future
collision implementation is injected through `ICollisionPipeline` before the
simulation starts. It produces contact forces before integration and snapshot
publication.

```text
gravity -> polygon overlap -> contact forces -> integrate -> publish snapshot
```

Every body receives a stable `BodyId`. Collision shapes, renderer objects, and
gameplay state must refer to that ID rather than a vector address or display name.

## Pipeline responsibilities

The future collision pipeline should contain independent stages:

1. Build/update broad-phase proxies from conservative world-space AABBs.
2. Produce potentially overlapping `BodyId` pairs.
3. Run shape-specific narrow-phase tests.
4. Use continuous collision detection for fast-moving bodies.
5. Build contact points from intersecting polygons.
6. Convert penetration and relative velocity into equal/opposite body forces.
7. Return forces to `World`; only the integrator changes body state.

`World` deliberately knows none of these details.

`World` receives no surface geometry. The scene loader registers a
`CollisionSurfaceDescription` directly with the injected pipeline by `BodyId`.
Gravity remains independent from polygon storage.

The data path is now wired as follows; concrete algorithms remain TODO:

```text
Body JSON -> CollisionSurfaceDescription -> IMeshCooker
          -> CookedTriangleMesh -> ICollisionDetector -> OverlapRegion
          -> contact-force model (TODO) -> World
```

## Broad phase and loose octree

`IBroadPhase` is the replacement boundary for broad-phase strategies. The first
candidate is a loose octree because bodies are sparse in three-dimensional space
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

Narrow phase should transform candidate triangles into a common coordinate frame,
query their local trees, calculate triangle overlap, and merge the results into a
stable contact manifold. Contact normals, penetration, relative linear velocity,
and rotational surface velocity are then used to create forces or impulses.

## Continuous collision detection

At high time scales, discrete overlap tests will tunnel through terrain. Broad
phase proxies should therefore cover the swept interval. Narrow phase should find
time of impact using conservative advancement or root finding, integrate to the
impact, resolve it, and then integrate the remaining fraction of the step.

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

Configuration parsing and pipeline registration are implemented. Mesh generation,
manifold validation, acceleration structures, overlap detection, and force
generation are intentionally TODO.
