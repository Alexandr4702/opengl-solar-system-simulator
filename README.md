# OpenGL Solar System Simulator

Interactive Solar System simulation built with C++17, Qt 6, OpenGL, Eigen, and
Assimp. The application simulates gravitational motion while rendering the Sun,
all eight planets, the Moon, and a CubeSat.

## Features

- Newtonian gravitational simulation with adjustable time scale up to 1,000,000x.
- The Sun, eight planets, the Moon, and a small spacecraft.
- Planet masses, radii, orbital distances, and initial velocities expressed in
  consistent simulation units.
- Hybrid shadows: a global point-light cubemap plus a high-resolution local
  directional map for spacecraft and nearby complex objects.
- Separate controls for orbital distance, celestial-body size, Sun size, and
  small-object size.
- `Overview` and `Real Scale` visualization presets.
- Camera movement with acceleration and damping.
- CPU collision meshes with swept broad-phase detection, GJK/EPA convex-hull
  contacts, restitution, friction, and impulse-based response.

## Controls

| Input | Action |
| --- | --- |
| `W` / `S` | Move forward / backward |
| `A` / `D` | Move left / right |
| `Shift` / `Space` | Move up / down |
| `Q` / `E` | Rotate around the view axis |
| Right mouse drag | Rotate the camera |
| `Reset Camera` | Restore the initial camera position |
| `Overview` | Compress distances and enlarge planets for navigation |
| `Real Scale` | Preserve the size ratio between the Sun and planets |

The sliders remain available after applying a preset, so the visualization can
be adjusted without changing the physical simulation state.

## Requirements

- CMake 3.16 or newer
- A C++17 compiler
- Qt 6 with `Widgets`, `OpenGL`, and `OpenGLWidgets`
- OpenGL
- Assimp

Eigen and GLM are included in the repository.

## Build

```powershell
cmake -S . -B build
cmake --build build
```

Resources are resolved from the configured project resource directory, so the
executable can be started from any working directory:

```powershell
./build/Qt-opengl-phys-enige.exe
```

## Simulation units

The physics core uses:

- mean Earth radius for distance;
- Earth mass for mass;
- minute for time.

Rendering scales affect only visualization. They do not change masses, physical
positions, or integration values.

## Planet models

The Venus, Mars, Jupiter, Saturn, and Uranus GLB assets come from
[NASA 3D Resources](https://science.nasa.gov/3d-resources/):

- [Venus](https://science.nasa.gov/resource/venus-3d-model/)
- [Mars](https://science.nasa.gov/resource/planet-mars-3d-model/)
- [Jupiter](https://science.nasa.gov/resource/jupiter-3d-model/)
- [Saturn](https://science.nasa.gov/resource/saturn-3d-model/)
- [Uranus](https://science.nasa.gov/resource/uranus-3d-model/)

The assets are credited to NASA Visualization Technology Applications and
Development (VTAD); the Mars model is credited to NASA/JPL-Caltech. Refer to the
[NASA media usage guidelines](https://www.nasa.gov/nasa-brand-center/images-and-media/)
when redistributing the assets.
