# ROOT 3D Ray Tracer

This ROOT application traces configurable beams of light rays from point
sources through a transparent glass scene. It uses Snell's law at optical object
boundaries, reflects rays that undergo total internal reflection, and displays
the ray paths and wireframe objects in an interactive 3D ROOT canvas.

## Build and run

With ROOT installed, configure and build the project:

```sh
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/ROOT
cmake --build build
./build/raytracer
```

If ROOT's `ROOTConfig.cmake` is already in CMake's package search path, omit
`-DCMAKE_PREFIX_PATH`. Alternatively, set `ROOT_DIR` to the directory
containing `ROOTConfig.cmake`. Scene descriptions use YAML (JSON-compatible flow
syntax is also accepted). STEP imports require OpenCASCADE
development libraries (for example, `libocct-data-exchange-dev` on Debian or
Ubuntu) in addition to ROOT.

The default [scene.yaml](./scene.yaml) is loaded when no argument is given.
Pass another scene description to load it instead:

```sh
./build/raytracer path/to/scene.yaml
```

The YAML scene format configures source positions and beams, path length,
Fresnel branching controls, optional finite plane detectors, and an array of
non-overlapping optical objects. Each source's `ray_count` sets the exact number
of rays (limited by available memory), `direction` aims the center ray, and
`opening_angle_degrees` sets the full cone angle (from 0 to 180 degrees). Rays
are distributed over the cone using a deterministic spiral pattern, with the
first ray following the configured direction. Each source's
`displayed_ray_count` limits the number of rays drawn
in the geometry window, selected evenly across the beam; all branches of each
selected ray are drawn. It defaults to `ray_count`, accepts zero to hide rays,
and is capped at `ray_count`. All rays from all sources contribute to the same
detector histograms. Use a nonempty `sources` array; existing scenes with a
single `source` object are also supported, but cannot combine both keys.
An optional source `rgb` is a three-element array of integers from 0 to 255.
When specified, the source marker and its ray branches use that color.
Without `rgb`, the previous ray coloring is retained and detected light is white.
The `optics.worker_count` setting controls the number of tracing
threads: `0` (the default) uses the available hardware concurrency, and a
positive value selects an explicit worker count from 1 to 256. The terminal
shows the percentage and count of rays completed for each source; all ROOT drawing
remains on the main thread. Every optical object has a unique `name`, a
snake_case-compatible identifier (letters, digits, and underscores, starting
with a letter or underscore), refractive index, and ROOT color index. Supported shapes are spheres,
axis-aligned boxes, solid cylindrical tubes, conical frustums, and STEP meshes.
Tube and cone axes are along Z.

An object can be positioned and oriented relative to another named object:

```yaml
objects:
  - type: null
    name: pivot
    center: [2, 0, 0]
    rotation: [0, 0, 90]
  - type: sphere
    name: attached_sphere
    reference: pivot
    shift: [1, 0, 0]
    rotation: [0, 0, 10]
    radius: 0.5
    refractive_index: 1.5
    color: 800
```

The `shift` field (`offset` is an alias) is in the reference object's rotated
coordinate frame. The child's final rotation is the reference rotation plus its
own `rotation` (Euler X/Y/Z degrees). A `rotation`/`rotate` field can also be
used without a reference. `type: null` creates a pure reference object with a
name, center, and optional rotation; it has no geometry and is not ray-traced.
Object names must be unique. Unknown references and reference cycles are errors.
STEP files are tessellated with OpenCASCADE at load time and ray-traced as
triangles. For example, add this object to the `objects` array:

```yaml
type: step
name: imported_cad_lens
file: models/lens.step
center: [0, 0, 0]
mesh_deflection: 0.1
refractive_index: 1.5
color: 800
```

The STEP `file` path is resolved relative to the YAML scene file.
`mesh_deflection` is the maximum linear tessellation deflection in the same
length units as the STEP model, defaulting to `0.1`. The `center` field is a
translation applied to the imported STEP coordinates. Imported CAD surfaces
are approximated by their triangles; use a smaller deflection for higher
fidelity at the cost of more triangles and slower tracing.
The sample scenes import [demo_step_block.step](./models/demo_step_block.step).

Each detector has a center, surface normal, in-plane `u_axis`, physical width
and height, histogram bin counts, and outline color. The `u_axis` is projected
onto the detector plane and the perpendicular `v` axis is derived from the
normal. Each ray branch is absorbed by the nearest detector it hits, and its
intensity is accumulated in that detector's 2D histogram. If detectors are at
the same distance, the first in the list wins. Each outline appears in the 3D
scene, with a separate ROOT `COLZ` histogram canvas for each detector.
Set a detector's `show_color: true` to open an additional RGB image. Detected
colors mix additively, weighted by branch intensity. Image brightness is scaled
by the detector's brightest intensity bin; black means no detected light (or
an explicitly black source). The image's top corresponds to positive detector
`v`. The intensity histogram remains available, independently of this setting.
This is an RGB visualization, not a wavelength-dependent optical model.

```yaml
sources:
  - position: [0, 0, -8]
    direction: [0, 0, 1]
    rgb: [255, 0, 0]
    ray_count: 49
    displayed_ray_count: 20
    opening_angle_degrees: 60
  - position: [-5, 0, -8]
    direction: [0, 0, 1]
    rgb: [0, 0, 255]
    ray_count: 49
    displayed_ray_count: 20
    opening_angle_degrees: 60
path_length: 20
optics:
  minimum_branch_intensity: 0.01
  max_boundary_interactions: 8
  worker_count: 0
detectors:
  - name: Exit plane detector
    center: [0, 0, 8]
    normal: [0, 0, -1]
    u_axis: [1, 0, 0]
    width: 20
    height: 20
    bins_x: 100
    bins_y: 100
    color: 2
    show_color: true
  - name: Reflection detector
    center: [0, 0, -10]
    normal: [0, 0, 1]
    u_axis: [1, 0, 0]
    width: 20
    height: 20
    bins_x: 100
    bins_y: 100
    color: 4
objects:
  - type: sphere
    name: glass_sphere
    center: [0, 0, 0]
    radius: 3
    refractive_index: 1.5
    color: 800
  - type: box
    name: glass_block
    center: [5, 0, 0]
    size: [2, 3, 4]
    refractive_index: 1.52
    color: 418
  - type: tube
    name: cylindrical_lens
    center: [0, 5, 0]
    radius: 1
    height: 3
    refractive_index: 1.49
    color: 432
  - type: cone
    name: tapered_lens
    center: [-5, 0, 0]
    bottom_radius: 1.5
    top_radius: 0.5
    height: 3
    refractive_index: 1.5
    color: 800
```

Use `detectors: []` or omit detectors to disable detection. The existing
single `detector` object (or `detector: null`) is also supported, but cannot
be combined with `detectors`. Detector bin
counts must be between 1 and 1000 per axis, with at most 1,000,000 bins total.
Spheres use `radius`; boxes use full `size` along X/Y/Z; tubes use `radius` and
`height`; cones use `bottom_radius`, `top_radius`, and `height` (set either
radius to zero for a pointed end). Tubes and cones are centered on `center`,
with their bases at `center.z - height/2` and `center.z + height/2`.
Dimensions must be positive (cone radii may be zero, but not both). Objects
must not overlap or touch; overlap validation uses their bounding spheres, so
some separated shapes with overlapping bounding spheres may also be rejected.
Each source must be outside every object's bounding sphere. Each direction
vector is normalized automatically. Each ray count must be at least 1. The 3D
view can be rotated with the mouse.

Run the scene loader tests with `ctest --test-dir build --output-on-failure`.

At each boundary, the unpolarized Fresnel equations split ray power into
reflected and transmitted branches; total internal reflection sends all power
into the reflected branch. Branch line width gives a visual indication of
relative intensity. To keep the render bounded, branches below
`optics.minimum_branch_intensity` are omitted, and each path ends after
`optics.max_boundary_interactions` (1–12) boundary encounters. Detector bins
sum the intensity of every Fresnel branch that reaches the plane.
