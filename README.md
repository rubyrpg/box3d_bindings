# box3d_bindings

Raw Ruby bindings for [Box3D](https://github.com/erincatto/box3d), Erin Catto's 3D physics engine.

This gem is a thin native extension over the Box3D C API. It exposes Box3D's own
concepts — worlds, bodies, shapes, contact/sensor events, ray casts — with as
little Ruby-side behaviour as possible, so higher-level game-engine integrations
can be built on top later. Box3D v0.1.0 is vendored in `vendor/box3d/` and
compiled from source as part of the extension.

> Box3D is pre-1.0 and its C API is still changing. This gem pins one Box3D
> release and may change its own API between minor versions.

## Building and testing

Requirements: Ruby >= 3.3.1, a C17 compiler, and `make`. On Windows, RubyInstaller's
MSYS2/UCRT toolchain provides the compiler.

```bash
bundle install
bundle exec rake compile   # build ext/box3d_native into lib/box3d_native.so
bundle exec rspec          # run the specs
bundle exec rake           # compile + specs
```

```ruby
require "box3d_bindings"
```

## Conventions

- Units are Box3D's: metres, kilograms, seconds. Gravity defaults to `[0, -10, 0]`.
- Vectors are `[x, y, z]` arrays by default. Optional `:matrix` and `:cglm` adapters
  return and accept `Vector` objects from the [matrix](https://rubygems.org/gems/matrix)
  gem or `CGLM::Vec3` objects from the
  [cglm_bindings](https://rubygems.org/gems/cglm_bindings) gem; see
  [Vector adapters](#vector-adapters).
- Quaternions are `[x, y, z, w]` arrays (Box3D's `b3Quat`: vector part first, then
  scalar) under `:array` and `:matrix`, and `CGLM::Quat` objects under `:cglm`. They are
  normalized on input.
- Body positions are the body **origin**. Linear velocity is the velocity of the
  body's centre of mass, which only differs from the origin when a body has
  offset shapes.
- Shapes have no local transform in Box3D v0.1.0. Placement is baked into the
  geometry: pass `center:` / `rotation:` to `create_box_shape`, or `center:` /
  `center1:` / `center2:` for spheres and capsules.
- Omitted shape options keep Box3D's defaults (for example density `1000.0`,
  friction `0.6`, restitution `0.0`, category and mask bits `2**64 - 1`).

## Vector adapters

Vectors can be represented by one of three built-in adapters, configured globally:

```ruby
Box3D.configure do |config|
  config.vector_adapter = :array   # default
end

Box3D.config.vector_adapter # => :array
```

| Adapter | Inputs | Outputs |
|---|---|---|
| `:array` (default) | 3-element numeric `[x, y, z]` vectors; `[x, y, z, w]` quaternions | plain arrays |
| `:matrix` | `Vector` objects from the `matrix` gem; array quaternions | `Vector` objects; array quaternions |
| `:cglm` | `CGLM::Vec3` vectors and `CGLM::Quat` quaternions from `cglm_bindings` | `CGLM::Vec3` and `CGLM::Quat` |

- Each adapter accepts only its own types: arrays are rejected under `:matrix` and
  `:cglm`, `Vector`s are rejected under `:array` and `:cglm`, and CGLM values are rejected
  under `:array` and `:matrix`. Quaternions are arrays under `:array` and `:matrix`, and
  `CGLM::Quat` under `:cglm`.
- The `:matrix` adapter requires the `matrix` gem (`require "matrix"`) and the `:cglm`
  adapter requires the `cglm_bindings` gem (`require "cglm_bindings"`); neither is a
  runtime dependency of `box3d_bindings`.
- `:cglm` values use CGLM's float32 components. Vectors and quaternions are built with
  `CGLM::Vec3` / `CGLM::Quat`, so their arithmetic and OpenGL upload helpers work directly
  on values returned by Box3D.
- Configure the adapter before creating worlds or values. Changing it affects values
  produced afterwards; values already returned keep their original type.

```ruby
require "cglm_bindings"

Box3D.configure { |config| config.vector_adapter = :cglm }

world = Box3D::World.new(gravity: CGLM::Vec3[0, -9.81, 0])
body = world.create_body(
  type: :dynamic,
  position: CGLM::Vec3[0, 4, 0],
  rotation: CGLM::Quat.from_axis_angle(CGLM::Vec3[0, 1, 0], Math::PI / 4)
)
body.position       # => CGLM::Vec3
body.rotation       # => CGLM::Quat
```

## Quick start

```ruby
require "box3d_bindings"

world = Box3D::World.new(gravity: [0, -9.81, 0])

floor = world.create_body(type: :static)
floor.create_box_shape(half_extents: [20, 0.5, 20], friction: 0.6)

crate = world.create_body(type: :dynamic, position: [0, 4, 0], name: "crate")
crate.create_box_shape(half_extents: [0.5, 0.5, 0.5], density: 1.0, restitution: 0.2)

60.times { world.step(1.0 / 60.0, 4) } # fixed step, 4 sub-steps (Box3D's recommendation)

crate.position      # => [x, y, z]
crate.linear_velocity # => [x, y, z]
crate.awake?
world.destroy
```

## API overview

### `Box3D::World`

```ruby
Box3D::World.new(gravity: [0, -10, 0], enable_sleep: true, enable_continuous: true, worker_count: 1)
world.gravity                      # => [x, y, z]
world.gravity = [0, -9.81, 0]
world.step(time_step, sub_steps = 4)
world.create_body(**options)       # => Box3D::Body
world.cast_ray_closest(origin, translation, mask_bits: ..., category_bits: ...) # => RayHit or nil
world.contact_begin_events         # => [ContactBeginEvent, ...]
world.contact_end_events           # => [ContactEndEvent, ...]
world.contact_hit_events           # => [ContactHitEvent, ...]
world.sensor_begin_events          # => [SensorBeginEvent, ...]
world.sensor_end_events            # => [SensorEndEvent, ...]
world.valid?
world.destroy                      # idempotent; also runs when the world is garbage collected
```

Event arrays describe the **most recent** `step` call. Box3D reuses the backing
memory on the next step, so consume them before stepping again. Calling these
methods before the world is destroyed raises `Box3D::Error`; destroying the world
invalidates every body and shape handle from it.

`World.new` accepts `gravity:`, `enable_sleep:`, `enable_continuous:` and
`worker_count:` (1–32); unknown keywords raise `ArgumentError`.

### `World#create_body`

All options are optional. Box3D's default body type is `:static`.

| Option | Meaning |
|---|---|
| `type:` | `:static`, `:kinematic` or `:dynamic` |
| `position:` | world position `[x, y, z]` |
| `rotation:` | world rotation quaternion `[x, y, z, w]` |
| `linear_velocity:`, `angular_velocity:` | initial velocities (m/s, rad/s) |
| `linear_damping:`, `angular_damping:` | damping coefficients |
| `gravity_scale:` | per-body gravity multiplier (0 for zero-G) |
| `sleep_threshold:` | speed threshold for sleeping |
| `enable_sleep:` | allow the body to sleep |
| `awake:` | start awake? (a body with sleeping disabled is always awake) |
| `bullet:` | enable continuous collision against dynamic/kinematic bodies |
| `enabled:` | include the body in the simulation |
| `motion_locks:` | e.g. `{ linear: [:x, :z], angular: [:y] }` |
| `name:` | debug name (string) |

### `Box3D::Body`

```ruby
body.valid?
body.destroy                       # idempotent; destroys its shapes too
body.type                          # => :static / :kinematic / :dynamic
body.type = :kinematic
body.position                      # => [x, y, z]
body.position = [1, 2, 3]    # teleport (does not wake the body)
body.rotation                      # => [x, y, z, w]
body.rotation = [0, 0, 0, 1]
body.transform                     # => [position, rotation]
body.set_transform([1, 2, 3], [0, 0, 0, 1])

body.linear_velocity               # => [x, y, z] (centre-of-mass velocity)
body.linear_velocity = [1, 0, 0]
body.angular_velocity              # => [x, y, z] radians/second (world space)
body.angular_velocity = [0, 1, 0]

body.linear_damping / body.linear_damping = 0.05
body.angular_damping / body.angular_damping = 0.05
body.gravity_scale / body.gravity_scale = 0.0

body.mass                          # => Float (computed from shape density/volume)
body.inverse_mass
body.local_center_of_mass          # => [x, y, z]
body.world_center_of_mass          # => [x, y, z]

body.awake? / body.awake = true
body.sleep_enabled? / body.sleep_enabled = false
body.sleep_threshold / body.sleep_threshold = 0.05
body.bullet? / body.bullet = true
body.enabled? / body.enabled = false
body.motion_locks                  # => { linear: [:x], angular: [] }
body.motion_locks = { linear: [:x, :z], angular: [:y] }
body.name / body.name = "crate"

body.world_point(local_point)      # => world position
body.local_point(world_point)      # => local point
body.world_vector(local_vector)    # => world vector
body.local_vector(world_vector)    # => local vector
body.world_point_velocity(world_point) # => [x, y, z]

# Forces and impulses (world space). `wake:` defaults to true.
body.apply_force(force, point)
body.apply_force_to_center(force)
body.apply_torque(torque)
body.apply_linear_impulse(impulse, point)
body.apply_linear_impulse_to_center(impulse)
body.apply_angular_impulse(impulse)

# Shapes (newest shape first, as returned by Box3D)
body.shapes                        # => [Box3D::Shape, ...]
body.create_sphere_shape(radius:, center: [0, 0, 0], **shape_options)
body.create_box_shape(half_extents:, center: [0, 0, 0], rotation: [0, 0, 0, 1], **shape_options)
body.create_capsule_shape(radius:, center1: [0, 0, 0], center2: [0, 0, 0], **shape_options)
```

Forces and torques accumulate during a step and Box3D clears them at the end of
each `step`, so call `apply_force` each frame while the force should act.
Impulses change velocity immediately. Bodies compare by handle identity (`==`,
`eql?`, `hash`), so a body obtained from `shape.body` equals the original handle.

### Shapes

All three `create_*_shape` methods accept the shared options below.

| Option | Default (Box3D) | Meaning |
|---|---|---|
| `density:` | `1000.0` | kg/m³, drives the body's mass |
| `friction:` | `0.6` | Coulomb friction |
| `restitution:` | `0.0` | bounce (0–1) |
| `rolling_resistance:` | `0.0` | rolling resistance for spheres/capsules |
| `sensor:` | `false` | sensor shapes detect overlaps but do not collide |
| `enable_sensor_events:` | `false` | emit sensor begin/end events (must be set on both sensor and visitor) |
| `enable_contact_events:` | `false` | emit contact begin/end events |
| `enable_hit_events:` | `false` | emit contact hit events above Box3D's hit speed threshold |
| `category_bits:` | `2**64 - 1` | collision category bit mask |
| `mask_bits:` | `2**64 - 1` | categories this shape collides with |
| `group_index:` | `0` | non-zero overrides mask filtering |

`create_box_shape` produces a convex hull (`shape.type == :hull`); a capsule whose
centres coincide becomes a sphere. `radius` and every `half_extents` component
must be positive.

```ruby
shape.valid?
shape.destroy(update_body_mass: true)  # idempotent
shape.type                         # => :sphere, :capsule, :hull, :mesh, :height_field, :compound
shape.body                         # => Box3D::Body
shape.sensor?
shape.density / shape.density = 2.0      # updates the body's mass
shape.friction / shape.friction = 0.8
shape.restitution / shape.restitution = 0.5
shape.rolling_resistance / shape.rolling_resistance = 0.1
shape.filter                       # => { category_bits:, mask_bits:, group_index: }
shape.filter = { mask_bits: 0b11 } # unspecified keys keep their current value
shape.contact_events? / shape.contact_events = true
shape.sensor_events? / shape.sensor_events = true
shape.hit_events? / shape.hit_events = true
```

Shapes compare by handle identity (`==`, `eql?`, `hash`), so shapes carried by
events or ray hits match the handles returned at creation. A shape handle becomes
invalid when the shape, its body, or its world is destroyed.

### Events and queries

```ruby
world.contact_begin_events # => [ContactBeginEvent(shape_a:, shape_b:), ...]
world.contact_end_events   # => [ContactEndEvent(shape_a:, shape_b:), ...]
world.contact_hit_events   # => [ContactHitEvent(shape_a:, shape_b:, point:, normal:, approach_speed:), ...]
world.sensor_begin_events  # => [SensorBeginEvent(sensor:, visitor:), ...]
world.sensor_end_events    # => [SensorEndEvent(sensor:, visitor:), ...]

hit = world.cast_ray_closest([0, 5, 0], [0, -10, 0])
hit.shape                  # => Box3D::Shape
hit.point                  # => [x, y, z]
hit.normal                 # => [x, y, z]
hit.fraction               # => 0.0..1.0 along the translation
```

Event value objects are `Data` instances. Moving a sleeping body with
`body.position=` does not wake it; set `body.awake = true` if it should resume
simulating (and so Box3D rebuilds its contacts).

## Not bound yet

The following Box3D features are not exposed by this first version: joints,
mesh / height-field / compound shapes, overlap queries and shape casts, the
character mover, debug drawing, body move/sleep events, hit-event material ids,
world tuning setters, and recording/replay. The C extension is structured so these
can be added without changing the existing API.

## License

MIT. Box3D is also MIT; see `THIRD_PARTY_NOTICES.md` and `vendor/box3d/LICENSE`.
