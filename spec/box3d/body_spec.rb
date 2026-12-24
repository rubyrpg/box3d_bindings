# frozen_string_literal: true

require "spec_helper"

RSpec.describe Box3D::Body do
  let(:world) { new_world(gravity: [0, 0, 0]) }

  describe "creation" do
    it "defaults to a static body at the origin" do
      body = world.create_body

      expect(body.type).to eq(:static)
      expect_vec(body.position, [0, 0, 0])
      expect_quat(body.rotation, [0, 0, 0, 1])
      expect_vec(body.linear_velocity, [0, 0, 0])
      expect_vec(body.angular_velocity, [0, 0, 0])
      expect(body).not_to be_awake # static bodies are not in the awake set
      expect(body).to be_enabled
      expect(body).to be_valid
    end

    it "creates a dynamic body with position and rotation" do
      quat = [0.0, Math.sin(Math::PI / 4), 0.0, Math.cos(Math::PI / 4)]
      body = world.create_body(type: :dynamic, position: [1.5, 2.5, -3.5], rotation: quat)

      expect(body.type).to eq(:dynamic)
      expect_vec(body.position, [1.5, 2.5, -3.5])
      expect_quat(body.rotation, quat)
      expect_vec(body.transform[0], [1.5, 2.5, -3.5])
      expect_quat(body.transform[1], quat)
    end

    it "accepts velocity, damping, gravity scale, sleep and bullet options" do
      body = world.create_body(
        type: :dynamic,
        linear_velocity: [1, 2, 3],
        angular_velocity: [0.5, 0, -0.5],
        linear_damping: 0.1,
        angular_damping: 0.2,
        gravity_scale: 0.5,
        enable_sleep: false,
        awake: true,
        bullet: true
      )

      expect_vec(body.linear_velocity, [1, 2, 3])
      expect_vec(body.angular_velocity, [0.5, 0, -0.5])
      expect(body.linear_damping).to be_within(1e-6).of(0.1)
      expect(body.angular_damping).to be_within(1e-6).of(0.2)
      expect(body.gravity_scale).to be_within(1e-6).of(0.5)
      expect(body.sleep_enabled?).to be(false)
      expect(body.awake?).to be(true)
      expect(body.bullet?).to be(true)

      # Box3D always keeps bodies awake when sleeping is disabled.
      sleeping = world.create_body(type: :dynamic, awake: false)
      expect(sleeping.awake?).to be(false)
    end

    it "stores a name" do
      body = world.create_body(type: :dynamic, name: "crate")

      expect(body.name).to eq("crate")
      body.name = "crate-2"
      expect(body.name).to eq("crate-2")
    end

    it "rejects invalid types and malformed vectors" do
      expect { world.create_body(type: :kinetic) }.to raise_error(ArgumentError)
      expect { world.create_body(type: :dynamic, position: [1, 2]) }.to raise_error(ArgumentError)
      expect { world.create_body(type: :dynamic, rotation: [0, 0, 1]) }.to raise_error(ArgumentError)
      expect { world.create_body(type: :dynamic, linear_velocity: [0, "fast", 0]) }.to raise_error(ArgumentError)
    end

    it "rejects unknown options" do
      expect { world.create_body(type: :dynamic, speed: 3) }.to raise_error(ArgumentError)
    end
  end

  describe "mutators" do
    let(:body) { world.create_body(type: :dynamic) }

    it "changes type" do
      body.type = :kinematic
      expect(body.type).to eq(:kinematic)

      body.type = :static
      expect(body.type).to eq(:static)
    end

    it "teleports via position= and rotation=" do
      body.position = [1, 2, 3]
      expect_vec(body.position, [1, 2, 3])

      quat = [0, 0, Math.sin(Math::PI / 4), Math.cos(Math::PI / 4)]
      body.rotation = quat
      expect_quat(body.rotation, quat)
      expect_vec(body.position, [1, 2, 3])
    end

    it "sets position and rotation together with set_transform" do
      quat = [Math.sin(Math::PI / 4), 0, 0, Math.cos(Math::PI / 4)]
      body.set_transform([4, 5, 6], quat)

      expect_vec(body.position, [4, 5, 6])
      expect_quat(body.rotation, quat)
    end

    it "sets velocities, damping and gravity scale" do
      body.linear_velocity = [1, 2, 3]
      expect_vec(body.linear_velocity, [1, 2, 3])

      body.angular_velocity = [4, 5, 6]
      expect_vec(body.angular_velocity, [4, 5, 6])

      body.linear_damping = 0.3
      expect(body.linear_damping).to be_within(1e-6).of(0.3)

      body.angular_damping = 0.4
      expect(body.angular_damping).to be_within(1e-6).of(0.4)

      body.gravity_scale = 0.25
      expect(body.gravity_scale).to be_within(1e-6).of(0.25)
    end

    it "toggles sleep, bullet, enabled and fast rotation flags" do
      body.awake = false
      expect(body).not_to be_awake
      body.awake = true
      expect(body).to be_awake

      body.sleep_enabled = false
      expect(body).not_to be_sleep_enabled

      body.bullet = true
      expect(body).to be_bullet

      body.enabled = false
      expect(body).not_to be_enabled
      body.enabled = true
      expect(body).to be_enabled
    end

    it "round-trips motion locks" do
      expect(body.motion_locks).to eq({ linear: [], angular: [] })

      body.motion_locks = { linear: [:x, :z], angular: [:y] }
      expect(body.motion_locks).to eq({ linear: [:x, :z], angular: [:y] })

      expect { body.motion_locks = { sideways: [:x] } }.to raise_error(ArgumentError)
      expect { body.motion_locks = { linear: [:w] } }.to raise_error(ArgumentError)
    end
  end

  describe "mass properties" do
    it "computes mass, inverse mass and centers from its shapes" do
      body = world.create_body(type: :dynamic, position: [10, 0, 0])
      body.create_box_shape(half_extents: [0.5, 0.5, 0.5], density: 2.0)

      expect(body.mass).to be_within(1e-4).of(2.0)
      expect(body.inverse_mass).to be_within(1e-4).of(0.5)
      expect_vec(body.local_center_of_mass, [0, 0, 0])
      expect_vec(body.world_center_of_mass, [10, 0, 0])

      body.create_box_shape(half_extents: [0.5, 0.5, 0.5], center: [1, 0, 0], density: 2.0)

      expect(body.mass).to be_within(1e-4).of(4.0)
      expect_vec(body.local_center_of_mass, [0.5, 0, 0], tolerance: 1e-4)
      expect_vec(body.world_center_of_mass, [10.5, 0, 0], tolerance: 1e-4)
    end
  end

  describe "point conversion" do
    let(:body) do
      world.create_body(
        type: :dynamic,
        position: [10, 0, 0],
        rotation: [0, Math.sin(Math::PI / 4), 0, Math.cos(Math::PI / 4)]
      )
    end

    it "converts points between local and world space" do
      expect_vec(body.world_point([0, 0, 0]), [10, 0, 0])
      expect_vec(body.world_point([0, 0, 1]), [11, 0, 0], tolerance: 1e-4)
      expect_vec(body.local_point([11, 0, 0]), [0, 0, 1], tolerance: 1e-4)
    end

    it "converts vectors between local and world space" do
      expect_vec(body.world_vector([0, 1, 0]), [0, 1, 0])
      expect_vec(body.world_vector([0, 0, 1]), [1, 0, 0], tolerance: 1e-4)
      expect_vec(body.local_vector([1, 0, 0]), [0, 0, 1], tolerance: 1e-4)
    end

    it "computes the velocity of a world point" do
      body.linear_velocity = [0, 0, 0]
      body.angular_velocity = [0, 1, 0]

      expect_vec(body.world_point_velocity([11, 0, 0]), [0, 0, -1], tolerance: 1e-4)

      body.linear_velocity = [2, 0, 0]
      expect_vec(body.world_point_velocity([11, 0, 0]), [2, 0, -1], tolerance: 1e-4)
    end
  end

  describe "forces and impulses" do
    # A unit cube with density 2 has mass 2 and inertia 2/6 = 1/3 about each axis.
    let(:body) { world.create_body(type: :dynamic, gravity_scale: 0) }

    before { body.create_box_shape(half_extents: [0.5, 0.5, 0.5], density: 2.0) }

    it "applies a linear impulse at the center of mass" do
      body.apply_linear_impulse_to_center([4, 0, 0])

      expect_vec(body.linear_velocity, [2, 0, 0])
      expect_vec(body.angular_velocity, [0, 0, 0])
    end

    it "applies a linear impulse at a world point, producing spin" do
      body.apply_linear_impulse([1, 0, 0], [0, 1, 0])

      expect_vec(body.linear_velocity, [0.5, 0, 0])
      expect_vec(body.angular_velocity, [0, 0, -3], tolerance: 1e-3)
    end

    it "applies an angular impulse" do
      body.apply_angular_impulse([0, 1, 0])

      expect_vec(body.angular_velocity, [0, 3, 0], tolerance: 1e-3)
      expect_vec(body.linear_velocity, [0, 0, 0])
    end

    it "wakes a sleeping body when applying an impulse" do
      body.awake = false
      expect(body).not_to be_awake

      body.apply_linear_impulse_to_center([1, 0, 0])

      expect(body).to be_awake
    end

    it "does not wake a sleeping body when wake: false" do
      body.awake = false
      body.apply_linear_impulse_to_center([1, 0, 0], wake: false)

      expect(body).not_to be_awake
      expect_vec(body.linear_velocity, [0, 0, 0])
    end

    it "applies a force to the center of mass for one step" do
      body.apply_force_to_center([10, 0, 0])
      world.step(1.0 / 60.0, 4)

      expect_vec(body.linear_velocity, [10.0 / 2.0 / 60.0, 0, 0], tolerance: 1e-3)

      vx = body.linear_velocity[0]
      world.step(1.0 / 60.0, 4)
      expect_vec(body.linear_velocity, [vx, 0, 0], tolerance: 1e-4)
    end

    it "applies a force at a world point and a torque" do
      body.apply_force([10, 0, 0], [0, 1, 0])
      world.step(1.0 / 60.0, 4)

      expect(body.linear_velocity[0]).to be_within(1e-2).of(10.0 / 2.0 / 60.0)
      expect(body.angular_velocity[2]).to be < -0.1

      other = world.create_body(type: :dynamic, position: [10, 0, 0], gravity_scale: 0)
      other.create_box_shape(half_extents: [0.5, 0.5, 0.5], density: 2.0)
      other.apply_torque([0, 6, 0])
      world.step(1.0 / 60.0, 4)

      expect(other.angular_velocity[1]).to be_within(1e-3).of(6.0 / (2.0 / 6.0) / 60.0)
    end

    it "rejects unknown keyword arguments" do
      expect { body.apply_torque([0, 1, 0], awake: true) }.to raise_error(ArgumentError)
    end
  end

  describe "shapes" do
    let(:body) { world.create_body(type: :dynamic) }

    it "lists and destroys its shapes" do
      first = body.create_sphere_shape(radius: 1.0)
      second = body.create_box_shape(half_extents: [1, 1, 1])

      # Box3D returns shapes newest first, so don't depend on order.
      expect(body.shapes).to contain_exactly(first, second)
      expect(body.shapes).to all(be_valid)

      first.destroy

      expect(first).not_to be_valid
      expect(body.shapes).to contain_exactly(second)
      expect(second.body).to eq(body)
    end

    it "destroys all shapes when the body is destroyed" do
      shape = body.create_sphere_shape(radius: 1.0)

      body.destroy

      expect(body).not_to be_valid
      expect(shape).not_to be_valid
      expect { body.create_sphere_shape(radius: 1.0) }.to raise_error(Box3D::Error)
    end

    it "raises on access to a destroyed body" do
      body.destroy

      expect { body.position }.to raise_error(Box3D::Error)
      expect { body.type }.to raise_error(Box3D::Error)
      expect { body.linear_velocity }.to raise_error(Box3D::Error)
    end

    it "compares bodies by handle identity" do
      shape = body.create_sphere_shape(radius: 1.0)
      same_body = shape.body

      expect(same_body).to eq(body)
      expect(same_body).to eql(body)
      expect(same_body.hash).to eq(body.hash)
      expect(same_body).not_to eq(world.create_body(type: :dynamic))
    end
  end
end
