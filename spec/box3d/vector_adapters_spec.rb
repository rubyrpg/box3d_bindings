# frozen_string_literal: true

require "spec_helper"
require "matrix"

RSpec.describe "Box3D vector adapters" do
  def expect_vector(value, expected, tolerance: 1e-4)
    expect(value).to be_a(Vector)
    expect_components(value, expected, tolerance: tolerance)
  end

  describe "configuration" do
    it "defaults to the :array adapter" do
      expect(Box3D.config.vector_adapter).to eq(:array)
    end

    it "yields the configuration object from configure" do
      yielded = nil
      Box3D.configure { |config| yielded = config }

      expect(yielded).to be(Box3D.config)
    end

    it "switches between the built-in adapters" do
      Box3D.configure { |config| config.vector_adapter = :matrix }
      expect(Box3D.config.vector_adapter).to eq(:matrix)

      Box3D.configure { |config| config.vector_adapter = :array }
      expect(Box3D.config.vector_adapter).to eq(:array)
    end

    it "rejects unknown adapters without changing the current adapter" do
      expect {
        Box3D.configure { |config| config.vector_adapter = :nope }
      }.to raise_error(ArgumentError, /Unknown vector adapter/)

      expect {
        Box3D.configure { |config| config.vector_adapter = "matrix" }
      }.to raise_error(ArgumentError, /Unknown vector adapter/)

      expect(Box3D.config.vector_adapter).to eq(:array)
    end
  end

  describe ":array adapter" do
    it "returns plain arrays" do
      world = new_world(gravity: [0, -9.81, 0])

      expect(world.gravity).to be_an(Array)
      expect_vec(world.gravity, [0, -9.81, 0])
    end

    it "rejects matrix Vector inputs" do
      world = new_world(gravity: [0, 0, 0])

      expect { world.gravity = Vector[0, -9.81, 0] }.to raise_error(ArgumentError, /Array/)
      expect { world.create_body(position: Vector[1, 2, 3]) }.to raise_error(ArgumentError, /Array/)
      expect { world.cast_ray_closest(Vector[0, 5, 0], Vector[0, -10, 0]) }.to raise_error(ArgumentError, /Array/)
    end
  end

  describe ":matrix adapter" do
    before do
      Box3D.configure { |config| config.vector_adapter = :matrix }
    end

    it "returns Vector instances for world and body vectors" do
      world = new_world(gravity: Vector[0, -9.81, 0])

      expect(world.gravity).to be_a(Vector)
      expect_vector(world.gravity, [0, -9.81, 0])

      body = world.create_body(
        type: :dynamic,
        position: Vector[1, 2, 3],
        linear_velocity: Vector[4, 5, 6]
      )

      expect(body.position).to be_a(Vector)
      expect_vector(body.position, [1, 2, 3])
      expect(body.position + Vector[1, 1, 1]).to eq(Vector[2.0, 3.0, 4.0])
      expect_vector(body.linear_velocity, [4, 5, 6])

      body.linear_velocity = Vector[1, 0, 0]
      expect_vector(body.linear_velocity, [1, 0, 0])
      expect_vector(body.world_point(Vector[0, 0, 1]), [1, 2, 4])
    end

    it "returns Vector instances for queries" do
      floor = new_world(gravity: Vector[0, 0, 0])
      floor.create_body(type: :static).create_box_shape(half_extents: Vector[10, 0.5, 10], center: Vector[0, 0, 0])

      hit = floor.cast_ray_closest(Vector[0, 5, 0], Vector[0, -10, 0])

      expect(hit).to be_a(Box3D::RayHit)
      expect_vector(hit.point, [0, 0.5, 0], tolerance: 1e-3)
      expect_vector(hit.normal, [0, 1, 0], tolerance: 1e-3)

      raw = floor.cast_ray_closest_raw(Vector[0, 5, 0], Vector[0, -10, 0])
      expect(raw[1]).to be_a(Vector)
      expect(raw[2]).to be_a(Vector)
    end

    it "returns Vector instances on contact hit events" do
      world = new_world(gravity: Vector[0, -10, 0])
      world.create_body(type: :static).create_box_shape(
        half_extents: Vector[20, 0.5, 20], enable_contact_events: true, enable_hit_events: true
      )
      world.create_body(type: :dynamic, position: Vector[0, 3, 0]).create_sphere_shape(
        radius: 0.5, enable_contact_events: true, enable_hit_events: true
      )

      contact_hits = []
      120.times do
        world.step(default_dt, 4)
        contact_hits.concat(world.contact_hit_events)
      end

      expect(contact_hits).not_to be_empty
      expect(contact_hits.first.point).to be_a(Vector)
      expect(contact_hits.first.normal).to be_a(Vector)
      expect(contact_hits.first.point.size).to eq(3)
      expect(contact_hits.first.normal.size).to eq(3)
    end

    it "rejects array inputs" do
      world = new_world(gravity: Vector[0, 0, 0])

      expect { world.gravity = [0, -9.81, 0] }.to raise_error(ArgumentError, /Vector/)
      expect { world.create_body(position: [1, 2, 3]) }.to raise_error(ArgumentError, /Vector/)
      expect { world.cast_ray_closest([0, 5, 0], [0, -10, 0]) }.to raise_error(ArgumentError, /Vector/)
      expect { world.create_body.create_box_shape(half_extents: [1, 1, 1]) }.to raise_error(ArgumentError, /Vector/)
    end

    it "rejects malformed Vectors" do
      world = new_world(gravity: Vector[0, 0, 0])

      expect { world.gravity = Vector[0, -9.81] }.to raise_error(ArgumentError)
      expect { world.gravity = Vector["a", "b", "c"] }.to raise_error(ArgumentError)
      expect { world.cast_ray_closest(Vector[0, 5], Vector[0, -10, 0]) }.to raise_error(ArgumentError)
    end

    it "keeps quaternions as arrays" do
      world = new_world(gravity: Vector[0, 0, 0])
      body = world.create_body(type: :dynamic, rotation: [0, 0, 0, 1])

      expect(body.rotation).to be_an(Array)
      expect(body.rotation.size).to eq(4)
    end
  end

  it "leaves previously returned values untouched when the adapter changes" do
    world = new_world(gravity: [0, -1, 0])
    array_gravity = world.gravity
    expect(array_gravity).to be_an(Array)

    Box3D.configure { |config| config.vector_adapter = :matrix }

    expect(array_gravity).to be_an(Array)
    expect(world.gravity).to be_a(Vector)
  end
end
