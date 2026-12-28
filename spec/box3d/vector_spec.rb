# frozen_string_literal: true

require "spec_helper"

RSpec.describe "Box3D vectors" do
  let(:world) { new_world(gravity: Vector[0, 0, 0]) }

  it "returns Vector instances that behave like vectors" do
    body = world.create_body(type: :dynamic, position: Vector[1.0, 2.0, 3.0])

    position = body.position
    expect(position).to be_a(Vector)
    expect(position).to eq(Vector[1.0, 2.0, 3.0])
    expect(position.to_a).to eq([1.0, 2.0, 3.0])
    expect(position + Vector[1.0, 1.0, 1.0]).to eq(Vector[2.0, 3.0, 4.0])
    expect(position.magnitude).to be_within(1e-6).of(Math.sqrt(14.0))
  end

  it "returns vectors from queries" do
    floor = world.create_body(type: :static)
    floor.create_box_shape(half_extents: [10, 0.5, 10])

    sphere = world.create_body(type: :dynamic, position: Vector[0, 3, 0])
    sphere.create_sphere_shape(radius: 0.5)

    hit = world.cast_ray_closest(Vector[0, 5, 0], Vector[0, -10, 0])
    expect(hit).to be_a(Box3D::RayHit)
    expect(hit.point).to be_a(Vector)
    expect(hit.normal).to be_a(Vector)
    expect_vec(hit.point, [0, 3.5, 0], tolerance: 1e-3)
    expect_vec(hit.normal, [0, 1, 0], tolerance: 1e-3)
  end

  it "returns vectors on contact hit events" do
    falling_world = new_world(gravity: Vector[0, -10, 0])
    floor = falling_world.create_body(type: :static)
    floor.create_box_shape(half_extents: [20, 0.5, 20], enable_contact_events: true, enable_hit_events: true)

    sphere = falling_world.create_body(type: :dynamic, position: Vector[0, 3, 0])
    sphere.create_sphere_shape(radius: 0.5, enable_contact_events: true, enable_hit_events: true)

    contact_hits = []
    120.times do
      falling_world.step(default_dt, 4)
      contact_hits.concat(falling_world.contact_hit_events)
    end

    expect(contact_hits).not_to be_empty
    expect(contact_hits.first.point).to be_a(Vector)
    expect(contact_hits.first.normal).to be_a(Vector)
    expect(contact_hits.first.point.size).to eq(3)
    expect(contact_hits.first.normal.size).to eq(3)
  end

  it "accepts vectors and arrays as input" do
    world.gravity = Vector[0, -9.81, 0]
    expect_vec(world.gravity, [0, -9.81, 0])
    world.gravity = [0, -1.0, 0]
    expect_vec(world.gravity, [0, -1.0, 0])

    body = world.create_body(
      type: :dynamic,
      position: Vector[1, 2, 3],
      linear_velocity: Vector[4, 5, 6]
    )
    expect_vec(body.position, [1, 2, 3])
    expect_vec(body.linear_velocity, [4, 5, 6])

    body.linear_velocity = Vector[1, 0, 0]
    expect_vec(body.linear_velocity, [1, 0, 0])

    expect_vec(body.world_point(Vector[0, 0, 1]), [1, 2, 4])
  end

  it "still returns quaternions as arrays" do
    body = world.create_body(type: :dynamic, rotation: [0, 0, 0, 1])

    expect(body.rotation).to be_an(Array)
    expect(body.rotation.size).to eq(4)
  end

  it "rejects vectors of the wrong dimension or with non-numeric components" do
    expect { world.gravity = Vector[0, -9.81] }.to raise_error(ArgumentError)
    expect { world.gravity = Vector[0, -9.81, 0, 1] }.to raise_error(ArgumentError)
    expect { world.gravity = Vector["a", "b", "c"] }.to raise_error(ArgumentError)
    expect { world.create_body(position: Vector[1, 2]) }.to raise_error(ArgumentError)
    expect { world.cast_ray_closest(Vector[0, 5], Vector[0, -10, 0]) }.to raise_error(ArgumentError)
  end
end
