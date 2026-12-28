# frozen_string_literal: true

require "spec_helper"

RSpec.describe "Box3D simulation" do
  let(:world) { new_world(gravity: [0, -10, 0]) }

  it "accelerates a dynamic body under gravity" do
    body = world.create_body(type: :dynamic, position: [0, 10, 0])
    body.create_sphere_shape(radius: 0.5, density: 1.0)

    step_world(world, 60)

    expect(body.linear_velocity[1]).to be_within(0.2).of(-10.0)
    expect(body.position[1]).to be < 6.0
  end

  it "settles a dynamic sphere on a static floor" do
    floor = world.create_body(type: :static)
    floor.create_box_shape(half_extents: [20, 0.5, 20], friction: 0.6)

    sphere = world.create_body(type: :dynamic, position: [0, 4, 0])
    sphere.create_sphere_shape(radius: 0.5)

    step_world(world, 300)

    expect(sphere.position[1]).to be_within(0.05).of(1.0)
    expect(sphere.linear_velocity[1].abs).to be < 0.05
    expect(sphere.position[0]).to be_within(0.05).of(0.0)
  end

  it "restricts linear motion with motion locks" do
    body = world.create_body(
      type: :dynamic,
      linear_velocity: [5, 3, -2],
      gravity_scale: 0,
      motion_locks: { linear: [:x, :z] }
    )

    step_world(world, 60)

    expect(body.position[0]).to be_within(1e-4).of(0.0)
    expect(body.position[1]).to be_within(1e-3).of(3.0)
    expect(body.position[2]).to be_within(1e-4).of(0.0)
  end

  it "respects collision filters" do
    floor = world.create_body(type: :static)
    floor.create_box_shape(half_extents: [20, 0.5, 20], category_bits: 0b01, mask_bits: 0b01)

    sphere = world.create_body(type: :dynamic, position: [0, 3, 0])
    sphere.create_sphere_shape(radius: 0.5, category_bits: 0b10, mask_bits: 0b10)

    step_world(world, 120)

    expect(sphere.position[1]).to be < -10.0
  end

  describe "contact events" do
    it "reports contact begin and hit events when a sphere lands on a floor" do
      floor = world.create_body(type: :static)
      floor_shape = floor.create_box_shape(half_extents: [20, 0.5, 20], enable_contact_events: true, enable_hit_events: true)

      sphere = world.create_body(type: :dynamic, position: [0, 3, 0])
      sphere_shape = sphere.create_sphere_shape(radius: 0.5, enable_contact_events: true, enable_hit_events: true)

      begins = []
      hits = []
      120.times do
        world.step(default_dt, 4)
        begins.concat(world.contact_begin_events)
        hits.concat(world.contact_hit_events)
      end

      expect(begins).not_to be_empty
      begin_event = begins.first
      expect(same_shape_pair?(begin_event.shape_a, begin_event.shape_b, floor_shape, sphere_shape)).to be(true)

      expect(hits).not_to be_empty
      hit = hits.first
      expect(same_shape_pair?(hit.shape_a, hit.shape_b, floor_shape, sphere_shape)).to be(true)
      expect(hit.approach_speed).to be > 1.0
      expect(hit.point).to be_a(Vector)
      expect(hit.point.size).to eq(3)
      expect(hit.normal).to be_a(Vector)
      expect(hit.normal.size).to eq(3)
    end

    it "reports contact end events when shapes separate" do
      floor = world.create_body(type: :static)
      floor_shape = floor.create_box_shape(half_extents: [20, 0.5, 20], enable_contact_events: true)

      sphere = world.create_body(type: :dynamic, position: [0, 2, 0])
      sphere_shape = sphere.create_sphere_shape(radius: 0.5, enable_contact_events: true)

      begins = []
      120.times do
        world.step(default_dt, 4)
        begins.concat(world.contact_begin_events)
      end
      expect(begins).not_to be_empty

      # Teleporting does not wake a sleeping body; wake it so contacts are rebuilt.
      sphere.position = [0, 10, 0]
      sphere.awake = true
      world.step(default_dt, 4)

      ends = world.contact_end_events
      expect(ends.any? { |event| same_shape_pair?(event.shape_a, event.shape_b, floor_shape, sphere_shape) }).to be(true)
    end

    it "does not report contact events for shapes that have events disabled" do
      floor = world.create_body(type: :static)
      floor.create_box_shape(half_extents: [20, 0.5, 20])

      sphere = world.create_body(type: :dynamic, position: [0, 3, 0])
      sphere.create_sphere_shape(radius: 0.5)

      begins = []
      120.times do
        world.step(default_dt, 4)
        begins.concat(world.contact_begin_events)
      end

      expect(begins).to be_empty
    end
  end

  describe "sensor events" do
    it "reports sensor begin and end events without blocking motion" do
      sensor_body = world.create_body(type: :static)
      sensor_shape = sensor_body.create_box_shape(half_extents: [1, 1, 1], sensor: true, enable_sensor_events: true)

      sphere = world.create_body(
        type: :dynamic,
        position: [-3, 0, 0],
        linear_velocity: [4, 0, 0],
        gravity_scale: 0
      )
      # Box3D only reports sensor hits when both the sensor and the visitor enable sensor events.
      sphere_shape = sphere.create_sphere_shape(radius: 0.5, density: 1.0, enable_sensor_events: true)

      sensor_begins = []
      sensor_ends = []
      120.times do
        world.step(default_dt, 4)
        sensor_begins.concat(world.sensor_begin_events)
        sensor_ends.concat(world.sensor_end_events)
      end

      expect(sensor_begins.length).to eq(1)
      expect(sensor_begins.first.sensor).to eq(sensor_shape)
      expect(sensor_begins.first.visitor).to eq(sphere_shape)

      expect(sensor_ends.length).to eq(1)
      expect(sensor_ends.first.sensor).to eq(sensor_shape)
      expect(sensor_ends.first.visitor).to eq(sphere_shape)

      expect_vec(sphere.linear_velocity, [4, 0, 0], tolerance: 1e-3)
      expect(sphere.position[0]).to be_within(0.05).of(5.0)
    end
  end
end
