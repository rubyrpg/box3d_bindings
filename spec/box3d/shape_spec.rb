# frozen_string_literal: true

require "spec_helper"

RSpec.describe Box3D::Shape do
  let(:world) { new_world(gravity: [0, 0, 0]) }
  let(:body) { world.create_body(type: :dynamic) }

  describe "creation" do
    it "creates a sphere shape with the Box3D default material and filter" do
      shape = body.create_sphere_shape(radius: 0.5)
      all_bits = (2**64) - 1

      expect(shape.type).to eq(:sphere)
      expect(shape).to be_valid
      expect(shape.body).to eq(body)
      expect(shape.sensor?).to be(false)
      expect(shape.density).to be_within(1e-4).of(1000.0)
      expect(shape.friction).to be_within(1e-6).of(0.6)
      expect(shape.restitution).to eq(0.0)
      expect(shape.rolling_resistance).to eq(0.0)
      expect(shape.filter).to eq({ category_bits: all_bits, mask_bits: all_bits, group_index: 0 })
    end

    it "creates a sphere with material and filter options" do
      shape = body.create_sphere_shape(
        radius: 1.0,
        density: 2.5,
        friction: 0.2,
        restitution: 0.8,
        rolling_resistance: 0.05,
        category_bits: 0b10,
        mask_bits: 0b101,
        group_index: -3
      )

      expect(shape.density).to be_within(1e-4).of(2.5)
      expect(shape.friction).to be_within(1e-5).of(0.2)
      expect(shape.restitution).to be_within(1e-5).of(0.8)
      expect(shape.rolling_resistance).to be_within(1e-5).of(0.05)
      expect(shape.filter).to eq({ category_bits: 0b10, mask_bits: 0b101, group_index: -3 })
    end

    it "computes sphere mass from radius, density and center offset" do
      body.create_sphere_shape(radius: 0.5, density: 10.0)
      expected_volume = 4.0 / 3.0 * Math::PI * 0.5**3
      expect(body.mass).to be_within(1e-3).of(expected_volume * 10.0)
      expect_vec(body.local_center_of_mass, [0, 0, 0])

      other = world.create_body(type: :dynamic)
      other.create_sphere_shape(radius: 1.0, center: [2, 0, 0], density: 1.0)
      expect_vec(other.local_center_of_mass, [2, 0, 0])
    end

    it "creates a capsule shape and computes its mass" do
      shape = body.create_capsule_shape(radius: 0.25, center1: [0, -0.5, 0], center2: [0, 0.5, 0], density: 1.0)

      volume = Math::PI * 0.25**2 * 1.0 + 4.0 / 3.0 * Math::PI * 0.25**3

      expect(shape.type).to eq(:capsule)
      expect(body.mass).to be_within(1e-4).of(volume)
    end

    it "creates a box shape as a convex hull with mass from its extents" do
      shape = body.create_box_shape(half_extents: [1, 2, 3], density: 1.0)

      expect(shape.type).to eq(:hull)
      expect(body.mass).to be_within(1e-3).of(48.0)
    end

    it "creates an offset and rotated box shape" do
      quat = [0, Math.sin(Math::PI / 4), 0, Math.cos(Math::PI / 4)]
      body.create_box_shape(half_extents: [0.5, 0.5, 0.5], center: [3, 0, 0], rotation: quat, density: 1.0)

      expect(body.mass).to be_within(1e-3).of(1.0)
      expect_vec(body.local_center_of_mass, [3, 0, 0])
    end

    it "rejects invalid geometry arguments" do
      expect { body.create_sphere_shape(radius: -1) }.to raise_error(ArgumentError)
      expect { body.create_sphere_shape(radius: 0) }.to raise_error(ArgumentError)
      expect { body.create_box_shape(half_extents: [1, 0, 1]) }.to raise_error(ArgumentError)
      expect { body.create_box_shape(half_extents: [1, 1]) }.to raise_error(ArgumentError)
      expect { body.create_sphere_shape({}) }.to raise_error(ArgumentError)
      expect { body.create_sphere_shape(radius: 1.0, bounciness: 0.5) }.to raise_error(ArgumentError)
    end
  end

  describe "runtime updates" do
    let!(:shape) { body.create_box_shape(half_extents: [0.5, 0.5, 0.5], density: 1.0) }

    it "updates friction, restitution and rolling resistance" do
      shape.friction = 0.25
      expect(shape.friction).to be_within(1e-5).of(0.25)

      shape.restitution = 0.75
      expect(shape.restitution).to be_within(1e-5).of(0.75)

      shape.rolling_resistance = 0.1
      expect(shape.rolling_resistance).to be_within(1e-5).of(0.1)
    end

    it "updates density and body mass" do
      expect(body.mass).to be_within(1e-3).of(1.0)

      shape.density = 4.0

      expect(shape.density).to be_within(1e-4).of(4.0)
      expect(body.mass).to be_within(1e-3).of(4.0)
    end

    it "updates filter" do
      shape.filter = { category_bits: 0b100, mask_bits: 0b011, group_index: 2 }

      expect(shape.filter).to eq({ category_bits: 0b100, mask_bits: 0b011, group_index: 2 })
    end

    it "toggles event flags" do
      expect(shape.contact_events?).to be(false)
      expect(shape.sensor_events?).to be(false)
      expect(shape.hit_events?).to be(false)

      shape.contact_events = true
      shape.sensor_events = true
      shape.hit_events = true

      expect(shape.contact_events?).to be(true)
      expect(shape.sensor_events?).to be(true)
      expect(shape.hit_events?).to be(true)
    end

    it "creates sensors" do
      sensor = body.create_sphere_shape(radius: 1.0, sensor: true)

      expect(sensor).to be_sensor
    end

    it "destroys the shape and updates body mass" do
      shape.destroy

      expect(shape).not_to be_valid
      expect(body.shapes).to be_empty
      expect(body.mass).to eq(0.0)
      expect { shape.friction }.to raise_error(Box3D::Error)
    end

    it "destroys idempotently" do
      shape.destroy
      expect(shape.destroy).to be_nil
    end
  end
end
