# frozen_string_literal: true

require "spec_helper"

RSpec.describe "Box3D queries" do
  let(:world) { new_world(gravity: [0, 0, 0]) }

  it "finds the closest shape hit by a ray" do
    floor = world.create_body(type: :static)
    floor.create_box_shape(half_extents: [10, 0.5, 10])

    blocker = world.create_body(type: :static, position: [0, 3, 0])
    blocker_shape = blocker.create_box_shape(half_extents: [1, 0.25, 1])

    hit = world.cast_ray_closest([0, 5, 0], [0, -10, 0])

    expect(hit).to be_a(Box3D::RayHit)
    expect(hit.shape).to eq(blocker_shape)
    expect(hit.fraction).to be_within(1e-4).of(1.75 / 10.0)
    expect_vec(hit.point, [0, 3.25, 0], tolerance: 1e-3)
    expect_vec(hit.normal, [0, 1, 0], tolerance: 1e-3)
  end

  it "returns nil when nothing is hit" do
    expect(world.cast_ray_closest([0, 5, 0], [0, -10, 0])).to be_nil

    floor = world.create_body(type: :static)
    floor.create_box_shape(half_extents: [10, 0.5, 10])

    expect(world.cast_ray_closest([100, 5, 100], [0, -10, 0])).to be_nil
  end

  it "supports mask filtering" do
    floor = world.create_body(type: :static)
    floor_shape = floor.create_box_shape(half_extents: [10, 0.5, 10], category_bits: 0b10, mask_bits: 0b10)

    expect(world.cast_ray_closest([0, 5, 0], [0, -10, 0], mask_bits: 0b01)).to be_nil

    hit = world.cast_ray_closest([0, 5, 0], [0, -10, 0], mask_bits: 0b10)
    expect(hit.shape).to eq(floor_shape)
  end

  it "validates ray arguments" do
    expect { world.cast_ray_closest([0, 5], [0, -10, 0]) }.to raise_error(ArgumentError)
    expect { world.cast_ray_closest([0, 5, 0], "down") }.to raise_error(ArgumentError)
    expect { world.cast_ray_closest([0, 5, 0], [0, -10, 0], min_distance: 2) }.to raise_error(ArgumentError)
  end
end
