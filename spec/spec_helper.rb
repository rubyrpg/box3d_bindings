# frozen_string_literal: true

$LOAD_PATH.unshift File.expand_path("../lib", __dir__)

require "box3d_bindings"

module Box3DSpecHelpers
  def default_dt
    1.0 / 60.0
  end

  def new_world(**options)
    world = Box3D::World.new(**options)
    (@created_worlds ||= []) << world
    world
  end

  def step_world(world, steps = 1, dt: nil, sub_steps: 4)
    dt ||= default_dt
    steps.times { world.step(dt, sub_steps) }
  end

  def expect_components(actual, expected, tolerance: 1e-4)
    expect(actual.size).to eq(expected.length)
    expected.each_with_index do |value, index|
      expect(actual[index]).to be_within(tolerance).of(value)
    end
  end

  def expect_vec(actual, expected, tolerance: 1e-4)
    expect(actual).to be_an(Array)
    expect_components(actual, expected, tolerance: tolerance)
  end

  # Quaternions q and -q describe the same rotation, so compare absolute dot product.
  def expect_quat(actual, expected, tolerance: 1e-4)
    expect(actual).to be_an(Array)
    expect(actual.length).to eq(4)
    dot = actual.zip(expected).sum { |a, b| a * b }
    expect(dot.abs).to be_within(tolerance).of(1.0)
  end

  def same_shape_pair?(first_a, first_b, second_a, second_b)
    (first_a == second_a && first_b == second_b) || (first_a == second_b && first_b == second_a)
  end
end

RSpec.configure do |config|
  config.include Box3DSpecHelpers

  config.after do
    @created_worlds&.each(&:destroy)
    @created_worlds = nil
    if Box3D.config.vector_adapter != :array
      Box3D.configure { |box3d| box3d.vector_adapter = :array }
    end
  end
end
