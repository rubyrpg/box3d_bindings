# frozen_string_literal: true

require "spec_helper"

RSpec.describe Box3D::World do
  it "creates a valid world with the Box3D default gravity" do
    world = new_world

    expect(world).to be_valid
    expect_vec(world.gravity, [0.0, -10.0, 0.0])
  end

  it "accepts gravity at creation" do
    world = new_world(gravity: [0, -9.81, 0])

    expect_vec(world.gravity, [0, -9.81, 0])
  end

  it "updates gravity" do
    world = new_world
    world.gravity = [1, 2, 3]

    expect_vec(world.gravity, [1, 2, 3])
  end

  it "rejects malformed gravity" do
    world = new_world

    expect { world.gravity = [0, -9.81] }.to raise_error(ArgumentError)
    expect { world.gravity = "down" }.to raise_error(ArgumentError)
    expect { new_world(gravity: [0, 0]) }.to raise_error(ArgumentError)
  end

  it "rejects unknown options" do
    expect { new_world(antigravity: true) }.to raise_error(ArgumentError)
  end

  it "steps with a default of 4 sub-steps" do
    world = new_world

    expect(world.step(1.0 / 60.0)).to be_nil
    expect(world.step(1.0 / 60.0, 4)).to be_nil
  end

  it "rejects invalid step arguments" do
    world = new_world

    expect { world.step(0) }.to raise_error(ArgumentError)
    expect { world.step(-0.01) }.to raise_error(ArgumentError)
    expect { world.step(1.0 / 60.0, 0) }.to raise_error(ArgumentError)
  end

  it "destroys the world idempotently" do
    world = Box3D::World.new

    expect(world.destroy).to be_nil
    expect(world).not_to be_valid
    expect(world.destroy).to be_nil
  end

  it "raises when used after destroy" do
    world = Box3D::World.new
    world.destroy

    expect { world.step(1.0 / 60.0) }.to raise_error(Box3D::Error)
    expect { world.gravity }.to raise_error(Box3D::Error)
    expect { world.create_body }.to raise_error(Box3D::Error)
  end
end
