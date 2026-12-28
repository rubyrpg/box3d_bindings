# frozen_string_literal: true

require_relative "lib/box3d_bindings/version"

Gem::Specification.new do |spec|
  spec.name          = "box3d_bindings"
  spec.version       = Box3D::VERSION
  spec.authors       = ["Max Hatfull"]
  spec.email         = ["max.hatfull@gmail.com"]
  spec.summary       = "Ruby bindings for the Box3D physics engine"
  spec.description   = "A native extension exposing the raw Box3D C API to Ruby"
  spec.files         = Dir[
    "ext/**/*.{rb,c,h}",
    "lib/**/*.rb",
    "vendor/box3d/include/**/*.h",
    "vendor/box3d/src/**/*.{c,h,inl}",
    "vendor/box3d/LICENSE",
    "vendor/box3d/VERSION",
    "README.md",
    "LICENSE",
    "THIRD_PARTY_NOTICES.md"
  ]
  spec.extensions    = ["ext/box3d_native/extconf.rb"]
  spec.homepage      = "https://github.com/rubyrpg/box3d_bindings"
  spec.license       = "MIT"
  spec.required_ruby_version = ">= 3.3.1"

  spec.add_dependency "matrix", "~> 0.3"
end
