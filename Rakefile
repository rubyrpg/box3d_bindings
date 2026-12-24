# frozen_string_literal: true

require "rake/extensiontask"
require "rspec/core/rake_task"

GEMSPEC = Gem::Specification.load("box3d_bindings.gemspec")

Rake::ExtensionTask.new("box3d_native", GEMSPEC) do |ext|
  ext.lib_dir = "lib"
end

RSpec::Core::RakeTask.new(:spec)

task spec: :compile
task default: :spec
