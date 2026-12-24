# frozen_string_literal: true

require "mkmf"

# Box3D is vendored under vendor/box3d. Compile its C sources directly into the
# extension so the gem builds from source on every platform.
box3d_src = "$(srcdir)/../../vendor/box3d/src"

$srcs = Dir.glob(File.expand_path("../../vendor/box3d/src/*.c", __dir__)).map { |path| File.basename(path) }
$srcs << "box3d_native.c"
$VPATH << box3d_src

$INCFLAGS << " -I$(srcdir)/../../vendor/box3d/include -I$(srcdir)/../../vendor/box3d/src"

# Box3D is C17. -ffp-contract=off matches its CMake build and keeps results
# deterministic across compilers.
case RUBY_PLATFORM
when /mswin/
  $CFLAGS << " /std:c17"
else
  $CFLAGS << " -std=gnu17 -ffp-contract=off"
end

if RUBY_PLATFORM =~ /linux/
  $libs = append_library($libs, "m")
  $libs = append_library($libs, "pthread")
end

create_makefile("box3d_native")
