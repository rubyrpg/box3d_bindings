# frozen_string_literal: true

require_relative "box3d_bindings/version"
require "box3d_native"

module Box3D
  # Global configuration for the value types returned and accepted by Box3D.
  class Configuration
    VECTOR_ADAPTERS = %i[array matrix cglm].freeze

    attr_reader :vector_adapter

    def initialize
      @vector_adapter = :array
    end

    # :array  - vectors are plain [x, y, z] arrays and quaternions are arrays (default)
    # :matrix - vectors are Vector objects from the matrix gem (requires "matrix")
    # :cglm   - vectors are CGLM::Vec3 and quaternions are CGLM::Quat from the
    #           cglm_bindings gem (requires "cglm_bindings")
    def vector_adapter=(adapter)
      unless adapter.is_a?(Symbol) && VECTOR_ADAPTERS.include?(adapter)
        raise ArgumentError,
              "Unknown vector adapter #{adapter.inspect}. Expected one of: #{VECTOR_ADAPTERS.join(', ')}"
      end

      ensure_matrix_available if adapter == :matrix
      ensure_cglm_available if adapter == :cglm
      Native.set_vector_adapter(adapter)
      @vector_adapter = adapter
    end

    private

    def ensure_matrix_available
      require "matrix"
    rescue LoadError => e
      raise LoadError, "The :matrix vector adapter requires the matrix gem (#{e.message})"
    end

    def ensure_cglm_available
      require "cglm_bindings"
    rescue LoadError => e
      raise LoadError, "The :cglm vector adapter requires the cglm_bindings gem (#{e.message})"
    end
  end

  class << self
    def config
      @config ||= Configuration.new
    end

    def configure
      yield config
    end
  end

  # Value objects returned by the world's event and query methods. The C
  # extension returns raw tuples; these wrap them with named accessors.
  ContactBeginEvent = Data.define(:shape_a, :shape_b)
  ContactEndEvent = Data.define(:shape_a, :shape_b)
  ContactHitEvent = Data.define(:shape_a, :shape_b, :point, :normal, :approach_speed)
  SensorBeginEvent = Data.define(:sensor, :visitor)
  SensorEndEvent = Data.define(:sensor, :visitor)
  RayHit = Data.define(:shape, :point, :normal, :fraction)

  class World
    def contact_begin_events
      contact_begin_events_raw.map do |shape_a, shape_b|
        ContactBeginEvent.new(shape_a: shape_a, shape_b: shape_b)
      end
    end

    def contact_end_events
      contact_end_events_raw.map do |shape_a, shape_b|
        ContactEndEvent.new(shape_a: shape_a, shape_b: shape_b)
      end
    end

    def contact_hit_events
      contact_hit_events_raw.map do |shape_a, shape_b, point, normal, approach_speed|
        ContactHitEvent.new(
          shape_a: shape_a,
          shape_b: shape_b,
          point: point,
          normal: normal,
          approach_speed: approach_speed
        )
      end
    end

    def sensor_begin_events
      sensor_begin_events_raw.map do |sensor, visitor|
        SensorBeginEvent.new(sensor: sensor, visitor: visitor)
      end
    end

    def sensor_end_events
      sensor_end_events_raw.map do |sensor, visitor|
        SensorEndEvent.new(sensor: sensor, visitor: visitor)
      end
    end

    def cast_ray_closest(origin, translation, **filter)
      result = cast_ray_closest_raw(origin, translation, **filter)
      return nil unless result

      shape, point, normal, fraction = result
      RayHit.new(shape: shape, point: point, normal: normal, fraction: fraction)
    end
  end
end
