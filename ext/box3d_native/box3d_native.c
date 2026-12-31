// Native bindings for the Box3D C API (https://github.com/erincatto/box3d).
//
// This extension is intentionally thin: each Ruby class wraps one Box3D
// concept and forwards to the corresponding C functions with as little
// translation as possible. See README.md for the exposed API.

#include <ruby.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "box3d/box3d.h"
#include "box3d/constants.h"

// ---------------------------------------------------------------------------
// Wrapper types
// ---------------------------------------------------------------------------

typedef struct {
  b3WorldId id;
  bool destroyed;
} world_t;

typedef struct {
  b3BodyId id;
  VALUE world; // Box3D::World wrapper, kept alive for the handle's lifetime
} body_t;

typedef struct {
  b3ShapeId id;
  VALUE world; // Box3D::World wrapper, kept alive for the handle's lifetime
} shape_t;

static VALUE mBox3D;
static VALUE cWorld;
static VALUE cBody;
static VALUE cShape;
static VALUE eError;
static VALUE cVector; // Vector (from the matrix gem), resolved when :matrix is selected
static VALUE cVec3;   // CGLM::Vec3 (from cglm_bindings), resolved when :cglm is selected
static VALUE cQuat;   // CGLM::Quat (from cglm_bindings), resolved when :cglm is selected
static const rb_data_type_t *cglm_vec3_data_type;
static const rb_data_type_t *cglm_quat_data_type;
static ID id_elements;

static void world_free(void *ptr) {
  world_t *world = ptr;
  if (!world->destroyed && b3World_IsValid(world->id)) {
    b3DestroyWorld(world->id);
  }
  xfree(world);
}

static size_t world_memsize(const void *ptr) {
  (void)ptr;
  return sizeof(world_t);
}

static const rb_data_type_t world_type = {
  "Box3D::World",
  { NULL, world_free, world_memsize, },
  0, 0, RUBY_TYPED_FREE_IMMEDIATELY
};

static void body_mark(void *ptr) {
  body_t *body = ptr;
  rb_gc_mark(body->world);
}

static size_t body_memsize(const void *ptr) {
  (void)ptr;
  return sizeof(body_t);
}

static const rb_data_type_t body_type = {
  "Box3D::Body",
  { body_mark, RUBY_DEFAULT_FREE, body_memsize, },
  0, 0, RUBY_TYPED_FREE_IMMEDIATELY
};

static void shape_mark(void *ptr) {
  shape_t *shape = ptr;
  rb_gc_mark(shape->world);
}

static size_t shape_memsize(const void *ptr) {
  (void)ptr;
  return sizeof(shape_t);
}

static const rb_data_type_t shape_type = {
  "Box3D::Shape",
  { shape_mark, RUBY_DEFAULT_FREE, shape_memsize, },
  0, 0, RUBY_TYPED_FREE_IMMEDIATELY
};

static VALUE world_alloc(VALUE klass) {
  world_t *world;
  VALUE object = TypedData_Make_Struct(klass, world_t, &world_type, world);
  world->destroyed = true;
  memset(&world->id, 0, sizeof(world->id));
  return object;
}

static world_t *world_ptr(VALUE object) {
  world_t *world;
  TypedData_Get_Struct(object, world_t, &world_type, world);
  return world;
}

static world_t *world_ptr_live(VALUE object) {
  world_t *world = world_ptr(object);
  if (world->destroyed || !b3World_IsValid(world->id)) {
    rb_raise(eError, "world has been destroyed");
  }
  return world;
}

static body_t *body_ptr(VALUE object) {
  body_t *body;
  TypedData_Get_Struct(object, body_t, &body_type, body);
  return body;
}

static body_t *body_ptr_live(VALUE object) {
  body_t *body = body_ptr(object);
  world_ptr_live(body->world);
  if (!b3Body_IsValid(body->id)) {
    rb_raise(eError, "body is no longer valid (it was destroyed)");
  }
  return body;
}

static shape_t *shape_ptr(VALUE object) {
  shape_t *shape;
  TypedData_Get_Struct(object, shape_t, &shape_type, shape);
  return shape;
}

static shape_t *shape_ptr_live(VALUE object) {
  shape_t *shape = shape_ptr(object);
  world_ptr_live(shape->world);
  if (!b3Shape_IsValid(shape->id)) {
    rb_raise(eError, "shape is no longer valid (it was destroyed)");
  }
  return shape;
}

static VALUE wrap_body(VALUE world, b3BodyId id) {
  body_t *body;
  VALUE object = TypedData_Make_Struct(cBody, body_t, &body_type, body);
  body->id = id;
  body->world = world;
  return object;
}

static VALUE wrap_shape(VALUE world, b3ShapeId id) {
  shape_t *shape;
  VALUE object = TypedData_Make_Struct(cShape, shape_t, &shape_type, shape);
  shape->id = id;
  shape->world = world;
  return object;
}

// ---------------------------------------------------------------------------
// Argument conversion helpers
// ---------------------------------------------------------------------------

static double to_double(VALUE value, const char *what) {
  if (!RB_FLOAT_TYPE_P(value) && !RB_INTEGER_TYPE_P(value)) {
    rb_raise(rb_eArgError, "%s must be a number", what);
  }
  return NUM2DBL(value);
}

static int to_int(VALUE value, const char *what) {
  if (!RB_INTEGER_TYPE_P(value)) {
    rb_raise(rb_eArgError, "%s must be an Integer", what);
  }
  return NUM2INT(value);
}

static uint64_t to_u64(VALUE value, const char *what) {
  if (!RB_INTEGER_TYPE_P(value)) {
    rb_raise(rb_eArgError, "%s must be an Integer", what);
  }
  return NUM2ULL(value);
}

static VALUE check_seq(VALUE value, long length, const char *what) {
  VALUE array = rb_check_array_type(value);
  if (NIL_P(array)) {
    rb_raise(rb_eArgError, "%s must be an Array", what);
  }
  if (RARRAY_LEN(array) != length) {
    rb_raise(rb_eArgError, "%s must have %ld elements", what, length);
  }
  return array;
}

// ---------------------------------------------------------------------------
// Vector and quaternion adapters
// ---------------------------------------------------------------------------
// A selected adapter slots its parse/build functions into active_vector_adapter
// so vec_to_ruby/pos_to_ruby/quat_to_ruby and parse_vec3/parse_pos/parse_quat
// call it directly, without branching on the adapter kind.

typedef void (*vector_parser_fn)(VALUE value, const char *what, double *x, double *y, double *z);
typedef VALUE (*vector_builder_fn)(double x, double y, double z);
typedef void (*quat_parser_fn)(VALUE value, const char *what, double *x, double *y, double *z, double *w);
typedef VALUE (*quat_builder_fn)(double x, double y, double z, double w);

typedef struct {
  vector_parser_fn parse;
  vector_builder_fn build;
  quat_parser_fn parse_quat;
  quat_builder_fn build_quat;
} vector_adapter_t;

// :array - vectors and quaternions are plain Ruby arrays.
static void vector_parse_array(VALUE value, const char *what, double *x, double *y, double *z) {
  VALUE components = rb_check_array_type(value);
  if (NIL_P(components)) {
    rb_raise(rb_eArgError, "%s must be an Array when the vector adapter is :array", what);
  }
  if (RARRAY_LEN(components) != 3) {
    rb_raise(rb_eArgError, "%s must have 3 elements", what);
  }
  *x = to_double(RARRAY_AREF(components, 0), what);
  *y = to_double(RARRAY_AREF(components, 1), what);
  *z = to_double(RARRAY_AREF(components, 2), what);
}

static VALUE vector_build_array(double x, double y, double z) {
  return rb_ary_new_from_args(3, rb_float_new(x), rb_float_new(y), rb_float_new(z));
}

static void quat_parse_array(VALUE value, const char *what, double *x, double *y, double *z, double *w) {
  VALUE array = check_seq(value, 4, what);
  *x = to_double(RARRAY_AREF(array, 0), what);
  *y = to_double(RARRAY_AREF(array, 1), what);
  *z = to_double(RARRAY_AREF(array, 2), what);
  *w = to_double(RARRAY_AREF(array, 3), what);
}

static VALUE quat_build_array(double x, double y, double z, double w) {
  return rb_ary_new_from_args(4, rb_float_new(x), rb_float_new(y), rb_float_new(z), rb_float_new(w));
}

// :matrix - vectors are Vector objects from the matrix gem. Their internal
// @elements array is read/written directly to avoid a Ruby-level to_a /
// Vector[] round trip. Quaternions stay arrays under this adapter.
static void vector_parse_matrix(VALUE value, const char *what, double *x, double *y, double *z) {
  if (!rb_obj_is_kind_of(value, cVector)) {
    rb_raise(rb_eArgError, "%s must be a Vector when the vector adapter is :matrix", what);
  }
  VALUE elements = rb_ivar_get(value, id_elements);
  if (!RB_TYPE_P(elements, T_ARRAY) || RARRAY_LEN(elements) != 3) {
    rb_raise(rb_eArgError, "%s must be a Vector with 3 elements", what);
  }
  *x = to_double(RARRAY_AREF(elements, 0), what);
  *y = to_double(RARRAY_AREF(elements, 1), what);
  *z = to_double(RARRAY_AREF(elements, 2), what);
}

static VALUE vector_build_matrix(double x, double y, double z) {
  VALUE vector = rb_obj_alloc(cVector);
  rb_ivar_set(vector, id_elements, rb_ary_new_from_args(3, rb_float_new(x), rb_float_new(y), rb_float_new(z)));
  return vector;
}

// :cglm - vectors are CGLM::Vec3 and quaternions are CGLM::Quat from the
// cglm_bindings gem. CGLM::Vec3 / CGLM::Quat carry cglm's inline float[3] /
// float[4] structs inside TypedData, so read and write their payload directly
// (no Ruby method dispatch or intermediate arrays). native_set_vector_adapter
// checks the layout once and caches the cglm_bindings data types.
static bool cglm_typed_p(VALUE value, const rb_data_type_t *type) {
  return RB_TYPE_P(value, T_DATA) && RTYPEDDATA_P(value) && RTYPEDDATA_TYPE(value) == type;
}

static void vector_parse_cglm(VALUE value, const char *what, double *x, double *y, double *z) {
  if (!cglm_typed_p(value, cglm_vec3_data_type)) {
    rb_raise(rb_eArgError, "%s must be a CGLM::Vec3 when the vector adapter is :cglm", what);
  }
  const float *components = (const float *)RTYPEDDATA_DATA(value);
  *x = (double)components[0];
  *y = (double)components[1];
  *z = (double)components[2];
}

static VALUE vector_build_cglm(double x, double y, double z) {
  VALUE vector = rb_obj_alloc(cVec3);
  float *components = (float *)RTYPEDDATA_DATA(vector);
  components[0] = (float)x;
  components[1] = (float)y;
  components[2] = (float)z;
  return vector;
}

static void quat_parse_cglm(VALUE value, const char *what, double *x, double *y, double *z, double *w) {
  if (!cglm_typed_p(value, cglm_quat_data_type)) {
    rb_raise(rb_eArgError, "%s must be a CGLM::Quat when the vector adapter is :cglm", what);
  }
  const float *components = (const float *)RTYPEDDATA_DATA(value);
  *x = (double)components[0];
  *y = (double)components[1];
  *z = (double)components[2];
  *w = (double)components[3];
}

static VALUE quat_build_cglm(double x, double y, double z, double w) {
  VALUE quat = rb_obj_alloc(cQuat);
  float *components = (float *)RTYPEDDATA_DATA(quat);
  components[0] = (float)x;
  components[1] = (float)y;
  components[2] = (float)z;
  components[3] = (float)w;
  return quat;
}

// Confirm cglm_bindings actually exposes its inline float[] payload the way
// the direct read/write paths above assume, so a layout change fails loudly at
// configuration time instead of silently corrupting values.
static void verify_cglm_layout(VALUE probe, int count, const char *what) {
  VALUE expected = rb_ary_new_capa(count);
  float *raw = (float *)RTYPEDDATA_DATA(probe);
  for (int i = 0; i < count; i++) {
    double value = (double)(i + 1) * 0.5;
    raw[i] = (float)value;
    rb_ary_push(expected, rb_float_new(value));
  }
  VALUE actual = rb_funcall(probe, rb_intern("to_a"), 0);
  if (!RB_TYPE_P(actual, T_ARRAY) || RARRAY_LEN(actual) != count ||
      rb_equal(actual, expected) != Qtrue) {
    rb_raise(rb_eArgError, "The :cglm adapter is incompatible with the %s layout in cglm_bindings", what);
  }
}

static const vector_adapter_t vector_adapter_array = {
  vector_parse_array,
  vector_build_array,
  quat_parse_array,
  quat_build_array,
};

static const vector_adapter_t vector_adapter_matrix = {
  vector_parse_matrix,
  vector_build_matrix,
  quat_parse_array,
  quat_build_array,
};

static const vector_adapter_t vector_adapter_cglm = {
  vector_parse_cglm,
  vector_build_cglm,
  quat_parse_cglm,
  quat_build_cglm,
};

static const vector_adapter_t *active_vector_adapter = &vector_adapter_array;

static b3Vec3 parse_vec3(VALUE value, const char *what) {
  double x, y, z;
  active_vector_adapter->parse(value, what, &x, &y, &z);
  b3Vec3 result;
  result.x = (float)x;
  result.y = (float)y;
  result.z = (float)z;
  return result;
}

static b3Pos parse_pos(VALUE value, const char *what) {
  double x, y, z;
  active_vector_adapter->parse(value, what, &x, &y, &z);
  b3Pos result;
  result.x = x;
  result.y = y;
  result.z = z;
  return result;
}

// Quaternions are [x, y, z, w] (Box3D's b3Quat: vector part v then scalar s)
// under :array and :matrix, or CGLM::Quat under :cglm. They are normalized on
// the way in so the C library never sees an invalid rotation.
static b3Quat parse_quat(VALUE value, const char *what) {
  double x, y, z, w;
  active_vector_adapter->parse_quat(value, what, &x, &y, &z, &w);
  b3Quat q;
  q.v.x = (float)x;
  q.v.y = (float)y;
  q.v.z = (float)z;
  q.s = (float)w;

  float length_squared = q.v.x * q.v.x + q.v.y * q.v.y + q.v.z * q.v.z + q.s * q.s;
  if (!(length_squared > 1e-12f) || !isfinite(length_squared)) {
    rb_raise(rb_eArgError, "%s must be a non-zero quaternion", what);
  }
  float inverse_length = 1.0f / sqrtf(length_squared);
  q.v.x *= inverse_length;
  q.v.y *= inverse_length;
  q.v.z *= inverse_length;
  q.s *= inverse_length;
  return q;
}

static VALUE vector_to_ruby(double x, double y, double z) {
  return active_vector_adapter->build(x, y, z);
}

static VALUE vec_to_ruby(b3Vec3 value) {
  return vector_to_ruby((double)value.x, (double)value.y, (double)value.z);
}

static VALUE pos_to_ruby(b3Pos value) {
  return vector_to_ruby(value.x, value.y, value.z);
}

static VALUE quat_to_ruby(b3Quat value) {
  return active_vector_adapter->build_quat(
    (double)value.v.x,
    (double)value.v.y,
    (double)value.v.z,
    (double)value.s
  );
}

static void validate_hash_keys(VALUE hash, const char *const *allowed, int count, const char *what) {
  if (!RB_TYPE_P(hash, T_HASH)) {
    rb_raise(rb_eArgError, "%s must be a Hash", what);
  }
  VALUE keys = rb_funcall(hash, rb_intern("keys"), 0);
  long key_count = RARRAY_LEN(keys);
  for (long i = 0; i < key_count; i++) {
    VALUE key = RARRAY_AREF(keys, i);
    if (!SYMBOL_P(key)) {
      rb_raise(rb_eArgError, "%s keys must be Symbols", what);
    }
    const char *name = rb_id2name(SYM2ID(key));
    bool allowed_key = false;
    for (int j = 0; j < count; j++) {
      if (strcmp(name, allowed[j]) == 0) {
        allowed_key = true;
        break;
      }
    }
    if (!allowed_key) {
      rb_raise(rb_eArgError, "unknown %s key :%s", what, name);
    }
  }
}

static void parse_axis_list(VALUE value, bool *x, bool *y, bool *z, const char *what) {
  VALUE array = rb_check_array_type(value);
  if (NIL_P(array)) {
    rb_raise(rb_eArgError, "%s must be an Array", what);
  }
  long count = RARRAY_LEN(array);
  for (long i = 0; i < count; i++) {
    VALUE axis = RARRAY_AREF(array, i);
    if (!SYMBOL_P(axis)) {
      rb_raise(rb_eArgError, "%s axes must be Symbols (:x, :y, :z)", what);
    }
    const char *name = rb_id2name(SYM2ID(axis));
    if (strcmp(name, "x") == 0) {
      *x = true;
    } else if (strcmp(name, "y") == 0) {
      *y = true;
    } else if (strcmp(name, "z") == 0) {
      *z = true;
    } else {
      rb_raise(rb_eArgError, "%s has unknown axis :%s", what, name);
    }
  }
}

static b3MotionLocks parse_motion_locks(VALUE value) {
  static const char *const allowed[] = { "linear", "angular" };
  validate_hash_keys(value, allowed, 2, "motion_locks");

  b3MotionLocks locks = { 0 };
  VALUE linear = rb_hash_lookup2(value, ID2SYM(rb_intern("linear")), Qundef);
  if (linear != Qundef) {
    parse_axis_list(linear, &locks.linearX, &locks.linearY, &locks.linearZ, "motion_locks[:linear]");
  }
  VALUE angular = rb_hash_lookup2(value, ID2SYM(rb_intern("angular")), Qundef);
  if (angular != Qundef) {
    parse_axis_list(angular, &locks.angularX, &locks.angularY, &locks.angularZ, "motion_locks[:angular]");
  }
  return locks;
}

static VALUE motion_locks_to_ruby(b3MotionLocks locks) {
  VALUE linear = rb_ary_new();
  VALUE angular = rb_ary_new();

  if (locks.linearX) rb_ary_push(linear, ID2SYM(rb_intern("x")));
  if (locks.linearY) rb_ary_push(linear, ID2SYM(rb_intern("y")));
  if (locks.linearZ) rb_ary_push(linear, ID2SYM(rb_intern("z")));

  if (locks.angularX) rb_ary_push(angular, ID2SYM(rb_intern("x")));
  if (locks.angularY) rb_ary_push(angular, ID2SYM(rb_intern("y")));
  if (locks.angularZ) rb_ary_push(angular, ID2SYM(rb_intern("z")));

  VALUE result = rb_hash_new();
  rb_hash_aset(result, ID2SYM(rb_intern("linear")), linear);
  rb_hash_aset(result, ID2SYM(rb_intern("angular")), angular);
  return result;
}

static b3BodyType parse_body_type(VALUE value) {
  const char *name = NULL;
  if (SYMBOL_P(value)) {
    name = rb_id2name(SYM2ID(value));
  } else if (RB_TYPE_P(value, T_STRING)) {
    name = StringValueCStr(value);
  } else {
    rb_raise(rb_eArgError, "type must be :static, :kinematic or :dynamic");
  }

  if (strcmp(name, "static") == 0) return b3_staticBody;
  if (strcmp(name, "kinematic") == 0) return b3_kinematicBody;
  if (strcmp(name, "dynamic") == 0) return b3_dynamicBody;
  rb_raise(rb_eArgError, "unknown body type (expected :static, :kinematic or :dynamic)");
  return b3_staticBody;
}

static VALUE body_type_to_ruby(b3BodyType type) {
  switch (type) {
    case b3_staticBody:
      return ID2SYM(rb_intern("static"));
    case b3_kinematicBody:
      return ID2SYM(rb_intern("kinematic"));
    case b3_dynamicBody:
      return ID2SYM(rb_intern("dynamic"));
    default:
      return Qnil;
  }
}

// Scans "0:" keyword arguments against `names`. `required` keywords must come
// first. Missing optional keywords remain Qundef in `values`.
static void scan_keywords(int argc, VALUE *argv, const char *const *names, int total, int required, VALUE *values) {
  ID ids[24];
  VALUE opts = Qnil;

  for (int i = 0; i < total; i++) {
    ids[i] = rb_intern(names[i]);
    values[i] = Qundef;
  }

  rb_scan_args(argc, argv, "0:", &opts);
  if (!NIL_P(opts)) {
    rb_get_kwargs(opts, ids, required, total - required, values);
  }
}

// ---------------------------------------------------------------------------
// World
// ---------------------------------------------------------------------------

static VALUE world_initialize(int argc, VALUE *argv, VALUE self) {
  world_t *world = world_ptr(self);
  if (!world->destroyed) {
    rb_raise(eError, "world is already initialized");
  }

  b3WorldDef def = b3DefaultWorldDef();

  static const char *const names[] = { "gravity", "enable_sleep", "enable_continuous", "worker_count" };
  VALUE values[4];
  scan_keywords(argc, argv, names, 4, 0, values);

  if (values[0] != Qundef) def.gravity = parse_vec3(values[0], "gravity");
  if (values[1] != Qundef) def.enableSleep = RTEST(values[1]);
  if (values[2] != Qundef) def.enableContinuous = RTEST(values[2]);
  if (values[3] != Qundef) {
    int worker_count = to_int(values[3], "worker_count");
    if (worker_count < 1 || worker_count > B3_MAX_WORKERS) {
      rb_raise(rb_eArgError, "worker_count must be between 1 and %d", B3_MAX_WORKERS);
    }
    def.workerCount = (uint32_t)worker_count;
  }

  world->id = b3CreateWorld(&def);
  if (!b3World_IsValid(world->id)) {
    rb_raise(eError, "failed to create Box3D world");
  }
  world->destroyed = false;
  return self;
}

static VALUE world_valid_p(VALUE self) {
  world_t *world = world_ptr(self);
  return (!world->destroyed && b3World_IsValid(world->id)) ? Qtrue : Qfalse;
}

static VALUE world_destroy(VALUE self) {
  world_t *world = world_ptr(self);
  if (!world->destroyed) {
    if (b3World_IsValid(world->id)) {
      b3DestroyWorld(world->id);
    }
    world->destroyed = true;
  }
  return Qnil;
}

static VALUE world_get_gravity(VALUE self) {
  world_t *world = world_ptr_live(self);
  return vec_to_ruby(b3World_GetGravity(world->id));
}

static VALUE world_set_gravity(VALUE self, VALUE value) {
  world_t *world = world_ptr_live(self);
  b3Vec3 gravity = parse_vec3(value, "gravity");
  b3World_SetGravity(world->id, gravity);
  return value;
}

static VALUE world_step(int argc, VALUE *argv, VALUE self) {
  world_t *world = world_ptr_live(self);

  VALUE time_step_value;
  VALUE sub_steps_value = Qnil;
  rb_scan_args(argc, argv, "11", &time_step_value, &sub_steps_value);

  double time_step = to_double(time_step_value, "time_step");
  if (!(time_step > 0.0) || !isfinite(time_step)) {
    rb_raise(rb_eArgError, "time_step must be a positive number");
  }

  int sub_steps = 4;
  if (!NIL_P(sub_steps_value)) {
    sub_steps = to_int(sub_steps_value, "sub_steps");
    if (sub_steps < 1) {
      rb_raise(rb_eArgError, "sub_steps must be at least 1");
    }
  }

  b3World_Step(world->id, (float)time_step, sub_steps);
  return Qnil;
}

#define WORLD_BODY_OPT_LIST(X) \
  X(BODY_OPT_TYPE, "type") \
  X(BODY_OPT_POSITION, "position") \
  X(BODY_OPT_ROTATION, "rotation") \
  X(BODY_OPT_LINEAR_VELOCITY, "linear_velocity") \
  X(BODY_OPT_ANGULAR_VELOCITY, "angular_velocity") \
  X(BODY_OPT_LINEAR_DAMPING, "linear_damping") \
  X(BODY_OPT_ANGULAR_DAMPING, "angular_damping") \
  X(BODY_OPT_GRAVITY_SCALE, "gravity_scale") \
  X(BODY_OPT_SLEEP_THRESHOLD, "sleep_threshold") \
  X(BODY_OPT_ENABLE_SLEEP, "enable_sleep") \
  X(BODY_OPT_AWAKE, "awake") \
  X(BODY_OPT_BULLET, "bullet") \
  X(BODY_OPT_ENABLED, "enabled") \
  X(BODY_OPT_MOTION_LOCKS, "motion_locks") \
  X(BODY_OPT_NAME, "name")

enum {
#define X(enum_name, string_name) enum_name,
  WORLD_BODY_OPT_LIST(X)
#undef X
  BODY_OPT_COUNT
};

static const char *const BODY_OPT_NAMES[BODY_OPT_COUNT] = {
#define X(enum_name, string_name) string_name,
  WORLD_BODY_OPT_LIST(X)
#undef X
};

static VALUE world_create_body(int argc, VALUE *argv, VALUE self) {
  world_t *world = world_ptr_live(self);

  b3BodyDef def = b3DefaultBodyDef();
  VALUE values[BODY_OPT_COUNT];
  scan_keywords(argc, argv, BODY_OPT_NAMES, BODY_OPT_COUNT, 0, values);

  if (values[BODY_OPT_TYPE] != Qundef) def.type = parse_body_type(values[BODY_OPT_TYPE]);
  if (values[BODY_OPT_POSITION] != Qundef) def.position = parse_pos(values[BODY_OPT_POSITION], "position");
  if (values[BODY_OPT_ROTATION] != Qundef) def.rotation = parse_quat(values[BODY_OPT_ROTATION], "rotation");
  if (values[BODY_OPT_LINEAR_VELOCITY] != Qundef) {
    def.linearVelocity = parse_vec3(values[BODY_OPT_LINEAR_VELOCITY], "linear_velocity");
  }
  if (values[BODY_OPT_ANGULAR_VELOCITY] != Qundef) {
    def.angularVelocity = parse_vec3(values[BODY_OPT_ANGULAR_VELOCITY], "angular_velocity");
  }
  if (values[BODY_OPT_LINEAR_DAMPING] != Qundef) {
    def.linearDamping = (float)to_double(values[BODY_OPT_LINEAR_DAMPING], "linear_damping");
  }
  if (values[BODY_OPT_ANGULAR_DAMPING] != Qundef) {
    def.angularDamping = (float)to_double(values[BODY_OPT_ANGULAR_DAMPING], "angular_damping");
  }
  if (values[BODY_OPT_GRAVITY_SCALE] != Qundef) {
    def.gravityScale = (float)to_double(values[BODY_OPT_GRAVITY_SCALE], "gravity_scale");
  }
  if (values[BODY_OPT_SLEEP_THRESHOLD] != Qundef) {
    def.sleepThreshold = (float)to_double(values[BODY_OPT_SLEEP_THRESHOLD], "sleep_threshold");
  }
  if (values[BODY_OPT_ENABLE_SLEEP] != Qundef) def.enableSleep = RTEST(values[BODY_OPT_ENABLE_SLEEP]);
  if (values[BODY_OPT_AWAKE] != Qundef) def.isAwake = RTEST(values[BODY_OPT_AWAKE]);
  if (values[BODY_OPT_BULLET] != Qundef) def.isBullet = RTEST(values[BODY_OPT_BULLET]);
  if (values[BODY_OPT_ENABLED] != Qundef) def.isEnabled = RTEST(values[BODY_OPT_ENABLED]);
  if (values[BODY_OPT_MOTION_LOCKS] != Qundef) {
    def.motionLocks = parse_motion_locks(values[BODY_OPT_MOTION_LOCKS]);
  }
  if (values[BODY_OPT_NAME] != Qundef) {
    VALUE name = values[BODY_OPT_NAME];
    def.name = StringValueCStr(name);
  }

  b3BodyId id = b3CreateBody(world->id, &def);
  if (!b3Body_IsValid(id)) {
    rb_raise(eError, "failed to create body");
  }
  return wrap_body(self, id);
}

static VALUE world_contact_begin_events_raw(VALUE self) {
  world_t *world = world_ptr_live(self);
  b3ContactEvents events = b3World_GetContactEvents(world->id);
  VALUE result = rb_ary_new_capa(events.beginCount);
  for (int i = 0; i < events.beginCount; i++) {
    b3ContactBeginTouchEvent *event = events.beginEvents + i;
    VALUE pair = rb_assoc_new(wrap_shape(self, event->shapeIdA), wrap_shape(self, event->shapeIdB));
    rb_ary_push(result, pair);
  }
  return result;
}

static VALUE world_contact_end_events_raw(VALUE self) {
  world_t *world = world_ptr_live(self);
  b3ContactEvents events = b3World_GetContactEvents(world->id);
  VALUE result = rb_ary_new_capa(events.endCount);
  for (int i = 0; i < events.endCount; i++) {
    b3ContactEndTouchEvent *event = events.endEvents + i;
    VALUE pair = rb_assoc_new(wrap_shape(self, event->shapeIdA), wrap_shape(self, event->shapeIdB));
    rb_ary_push(result, pair);
  }
  return result;
}

static VALUE world_contact_hit_events_raw(VALUE self) {
  world_t *world = world_ptr_live(self);
  b3ContactEvents events = b3World_GetContactEvents(world->id);
  VALUE result = rb_ary_new_capa(events.hitCount);
  for (int i = 0; i < events.hitCount; i++) {
    b3ContactHitEvent *event = events.hitEvents + i;
    VALUE entry = rb_ary_new_capa(5);
    rb_ary_push(entry, wrap_shape(self, event->shapeIdA));
    rb_ary_push(entry, wrap_shape(self, event->shapeIdB));
    rb_ary_push(entry, pos_to_ruby(event->point));
    rb_ary_push(entry, vec_to_ruby(event->normal));
    rb_ary_push(entry, rb_float_new(event->approachSpeed));
    rb_ary_push(result, entry);
  }
  return result;
}

static VALUE world_sensor_begin_events_raw(VALUE self) {
  world_t *world = world_ptr_live(self);
  b3SensorEvents events = b3World_GetSensorEvents(world->id);
  VALUE result = rb_ary_new_capa(events.beginCount);
  for (int i = 0; i < events.beginCount; i++) {
    b3SensorBeginTouchEvent *event = events.beginEvents + i;
    VALUE pair = rb_assoc_new(
      wrap_shape(self, event->sensorShapeId),
      wrap_shape(self, event->visitorShapeId)
    );
    rb_ary_push(result, pair);
  }
  return result;
}

static VALUE world_sensor_end_events_raw(VALUE self) {
  world_t *world = world_ptr_live(self);
  b3SensorEvents events = b3World_GetSensorEvents(world->id);
  VALUE result = rb_ary_new_capa(events.endCount);
  for (int i = 0; i < events.endCount; i++) {
    b3SensorEndTouchEvent *event = events.endEvents + i;
    VALUE pair = rb_assoc_new(
      wrap_shape(self, event->sensorShapeId),
      wrap_shape(self, event->visitorShapeId)
    );
    rb_ary_push(result, pair);
  }
  return result;
}

static VALUE world_cast_ray_closest_raw(int argc, VALUE *argv, VALUE self) {
  world_t *world = world_ptr_live(self);

  VALUE origin_value;
  VALUE translation_value;
  VALUE opts = Qnil;
  rb_scan_args(argc, argv, "2:", &origin_value, &translation_value, &opts);

  b3QueryFilter filter = b3DefaultQueryFilter();
  if (!NIL_P(opts)) {
    ID ids[2] = { rb_intern("mask_bits"), rb_intern("category_bits") };
    VALUE values[2] = { Qundef, Qundef };
    rb_get_kwargs(opts, ids, 0, 2, values);
    if (values[0] != Qundef) filter.maskBits = to_u64(values[0], "mask_bits");
    if (values[1] != Qundef) filter.categoryBits = to_u64(values[1], "category_bits");
  }

  b3Pos origin = parse_pos(origin_value, "origin");
  b3Vec3 translation = parse_vec3(translation_value, "translation");

  b3RayResult result = b3World_CastRayClosest(world->id, origin, translation, filter);
  if (!result.hit) {
    return Qnil;
  }

  VALUE array = rb_ary_new_capa(4);
  rb_ary_push(array, wrap_shape(self, result.shapeId));
  rb_ary_push(array, pos_to_ruby(result.point));
  rb_ary_push(array, vec_to_ruby(result.normal));
  rb_ary_push(array, rb_float_new(result.fraction));
  return array;
}

// ---------------------------------------------------------------------------
// Body
// ---------------------------------------------------------------------------

static VALUE body_valid_p(VALUE self) {
  body_t *body = body_ptr(self);
  world_t *world = world_ptr(body->world);
  if (world->destroyed) return Qfalse;
  return b3Body_IsValid(body->id) ? Qtrue : Qfalse;
}

static VALUE body_destroy(VALUE self) {
  body_t *body = body_ptr(self);
  world_t *world = world_ptr(body->world);
  if (!world->destroyed && b3Body_IsValid(body->id)) {
    b3DestroyBody(body->id);
  }
  return Qnil;
}

static VALUE body_get_type(VALUE self) {
  body_t *body = body_ptr_live(self);
  return body_type_to_ruby(b3Body_GetType(body->id));
}

static VALUE body_set_type(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_SetType(body->id, parse_body_type(value));
  return value;
}

static VALUE body_get_position(VALUE self) {
  body_t *body = body_ptr_live(self);
  return pos_to_ruby(b3Body_GetPosition(body->id));
}

static VALUE body_set_position(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Pos position = parse_pos(value, "position");
  b3Quat rotation = b3Body_GetRotation(body->id);
  b3Body_SetTransform(body->id, position, rotation);
  return value;
}

static VALUE body_get_rotation(VALUE self) {
  body_t *body = body_ptr_live(self);
  return quat_to_ruby(b3Body_GetRotation(body->id));
}

static VALUE body_set_rotation(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Quat rotation = parse_quat(value, "rotation");
  b3Pos position = b3Body_GetPosition(body->id);
  b3Body_SetTransform(body->id, position, rotation);
  return value;
}

static VALUE body_get_transform(VALUE self) {
  body_t *body = body_ptr_live(self);
  b3WorldTransform transform = b3Body_GetTransform(body->id);
  return rb_ary_new_from_args(2, pos_to_ruby(transform.p), quat_to_ruby(transform.q));
}

static VALUE body_set_transform(VALUE self, VALUE position_value, VALUE rotation_value) {
  body_t *body = body_ptr_live(self);
  b3Pos position = parse_pos(position_value, "position");
  b3Quat rotation = parse_quat(rotation_value, "rotation");
  b3Body_SetTransform(body->id, position, rotation);
  return Qnil;
}

static VALUE body_get_linear_velocity(VALUE self) {
  body_t *body = body_ptr_live(self);
  return vec_to_ruby(b3Body_GetLinearVelocity(body->id));
}

static VALUE body_set_linear_velocity(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Vec3 velocity = parse_vec3(value, "linear_velocity");
  b3Body_SetLinearVelocity(body->id, velocity);
  return value;
}

static VALUE body_get_angular_velocity(VALUE self) {
  body_t *body = body_ptr_live(self);
  return vec_to_ruby(b3Body_GetAngularVelocity(body->id));
}

static VALUE body_set_angular_velocity(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Vec3 velocity = parse_vec3(value, "angular_velocity");
  b3Body_SetAngularVelocity(body->id, velocity);
  return value;
}

static VALUE body_get_linear_damping(VALUE self) {
  body_t *body = body_ptr_live(self);
  return rb_float_new(b3Body_GetLinearDamping(body->id));
}

static VALUE body_set_linear_damping(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_SetLinearDamping(body->id, (float)to_double(value, "linear_damping"));
  return value;
}

static VALUE body_get_angular_damping(VALUE self) {
  body_t *body = body_ptr_live(self);
  return rb_float_new(b3Body_GetAngularDamping(body->id));
}

static VALUE body_set_angular_damping(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_SetAngularDamping(body->id, (float)to_double(value, "angular_damping"));
  return value;
}

static VALUE body_get_gravity_scale(VALUE self) {
  body_t *body = body_ptr_live(self);
  return rb_float_new(b3Body_GetGravityScale(body->id));
}

static VALUE body_set_gravity_scale(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_SetGravityScale(body->id, (float)to_double(value, "gravity_scale"));
  return value;
}

static VALUE body_get_mass(VALUE self) {
  body_t *body = body_ptr_live(self);
  return rb_float_new(b3Body_GetMass(body->id));
}

static VALUE body_get_inverse_mass(VALUE self) {
  body_t *body = body_ptr_live(self);
  return rb_float_new(b3Body_GetInverseMass(body->id));
}

static VALUE body_get_local_center_of_mass(VALUE self) {
  body_t *body = body_ptr_live(self);
  return vec_to_ruby(b3Body_GetLocalCenterOfMass(body->id));
}

static VALUE body_get_world_center_of_mass(VALUE self) {
  body_t *body = body_ptr_live(self);
  return pos_to_ruby(b3Body_GetWorldCenterOfMass(body->id));
}

static VALUE body_awake_p(VALUE self) {
  body_t *body = body_ptr_live(self);
  return b3Body_IsAwake(body->id) ? Qtrue : Qfalse;
}

static VALUE body_set_awake(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_SetAwake(body->id, RTEST(value));
  return value;
}

static VALUE body_sleep_enabled_p(VALUE self) {
  body_t *body = body_ptr_live(self);
  return b3Body_IsSleepEnabled(body->id) ? Qtrue : Qfalse;
}

static VALUE body_set_sleep_enabled(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_EnableSleep(body->id, RTEST(value));
  return value;
}

static VALUE body_get_sleep_threshold(VALUE self) {
  body_t *body = body_ptr_live(self);
  return rb_float_new(b3Body_GetSleepThreshold(body->id));
}

static VALUE body_set_sleep_threshold(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_SetSleepThreshold(body->id, (float)to_double(value, "sleep_threshold"));
  return value;
}

static VALUE body_bullet_p(VALUE self) {
  body_t *body = body_ptr_live(self);
  return b3Body_IsBullet(body->id) ? Qtrue : Qfalse;
}

static VALUE body_set_bullet(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_SetBullet(body->id, RTEST(value));
  return value;
}

static VALUE body_enabled_p(VALUE self) {
  body_t *body = body_ptr_live(self);
  return b3Body_IsEnabled(body->id) ? Qtrue : Qfalse;
}

static VALUE body_set_enabled(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  if (RTEST(value)) {
    b3Body_Enable(body->id);
  } else {
    b3Body_Disable(body->id);
  }
  return value;
}

static VALUE body_get_motion_locks(VALUE self) {
  body_t *body = body_ptr_live(self);
  return motion_locks_to_ruby(b3Body_GetMotionLocks(body->id));
}

static VALUE body_set_motion_locks(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  b3Body_SetMotionLocks(body->id, parse_motion_locks(value));
  return value;
}

static VALUE body_get_name(VALUE self) {
  body_t *body = body_ptr_live(self);
  const char *name = b3Body_GetName(body->id);
  return rb_utf8_str_new_cstr(name ? name : "");
}

static VALUE body_set_name(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  StringValueCStr(value);
  b3Body_SetName(body->id, RSTRING_PTR(value));
  return value;
}

static VALUE body_world_point(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  return pos_to_ruby(b3Body_GetWorldPoint(body->id, parse_vec3(value, "local_point")));
}

static VALUE body_local_point(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  return vec_to_ruby(b3Body_GetLocalPoint(body->id, parse_pos(value, "world_point")));
}

static VALUE body_world_vector(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  return vec_to_ruby(b3Body_GetWorldVector(body->id, parse_vec3(value, "local_vector")));
}

static VALUE body_local_vector(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  return vec_to_ruby(b3Body_GetLocalVector(body->id, parse_vec3(value, "world_vector")));
}

static VALUE body_world_point_velocity(VALUE self, VALUE value) {
  body_t *body = body_ptr_live(self);
  return vec_to_ruby(b3Body_GetWorldPointVelocity(body->id, parse_pos(value, "world_point")));
}

// Parses positional arguments plus an optional `wake:` keyword (default true).
static bool scan_wake_option(int argc, VALUE *argv, int positional_count, VALUE *positional_values) {
  VALUE opts = Qnil;
  if (positional_count == 1) {
    rb_scan_args(argc, argv, "1:", &positional_values[0], &opts);
  } else {
    rb_scan_args(argc, argv, "2:", &positional_values[0], &positional_values[1], &opts);
  }
  if (NIL_P(opts)) return true;

  ID id = rb_intern("wake");
  VALUE wake = Qundef;
  rb_get_kwargs(opts, &id, 0, 1, &wake);
  if (wake == Qundef) return true;
  return RTEST(wake);
}

static VALUE body_apply_force(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);
  VALUE args[2];
  bool wake = scan_wake_option(argc, argv, 2, args);
  b3Vec3 force = parse_vec3(args[0], "force");
  b3Pos point = parse_pos(args[1], "point");
  b3Body_ApplyForce(body->id, force, point, wake);
  return Qnil;
}

static VALUE body_apply_force_to_center(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);
  VALUE args[1];
  bool wake = scan_wake_option(argc, argv, 1, args);
  b3Vec3 force = parse_vec3(args[0], "force");
  b3Body_ApplyForceToCenter(body->id, force, wake);
  return Qnil;
}

static VALUE body_apply_torque(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);
  VALUE args[1];
  bool wake = scan_wake_option(argc, argv, 1, args);
  b3Vec3 torque = parse_vec3(args[0], "torque");
  b3Body_ApplyTorque(body->id, torque, wake);
  return Qnil;
}

static VALUE body_apply_linear_impulse(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);
  VALUE args[2];
  bool wake = scan_wake_option(argc, argv, 2, args);
  b3Vec3 impulse = parse_vec3(args[0], "impulse");
  b3Pos point = parse_pos(args[1], "point");
  b3Body_ApplyLinearImpulse(body->id, impulse, point, wake);
  return Qnil;
}

static VALUE body_apply_linear_impulse_to_center(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);
  VALUE args[1];
  bool wake = scan_wake_option(argc, argv, 1, args);
  b3Vec3 impulse = parse_vec3(args[0], "impulse");
  b3Body_ApplyLinearImpulseToCenter(body->id, impulse, wake);
  return Qnil;
}

static VALUE body_apply_angular_impulse(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);
  VALUE args[1];
  bool wake = scan_wake_option(argc, argv, 1, args);
  b3Vec3 impulse = parse_vec3(args[0], "impulse");
  b3Body_ApplyAngularImpulse(body->id, impulse, wake);
  return Qnil;
}

// ---------------------------------------------------------------------------
// Shapes
// ---------------------------------------------------------------------------

#define SHAPE_OPT_LIST(X) \
  X(SHAPE_OPT_DENSITY, "density") \
  X(SHAPE_OPT_FRICTION, "friction") \
  X(SHAPE_OPT_RESTITUTION, "restitution") \
  X(SHAPE_OPT_ROLLING_RESISTANCE, "rolling_resistance") \
  X(SHAPE_OPT_SENSOR, "sensor") \
  X(SHAPE_OPT_ENABLE_SENSOR_EVENTS, "enable_sensor_events") \
  X(SHAPE_OPT_ENABLE_CONTACT_EVENTS, "enable_contact_events") \
  X(SHAPE_OPT_ENABLE_HIT_EVENTS, "enable_hit_events") \
  X(SHAPE_OPT_CATEGORY_BITS, "category_bits") \
  X(SHAPE_OPT_MASK_BITS, "mask_bits") \
  X(SHAPE_OPT_GROUP_INDEX, "group_index")

enum {
#define X(enum_name, string_name) enum_name,
  SHAPE_OPT_LIST(X)
#undef X
  SHAPE_OPT_COUNT
};

static const char *const SHAPE_OPT_NAMES[SHAPE_OPT_COUNT] = {
#define X(enum_name, string_name) string_name,
  SHAPE_OPT_LIST(X)
#undef X
};

static void apply_shape_options(b3ShapeDef *def, const VALUE *values) {
  if (values[SHAPE_OPT_DENSITY] != Qundef) {
    def->density = (float)to_double(values[SHAPE_OPT_DENSITY], "density");
  }
  if (values[SHAPE_OPT_FRICTION] != Qundef) {
    def->baseMaterial.friction = (float)to_double(values[SHAPE_OPT_FRICTION], "friction");
  }
  if (values[SHAPE_OPT_RESTITUTION] != Qundef) {
    def->baseMaterial.restitution = (float)to_double(values[SHAPE_OPT_RESTITUTION], "restitution");
  }
  if (values[SHAPE_OPT_ROLLING_RESISTANCE] != Qundef) {
    def->baseMaterial.rollingResistance = (float)to_double(values[SHAPE_OPT_ROLLING_RESISTANCE], "rolling_resistance");
  }
  if (values[SHAPE_OPT_SENSOR] != Qundef) def->isSensor = RTEST(values[SHAPE_OPT_SENSOR]);
  if (values[SHAPE_OPT_ENABLE_SENSOR_EVENTS] != Qundef) {
    def->enableSensorEvents = RTEST(values[SHAPE_OPT_ENABLE_SENSOR_EVENTS]);
  }
  if (values[SHAPE_OPT_ENABLE_CONTACT_EVENTS] != Qundef) {
    def->enableContactEvents = RTEST(values[SHAPE_OPT_ENABLE_CONTACT_EVENTS]);
  }
  if (values[SHAPE_OPT_ENABLE_HIT_EVENTS] != Qundef) {
    def->enableHitEvents = RTEST(values[SHAPE_OPT_ENABLE_HIT_EVENTS]);
  }
  if (values[SHAPE_OPT_CATEGORY_BITS] != Qundef) {
    def->filter.categoryBits = to_u64(values[SHAPE_OPT_CATEGORY_BITS], "category_bits");
  }
  if (values[SHAPE_OPT_MASK_BITS] != Qundef) {
    def->filter.maskBits = to_u64(values[SHAPE_OPT_MASK_BITS], "mask_bits");
  }
  if (values[SHAPE_OPT_GROUP_INDEX] != Qundef) {
    def->filter.groupIndex = to_int(values[SHAPE_OPT_GROUP_INDEX], "group_index");
  }
}

static VALUE body_create_sphere_shape(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);

  // Required keywords must come first for rb_get_kwargs.
  const char *names[2 + SHAPE_OPT_COUNT] = { "radius", "center" };
  for (int i = 0; i < SHAPE_OPT_COUNT; i++) names[2 + i] = SHAPE_OPT_NAMES[i];

  VALUE values[2 + SHAPE_OPT_COUNT];
  scan_keywords(argc, argv, names, 2 + SHAPE_OPT_COUNT, 1, values);

  double radius = to_double(values[0], "radius");
  if (!(radius > 0.0) || !isfinite(radius)) {
    rb_raise(rb_eArgError, "radius must be a positive number");
  }

  b3Vec3 center = values[1] != Qundef ? parse_vec3(values[1], "center") : (b3Vec3){ 0.0f, 0.0f, 0.0f };
  b3ShapeDef def = b3DefaultShapeDef();
  apply_shape_options(&def, values + 2);

  b3Sphere sphere = { center, (float)radius };
  b3ShapeId id = b3CreateSphereShape(body->id, &def, &sphere);
  if (!b3Shape_IsValid(id)) {
    rb_raise(eError, "failed to create sphere shape");
  }
  return wrap_shape(body->world, id);
}

static VALUE body_create_box_shape(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);

  const char *names[3 + SHAPE_OPT_COUNT] = { "half_extents", "center", "rotation" };
  for (int i = 0; i < SHAPE_OPT_COUNT; i++) names[3 + i] = SHAPE_OPT_NAMES[i];

  VALUE values[3 + SHAPE_OPT_COUNT];
  scan_keywords(argc, argv, names, 3 + SHAPE_OPT_COUNT, 1, values);

  b3Vec3 half_extents = parse_vec3(values[0], "half_extents");
  if (!(half_extents.x > 0.0f && half_extents.y > 0.0f && half_extents.z > 0.0f)) {
    rb_raise(rb_eArgError, "half_extents must be positive");
  }

  b3Vec3 center = values[1] != Qundef ? parse_vec3(values[1], "center") : (b3Vec3){ 0.0f, 0.0f, 0.0f };
  b3Quat rotation = values[2] != Qundef ? parse_quat(values[2], "rotation") : b3Quat_identity;

  b3ShapeDef def = b3DefaultShapeDef();
  apply_shape_options(&def, values + 3);

  b3BoxHull hull = b3MakeTransformedBoxHull(half_extents.x, half_extents.y, half_extents.z, (b3Transform){ center, rotation });
  b3ShapeId id = b3CreateHullShape(body->id, &def, &hull.base);
  if (!b3Shape_IsValid(id)) {
    rb_raise(eError, "failed to create box shape");
  }
  return wrap_shape(body->world, id);
}

static VALUE body_create_capsule_shape(int argc, VALUE *argv, VALUE self) {
  body_t *body = body_ptr_live(self);

  const char *names[3 + SHAPE_OPT_COUNT] = { "radius", "center1", "center2" };
  for (int i = 0; i < SHAPE_OPT_COUNT; i++) names[3 + i] = SHAPE_OPT_NAMES[i];

  VALUE values[3 + SHAPE_OPT_COUNT];
  scan_keywords(argc, argv, names, 3 + SHAPE_OPT_COUNT, 1, values);

  double radius = to_double(values[0], "radius");
  if (!(radius > 0.0) || !isfinite(radius)) {
    rb_raise(rb_eArgError, "radius must be a positive number");
  }

  b3Vec3 center1 = values[1] != Qundef ? parse_vec3(values[1], "center1") : (b3Vec3){ 0.0f, 0.0f, 0.0f };
  b3Vec3 center2 = values[2] != Qundef ? parse_vec3(values[2], "center2") : (b3Vec3){ 0.0f, 0.0f, 0.0f };
  b3ShapeDef def = b3DefaultShapeDef();
  apply_shape_options(&def, values + 3);

  b3Capsule capsule = { center1, center2, (float)radius };
  b3ShapeId id = b3CreateCapsuleShape(body->id, &def, &capsule);
  if (!b3Shape_IsValid(id)) {
    rb_raise(eError, "failed to create capsule shape");
  }
  return wrap_shape(body->world, id);
}

static VALUE body_shapes(VALUE self) {
  body_t *body = body_ptr_live(self);

  int count = b3Body_GetShapeCount(body->id);
  if (count <= 0) {
    return rb_ary_new();
  }

  b3ShapeId *ids = ALLOC_N(b3ShapeId, count);
  int written = b3Body_GetShapes(body->id, ids, count);

  VALUE result = rb_ary_new_capa(written);
  for (int i = 0; i < written; i++) {
    rb_ary_push(result, wrap_shape(body->world, ids[i]));
  }
  xfree(ids);
  return result;
}

static VALUE shape_valid_p(VALUE self) {
  shape_t *shape = shape_ptr(self);
  world_t *world = world_ptr(shape->world);
  if (world->destroyed) return Qfalse;
  return b3Shape_IsValid(shape->id) ? Qtrue : Qfalse;
}

static VALUE shape_destroy(int argc, VALUE *argv, VALUE self) {
  shape_t *shape = shape_ptr(self);

  VALUE opts = Qnil;
  rb_scan_args(argc, argv, "0:", &opts);
  bool update_body_mass = true;
  if (!NIL_P(opts)) {
    ID id = rb_intern("update_body_mass");
    VALUE value = Qundef;
    rb_get_kwargs(opts, &id, 0, 1, &value);
    if (value != Qundef) update_body_mass = RTEST(value);
  }

  world_t *world = world_ptr(shape->world);
  if (!world->destroyed && b3Shape_IsValid(shape->id)) {
    b3DestroyShape(shape->id, update_body_mass);
  }
  return Qnil;
}

static VALUE shape_get_type(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  switch (b3Shape_GetType(shape->id)) {
    case b3_sphereShape:
      return ID2SYM(rb_intern("sphere"));
    case b3_capsuleShape:
      return ID2SYM(rb_intern("capsule"));
    case b3_hullShape:
      return ID2SYM(rb_intern("hull"));
    case b3_meshShape:
      return ID2SYM(rb_intern("mesh"));
    case b3_heightShape:
      return ID2SYM(rb_intern("height_field"));
    case b3_compoundShape:
      return ID2SYM(rb_intern("compound"));
    default:
      return Qnil;
  }
}

static VALUE shape_get_body(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return wrap_body(shape->world, b3Shape_GetBody(shape->id));
}

static VALUE shape_sensor_p(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return b3Shape_IsSensor(shape->id) ? Qtrue : Qfalse;
}

static VALUE shape_get_density(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return rb_float_new(b3Shape_GetDensity(shape->id));
}

static VALUE shape_set_density(VALUE self, VALUE value) {
  shape_t *shape = shape_ptr_live(self);
  b3Shape_SetDensity(shape->id, (float)to_double(value, "density"), true);
  return value;
}

static VALUE shape_get_friction(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return rb_float_new(b3Shape_GetFriction(shape->id));
}

static VALUE shape_set_friction(VALUE self, VALUE value) {
  shape_t *shape = shape_ptr_live(self);
  b3Shape_SetFriction(shape->id, (float)to_double(value, "friction"));
  return value;
}

static VALUE shape_get_restitution(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return rb_float_new(b3Shape_GetRestitution(shape->id));
}

static VALUE shape_set_restitution(VALUE self, VALUE value) {
  shape_t *shape = shape_ptr_live(self);
  b3Shape_SetRestitution(shape->id, (float)to_double(value, "restitution"));
  return value;
}

static VALUE shape_get_rolling_resistance(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial(shape->id);
  return rb_float_new(material.rollingResistance);
}

static VALUE shape_set_rolling_resistance(VALUE self, VALUE value) {
  shape_t *shape = shape_ptr_live(self);
  b3SurfaceMaterial material = b3Shape_GetSurfaceMaterial(shape->id);
  material.rollingResistance = (float)to_double(value, "rolling_resistance");
  b3Shape_SetSurfaceMaterial(shape->id, material);
  return value;
}

static VALUE filter_to_ruby(b3Filter filter) {
  VALUE result = rb_hash_new();
  rb_hash_aset(result, ID2SYM(rb_intern("category_bits")), ULL2NUM(filter.categoryBits));
  rb_hash_aset(result, ID2SYM(rb_intern("mask_bits")), ULL2NUM(filter.maskBits));
  rb_hash_aset(result, ID2SYM(rb_intern("group_index")), INT2NUM(filter.groupIndex));
  return result;
}

static VALUE shape_get_filter(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return filter_to_ruby(b3Shape_GetFilter(shape->id));
}

static VALUE shape_set_filter(VALUE self, VALUE value) {
  shape_t *shape = shape_ptr_live(self);
  static const char *const allowed[] = { "category_bits", "mask_bits", "group_index" };
  validate_hash_keys(value, allowed, 3, "filter");

  // Unspecified keys keep their current value.
  b3Filter filter = b3Shape_GetFilter(shape->id);

  VALUE field = rb_hash_lookup2(value, ID2SYM(rb_intern("category_bits")), Qundef);
  if (field != Qundef) filter.categoryBits = to_u64(field, "category_bits");

  field = rb_hash_lookup2(value, ID2SYM(rb_intern("mask_bits")), Qundef);
  if (field != Qundef) filter.maskBits = to_u64(field, "mask_bits");

  field = rb_hash_lookup2(value, ID2SYM(rb_intern("group_index")), Qundef);
  if (field != Qundef) filter.groupIndex = to_int(field, "group_index");

  b3Shape_SetFilter(shape->id, filter, false);
  return value;
}

static VALUE shape_contact_events_p(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return b3Shape_AreContactEventsEnabled(shape->id) ? Qtrue : Qfalse;
}

static VALUE shape_set_contact_events(VALUE self, VALUE value) {
  shape_t *shape = shape_ptr_live(self);
  b3Shape_EnableContactEvents(shape->id, RTEST(value));
  return value;
}

static VALUE shape_sensor_events_p(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return b3Shape_AreSensorEventsEnabled(shape->id) ? Qtrue : Qfalse;
}

static VALUE shape_set_sensor_events(VALUE self, VALUE value) {
  shape_t *shape = shape_ptr_live(self);
  b3Shape_EnableSensorEvents(shape->id, RTEST(value));
  return value;
}

static VALUE shape_hit_events_p(VALUE self) {
  shape_t *shape = shape_ptr_live(self);
  return b3Shape_AreHitEventsEnabled(shape->id) ? Qtrue : Qfalse;
}

static VALUE shape_set_hit_events(VALUE self, VALUE value) {
  shape_t *shape = shape_ptr_live(self);
  b3Shape_EnableHitEvents(shape->id, RTEST(value));
  return value;
}

// ---------------------------------------------------------------------------
// Handle equality
// ---------------------------------------------------------------------------

static bool body_id_equal(b3BodyId a, b3BodyId b) {
  return a.index1 == b.index1 && a.world0 == b.world0 && a.generation == b.generation;
}

static bool shape_id_equal(b3ShapeId a, b3ShapeId b) {
  return a.index1 == b.index1 && a.world0 == b.world0 && a.generation == b.generation;
}

static VALUE body_equal(VALUE self, VALUE other) {
  if (!rb_obj_is_kind_of(other, cBody)) return Qfalse;
  body_t *a = body_ptr(self);
  body_t *b = body_ptr(other);
  if (a->world != b->world) return Qfalse;
  return body_id_equal(a->id, b->id) ? Qtrue : Qfalse;
}

static VALUE body_hash(VALUE self) {
  body_t *body = body_ptr(self);
  uint64_t hash = ((uint64_t)(uint32_t)body->id.index1 << 32) ^
                  ((uint64_t)body->id.world0 << 16) ^
                  (uint64_t)body->id.generation;
  hash ^= NUM2ULL(rb_obj_id(body->world));
  return ULL2NUM(hash);
}

static VALUE shape_equal(VALUE self, VALUE other) {
  if (!rb_obj_is_kind_of(other, cShape)) return Qfalse;
  shape_t *a = shape_ptr(self);
  shape_t *b = shape_ptr(other);
  if (a->world != b->world) return Qfalse;
  return shape_id_equal(a->id, b->id) ? Qtrue : Qfalse;
}

static VALUE shape_hash(VALUE self) {
  shape_t *shape = shape_ptr(self);
  uint64_t hash = ((uint64_t)(uint32_t)shape->id.index1 << 32) ^
                  ((uint64_t)shape->id.world0 << 16) ^
                  (uint64_t)shape->id.generation;
  hash ^= NUM2ULL(rb_obj_id(shape->world));
  return ULL2NUM(hash);
}

// ---------------------------------------------------------------------------
// Extension init
// ---------------------------------------------------------------------------

// Internal entry point used by Box3D::Configuration#vector_adapter=.
static VALUE native_set_vector_adapter(VALUE self, VALUE adapter) {
  if (adapter == ID2SYM(rb_intern("matrix"))) {
    cVector = rb_const_get(rb_cObject, rb_intern("Vector"));
    id_elements = rb_intern("@elements");
    active_vector_adapter = &vector_adapter_matrix;
  } else if (adapter == ID2SYM(rb_intern("cglm"))) {
    VALUE mCGLM = rb_const_get(rb_cObject, rb_intern("CGLM"));
    cVec3 = rb_const_get(mCGLM, rb_intern("Vec3"));
    cQuat = rb_const_get(mCGLM, rb_intern("Quat"));
    VALUE vec_probe = rb_obj_alloc(cVec3);
    VALUE quat_probe = rb_obj_alloc(cQuat);
    if (!RB_TYPE_P(vec_probe, T_DATA) || !RTYPEDDATA_P(vec_probe) ||
        !RB_TYPE_P(quat_probe, T_DATA) || !RTYPEDDATA_P(quat_probe)) {
      rb_raise(rb_eArgError, "The :cglm adapter requires TypedData-based CGLM::Vec3 and CGLM::Quat");
    }
    cglm_vec3_data_type = RTYPEDDATA_TYPE(vec_probe);
    cglm_quat_data_type = RTYPEDDATA_TYPE(quat_probe);
    verify_cglm_layout(vec_probe, 3, "CGLM::Vec3");
    verify_cglm_layout(quat_probe, 4, "CGLM::Quat");
    active_vector_adapter = &vector_adapter_cglm;
  } else if (adapter == ID2SYM(rb_intern("array"))) {
    active_vector_adapter = &vector_adapter_array;
  } else {
    rb_raise(rb_eArgError, "unknown vector adapter");
  }
  return adapter;
}

void Init_box3d_native(void) {
  mBox3D = rb_define_module("Box3D");
  eError = rb_define_class_under(mBox3D, "Error", rb_eStandardError);

  VALUE mNative = rb_define_module_under(mBox3D, "Native");
  rb_define_module_function(mNative, "set_vector_adapter", native_set_vector_adapter, 1);

  cWorld = rb_define_class_under(mBox3D, "World", rb_cObject);
  rb_define_alloc_func(cWorld, world_alloc);
  rb_define_private_method(cWorld, "initialize", world_initialize, -1);
  rb_define_method(cWorld, "valid?", world_valid_p, 0);
  rb_define_method(cWorld, "destroy", world_destroy, 0);
  rb_define_method(cWorld, "gravity", world_get_gravity, 0);
  rb_define_method(cWorld, "gravity=", world_set_gravity, 1);
  rb_define_method(cWorld, "step", world_step, -1);
  rb_define_method(cWorld, "create_body", world_create_body, -1);
  rb_define_method(cWorld, "contact_begin_events_raw", world_contact_begin_events_raw, 0);
  rb_define_method(cWorld, "contact_end_events_raw", world_contact_end_events_raw, 0);
  rb_define_method(cWorld, "contact_hit_events_raw", world_contact_hit_events_raw, 0);
  rb_define_method(cWorld, "sensor_begin_events_raw", world_sensor_begin_events_raw, 0);
  rb_define_method(cWorld, "sensor_end_events_raw", world_sensor_end_events_raw, 0);
  rb_define_method(cWorld, "cast_ray_closest_raw", world_cast_ray_closest_raw, -1);

  cBody = rb_define_class_under(mBox3D, "Body", rb_cObject);
  rb_undef_alloc_func(cBody);
  rb_define_method(cBody, "valid?", body_valid_p, 0);
  rb_define_method(cBody, "destroy", body_destroy, 0);
  rb_define_method(cBody, "type", body_get_type, 0);
  rb_define_method(cBody, "type=", body_set_type, 1);
  rb_define_method(cBody, "position", body_get_position, 0);
  rb_define_method(cBody, "position=", body_set_position, 1);
  rb_define_method(cBody, "rotation", body_get_rotation, 0);
  rb_define_method(cBody, "rotation=", body_set_rotation, 1);
  rb_define_method(cBody, "transform", body_get_transform, 0);
  rb_define_method(cBody, "set_transform", body_set_transform, 2);
  rb_define_method(cBody, "linear_velocity", body_get_linear_velocity, 0);
  rb_define_method(cBody, "linear_velocity=", body_set_linear_velocity, 1);
  rb_define_method(cBody, "angular_velocity", body_get_angular_velocity, 0);
  rb_define_method(cBody, "angular_velocity=", body_set_angular_velocity, 1);
  rb_define_method(cBody, "linear_damping", body_get_linear_damping, 0);
  rb_define_method(cBody, "linear_damping=", body_set_linear_damping, 1);
  rb_define_method(cBody, "angular_damping", body_get_angular_damping, 0);
  rb_define_method(cBody, "angular_damping=", body_set_angular_damping, 1);
  rb_define_method(cBody, "gravity_scale", body_get_gravity_scale, 0);
  rb_define_method(cBody, "gravity_scale=", body_set_gravity_scale, 1);
  rb_define_method(cBody, "mass", body_get_mass, 0);
  rb_define_method(cBody, "inverse_mass", body_get_inverse_mass, 0);
  rb_define_method(cBody, "local_center_of_mass", body_get_local_center_of_mass, 0);
  rb_define_method(cBody, "world_center_of_mass", body_get_world_center_of_mass, 0);
  rb_define_method(cBody, "awake?", body_awake_p, 0);
  rb_define_method(cBody, "awake=", body_set_awake, 1);
  rb_define_method(cBody, "sleep_enabled?", body_sleep_enabled_p, 0);
  rb_define_method(cBody, "sleep_enabled=", body_set_sleep_enabled, 1);
  rb_define_method(cBody, "sleep_threshold", body_get_sleep_threshold, 0);
  rb_define_method(cBody, "sleep_threshold=", body_set_sleep_threshold, 1);
  rb_define_method(cBody, "bullet?", body_bullet_p, 0);
  rb_define_method(cBody, "bullet=", body_set_bullet, 1);
  rb_define_method(cBody, "enabled?", body_enabled_p, 0);
  rb_define_method(cBody, "enabled=", body_set_enabled, 1);
  rb_define_method(cBody, "motion_locks", body_get_motion_locks, 0);
  rb_define_method(cBody, "motion_locks=", body_set_motion_locks, 1);
  rb_define_method(cBody, "name", body_get_name, 0);
  rb_define_method(cBody, "name=", body_set_name, 1);
  rb_define_method(cBody, "world_point", body_world_point, 1);
  rb_define_method(cBody, "local_point", body_local_point, 1);
  rb_define_method(cBody, "world_vector", body_world_vector, 1);
  rb_define_method(cBody, "local_vector", body_local_vector, 1);
  rb_define_method(cBody, "world_point_velocity", body_world_point_velocity, 1);
  rb_define_method(cBody, "apply_force", body_apply_force, -1);
  rb_define_method(cBody, "apply_force_to_center", body_apply_force_to_center, -1);
  rb_define_method(cBody, "apply_torque", body_apply_torque, -1);
  rb_define_method(cBody, "apply_linear_impulse", body_apply_linear_impulse, -1);
  rb_define_method(cBody, "apply_linear_impulse_to_center", body_apply_linear_impulse_to_center, -1);
  rb_define_method(cBody, "apply_angular_impulse", body_apply_angular_impulse, -1);
  rb_define_method(cBody, "create_sphere_shape", body_create_sphere_shape, -1);
  rb_define_method(cBody, "create_box_shape", body_create_box_shape, -1);
  rb_define_method(cBody, "create_capsule_shape", body_create_capsule_shape, -1);
  rb_define_method(cBody, "shapes", body_shapes, 0);
  rb_define_method(cBody, "==", body_equal, 1);
  rb_define_method(cBody, "eql?", body_equal, 1);
  rb_define_method(cBody, "hash", body_hash, 0);

  cShape = rb_define_class_under(mBox3D, "Shape", rb_cObject);
  rb_undef_alloc_func(cShape);
  rb_define_method(cShape, "valid?", shape_valid_p, 0);
  rb_define_method(cShape, "destroy", shape_destroy, -1);
  rb_define_method(cShape, "type", shape_get_type, 0);
  rb_define_method(cShape, "body", shape_get_body, 0);
  rb_define_method(cShape, "sensor?", shape_sensor_p, 0);
  rb_define_method(cShape, "density", shape_get_density, 0);
  rb_define_method(cShape, "density=", shape_set_density, 1);
  rb_define_method(cShape, "friction", shape_get_friction, 0);
  rb_define_method(cShape, "friction=", shape_set_friction, 1);
  rb_define_method(cShape, "restitution", shape_get_restitution, 0);
  rb_define_method(cShape, "restitution=", shape_set_restitution, 1);
  rb_define_method(cShape, "rolling_resistance", shape_get_rolling_resistance, 0);
  rb_define_method(cShape, "rolling_resistance=", shape_set_rolling_resistance, 1);
  rb_define_method(cShape, "filter", shape_get_filter, 0);
  rb_define_method(cShape, "filter=", shape_set_filter, 1);
  rb_define_method(cShape, "contact_events?", shape_contact_events_p, 0);
  rb_define_method(cShape, "contact_events=", shape_set_contact_events, 1);
  rb_define_method(cShape, "sensor_events?", shape_sensor_events_p, 0);
  rb_define_method(cShape, "sensor_events=", shape_set_sensor_events, 1);
  rb_define_method(cShape, "hit_events?", shape_hit_events_p, 0);
  rb_define_method(cShape, "hit_events=", shape_set_hit_events, 1);
  rb_define_method(cShape, "==", shape_equal, 1);
  rb_define_method(cShape, "eql?", shape_equal, 1);
  rb_define_method(cShape, "hash", shape_hash, 0);
}
