#include "../../src/math/quaternion.h"
#include "../../third_party/unity/unity.h"
// #include "unity_internals.h"
#include <math.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>

void setUp(void);
void tearDown(void);

void setUp(void){}
void tearDown(void){}

#define zero_f 0.0f

static void test_quat_is_finite_true(void){
    quaternion_t q;
    quat_init(&q, -zero_f, zero_f, zero_f, zero_f); 
    TEST_ASSERT_TRUE(quat_is_finite(&q));
    quat_init(&q, 1.0f, 1.0f, 1.0f, 1.0f);
    TEST_ASSERT_TRUE(quat_is_finite(&q));
    quat_init(&q, 1e-12f, 1.0f, 1.0f, 1.0f);
    TEST_ASSERT_TRUE(quat_is_finite(&q));
    quat_init(&q, 1e-30f, 1.0f, 1.0f, 1.0f);
    TEST_ASSERT_TRUE(quat_is_finite(&q));
}

static void test_quat_is_finite_false(void){
    quaternion_t q;
    // propagate nan accross the board;
    quat_init(&q, NAN, zero_f, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, NAN, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, zero_f, NAN, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q,zero_f, zero_f, zero_f, NAN);
    TEST_ASSERT_FALSE(quat_is_finite(&q));

    // propagate +infinity accorss the board;

    quat_init(&q, INFINITY, zero_f, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, INFINITY, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, zero_f,INFINITY, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q,zero_f, zero_f, zero_f, INFINITY);
    TEST_ASSERT_FALSE(quat_is_finite(&q));

    quat_init(&q, -INFINITY, zero_f, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, -INFINITY, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, zero_f,-INFINITY, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q,zero_f, zero_f, zero_f, -INFINITY);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
}

static float random_float_range(float min, float max){
    float scale = (float)rand() / (float)RAND_MAX;
    return min+scale * (max-min);
}

static void quat_init_rand(quaternion_t *self, float min, float max){
    assert(self != NULL);
    quat_init(
        self, 
        random_float_range(min, max),
        random_float_range(min, max),
        random_float_range(min, max),
        random_float_range(min, max)
    );
}

static void test_quat_multiply_on_identities(void){
    srand((unsigned int)time(NULL));

    quaternion_t q1, q2, q3, rhs, lhs, temp;
    float min = -1.0f;
    float max = 1.0f;
    float eps = 1e-5f;
    // testing (p ⊗ q) ⊗ r = p ⊗ (q ⊗ r)
    for(int i=0; i<1000; i++){
        quat_init_rand(&q1, min, max);
        quat_init_rand(&q2, min, max);
        quat_init_rand(&q3, min, max);

        temp = quat_multiply(&q1, &q2);
        rhs = quat_multiply(&temp, &q3);

        temp = quat_multiply(&q2, &q3);
        lhs = quat_multiply(&q1, &temp);

        TEST_ASSERT_TRUE(quat_is_equal(&lhs, &rhs, eps));
    }
}
static void test_quat_multiply_known_values(void){
    float eps = 1e-6f;
    quaternion_t p, q, expected, out;

    // Hamilton basis: i ⊗ j = k  (JPL would give -k)
    quaternion_t i, j, k;
    quat_init(&i, 0, 1, 0, 0);
    quat_init(&j, 0, 0, 1, 0);
    quat_init(&k, 0, 0, 0, 1);
    out = quat_multiply(&i, &j);
    TEST_ASSERT_TRUE(quat_is_equal(&out, &k, eps));

    // General case, exercises every term of the formula
    quat_init(&p, 1, 2, 3, 4);
    quat_init(&q, 5, 6, 7, 8);

    quat_init(&expected, -60, 12, 30, 24);
    out = quat_multiply(&p, &q);
    TEST_ASSERT_TRUE(quat_is_equal(&out, &expected, eps));

    quat_init(&expected, -60, 20, 14, 32);   // order matters
    out = quat_multiply(&q, &p);
    TEST_ASSERT_TRUE(quat_is_equal(&out, &expected, eps));
}

// Component value at the rejection boundary.
// If your check is |q|² < 1e-12 → boundary component is sqrt(1e-12) = 1e-6.
// If your check is |q|  < 1e-12 → set this to 1e-12f.
#define INV_BOUNDARY 1e-6f

static void quat_from_array(quaternion_t *q, const float c[4]){
    quat_init(q, c[0], c[1], c[2], c[3]);
}

// Relative compare. Absolute eps is meaningless at 5e5 or 1e-19.
// Unity's EQUAL_FLOAT uses relative precision (UNITY_FLOAT_PRECISION).
static void assert_quat_rel(const quaternion_t *e, const quaternion_t *a){
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(e->w, a->w, "w");
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(e->x, a->x, "x");
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(e->y, a->y, "y");
    TEST_ASSERT_EQUAL_FLOAT_MESSAGE(e->z, a->z, "z");
}

static void test_quat_inverse_known_values(void){
    float eps = 1e-6f;
    quaternion_t q, expected, out;

    // (1,1,1,1): |q|² = 4 → inverse = conj / 4, exact in float.
    // Catches: missing conjugate (signs), dividing by |q| instead of |q|² (would give 0.5)
    quat_init(&q, 1, 1, 1, 1);
    quat_init(&expected, 0.25f, -0.25f, -0.25f, -0.25f);
    TEST_ASSERT_TRUE(quat_inverse(&q, &out));
    TEST_ASSERT_TRUE(quat_is_equal(&out, &expected, eps));

    // Pure real: (2,0,0,0) → (0.5,0,0,0)
    quat_init(&q, 2, 0, 0, 0);
    quat_init(&expected, 0.5f, 0, 0, 0);
    TEST_ASSERT_TRUE(quat_inverse(&q, &out));
    TEST_ASSERT_TRUE(quat_is_equal(&out, &expected, eps));

    // Basis: i⁻¹ = -i
    quat_init(&q, 0, 1, 0, 0);
    quat_init(&expected, 0, -1, 0, 0);
    TEST_ASSERT_TRUE(quat_inverse(&q, &out));
    TEST_ASSERT_TRUE(quat_is_equal(&out, &expected, eps));

    // General: (1,2,3,4), |q|² = 30 → (1,-2,-3,-4)/30
    quat_init(&q, 1, 2, 3, 4);
    quat_init(&expected, 1.0f/30, -2.0f/30, -3.0f/30, -4.0f/30);
    TEST_ASSERT_TRUE(quat_inverse(&q, &out));
    TEST_ASSERT_TRUE(quat_is_equal(&out, &expected, eps));
}

static void test_quat_inverse_zero_fails(void){
    quaternion_t zero, out;
    quat_init(&zero, 0, 0, 0, 0);
    TEST_ASSERT_FALSE(quat_inverse(&zero, &out));
}

static void test_quat_inverse_aliased(void){
    // self == result must work since the signature allows it
    float eps = 1e-6f;
    quaternion_t q, expected;
    quat_init(&q, 1, 1, 1, 1);
    quat_init(&expected, 0.25f, -0.25f, -0.25f, -0.25f);
    TEST_ASSERT_TRUE(quat_inverse(&q, &q));
    TEST_ASSERT_TRUE(quat_is_equal(&q, &expected, eps));
}

// static float quat_norm_sq(const quaternion_t *q){
//     return q->w*q->w + q->x*q->x + q->y*q->y + q->z*q->z;
// }

static void test_quat_inverse_on_identities(void){
    quaternion_t p, q, p_inv, q_inv, inv_inv, out, pq, pq_inv, rhs, identity;
    float eps = 1e-5f;
    quat_init(&identity, 1, 0, 0, 0);

    for(int i = 0; i < 1000; i++){
        // Reject near-zero quats: inverse blows up and error scales with 1/|q|²
        do { quat_init_rand(&q, -1.0f, 1.0f); } while(quat_norm_sqr(&q) < 0.01f);
        do { quat_init_rand(&p, -1.0f, 1.0f); } while(quat_norm_sqr(&p) < 0.01f);

        TEST_ASSERT_TRUE(quat_inverse(&q, &q_inv));
        TEST_ASSERT_TRUE(quat_inverse(&p, &p_inv));

        // q ⊗ q⁻¹ = 1 and q⁻¹ ⊗ q = 1
        out = quat_multiply(&q, &q_inv);
        TEST_ASSERT_TRUE(quat_is_equal(&out, &identity, eps));
        out = quat_multiply(&q_inv, &q);
        TEST_ASSERT_TRUE(quat_is_equal(&out, &identity, eps));

        // (q⁻¹)⁻¹ = q
        TEST_ASSERT_TRUE(quat_inverse(&q_inv, &inv_inv));
        TEST_ASSERT_TRUE(quat_is_equal(&inv_inv, &q, eps));

        // (p ⊗ q)⁻¹ = q⁻¹ ⊗ p⁻¹   (order reverses)
        pq = quat_multiply(&p, &q);
        TEST_ASSERT_TRUE(quat_inverse(&pq, &pq_inv));
        rhs = quat_multiply(&q_inv, &p_inv);
        TEST_ASSERT_TRUE(quat_is_equal(&pq_inv, &rhs, eps));
    }
}


static void test_quat_inverse_rejects_nonfinite(void){
    const float bad[] = { NAN, INFINITY, -INFINITY };
    quaternion_t q, out;
    char msg[64];

    // Every bad value in every slot. Catches checks that only look at w,
    // or that use isnan() but forget isinf().
    for (int b = 0; b < 3; b++){
        for (int comp = 0; comp < 4; comp++){
            float c[4] = { 1, 1, 1, 1 };
            c[comp] = bad[b];
            quat_from_array(&q, c);
            snprintf(msg, sizeof msg, "value=%f in component %d", (double)bad[b], comp);
            TEST_ASSERT_FALSE_MESSAGE(quat_inverse(&q, &out), msg);
        }
    }
}

static void test_quat_inverse_rejects_norm_overflow(void){
    // Finite inputs whose |q|² overflows float (max ~3.4e38)
    const float cases[][4] = {
        { 1e20f, 0, 0, 0 },
        { 0, 0, 0, -1e20f },
        { 1e19f, 1e19f, 1e19f, 1e19f },   // each square is 1e38, sum is 4e38 → inf
        { 3.4e38f, 0, 0, 0 },             // ~FLT_MAX
    };
    quaternion_t q, out;
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++){
        quat_from_array(&q, cases[i]);
        TEST_ASSERT_FALSE(quat_inverse(&q, &out));
    }
}

static void test_quat_inverse_large_finite(void){
    // Big but |q|² still fits. Must succeed and be correct.
    quaternion_t q, out, expected;

    quat_init(&q, 1e18f, 0, 0, 0);               // |q|² = 1e36
    quat_init(&expected, 1e-18f, 0, 0, 0);
    TEST_ASSERT_TRUE(quat_inverse(&q, &out));
    assert_quat_rel(&expected, &out);

    quat_init(&q, 1e18f, 1e18f, 1e18f, 1e18f);   // |q|² = 4e36
    quat_init(&expected, 2.5e-19f, -2.5e-19f, -2.5e-19f, -2.5e-19f);
    TEST_ASSERT_TRUE(quat_inverse(&q, &out));
    assert_quat_rel(&expected, &out);
}

static void test_quat_inverse_small_norm(void){
    const float B = INV_BOUNDARY;
    quaternion_t q, out, expected;

    // Below threshold → reject
    const float below[][4] = {
        { 0.5f * B, 0, 0, 0 },
        { 0, 0, 0.5f * B, 0 },
        { 0.4f * B, 0.4f * B, 0.4f * B, 0.4f * B },  // only the SUM is below; catches per-component checks
        { 1e-30f, 0, 0, 0 },                          // squares underflow to 0
        { 1e-40f, 0, 0, 0 },                          // subnormal input
        { -0.0f, 0, 0, 0 },                           // negative zero
    };
    for (size_t i = 0; i < sizeof below / sizeof below[0]; i++){
        quat_from_array(&q, below[i]);
        TEST_ASSERT_FALSE(quat_inverse(&q, &out));
    }

    // Just above threshold → accept, and the huge result must be right
    quat_init(&q, 2.0f * B, 0, 0, 0);
    quat_init(&expected, 1.0f / (2.0f * B), 0, 0, 0);
    TEST_ASSERT_TRUE(quat_inverse(&q, &out));
    assert_quat_rel(&expected, &out);

    quat_init(&q, B, B, B, B);                    // |q|² = 4B², above threshold
    float s = 1.0f / (4.0f * B);                  // x / |q|² = B / 4B²
    quat_init(&expected, s, -s, -s, -s);
    TEST_ASSERT_TRUE(quat_inverse(&q, &out));
    assert_quat_rel(&expected, &out);
}


// Bitwise compare: quat_is_equal can't confirm "unchanged" when the input holds NaN (NaN != NaN)
static void assert_quat_bits_equal(const quaternion_t *a, const quaternion_t *b){
    TEST_ASSERT_EQUAL_MEMORY(a, b, sizeof(quaternion_t));
}

// Asserts normalize rejects q AND leaves it untouched
static void assert_normalize_rejects(const float c[4]){
    quaternion_t q, before;
    quat_from_array(&q, c);
    before = q;
    TEST_ASSERT_FALSE(quat_normalize(&q));
    assert_quat_bits_equal(&before, &q);
}

static void test_quat_normalize_known_values(void){
    quaternion_t q, expected;

    quat_init(&q, 1, 1, 1, 1);
    quat_init(&expected, 0.5f, 0.5f, 0.5f, 0.5f);
    TEST_ASSERT_TRUE(quat_normalize(&q));
    assert_quat_rel(&expected, &q);

    quat_init(&q, 0, 3, 0, 4);
    quat_init(&expected, 0, 0.6f, 0, 0.8f);
    TEST_ASSERT_TRUE(quat_normalize(&q));
    assert_quat_rel(&expected, &q);

    quat_init(&q, 2, 0, 0, 0);
    quat_init(&expected, 1, 0, 0, 0);
    TEST_ASSERT_TRUE(quat_normalize(&q));
    assert_quat_rel(&expected, &q);

    // Sign preserved. Normalize must NOT flip to w >= 0 (that's a separate canonicalize step)
    quat_init(&q, -5, 0, 0, 0);
    quat_init(&expected, -1, 0, 0, 0);
    TEST_ASSERT_TRUE(quat_normalize(&q));
    assert_quat_rel(&expected, &q);

    // Already unit: unchanged
    quat_init(&q, 0, 0, 1, 0);
    quat_init(&expected, 0, 0, 1, 0);
    TEST_ASSERT_TRUE(quat_normalize(&q));
    assert_quat_rel(&expected, &q);
}

static void test_quat_normalize_rejects_nonfinite(void){
    // Guards against: `n2 < MIN` lets NaN through. Input must also stay untouched.
    const float bad[] = { NAN, INFINITY, -INFINITY };
    for (int b = 0; b < 3; b++){
        for (int comp = 0; comp < 4; comp++){
            float c[4] = { 1, 1, 1, 1 };
            c[comp] = bad[b];
            assert_normalize_rejects(c);
        }
    }
}

static void test_quat_normalize_rejects_norm_overflow(void){
    const float cases[][4] = {
        { 1e20f, 0, 0, 0 },
        { 0, 0, 0, -1e20f },
        { 1e19f, 1e19f, 1e19f, 1e19f },
        { 3.4e38f, 0, 0, 0 },
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++)
        assert_normalize_rejects(cases[i]);
}

static void test_quat_normalize_small_norm(void){
    const float B = INV_BOUNDARY;
    const float below[][4] = {
        { 0, 0, 0, 0 },
        { -0.0f, 0, 0, 0 },
        { 0.5f * B, 0, 0, 0 },
        { 0.4f * B, 0.4f * B, 0.4f * B, 0.4f * B },  // only the sum is below
        { 1e-30f, 0, 0, 0 },
        { 1e-40f, 0, 0, 0 },
    };
    for (size_t i = 0; i < sizeof below / sizeof below[0]; i++)
        assert_normalize_rejects(below[i]);

    // Just above threshold: tiny input must still normalize to a proper unit quat
    quaternion_t q, expected;
    quat_init(&q, B, B, B, B);
    quat_init(&expected, 0.5f, 0.5f, 0.5f, 0.5f);
    TEST_ASSERT_TRUE(quat_normalize(&q));
    assert_quat_rel(&expected, &q);
}

static void test_quat_normalize_large_finite(void){
    quaternion_t q, expected;
    quat_init(&q, 1e18f, 1e18f, 1e18f, 1e18f);   // |q|² = 4e36, still finite
    quat_init(&expected, 0.5f, 0.5f, 0.5f, 0.5f);
    TEST_ASSERT_TRUE(quat_normalize(&q));
    assert_quat_rel(&expected, &q);
}

static void test_quat_normalize_on_identities(void){
    quaternion_t q, orig, twice;
    float eps = 1e-5f;

    for (int i = 0; i < 1000; i++){
        do { quat_init_rand(&q, -1.0f, 1.0f); } while (quat_norm_sqr(&q) < 0.01f);
        orig = q;

        TEST_ASSERT_TRUE(quat_normalize(&q));

        // Unit length
        TEST_ASSERT_FLOAT_WITHIN(eps, 1.0f, quat_norm_sqr(&q));

        // Direction preserved: reference computed independently of quat_normalize
        float n = sqrtf(quat_norm_sqr(&orig));
        TEST_ASSERT_FLOAT_WITHIN(eps, orig.w / n, q.w);
        TEST_ASSERT_FLOAT_WITHIN(eps, orig.x / n, q.x);
        TEST_ASSERT_FLOAT_WITHIN(eps, orig.y / n, q.y);
        TEST_ASSERT_FLOAT_WITHIN(eps, orig.z / n, q.z);

        // Idempotent: normalizing a unit quat changes (almost) nothing
        twice = q;
        TEST_ASSERT_TRUE(quat_normalize(&twice));
        TEST_ASSERT_TRUE(quat_is_equal(&twice, &q, eps));
    }
}

static const float PI_F = 3.14159265f;

// Rotation of `angle` radians about (ax, ay, az). Axis need not be unit.
static quaternion_t make_axis_angle(float ax, float ay, float az, float angle){
    float n = sqrtf(ax*ax + ay*ay + az*az);
    float s = sinf(0.5f * angle) / n;
    quaternion_t q;
    quat_init(&q, cosf(0.5f * angle), ax * s, ay * s, az * s);
    return q;
}

static void assert_angle_error(const quaternion_t *ref, const quaternion_t *est,
                               float expected, float eps){
    float out = -1.0f;
    TEST_ASSERT_TRUE(quat_calc_angle_error(ref, est, &out));
    TEST_ASSERT_FLOAT_IS_NOT_NAN(out);
    TEST_ASSERT_FLOAT_WITHIN(eps, expected, out);
}

// Asserts rejection, result untouched, and inputs untouched (const really means const)
static void assert_angle_error_rejects(const float a[4], const float b[4]){
    quaternion_t ref, est, ref_before, est_before;
    const float sentinel = 123.0f;
    float out = sentinel;

    quat_from_array(&ref, a);
    quat_from_array(&est, b);
    ref_before = ref;
    est_before = est;

    TEST_ASSERT_FALSE(quat_calc_angle_error(&ref, &est, &out));
    TEST_ASSERT_EQUAL_MEMORY(&sentinel, &out, sizeof(float));
    assert_quat_bits_equal(&ref_before, &ref);
    assert_quat_bits_equal(&est_before, &est);
}

static void test_quat_angle_error_known_values(void){
    float eps = 1e-5f;
    quaternion_t ident, r, e;
    quat_init(&ident, 1, 0, 0, 0);

    // Identical → 0
    assert_angle_error(&ident, &ident, 0.0f, eps);

    // q vs -q → 0 (same orientation)
    quat_init(&e, -1, 0, 0, 0);
    assert_angle_error(&ident, &e, 0.0f, eps);

    // 90° about z
    e = make_axis_angle(0, 0, 1, 0.5f * PI_F);
    assert_angle_error(&ident, &e, 0.5f * PI_F, eps);

    // 60° about x
    e = make_axis_angle(1, 0, 0, PI_F / 3.0f);
    assert_angle_error(&ident, &e, PI_F / 3.0f, eps);

    // 180° about x and about z → pi (dot is exactly 0)
    quat_init(&e, 0, 1, 0, 0);
    assert_angle_error(&ident, &e, PI_F, eps);
    quat_init(&e, 0, 0, 0, 1);
    assert_angle_error(&ident, &e, PI_F, eps);

    // Non-unit inputs: must normalize copies
    quat_init(&r, 2, 0, 0, 0);
    quat_init(&e, 0, 0, 0, 3);
    assert_angle_error(&r, &e, PI_F, eps);

    quat_init(&r, 5, 0, 0, 0);
    quat_init(&e, 1, 0, 0, 1);                       // unnormalized 90° about z
    assert_angle_error(&r, &e, 0.5f * PI_F, eps);

    // Rotation past pi wraps to the shortest angle: (pi + 0.5) → (pi - 0.5)
    e = make_axis_angle(1, 0, 0, PI_F + 0.5f);       // w < 0 here
    assert_angle_error(&ident, &e, PI_F - 0.5f, eps);

    // Near the top of the range
    e = make_axis_angle(0, 1, 0, PI_F - 1e-3f);
    assert_angle_error(&ident, &e, PI_F - 1e-3f, eps);

    // Neither input is identity: error is the RELATIVE rotation
    r = make_axis_angle(0, 0, 1, 0.5f * PI_F);
    e = make_axis_angle(0, 0, 1, 0.5f * PI_F + 0.3f);
    assert_angle_error(&r, &e, 0.3f, eps);
}

static void test_quat_angle_error_small_angles(void){
    // acos-based implementations fail here; atan2-based pass.
    // These are the errors a good attitude filter actually produces.
    quaternion_t ident, r, d, e;
    quat_init(&ident, 1, 0, 0, 0);

    const float angles[] = { 1e-2f, 1e-3f, 1e-4f };
    for (size_t i = 0; i < sizeof angles / sizeof angles[0]; i++){
        e = make_axis_angle(1, 2, 3, angles[i]);
        assert_angle_error(&ident, &e, angles[i], 1e-6f);
    }

    // Small error on top of a non-trivial reference
    r = make_axis_angle(0, 1, 1, 1.0f);
    d = make_axis_angle(1, 0, 0, 1e-3f);
    e = quat_multiply(&r, &d);
    assert_angle_error(&r, &e, 1e-3f, 5e-6f);
}

static void test_quat_angle_error_self_is_zero(void){
    // Catches missing clamp (acos(1.0000001) = NaN) and acos quantization near 1.
    quaternion_t q, neg;
    float eps = 1e-5f;

    for (int i = 0; i < 1000; i++){
        do { quat_init_rand(&q, -1.0f, 1.0f); } while (quat_norm_sqr(&q) < 0.01f);
        quat_init(&neg, -q.w, -q.x, -q.y, -q.z);

        assert_angle_error(&q, &q, 0.0f, eps);
        assert_angle_error(&q, &neg, 0.0f, eps);
    }
}

static void test_quat_angle_error_rejects_nonfinite(void){
    const float good[4] = { 1, 1, 1, 1 };
    const float bad[] = { NAN, INFINITY, -INFINITY };

    // Every bad value, every component, in EITHER input
    for (int b = 0; b < 3; b++){
        for (int comp = 0; comp < 4; comp++){
            float c[4] = { 1, 1, 1, 1 };
            c[comp] = bad[b];
            assert_angle_error_rejects(c, good);
            assert_angle_error_rejects(good, c);
        }
    }
}

static void test_quat_angle_error_rejects_norm_overflow(void){
    const float good[4] = { 1, 1, 1, 1 };
    const float cases[][4] = {
        { 1e20f, 0, 0, 0 },
        { 0, 0, 0, -1e20f },
        { 1e19f, 1e19f, 1e19f, 1e19f },
        { 3.4e38f, 0, 0, 0 },
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++){
        assert_angle_error_rejects(cases[i], good);
        assert_angle_error_rejects(good, cases[i]);
    }
}

static void test_quat_angle_error_small_norm(void){
    const float B = INV_BOUNDARY;
    const float good[4] = { 1, 1, 1, 1 };
    const float below[][4] = {
        { 0, 0, 0, 0 },
        { -0.0f, 0, 0, 0 },
        { 0.5f * B, 0, 0, 0 },
        { 0.4f * B, 0.4f * B, 0.4f * B, 0.4f * B },   // only the sum is below
        { 1e-30f, 0, 0, 0 },
        { 1e-40f, 0, 0, 0 },
    };
    for (size_t i = 0; i < sizeof below / sizeof below[0]; i++){
        assert_angle_error_rejects(below[i], good);
        assert_angle_error_rejects(good, below[i]);
    }

    // Just above threshold: accepted and correct
    quaternion_t r, e;
    quat_init(&r, 2.0f * B, 0, 0, 0);
    quat_init(&e, 0, 0, 0, 2.0f * B);
    assert_angle_error(&r, &e, PI_F, 1e-5f);
}

static void test_quat_angle_error_large_finite(void){
    quaternion_t r, e;
    float eps = 1e-5f;

    quat_init(&r, 1e18f, 0, 0, 0);
    quat_init(&e, 0, 0, 0, 1e18f);
    assert_angle_error(&r, &e, PI_F, eps);

    quat_init(&r, 1e18f, 1e18f, 1e18f, 1e18f);
    quat_init(&e, 1, 1, 1, 1);                         // same orientation, wildly different scale
    assert_angle_error(&r, &e, 0.0f, eps);
}

static void test_quat_angle_error_on_identities(void){
    quaternion_t r, d, e_right, e_left, e_neg, r_scaled, e_scaled;
    float ax, ay, az, a, out_re, out_er;
    float eps = 5e-5f;

    for (int i = 0; i < 1000; i++){
        out_er = NAN;
        out_re = NAN;
        // Non-unit reference on purpose: exercises normalization
        do { quat_init_rand(&r, -1.0f, 1.0f); } while (quat_norm_sqr(&r) < 0.01f);

        do {
            ax = random_float_range(-1.0f, 1.0f);
            ay = random_float_range(-1.0f, 1.0f);
            az = random_float_range(-1.0f, 1.0f);
        } while (ax*ax + ay*ay + az*az < 0.01f);

        // Small angles are test_quat_angle_error_small_angles' job; keep this one about correctness
        a = random_float_range(0.05f, PI_F);
        d = make_axis_angle(ax, ay, az, a);

        // Perturbing on either side gives the same angle
        e_right = quat_multiply(&r, &d);
        e_left  = quat_multiply(&d, &r);
        assert_angle_error(&r, &e_right, a, eps);
        assert_angle_error(&r, &e_left,  a, eps);

        // Symmetric
        TEST_ASSERT_TRUE(quat_calc_angle_error(&r, &e_right, &out_re));
        TEST_ASSERT_TRUE(quat_calc_angle_error(&e_right, &r, &out_er));
        TEST_ASSERT_FLOAT_WITHIN(eps, out_re, out_er);

        // In range [0, pi]
        TEST_ASSERT_TRUE(out_re >= 0.0f);
        TEST_ASSERT_TRUE(out_re <= PI_F + 1e-6f);

        // Sign-invariant
        quat_init(&e_neg, -e_right.w, -e_right.x, -e_right.y, -e_right.z);
        assert_angle_error(&r, &e_neg, a, eps);

        // Scale-invariant, including negative scale
        quat_init(&r_scaled, 2.5f * r.w, 2.5f * r.x, 2.5f * r.y, 2.5f * r.z);
        quat_init(&e_scaled, -0.3f * e_right.w, -0.3f * e_right.x,
                             -0.3f * e_right.y, -0.3f * e_right.z);
        assert_angle_error(&r_scaled, &e_scaled, a, eps);
    }
}

int main(void){
    UNITY_BEGIN();
    RUN_TEST(test_quat_is_finite_true);
    RUN_TEST(test_quat_is_finite_false);

    RUN_TEST(test_quat_multiply_on_identities);
    RUN_TEST(test_quat_multiply_known_values);
    RUN_TEST(test_quat_multiply_on_identities);
    RUN_TEST(test_quat_multiply_known_values);

    RUN_TEST(test_quat_inverse_known_values);
    RUN_TEST(test_quat_inverse_zero_fails);
    RUN_TEST(test_quat_inverse_aliased);
    RUN_TEST(test_quat_inverse_on_identities);
    RUN_TEST(test_quat_inverse_rejects_nonfinite);
    RUN_TEST(test_quat_inverse_rejects_norm_overflow);
    RUN_TEST(test_quat_inverse_large_finite);
    RUN_TEST(test_quat_inverse_small_norm);

    RUN_TEST(test_quat_normalize_known_values);
    RUN_TEST(test_quat_normalize_rejects_nonfinite);
    RUN_TEST(test_quat_normalize_rejects_norm_overflow);
    RUN_TEST(test_quat_normalize_small_norm);
    RUN_TEST(test_quat_normalize_large_finite);
    RUN_TEST(test_quat_normalize_on_identities);

    RUN_TEST(test_quat_angle_error_known_values);
    RUN_TEST(test_quat_angle_error_small_angles);
    RUN_TEST(test_quat_angle_error_self_is_zero);
    RUN_TEST(test_quat_angle_error_rejects_nonfinite);
    RUN_TEST(test_quat_angle_error_rejects_norm_overflow);
    RUN_TEST(test_quat_angle_error_small_norm);
    RUN_TEST(test_quat_angle_error_large_finite);
    RUN_TEST(test_quat_angle_error_on_identities);
    UNITY_END();
    return 0;
}