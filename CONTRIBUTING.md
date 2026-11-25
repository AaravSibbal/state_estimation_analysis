# Contributing

How this codebase is laid out, how to build and test it, and the rules we follow when writing code. If something here is unclear or wrong, ask or open a PR to fix this file.

---

## Project layout

```
.
├── Makefile
├── data/                     BROAD dataset trials (.zoro)
├── src/
│   ├── main.c                benchmark entry point (not linked into tests)
│   ├── analysis.h
│   ├── filters/              attitude filters (madgwick, mahony, my_mahony)
│   ├── math/                 float_util, vec3, quaternion (header-only)
│   └── zoro/                 .zoro file format reader/writer
├── tests/                    mirrors src/
│   ├── filters/
│   ├── math/
│   └── zoro/
├── third_party/
│   └── unity/                Unity test framework (do not modify)
└── build/                    generated, never commit
```

**Rules**

- `src/` contains only our code. External code goes in `third_party/`.
- `tests/` mirrors `src/`. The test for `src/<dir>/<module>.c|h` is `tests/<dir>/test_<module>.c`.
  If a module has no matching test file, it is untested.
- Everything the build generates goes in `build/`, which mirrors the source tree. Never commit `build/`.

---

## Building and running tests

Requires `gcc` and `make`. On Windows, using WSL is recommended:

```bash
cd /mnt/c/path/to/repo
make test
```

| Command      | What it does                                         |
|--------------|------------------------------------------------------|
| `make`       | Build all test binaries into `build/bin/`            |
| `make test`  | Build and run every test; stops at the first failure |
| `make clean` | Delete `build/`                                      |

The Makefile also runs under native Windows `make`, but WSL is what we test on.

### Adding a test

1. Create `tests/<dir>/test_<module>.c` (see the template below).
2. Add it to `TESTS` in the Makefile.
3. If the module has a `.c` file (not header-only), add it to `SRCS`.
4. Run `make test`.

> Makefile recipe lines **must** start with a tab, not spaces. If you get `missing separator`, your editor converted them.

---

## Code conventions

### Naming

- Functions: `module_verb()`, e.g. `vec3_normalize()`, `quat_mul()`, `zoro_read_header()`.
- Types: `module_t`, e.g. `vec3_t`, `quat_t`, `mahony_t`.
- Constants and macros: `MODULE_NAME` in caps, e.g. `VEC3_NORM_SQ_MIN`, `FLOAT_EPS`.
- File names are lowercase and match the module, e.g. `my_mahony.c`, not `MahonyAHRS.c`.

### Includes

Include paths are relative to `src/`:

```c
#include "math/vec3.h"      // yes
#include "vec3.h"           // no
```

Every header has include guards.

### No global state

Pass state in through a struct pointer instead of using file-level globals:

```c
typedef struct { float q[4]; float kp, ki; float integral[3]; } mahony_t;

void mahony_init(mahony_t *f, float kp, float ki);
void mahony_update(mahony_t *f, const float gyro[3], const float accel[3], float dt);
```

Why:
- Tests can create a fresh instance each time, so test results don't depend on run order.
- Several filters can run side by side.
- Two modules can't clash on symbol names like `q0`.

Static allocation is still fine. The owner (e.g. `main.c` or a task) declares `static mahony_t g_attitude;`.

**No `static` local variables** inside functions unless you deliberately want state that persists between calls.
They are shared across calls and across RTOS tasks.

### Header-only functions

Functions defined in a header must be `static inline`. Otherwise, two `.c` files that include the header will fail to link with "multiple definition" errors.

### Const correctness

If a function doesn't modify what a pointer points to, take `const T *`.

### Dependencies

Dependencies go one way. Lower layers never include higher ones:

```
float_util  ←  vec3  ←  quaternion  ←  filters  ←  main
```

---

## Error handling: `assert` vs return values

- **`assert` is for programmer errors**: things that can only happen if the code is wrong, such as a NULL pointer passed in.
  Asserts are removed in release builds (`-DNDEBUG`), so never rely on them for runtime checks.
- **Return a status for bad data**: things that can happen at runtime, such as a zero/NaN sensor reading or a corrupt file.
  The caller decides what to do.

```c
// returns false and leaves *v untouched if it can't be normalized
bool vec3_normalize(vec3_t *v);

if (!vec3_normalize(&accel)) {
    // skip accelerometer correction this step
}
```

Document the return contract in a comment above the function in the header. Teammates read headers, not tests.

---

## Floating-point rules

1. **Never compare floats with `==`.** Use `is_equalsf(a, b, eps)` from `math/float_util.h`.
   (Comparing against an exact `0.0f` you assigned yourself is fine.)
2. **Guard every divide, `sqrtf`, `asinf`, and `acosf`** against zero or out-of-range input.
3. **Use `isfinite()`, not `isnan()` or `isnanf()`.** `isfinite()` is standard C99 and rejects both NaN and ±inf.
4. **Write range checks so NaN fails them.** Every comparison with NaN is false, so phrase the check as "this is a good value" and negate it:
   ```c
   if (!(n2 >= MIN)) return false;   // rejects small values AND NaN
   if (n2 < MIN)     return false;   // lets NaN through
   ```
5. **Name your thresholds** (`VEC3_NORM_SQ_MIN`, `FLOAT_EPS`) and write a comment explaining why the value was chosen.
6. **Validate at boundaries**: sensor input, file parsing, and before actuator output. Code between those points can trust its inputs.
7. **Never build with `-ffast-math`.** It tells the compiler NaN and inf can't happen, so it may delete our `isfinite` checks.

---

## Testing guidelines

We use [Unity](https://github.com/ThrowTheSwitch/Unity) (ThrowTheSwitch).

### What to test

Write a test for each distinct behaviour, not a fixed number per function:

- **A known answer**: an output you worked out by hand or from a reference (e.g. a 3-4-5 vector normalizes to 0.6, 0.8, 0).
- **Edge cases**: zero, `-0.0f`, negatives, very small (`1e-20f`), very large (`1e20f`), NaN, inf.
- **Invariants**: properties that must always hold (normalized output has norm 1; `q * conj(q)` is the identity).
- **Every branch**: each `if` path gets a test.

For filters, prefer **scenario tests** over single-step tests, e.g. stationary and level stays at identity, a constant gyro rate integrates to the expected angle, a tilted stationary accel converges to the tilt.

Not everything needs a test. Test code other code depends on (math, filters, parsers). Exploratory or throwaway code doesn't need one.

### Rules

- In tests, use Unity's float assertions (`TEST_ASSERT_FLOAT_WITHIN`), **not** `is_equalsf`.
  Unity prints expected vs actual values, and the code under test shouldn't be used to check its own results.
- Each test checks one behaviour, and its name says what that is:
  `test_normalize_rejects_tiny_vector`, not `test_normalize_3`.
- Reset any state in `setUp()` so tests don't depend on each other.

### Template

```c
#include "unity.h"
#include "math/vec3.h"

#define TOL 1e-6f

void setUp(void)    { }   // runs before every test
void tearDown(void) { }   // runs after every test

void test_normalize_known_answer_3_4_0(void) {
    vec3_t v = {3, 4, 0};
    TEST_ASSERT_TRUE(vec3_normalize(&v));
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.6f, v.x);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.8f, v.y);
    TEST_ASSERT_FLOAT_WITHIN(TOL, 0.0f, v.z);
}

void test_normalize_rejects_zero_and_leaves_it(void) {
    vec3_t v = {0, 0, 0};
    TEST_ASSERT_FALSE(vec3_normalize(&v));
}

int main(void) {
    UNITY_BEGIN();
    RUN_TEST(test_normalize_known_answer_3_4_0);
    RUN_TEST(test_normalize_rejects_zero_and_leaves_it);
    return UNITY_END();
}
```

### Common assertions

| Assertion | Use |
|---|---|
| `TEST_ASSERT_TRUE(x)` / `TEST_ASSERT_FALSE(x)` | booleans, return status |
| `TEST_ASSERT_EQUAL_INT(exp, act)` (`_UINT8`, `_HEX32`, ...) | integers, register values, bytes |
| `TEST_ASSERT_FLOAT_WITHIN(tol, exp, act)` | floats, always use a tolerance |
| `TEST_ASSERT_EQUAL_FLOAT_ARRAY(exp, act, n)` | float arrays |
| `TEST_ASSERT_EQUAL_MEMORY(exp, act, len)` | raw buffers, packets, file headers |
| `TEST_ASSERT_NULL(p)` / `TEST_ASSERT_NOT_NULL(p)` | pointers |
| `TEST_IGNORE()` | skip an unfinished test |

Add `_MESSAGE` to any assertion to attach a message string.

---

## Before opening a PR

- [ ] `make test` passes
- [ ] New or changed module code has tests covering the cases above
- [ ] Builds with no warnings (`-Wall -Wextra`)
- [ ] Public functions have a comment in the header describing behaviour and return contract
- [ ] No new globals; no `==` on floats
- [ ] Nothing in `build/` committed

---

## References

- Unity repo and docs: https://github.com/ThrowTheSwitch/Unity
  (see `docs/UnityGettingStartedGuide.md` and `docs/UnityAssertionsReference.md`)
- `isfinite`: https://en.cppreference.com/w/c/numeric/math/isfinite
- `isnan` and NaN comparison behaviour: https://en.cppreference.com/w/c/numeric/math/isnan
- Floating-point background (optional, in-depth): David Goldberg, *What Every Computer Scientist Should Know About Floating-Point Arithmetic* (1991)