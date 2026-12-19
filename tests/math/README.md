# `tests/math` - Math Layer Tests

GoogleTest suites for [`src/core/math`](../../src/core/math/README.md).

## Operation and overview

| Item | Value |
| --- | --- |
| Files | `constants_test.cpp`, `vector2_test.cpp`, `vector3_test.cpp` (0 headers, 3 sources) |
| Suites | `ConstantsTest`, `Vector2Test`, `Vector3Test` |
| Under test | `core/math/constants.h`, `core/math/vector2.h`, `core/math/vector3.h` |
| Build | Compiled into the single `AirfoilSimulator_tests` executable (`tests/CMakeLists.txt`), linked with `AirfoilSimulator_core` and `GTest::gtest_main`; GoogleTest v1.17.0 is fetched with `FetchContent` |
| Run | `ctest --test-dir <build> --output-on-failure` (each `TEST` is registered by `gtest_discover_tests`, 30 s discovery timeout) |

Qt is not needed: configure with `-DAIRFOIL_BUILD_GUI=OFF -DBUILD_TESTING=ON`. On MinGW, a `TEST_LAUNCHER` prepends the compiler `bin` directory to `PATH` so the test binary finds the runtime DLLs.

## Mathematical basis and formulas

The tests check identities instead of only spot values.

- Constants: $\pi$, $2\pi$, $\pi/2$, $1/\pi$ against `std::numbers`, and $k_{d\to r}k_{r\to d} = 1$. `static_assert` checks that the conversions are `constexpr`.
- Conversions at reference angles: $0, 30, 45, 90, 180, 270, 360$ degrees and negatives, plus the round trips $\theta \to \text{rad} \to \text{deg}$ and the reverse.
- Vector algebra: component-wise arithmetic, $\mathbf a\cdot\mathbf b = 0$ for perpendicular vectors, and in 3D the right-hand rule $\hat x\times\hat y = \hat z$, $\mathbf a\times\mathbf b = -\mathbf b\times\mathbf a$, $\mathbf a\times\mathbf a = \mathbf 0$, $(\mathbf a\times\mathbf b)\cdot\mathbf a = 0$.
- Magnitude: values near $10^{200}$ to confirm that `hypot` does not overflow.
- Angles: unsigned and symmetric, $\angle(\mathbf a,\mathbf b) = \angle(\mathbf b,\mathbf a) \in [0,\pi]$; known values $0$, $\pi/4$, $\pi/2$, $\pi$.
- Rotations: $R(0) = I$, $R(2\pi) \approx I$, $\lVert R\mathbf v\rVert = \lVert\mathbf v\rVert$, and $R(-\theta)R(\theta)\mathbf v \approx \mathbf v$. For Rodrigues: it matches $R_x$, $R_y$ and $R_z$; it handles non-unit and diagonal axes; it preserves $\hat{\mathbf k}\cdot\mathbf v$; and a vector parallel to the axis is unchanged.

Tolerances: the suites use `EXPECT_NEAR` with small absolute epsilons (for example `EPSILON = 1e-12` in `constants_test.cpp`) for transcendental results. `EXPECT_EQ` and `EXPECT_DOUBLE_EQ` are used where the arithmetic is exact.

## File-by-file breakdown

### `constants_test.cpp`

- Covers the constant values (`Pi`, `TwoPi`, `HalfPi`, `InversePi`, both conversion factors), `DegreesToRadians*` at 0, 30, 45, 90, 180, 270, 360 and a negative angle, `RadiansToDegrees*` at 0, $\pi/2$, $\pi$, $2\pi$ and a negative angle, and both round trips.
- Failure modes detected: wrong constant definitions, and accidental removal of `constexpr`, which breaks the build through `static_assert`.

### `vector2_test.cpp`

- Covers default initialization, every arithmetic and compound operator, scalar-left multiplication, and division by `0.0` and `-0.0` throwing `std::invalid_argument` (the compound form leaves the value unchanged).
- Also covers equality, magnitude (including large components), normalization and its zero-vector exception, dot and cross products, distance, `perpendicular`, `angle` and its zero exception, and `angleTo` (unsigned; throws for a zero vector on either side).
- Rotations: 0, +90, -90, 180 and 360 degrees, magnitude preservation, and the round trip.

### `vector3_test.cpp`

- Covers the same arithmetic and exception coverage as `Vector2`, plus cross-product properties (right-hand rule, anticommutativity, parallel vectors, perpendicular to the inputs).
- Angles: identical, perpendicular, opposite, 45 degrees, symmetric, and zero-vector exceptions.
- Principal rotations `RotationX/Y/Z`, negative angles, zero and full-circle rotations, and magnitude preservation.
- Rodrigues: matches the principal axes, handles non-unit and diagonal axes, preserves magnitude and the axis component, round-trips, leaves a parallel vector unchanged, handles a zero angle, and throws `std::invalid_argument` for a zero axis.
