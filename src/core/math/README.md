# `src/core/math` - Vector Math and Constants

Header-only numerical primitives that every other part of the core library builds on.

## Operation and overview

| Item | Value |
| --- | --- |
| Role | Lowest layer: 2D/3D vector algebra, angle constants and conversions |
| Namespaces | `airfoil::math`, `airfoil::math::constants` |
| Files | `constants.h`, `vector2.h`, `vector3.h` (3 headers, 0 sources) |
| Project dependencies | None |
| Standard headers | `<numbers>`, `<cmath>`, `<stdexcept>` |
| Used by | `core/geometry/airfoil.h` (`Vector2`), `core/geometry/naca4.cpp` (`constants.h`). `Vector3` supports the implemented wing and mesh geometry. |
| Build | Listed in the `AirfoilSimulator_core` static library in the root `CMakeLists.txt`; C++20 required (`<numbers>`, designated initializers, defaulted `operator==`). |
| Tests | [Math tests](../../../tests/math/README.md) |

Data flow is trivial: these are value types with no state beyond their components. `Vector2` and `Vector3` are aggregates (`double x, y[, z]`, default `0.0`), so they are trivially copyable. You can build them with designated initializers (`{.x = 1.0, .y = 2.0}`) and destructure them with structured bindings, which `airfoil.cpp` does.

Shared design conventions:

- All angles are radians. Degrees appear only through `degreesToRadians` / `radiansToDegrees`.
- Frames are right-handed. In 2D, positive angles are counter-clockwise. In 3D, rotations follow the right-hand rule.
- Equality is exact (`= default`), with no tolerance. All zero-vector checks therefore use exact equality.
- Exceptions: only operations that are undefined for a zero input throw `std::invalid_argument`. These are division by a zero scalar, `normalized()`, `angle()`, `angleTo()` and `Vector3::rotated()` with a zero axis. Everything else is `noexcept`.
- Thread safety: no shared or static mutable state. Distinct objects are independent, and concurrent `const` use of one object is safe.

## Mathematical basis and formulas

### Reading the mathematics

A vector is an ordered set of components, often used to represent a displacement. Subtracting positions B - A gives the displacement from A to B. Its magnitude is the straight-line distance: for (3, 4), the magnitude is 5 by Pythagoras. Dividing by magnitude gives a unit vector (0.6, 0.8), which retains direction but has length one.

The dot product measures alignment: perpendicular vectors have zero dot product, and unit vectors pointing in the same direction have dot product one. For nonzero vectors, dividing the dot product by both magnitudes gives the cosine of their angle. The cross product of 3D vectors is perpendicular to both, with magnitude equal to the area of their parallelogram; reversing the operands reverses its direction. Half that magnitude is the area of a triangle formed by the two vectors. In 2D, the scalar cross product is the signed Z component of the corresponding 3D cross product. Its sign distinguishes left and right turns, which is useful for triangulation.

Angles in radians measure arc length divided by radius: a half turn is π radians or 180 degrees. Rotation changes direction without changing length in exact arithmetic. Floating-point rounding means numerical results may differ slightly from exact formulas.

### Constants and conversions

$$\pi_{\text{double}} = \texttt{std::numbers::pi},\quad 2\pi,\quad \tfrac{\pi}{2},\quad \tfrac{1}{\pi},\quad k_{r\to d} = \frac{180}{\pi},\quad k_{d\to r} = \frac{\pi}{180}$$

$$\theta_{\text{rad}} = \theta_{\text{deg}}\cdot k_{d\to r}, \qquad \theta_{\text{deg}} = \theta_{\text{rad}}\cdot k_{r\to d}$$

There is no range reduction: $370^\circ \mapsto 6.458\ldots$ rad.

### 2D vectors

For $\mathbf a = (a_x, a_y)$, $\mathbf b = (b_x, b_y)$:

$$\mathbf a\cdot\mathbf b = a_x b_x + a_y b_y, \qquad \mathbf a\times\mathbf b = a_x b_y - a_y b_x$$

The scalar cross product is the $z$-component of the 3D cross product. It is positive when the signed shortest rotation from $\mathbf a$ to $\mathbf b$ is strictly between $0$ and $\pi$, and it equals twice the signed triangle area. The geometry layer relies on this for orientation tests and the shoelace area.

$$\lVert\mathbf a\rVert = \mathrm{hypot}(a_x, a_y), \qquad \hat{\mathbf a} = \mathbf a / \lVert\mathbf a\rVert, \qquad \mathbf a^{\perp} = (-a_y,\ a_x)$$

Polar angle and unsigned relative angle:

$$\varphi(\mathbf a) = \mathrm{atan2}(a_y, a_x) \in [-\pi, \pi], \qquad \angle(\mathbf a, \mathbf b) = \mathrm{atan2}\big(\lvert\mathbf a\times\mathbf b\rvert,\ \mathbf a\cdot\mathbf b\big) \in [0, \pi]$$

Counter-clockwise rotation by $\theta$:

```text
x' = x cos(θ) − y sin(θ)
y' = x sin(θ) + y cos(θ)
```

### 3D vectors

$$\mathbf a\times\mathbf b = (a_y b_z - a_z b_y,\ a_z b_x - a_x b_z,\ a_x b_y - a_y b_x), \qquad \angle(\mathbf a,\mathbf b) = \mathrm{atan2}\big(\lVert\mathbf a\times\mathbf b\rVert,\ \mathbf a\cdot\mathbf b\big)$$

Principal-axis rotations (right-hand rule, $c = \cos\theta$, $s = \sin\theta$):

| Rotation | Result for input `(x, y, z)` |
| --- | --- |
| About x | `(x, cy − sz, sy + cz)` |
| About y | `(cx + sz, y, −sx + cz)` |
| About z | `(cx − sy, sx + cy, z)` |

Arbitrary axis (Rodrigues' rotation formula), with $\hat{\mathbf k} = \mathbf k/\lVert\mathbf k\rVert$:

$$\mathbf v' = \mathbf v\cos\theta + (\hat{\mathbf k}\times\mathbf v)\sin\theta + \hat{\mathbf k} (\hat{\mathbf k}\cdot\mathbf v)(1-\cos\theta)$$

### Edge cases and numerical stability

- `magnitude()` uses `std::hypot`, which avoids overflow and underflow in the intermediate squares. A vector with components near $10^{200}$ still has a finite length. `magnitudeSquared()` can overflow when the sum of squares exceeds the representable range. Even `hypot` can overflow if the true norm is too large.
- Angles use the `atan2(|cross|, dot)` form instead of $\arccos\big(\frac{\mathbf a\cdot\mathbf b}{\lVert\mathbf a\rVert\lVert\mathbf b\rVert}\big)$. The `acos` form loses most of its precision near $0$ and $\pi$, and it can receive arguments slightly outside $[-1, 1]$.
- Dot and cross products are not rescaled, so `angleTo()` can return an inaccurate result or NaN for extreme magnitudes even when the vectors are finite.
- Zero detection is exact. A vector with tiny non-zero components (for example $10^{-300}$) normalizes correctly because `hypot` keeps the magnitude representable. A non-finite vector does not throw: it propagates NaN or infinity.
- `-0.0 == 0.0`, so dividing by `-0.0` throws, as the tests confirm.
- Rotations are not renormalized. Repeated rotation accumulates rounding of order $\varepsilon \approx 2.2\times 10^{-16}$ per step.

## File-by-file breakdown

### `constants.h`

- Responsibilities: provides the radian constants and degree/radian conversions.
- Key items: `constants::PI`, `TWO_PI`, `HALF_PI`, `INV_PI`, `RAD_TO_DEG`, `DEG_TO_RAD` (`inline constexpr double`). `degreesToRadians()` and `radiansToDegrees()` are `constexpr noexcept [[nodiscard]]`.
- Preconditions: none. Postconditions: one multiplication by a precomputed double-precision conversion factor, subject to floating-point rounding.
- Complexity: $O(1)$. Usable at compile time (the tests use `static_assert`).
- Failure modes: none. NaN and infinity propagate.

### `vector2.h`

- Responsibilities: provides the 2D point and vector type used for every airfoil coordinate.
- Arithmetic: `+ - * /`, the compound forms, unary `-`, and left scalar multiplication `operator*(double, Vector2)`. All are `constexpr`.
- Products and metrics: `dot`, `cross` (scalar), `magnitude`, `magnitudeSquared`, `distanceTo`.
- Directions: `normalized`, `perpendicular` (+90 degrees), `angle` (polar), `angleTo` (unsigned), `rotated(radians)`.
- Preconditions: a non-zero divisor for `/` and `/=`. A non-zero vector for `normalized`, `angle` and `angleTo`.
- Postconditions: `/=` leaves `*this` unchanged when it throws. `rotated` preserves magnitude up to rounding.
- Complexity: every operation is $O(1)$.
- Failure modes: `std::invalid_argument` for the zero cases above. Silent NaN or infinity propagation for non-finite input.
- `constexpr` limits: `magnitude`, `normalized`, `distanceTo`, angles and rotation are not `constexpr`, because `std::hypot`, `atan2`, `sin` and `cos` are not `constexpr` in C++20.

### `vector3.h`

- Responsibilities: provides the 3D vector type for wing and mesh features.
- API: the same arithmetic, products and metrics as `Vector2`. `cross` returns a `Vector3`. Adds `rotatedX/Y/Z(radians)` and `rotated(axis, radians)` (Rodrigues).
- Preconditions: a non-zero divisor. Non-zero vectors for `normalized` and `angleTo`. A non-zero axis for `rotated(axis, ...)`. The axis does not need unit length.
- Postconditions: rotations preserve magnitude, and the arbitrary-axis rotation preserves the component along the axis. Both are covered by the tests.
- Complexity: every operation is $O(1)$.
- Failure modes: `std::invalid_argument` for the zero cases. `rotated(axis, ...)` is not `noexcept` because `axis.normalized()` may throw.
- Layout note: `magnitude()` and `magnitudeSquared()` are declared before the operators, unlike `Vector2`. This is cosmetic.
