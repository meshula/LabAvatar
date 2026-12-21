#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace Momentum {

using Scalar = double;

inline constexpr Scalar kPi = 3.141592653589793238462643383279502884;
inline constexpr Scalar kTwoPi = Scalar(2) * kPi;
inline constexpr Scalar kEpsilon = 1e-12;

inline constexpr Scalar degToRad(Scalar degrees) { return degrees * (kPi / Scalar(180)); }
inline constexpr Scalar radToDeg(Scalar radians) { return radians * (Scalar(180) / kPi); }

inline constexpr Scalar clampValue(Scalar value, Scalar low, Scalar high) {
  return value < low ? low : (value > high ? high : value);
}

inline constexpr Scalar lerp(Scalar a, Scalar b, Scalar t) { return a + (b - a) * t; }

inline bool isFinite(Scalar value) { return std::isfinite(value); }

inline bool isApprox(Scalar a, Scalar b, Scalar tolerance = 1e-9) {
  return std::abs(a - b) <= tolerance * std::max(Scalar(1), std::max(std::abs(a), std::abs(b)));
}

// ---------------------------------------------------------------------------
// Small vectors
// ---------------------------------------------------------------------------

struct Vec2 {
  Scalar x = 0;
  Scalar y = 0;

  constexpr Vec2() = default;
  constexpr Vec2(Scalar xIn, Scalar yIn) : x(xIn), y(yIn) {}

  static constexpr Vec2 zero() { return {}; }

  Scalar& operator[](int index) { return index == 0 ? x : y; }
  Scalar operator[](int index) const { return index == 0 ? x : y; }

  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator-() const { return {-x, -y}; }
  Vec2 operator*(Scalar s) const { return {x * s, y * s}; }
  Vec2 operator/(Scalar s) const { return {x / s, y / s}; }
  Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
  Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }
  Vec2& operator*=(Scalar s) { x *= s; y *= s; return *this; }
  Scalar dot(const Vec2& o) const { return x * o.x + y * o.y; }
  Scalar squaredNorm() const { return dot(*this); }
  Scalar norm() const { return std::sqrt(squaredNorm()); }
  bool allFinite() const { return isFinite(x) && isFinite(y); }
};

inline Vec2 operator*(Scalar s, const Vec2& v) { return v * s; }

struct Vec3 {
  Scalar x = 0;
  Scalar y = 0;
  Scalar z = 0;

  constexpr Vec3() = default;
  constexpr Vec3(Scalar xIn, Scalar yIn, Scalar zIn) : x(xIn), y(yIn), z(zIn) {}

  static constexpr Vec3 zero() { return {}; }
  static constexpr Vec3 unitX() { return {1, 0, 0}; }
  static constexpr Vec3 unitY() { return {0, 1, 0}; }
  static constexpr Vec3 unitZ() { return {0, 0, 1}; }

  Scalar& operator[](int index) {
    return index == 0 ? x : (index == 1 ? y : z);
  }
  Scalar operator[](int index) const { return index == 0 ? x : (index == 1 ? y : z); }

  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator-() const { return {-x, -y, -z}; }
  Vec3 operator*(Scalar s) const { return {x * s, y * s, z * s}; }
  Vec3 operator/(Scalar s) const { return {x / s, y / s, z / s}; }
  Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
  Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
  Vec3& operator*=(Scalar s) { x *= s; y *= s; z *= s; return *this; }

  Scalar dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  Vec3 cross(const Vec3& o) const {
    return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
  }
  Scalar squaredNorm() const { return dot(*this); }
  Scalar norm() const { return std::sqrt(squaredNorm()); }
  Vec3 normalized() const {
    const Scalar n = norm();
    return n > kEpsilon ? (*this) / n : Vec3::zero();
  }
  bool allFinite() const { return isFinite(x) && isFinite(y) && isFinite(z); }
};

inline Vec3 operator*(Scalar s, const Vec3& v) { return v * s; }
inline Scalar dot(const Vec3& a, const Vec3& b) { return a.dot(b); }
inline Vec3 cross(const Vec3& a, const Vec3& b) { return a.cross(b); }
inline Vec3 lerp(const Vec3& a, const Vec3& b, Scalar t) { return a + (b - a) * t; }

struct Vec4 {
  Scalar x = 0;
  Scalar y = 0;
  Scalar z = 0;
  Scalar w = 0;

  constexpr Vec4() = default;
  constexpr Vec4(Scalar xIn, Scalar yIn, Scalar zIn, Scalar wIn)
      : x(xIn), y(yIn), z(zIn), w(wIn) {}

  Scalar& operator[](int index) { return index == 0 ? x : (index == 1 ? y : (index == 2 ? z : w)); }
  Scalar operator[](int index) const {
    return index == 0 ? x : (index == 1 ? y : (index == 2 ? z : w));
  }
  Vec4 operator+(const Vec4& o) const { return {x + o.x, y + o.y, z + o.z, w + o.w}; }
  Vec4 operator-(const Vec4& o) const { return {x - o.x, y - o.y, z - o.z, w - o.w}; }
  Vec4 operator*(Scalar s) const { return {x * s, y * s, z * s, w * s}; }
  Scalar dot(const Vec4& o) const { return x * o.x + y * o.y + z * o.z + w * o.w; }
};

struct Mat3;
struct Mat4;

// ---------------------------------------------------------------------------
// Quaternion (x, y, z, w), Hamilton product, unit quaternions for rotations
// ---------------------------------------------------------------------------

struct Quat {
  Scalar x = 0;
  Scalar y = 0;
  Scalar z = 0;
  Scalar w = 1;

  constexpr Quat() = default;
  constexpr Quat(Scalar xIn, Scalar yIn, Scalar zIn, Scalar wIn)
      : x(xIn), y(yIn), z(zIn), w(wIn) {}

  static constexpr Quat identity() { return {}; }

  static Quat fromAxisAngle(const Vec3& axis, Scalar angle) {
    const Vec3 n = axis.normalized();
    const Scalar half = angle * Scalar(0.5);
    const Scalar s = std::sin(half);
    return {n.x * s, n.y * s, n.z * s, std::cos(half)};
  }

  /// Product qz * qy * qx matching Momentum's joint rotation order.
  static Quat fromEulerRzRyRx(Scalar rx, Scalar ry, Scalar rz) {
    const Quat qx = fromAxisAngle(Vec3::unitX(), rx);
    const Quat qy = fromAxisAngle(Vec3::unitY(), ry);
    const Quat qz = fromAxisAngle(Vec3::unitZ(), rz);
    return qz * qy * qx;
  }

  static Quat fromRotationMatrix(const Mat3& rotation);
  static Quat slerp(const Quat& a, const Quat& b, Scalar t);

  Scalar dot(const Quat& o) const { return x * o.x + y * o.y + z * o.z + w * o.w; }
  Quat conjugate() const { return {-x, -y, -z, w}; }
  Scalar norm() const { return std::sqrt(x * x + y * y + z * z + w * w); }
  Quat normalized() const {
    const Scalar n = norm();
    return n > kEpsilon ? Quat{x / n, y / n, z / n, w / n} : Quat::identity();
  }
  Quat inverse() const {
    const Scalar n2 = x * x + y * y + z * z + w * w;
    if (n2 <= kEpsilon) {
      return Quat::identity();
    }
    const Scalar inv = Scalar(1) / n2;
    return {-x * inv, -y * inv, -z * inv, w * inv};
  }

  Quat operator*(const Quat& o) const {
    return {
        w * o.x + x * o.w + y * o.z - z * o.y,
        w * o.y - x * o.z + y * o.w + z * o.x,
        w * o.z + x * o.y - y * o.x + z * o.w,
        w * o.w - x * o.x - y * o.y - z * o.z};
  }

  Vec3 rotate(const Vec3& v) const {
    const Vec3 qv{x, y, z};
    const Vec3 t = Scalar(2) * qv.cross(v);
    return v + w * t + qv.cross(t);
  }

  Mat3 toMat3() const;
  Mat4 toMat4() const;
  bool allFinite() const { return isFinite(x) && isFinite(y) && isFinite(z) && isFinite(w); }
};

// ---------------------------------------------------------------------------
// 3x3 and 4x4 matrices (row-major)
// ---------------------------------------------------------------------------

struct Mat3 {
  Scalar m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

  Mat3() = default;

  static Mat3 zero() {
    Mat3 out;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) out.m[r][c] = 0;
    }
    return out;
  }
  static Mat3 identity() { return Mat3(); }
  static Mat3 fromQuat(const Quat& q) {
    const Quat n = q.normalized();
    const Scalar xx = n.x * n.x, yy = n.y * n.y, zz = n.z * n.z;
    const Scalar xy = n.x * n.y, xz = n.x * n.z, yz = n.y * n.z;
    const Scalar wx = n.w * n.x, wy = n.w * n.y, wz = n.w * n.z;
    Mat3 out;
    out.m[0][0] = 1 - 2 * (yy + zz);
    out.m[0][1] = 2 * (xy - wz);
    out.m[0][2] = 2 * (xz + wy);
    out.m[1][0] = 2 * (xy + wz);
    out.m[1][1] = 1 - 2 * (xx + zz);
    out.m[1][2] = 2 * (yz - wx);
    out.m[2][0] = 2 * (xz - wy);
    out.m[2][1] = 2 * (yz + wx);
    out.m[2][2] = 1 - 2 * (xx + yy);
    return out;
  }
  static Mat3 fromDiagonal(Scalar d) {
    Mat3 out;
    out.m[0][0] = d;
    out.m[1][1] = d;
    out.m[2][2] = d;
    return out;
  }

  Scalar& operator()(int row, int col) { return m[row][col]; }
  Scalar operator()(int row, int col) const { return m[row][col]; }

  Vec3 col(int c) const { return {m[0][c], m[1][c], m[2][c]}; }
  Vec3 row(int r) const { return {m[r][0], m[r][1], m[r][2]}; }

  Vec3 operator*(const Vec3& v) const {
    return {
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
  }

  Mat3 operator*(const Mat3& o) const {
    Mat3 out = Mat3::zero();
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        for (int k = 0; k < 3; ++k) out.m[r][c] += m[r][k] * o.m[k][c];
      }
    }
    return out;
  }

  Mat3 operator+(const Mat3& o) const {
    Mat3 out;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) out.m[r][c] = m[r][c] + o.m[r][c];
    return out;
  }
  Mat3 operator-(const Mat3& o) const {
    Mat3 out;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) out.m[r][c] = m[r][c] - o.m[r][c];
    return out;
  }
  Mat3 operator*(Scalar s) const {
    Mat3 out;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) out.m[r][c] = m[r][c] * s;
    return out;
  }

  Mat3 transpose() const {
    Mat3 out;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) out.m[r][c] = m[c][r];
    return out;
  }

  Scalar determinant() const {
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
           m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
           m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  }

  Mat3 inverse() const {
    const Scalar det = determinant();
    if (std::abs(det) <= kEpsilon) {
      return Mat3::zero();
    }
    const Scalar inv = Scalar(1) / det;
    Mat3 out;
    out.m[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * inv;
    out.m[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * inv;
    out.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * inv;
    out.m[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) * inv;
    out.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * inv;
    out.m[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * inv;
    out.m[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * inv;
    out.m[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * inv;
    out.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * inv;
    return out;
  }

  bool allFinite() const {
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c)
        if (!isFinite(m[r][c])) return false;
    return true;
  }
};

inline Quat Quat::fromRotationMatrix(const Mat3& R) {
  const Scalar trace = R.m[0][0] + R.m[1][1] + R.m[2][2];
  Quat q;
  if (trace > 0) {
    const Scalar s = std::sqrt(trace + Scalar(1)) * Scalar(2);
    q.w = Scalar(0.25) * s;
    q.x = (R.m[2][1] - R.m[1][2]) / s;
    q.y = (R.m[0][2] - R.m[2][0]) / s;
    q.z = (R.m[1][0] - R.m[0][1]) / s;
  } else if (R.m[0][0] > R.m[1][1] && R.m[0][0] > R.m[2][2]) {
    const Scalar s = std::sqrt(Scalar(1) + R.m[0][0] - R.m[1][1] - R.m[2][2]) * Scalar(2);
    q.w = (R.m[2][1] - R.m[1][2]) / s;
    q.x = Scalar(0.25) * s;
    q.y = (R.m[0][1] + R.m[1][0]) / s;
    q.z = (R.m[0][2] + R.m[2][0]) / s;
  } else if (R.m[1][1] > R.m[2][2]) {
    const Scalar s = std::sqrt(Scalar(1) + R.m[1][1] - R.m[0][0] - R.m[2][2]) * Scalar(2);
    q.w = (R.m[0][2] - R.m[2][0]) / s;
    q.x = (R.m[0][1] + R.m[1][0]) / s;
    q.y = Scalar(0.25) * s;
    q.z = (R.m[1][2] + R.m[2][1]) / s;
  } else {
    const Scalar s = std::sqrt(Scalar(1) + R.m[2][2] - R.m[0][0] - R.m[1][1]) * Scalar(2);
    q.w = (R.m[1][0] - R.m[0][1]) / s;
    q.x = (R.m[0][2] + R.m[2][0]) / s;
    q.y = (R.m[1][2] + R.m[2][1]) / s;
    q.z = Scalar(0.25) * s;
  }
  return q.normalized();
}

inline Quat Quat::slerp(const Quat& aIn, const Quat& bIn, Scalar t) {
  Quat a = aIn.normalized();
  Quat b = bIn.normalized();
  Scalar cosTheta = a.dot(b);
  if (cosTheta < 0) {
    cosTheta = -cosTheta;
    b = {-b.x, -b.y, -b.z, -b.w};
  }
  if (cosTheta > Scalar(0.9995)) {
    return Quat{
               a.x + (b.x - a.x) * t,
               a.y + (b.y - a.y) * t,
               a.z + (b.z - a.z) * t,
               a.w + (b.w - a.w) * t}
        .normalized();
  }
  const Scalar angle = std::acos(clampValue(cosTheta, Scalar(-1), Scalar(1)));
  const Scalar sinAngle = std::sin(angle);
  const Scalar wa = std::sin((Scalar(1) - t) * angle) / sinAngle;
  const Scalar wb = std::sin(t * angle) / sinAngle;
  return {a.x * wa + b.x * wb,
          a.y * wa + b.y * wb,
          a.z * wa + b.z * wb,
          a.w * wa + b.w * wb};
}

inline Mat3 Quat::toMat3() const { return Mat3::fromQuat(*this); }

struct Mat4 {
  Scalar m[4][4];

  constexpr Mat4() {
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) m[r][c] = (r == c) ? Scalar(1) : Scalar(0);
  }

  static Mat4 zero() {
    Mat4 out;
    for (int r = 0; r < 4; ++r)
      for (int c = 0; c < 4; ++c) out.m[r][c] = 0;
    return out;
  }
  static Mat4 identity() { return Mat4(); }

  Scalar& operator()(int r, int c) { return m[r][c]; }
  Scalar operator()(int r, int c) const { return m[r][c]; }

  Vec4 operator*(const Vec4& v) const {
    return {
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z + m[0][3] * v.w,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z + m[1][3] * v.w,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z + m[2][3] * v.w,
        m[3][0] * v.x + m[3][1] * v.y + m[3][2] * v.z + m[3][3] * v.w};
  }

  Mat4 operator*(const Mat4& o) const {
    Mat4 out = Mat4::zero();
    for (int r = 0; r < 4; ++r) {
      for (int c = 0; c < 4; ++c) {
        Scalar s = 0;
        for (int k = 0; k < 4; ++k) s += m[r][k] * o.m[k][c];
        out.m[r][c] = s;
      }
    }
    return out;
  }

  Vec3 transformPoint(const Vec3& p) const {
    const Vec4 out = (*this) * Vec4{p.x, p.y, p.z, 1};
    const Scalar w = std::abs(out.w) > kEpsilon ? out.w : Scalar(1);
    return {out.x / w, out.y / w, out.z / w};
  }
};

inline Mat4 Quat::toMat4() const {
  const Mat3 r = toMat3();
  Mat4 out = Mat4::identity();
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col) out.m[row][col] = r.m[row][col];
  return out;
}

// ---------------------------------------------------------------------------
// Transform: p' = translation + rotation * (scale * p)
// ---------------------------------------------------------------------------

struct Transform {
  Quat rotation{0, 0, 0, 1};
  Vec3 translation{};
  Scalar scale = 1;

  Transform() = default;
  Transform(const Vec3& translationIn, const Quat& rotationIn = {}, Scalar scaleIn = 1)
      : rotation(rotationIn), translation(translationIn), scale(scaleIn) {}

  static Transform identity() { return {}; }
  static Transform makeRotation(const Quat& q) {
    Transform t;
    t.rotation = q;
    return t;
  }
  static Transform makeTranslation(const Vec3& translationIn) {
    Transform t;
    t.translation = translationIn;
    return t;
  }
  static Transform makeScale(Scalar scaleIn) {
    Transform t;
    t.scale = scaleIn;
    return t;
  }

  Transform operator*(const Transform& other) const {
    Transform out;
    out.translation = translation + rotation.rotate(scale * other.translation);
    out.rotation = (rotation * other.rotation).normalized();
    out.scale = scale * other.scale;
    return out;
  }

  Vec3 transformPoint(const Vec3& point) const {
    return translation + rotation.rotate(scale * point);
  }

  Vec3 rotate(const Vec3& direction) const { return rotation.rotate(direction); }

  Transform inverse() const {
    Transform out;
    out.rotation = rotation.conjugate();
    out.scale = std::abs(scale) > kEpsilon ? Scalar(1) / scale : Scalar(1);
    out.translation = out.rotation.rotate(-translation) / (std::abs(scale) > kEpsilon ? scale : Scalar(1));
    return out;
  }

  Mat4 toMatrix() const {
    Mat4 out = Mat4::identity();
    const Mat3 r = Mat3::fromQuat(rotation) * scale;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) out.m[row][col] = r.m[row][col];
      out.m[row][3] = translation[row];
    }
    return out;
  }

  static Transform fromMatrix(const Mat4& matrix) {
    Transform out;
    Mat3 linear;
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col) linear.m[row][col] = matrix.m[row][col];
    const Scalar sx = linear.col(0).norm();
    const Scalar sy = linear.col(1).norm();
    const Scalar sz = linear.col(2).norm();
    Scalar scale = (sx + sy + sz) / Scalar(3);
    if (std::abs(scale) <= kEpsilon) {
      scale = 1;
    }
    Mat3 rotation;
    for (int row = 0; row < 3; ++row)
      for (int col = 0; col < 3; ++col) rotation.m[row][col] = linear.m[row][col] / scale;
    out.rotation = Quat::fromRotationMatrix(rotation);
    out.translation = {matrix.m[0][3], matrix.m[1][3], matrix.m[2][3]};
    out.scale = scale;
    return out;
  }

  bool isApprox(const Transform& other, Scalar tolerance = 1e-6) const {
    const Vec3 dt = translation - other.translation;
    const Scalar dx = rotation.x - other.rotation.x;
    const Scalar dy = rotation.y - other.rotation.y;
    const Scalar dz = rotation.z - other.rotation.z;
    const Scalar dw = rotation.w - other.rotation.w;
    const Scalar sx = rotation.x + other.rotation.x;
    const Scalar sy = rotation.y + other.rotation.y;
    const Scalar sz = rotation.z + other.rotation.z;
    const Scalar sw = rotation.w + other.rotation.w;
    const Scalar dq = std::min(std::sqrt(dx * dx + dy * dy + dz * dz + dw * dw),
                               std::sqrt(sx * sx + sy * sy + sz * sz + sw * sw));
    return dt.norm() <= tolerance && dq <= tolerance &&
           std::abs(scale - other.scale) <= tolerance * std::max(Scalar(1), std::max(std::abs(scale), std::abs(other.scale)));
  }

  bool allFinite() const {
    return translation.allFinite() && rotation.allFinite() && isFinite(scale);
  }
};

inline Transform blendTransforms(const Transform& a, const Transform& b, Scalar weight) {
  Transform out;
  out.translation = lerp(a.translation, b.translation, weight);
  out.rotation = Quat::slerp(a.rotation, b.rotation, weight);
  out.scale = lerp(a.scale, b.scale, weight);
  return out;
}

}  // namespace Momentum
