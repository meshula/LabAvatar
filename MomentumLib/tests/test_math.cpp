#include "TestHarness.h"

#include <MomentumLib/Math/LinearAlgebra.h>
#include <MomentumLib/Math/Random.h>
#include <MomentumLib/Math/SparseMatrix.h>
#include <MomentumLib/Math/Types.h>
#include <MomentumLib/Model/ParameterTransform.h>

#include <cmath>
#include <vector>

using namespace Momentum;

MOMENTUM_TEST_CASE(VectorAndQuaternionBasics) {
  const Vec3 a{1, 2, 3};
  const Vec3 b{4, -5, 6};
  TEST_CHECK_NEAR(a.dot(b), 12.0, 1e-12);
  const Vec3 c = a.cross(b);
  TEST_CHECK_NEAR(c.x, 27.0, 1e-12);
  TEST_CHECK_NEAR(c.y, 6.0, 1e-12);
  TEST_CHECK_NEAR(c.z, -13.0, 1e-12);
  TEST_CHECK_NEAR(a.norm(), std::sqrt(14.0), 1e-12);
  TEST_CHECK_NEAR((Vec3{3, 4, 0}).normalized().norm(), 1.0, 1e-12);
  TEST_CHECK_NEAR((Vec3{0, 0, 0}).normalized().norm(), 0.0, 1e-12);

  const Quat q = Quat::fromAxisAngle(Vec3::unitZ(), kPi * 0.5);
  const Vec3 r = q.rotate(Vec3::unitX());
  TEST_CHECK_NEAR(r.x, 0.0, 1e-12);
  TEST_CHECK_NEAR(r.y, 1.0, 1e-12);
  TEST_CHECK_NEAR(r.z, 0.0, 1e-12);

  const Quat qx = Quat::fromAxisAngle(Vec3::unitX(), 0.2);
  const Quat qy = Quat::fromAxisAngle(Vec3::unitY(), -0.3);
  const Quat qz = Quat::fromAxisAngle(Vec3::unitZ(), 0.4);
  const Quat euler = Quat::fromEulerRzRyRx(0.2, -0.3, 0.4);
  const Quat product = qz * qy * qx;
  TEST_CHECK_NEAR(euler.x, product.x, 1e-12);
  TEST_CHECK_NEAR(euler.y, product.y, 1e-12);
  TEST_CHECK_NEAR(euler.z, product.z, 1e-12);
  TEST_CHECK_NEAR(euler.w, product.w, 1e-12);
  TEST_CHECK_NEAR((q * q.inverse()).w, 1.0, 1e-12);
  TEST_CHECK_NEAR(Quat::slerp(Quat::identity(), q, 0.0).w, 1.0, 1e-12);
}

MOMENTUM_TEST_CASE(TransformCompositionAndMatrices) {
  const Quat rot = Quat::fromAxisAngle(Vec3::unitY(), 0.7);
  const Transform parent(Vec3{1, 2, 3}, rot, Scalar(2));
  const Transform local(Vec3{0.5, -1, 2}, Quat::fromAxisAngle(Vec3::unitX(), -0.3), Scalar(0.5));
  const Transform composed = parent * local;
  const Vec3 point{0.25, 0.5, -0.75};
  const Vec3 byComposition = composed.transformPoint(point);
  const Vec3 bySteps = parent.transformPoint(local.transformPoint(point));
  TEST_CHECK_NEAR((byComposition - bySteps).norm(), 0.0, 1e-12);

  const Transform identity = parent * parent.inverse();
  TEST_CHECK_NEAR((identity.translation).norm(), 0.0, 1e-10);
  TEST_CHECK_NEAR(identity.scale, 1.0, 1e-12);
  TEST_CHECK((identity.rotation.normalized().w > 0.999999));

  const Mat4 matrix = composed.toMatrix();
  const Transform decomposed = Transform::fromMatrix(matrix);
  TEST_CHECK(decomposed.isApprox(composed, 1e-8));
  TEST_CHECK_NEAR(decomposed.transformPoint(point).x, byComposition.x, 1e-8);

  const Mat3 m = Mat3::fromQuat(rot);
  TEST_CHECK_NEAR((m * m.transpose()).determinant(), 1.0, 1e-12);
  const Mat3 back = m * m.inverse();
  TEST_CHECK_NEAR(back.m[0][0], 1.0, 1e-12);
  TEST_CHECK_NEAR(back.m[1][1], 1.0, 1e-12);
  TEST_CHECK_NEAR(back.m[2][2], 1.0, 1e-12);

  const Mat3 singular = Mat3::zero();
  const Mat3 invSingular = singular.inverse();
  TEST_CHECK_NEAR(invSingular.m[0][0], 0.0, 1e-12);
}

MOMENTUM_TEST_CASE(SparseMatrixAndParameterSet) {
  SparseRowMatrix matrix(3, 4);
  matrix.set(0, 1, 2.0);
  matrix.set(0, 1, 3.0);  // replace
  matrix.add(1, 0, 1.5);
  matrix.add(1, 2, -2.0);
  matrix.add(2, 3, 4.0);
  TEST_CHECK_NEAR(matrix.coefficient(0, 1), 3.0, 1e-12);
  TEST_CHECK_NEAR(matrix.coefficient(1, 0), 1.5, 1e-12);
  const std::vector<Scalar> x{1, 2, 3, 4};
  const std::vector<Scalar> y = matrix.apply(x);
  TEST_CHECK_NEAR(y[0], 6.0, 1e-12);
  TEST_CHECK_NEAR(y[1], -4.5, 1e-12);
  TEST_CHECK_NEAR(y[2], 16.0, 1e-12);
  const std::vector<Scalar> z = matrix.multiplyTranspose(y);
  TEST_CHECK_NEAR(z[0], -6.75, 1e-12);
  TEST_CHECK_NEAR(z[1], 18.0, 1e-12);
  TEST_CHECK_NEAR(z[2], 9.0, 1e-12);
  TEST_CHECK_NEAR(z[3], 64.0, 1e-12);

  ParameterSet set(5, false);
  set.set(1);
  set.set(3);
  TEST_CHECK(set.count() == 2);
  TEST_CHECK(set.test(1));
  TEST_CHECK(set.any());
  set.flip();
  TEST_CHECK(set.count() == 3);
  TEST_CHECK(ParameterSet::all(5).count() == 5);
  TEST_CHECK(ParameterSet::none(5).count() == 0);

  ParameterTransform transform = ParameterTransform::identity({"root", "child"});
  TEST_CHECK(transform.numJointParameters() == 14);
  TEST_CHECK(transform.numModelParameters() == 14);
  TEST_CHECK(transform.getParameterIdByName("child_rx") == 10);
  ModelParameters params(14, Scalar(0));
  params[10] = 0.5;
  const JointParameters jp = transform.apply(params);
  TEST_CHECK_NEAR(jp[10], 0.5, 1e-12);
  TEST_CHECK_NEAR(jp[0], 0.0, 1e-12);
  const ParameterSet enabled = [&]() {
    ParameterSet s(14, false);
    s.set(10);
    return s;
  }();
  const std::vector<bool> active = transform.computeActiveJointParams(enabled);
  TEST_CHECK(active[10]);
  TEST_CHECK(!active[9]);
}

MOMENTUM_TEST_CASE(DenseLinearAlgebraAndRandom) {
  DenseMatrix m(2, 2, Scalar(0));
  m(0, 0) = 4;
  m(0, 1) = 1;
  m(1, 0) = 1;
  m(1, 1) = 3;
  std::vector<Scalar> x;
  TEST_CHECK(solveLinearSystem(m, std::vector<Scalar>{1, 2}, x));
  TEST_CHECK_NEAR(x[0], 1.0 / 11.0, 1e-12);
  TEST_CHECK_NEAR(x[1], 7.0 / 11.0, 1e-12);

  DenseMatrix singular = DenseMatrix::zero(2, 2);
  TEST_CHECK(!solveLinearSystem(singular, std::vector<Scalar>{1, 2}, x));

  DenseMatrix a = DenseMatrix::identity(2);
  DenseMatrix b = DenseMatrix::identity(2);
  b(0, 0) = 2;
  const DenseMatrix c = a * b;
  TEST_CHECK_NEAR(c(0, 0), 2.0, 1e-12);
  const DenseMatrix t = transpose(b);
  TEST_CHECK_NEAR(t(0, 0), 2.0, 1e-12);

  Random r1(12345);
  Random r2(12345);
  const Scalar v1 = r1.uniform01();
  const Scalar v2 = r2.uniform01();
  TEST_CHECK_NEAR(v1, v2, 0.0);
  const Vec3 u = r1.unitVector();
  TEST_CHECK_NEAR(u.norm(), 1.0, 1e-12);
}

int main() {
  return momentum_test::runAll("test_math");
}
