#include "imu_propagator.hpp"
#include <gtest/gtest.h>
using namespace propagation;
constexpr Stamp ms = 1000000;
Sample sample(int t) { return {t*ms, Vec(0,0,1), Vec(0,0,1)}; }
TEST(Propagation, InvertedScaleBias) {
  Propagator f;
  State s;
  s.t = ms; s.q = Eigen::AngleAxisd(M_PI,Vec::UnitX());
  s.bg.z() = 1; s.scale = 9.8; s.ba.z() = 19.61;
  ASSERT_TRUE(f.correct(s));
  f.push(sample(1));
  ASSERT_TRUE(f.push(sample(11)));
  EXPECT_LT(f.state().v.norm(),1e-12);
  EXPECT_LT(f.state().q.angularDistance(s.q),1e-12);
}
TEST(Propagation, Replay) {
  Propagator a,b;
  State s; s.t=7*ms; s.scale=9.81;
  a.correct(s);
  for (int i=5; i<=100; i+=5) { a.push(sample(i)); b.push(sample(i)); }
  b.correct(s);
  EXPECT_TRUE(a.state().q.isApprox(b.state().q));
  EXPECT_NEAR(Eigen::AngleAxisd(b.state().q).angle(),.093,1e-10);
  EXPECT_FALSE(b.correct(s));
  EXPECT_FALSE(b.push(sample(100)));
  EXPECT_FALSE(b.push(sample(90)));
}
TEST(Propagation, GapAndRecovery) {
  Propagator f;
  State s; s.t=ms; f.correct(s);
  f.push(sample(1));
  EXPECT_FALSE(f.push(sample(50)));
  EXPECT_FALSE(f.push(sample(55)));
  s.t=50*ms; f.correct(s);
  EXPECT_TRUE(f.push(sample(60)));
  for(int i=65;i<=300;i+=5) ASSERT_TRUE(f.push(sample(i)));
  EXPECT_FALSE(f.push(sample(305)));
}
TEST(Propagation, Modes) {
  for(bool integrate : {true,false}) {
    Propagator f(integrate);
    State s; s.t=ms; s.v=Vec(1,0,1); s.bg.z()=1; s.scale=10.81;
    f.correct(s);
    for(int i=1;i<=101;i+=5) f.push(sample(i));
    EXPECT_NEAR(f.state().p.x(),.1,1e-10);
    EXPECT_NEAR(f.state().p.z(),integrate?.105:0.,1e-10);
  }
}
TEST(Propagation, InvalidInputs) {
  Propagator f;
  State s; s.t=ms; s.scale=NAN;
  EXPECT_FALSE(f.correct(s));
  EXPECT_THROW(Propagator(true,.25,.03,.2),std::invalid_argument);
  EXPECT_FALSE(f.push(sample(1)));
  EXPECT_FALSE(f.push(sample(6)));
}
