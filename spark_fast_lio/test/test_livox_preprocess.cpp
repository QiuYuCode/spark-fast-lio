#include <gtest/gtest.h>

#include "preprocess.h"

namespace {

livox_ros_driver2::msg::CustomPoint point(float x, float y, float z) {
  livox_ros_driver2::msg::CustomPoint p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.line = 0;
  p.tag = 0x10;
  p.reflectivity = 42;
  p.offset_time = 2500000;
  return p;
}

PointCloudXYZI filter(const std::vector<livox_ros_driver2::msg::CustomPoint> &points) {
  auto msg = std::make_shared<livox_ros_driver2::msg::CustomMsg>();
  // The Livox handler starts at index 1.
  msg->points.push_back(point(0, 0, 0));
  msg->points.insert(msg->points.end(), points.begin(), points.end());
  msg->point_num = msg->points.size();
  Preprocess preprocess;
  preprocess.set(false, AVIA, 0.5, 1);
  preprocess.N_SCANS = 4;
  auto output = std::make_shared<PointCloudXYZI>();
  preprocess.process(msg, output);
  return *output;
}

TEST(LivoxPreprocess, RejectsNearPointsForEveryAxis) {
  for (const auto &p : {point(0.25, 0, 0), point(0, 0.25, 0), point(0, 0, 0.25),
                        point(-0.25, -0.25, 0.25)}) {
    EXPECT_TRUE(filter({p}).empty());
  }
}

TEST(LivoxPreprocess, RejectsBlindBoundaryForEveryAxis) {
  for (const auto &p : {point(0.5, 0, 0), point(0, 0.5, 0), point(0, 0, 0.5)}) {
    EXPECT_TRUE(filter({p}).empty());
  }
}

TEST(LivoxPreprocess, PreservesFarPointsAndTheirMeasurementFields) {
  for (const auto &p : {point(0.51, 0, 0), point(0, 0.51, 0), point(0, 0, 0.51),
                        point(-0.4, 0.4, 0.4)}) {
    const auto output = filter({p});
    ASSERT_EQ(output.size(), 1u);
    EXPECT_FLOAT_EQ(output[0].x, p.x);
    EXPECT_FLOAT_EQ(output[0].y, p.y);
    EXPECT_FLOAT_EQ(output[0].z, p.z);
    EXPECT_FLOAT_EQ(output[0].intensity, 42);
    EXPECT_FLOAT_EQ(output[0].curvature, 2.5);
  }
}

TEST(LivoxPreprocess, RejectsConsecutiveDuplicates) {
  EXPECT_EQ(filter({point(1, 0, 0), point(1, 0, 0)}).size(), 1u);
}

}  // namespace
