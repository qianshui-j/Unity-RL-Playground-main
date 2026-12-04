#include "x2_grasp/geometry.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace x2_rgbd_localizer {
namespace {

CameraModel camera(
  int width = 5,
  int height = 5,
  double fx = 100.0,
  double fy = 100.0,
  double cx = 2.0,
  double cy = 2.0)
{
  CameraModel model;
  model.width = width;
  model.height = height;
  model.k = cv::Matx33d(
    fx, 0.0, cx,
    0.0, fy, cy,
    0.0, 0.0, 1.0);
  return model;
}

TEST(Geometry, ConvertsRep118DepthAndInvalidValues)
{
  cv::Mat raw(2, 2, CV_16UC1);
  raw.at<std::uint16_t>(0, 0) = 1000;
  raw.at<std::uint16_t>(0, 1) = 0;
  raw.at<std::uint16_t>(1, 0) = 2500;
  raw.at<std::uint16_t>(1, 1) = 65535;
  const cv::Mat result = depth_to_meters(raw, "16UC1");
  EXPECT_FLOAT_EQ(result.at<float>(0, 0), 1.0F);
  EXPECT_TRUE(std::isnan(result.at<float>(0, 1)));
  EXPECT_FLOAT_EQ(result.at<float>(1, 0), 2.5F);
  EXPECT_FLOAT_EQ(result.at<float>(1, 1), 65.535F);
}

TEST(Geometry, ConvertsFloat64DepthAndExplicitScale)
{
  cv::Mat raw(1, 2, CV_64FC1);
  raw.at<double>(0, 0) = 1.5;
  raw.at<double>(0, 1) = 0.0;
  const cv::Mat result = depth_to_meters(raw, "32FC1");
  EXPECT_FLOAT_EQ(result.at<float>(0, 0), 1.5F);
  EXPECT_TRUE(std::isnan(result.at<float>(0, 1)));

  cv::Mat millimeters(1, 1, CV_16UC1);
  millimeters.at<std::uint16_t>(0, 0) = 2500;
  const cv::Mat scaled = depth_to_meters(millimeters, "ignored", 0.001);
  EXPECT_FLOAT_EQ(scaled.at<float>(0, 0), 2.5F);
}

TEST(Geometry, IdentityRegistrationPreservesDepth)
{
  const auto model = camera();
  cv::Mat depth(5, 5, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  depth.at<float>(2, 2) = 1.25F;
  const cv::Mat result = reproject_depth_to_rgb(
    depth, model, model, cv::Matx33d::eye(), cv::Vec3d(0.0, 0.0, 0.0));
  EXPECT_FLOAT_EQ(result.at<float>(2, 2), 1.25F);
  EXPECT_TRUE(std::isnan(result.at<float>(0, 0)));
}

TEST(Geometry, AppliesTranslationAndZBuffer)
{
  const auto model = camera(5, 5, 10.0, 10.0);
  cv::Mat depth(5, 5, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  depth.at<float>(2, 2) = 1.0F;
  const cv::Mat translated = reproject_depth_to_rgb(
    depth, model, model, cv::Matx33d::eye(), cv::Vec3d(0.1, 0.0, 0.0));
  EXPECT_FLOAT_EQ(translated.at<float>(2, 3), 1.0F);

  const auto depth_camera = camera(2, 1, 100.0, 100.0, 0.5, 0.0);
  const auto rgb_camera = camera(1, 1, 0.1, 100.0, 0.0, 0.0);
  cv::Mat collision(1, 2, CV_32FC1);
  collision.at<float>(0, 0) = 2.0F;
  collision.at<float>(0, 1) = 1.0F;
  const cv::Mat zbuffered = reproject_depth_to_rgb(
    collision, depth_camera, rgb_camera, cv::Matx33d::eye(), cv::Vec3d(0.0, 0.0, 0.0));
  EXPECT_FLOAT_EQ(zbuffered.at<float>(0, 0), 1.0F);
}

TEST(Geometry, UsesNearestEvenProjectionRounding)
{
  const auto depth_camera = camera(6, 1, 2.0, 1.0, 0.0, 0.0);
  const auto rgb_camera = camera(4, 1, 1.0, 1.0, 0.0, 0.0);
  cv::Mat depth(1, 6, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  depth.at<float>(0, 1) = 1.0F;
  depth.at<float>(0, 3) = 1.0F;
  depth.at<float>(0, 5) = 1.0F;
  const cv::Mat result = reproject_depth_to_rgb(
    depth, depth_camera, rgb_camera, cv::Matx33d::eye(), cv::Vec3d(0.0, 0.0, 0.0),
    1.0, 1.0);
  EXPECT_FLOAT_EQ(result.at<float>(0, 0), 1.0F);
  EXPECT_TRUE(std::isnan(result.at<float>(0, 1)));
  EXPECT_FLOAT_EQ(result.at<float>(0, 2), 1.0F);
  EXPECT_TRUE(std::isnan(result.at<float>(0, 3)));
}

TEST(Geometry, SupportsOpenCvDistortionModels)
{
  const auto base = camera();
  for (const auto & model_name : {std::string("plumb_bob"), std::string("equidistant")}) {
    auto model = base;
    model.distortion_model = model_name;
    model.d = model_name == "equidistant" ?
      std::vector<double>{0.01, -0.001, 0.0001, -0.00001} :
      std::vector<double>{0.01, -0.001, 0.0001, -0.0001, 0.00001};
    cv::Mat depth(5, 5, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
    depth.at<float>(2, 3) = 1.0F;
    const cv::Mat result = reproject_depth_to_rgb(
      depth, model, model, cv::Matx33d::eye(), cv::Vec3d(0.0, 0.0, 0.0));
    EXPECT_FLOAT_EQ(result.at<float>(2, 3), 1.0F) << model_name;
  }
}

TEST(Geometry, ComparesTheCompleteCameraPixelModel)
{
  const auto base = camera();
  auto different_distortion = base;
  different_distortion.d = {0.01, 0.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(camera_models_match(base, different_distortion));

  auto different_model = base;
  different_model.distortion_model = "equidistant";
  different_model.d = {0.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(camera_models_match(base, different_model));
}

TEST(Geometry, CachedRegistrationMatchesReferenceAcrossCalibrationAndDepthChanges)
{
  DepthRayCache cache;
  for (int version = 0; version < 6; ++version) {
    auto depth_camera = camera(31 + version, 25, 30.0 + version, 32.0, 15.0, 12.0);
    auto rgb_camera = camera(35, 27, 33.0, 34.0, 17.0, 13.0);
    depth_camera.distortion_model = version % 2 ? "equidistant" : "plumb_bob";
    depth_camera.d = version % 2 ? std::vector<double>{0.1, -0.02, 0.001, 0.0} :
      std::vector<double>{0.1, -0.02, 0.001, 0.002, 0.0};
    rgb_camera.d = {0.02, -0.001, 0.0001, -0.0001, 0.0};
    for (int frame = 0; frame < 3; ++frame) {
      cv::Mat depth(depth_camera.height, depth_camera.width, CV_32FC1);
      for (int y = 0; y < depth.rows; ++y) {
        for (int x = 0; x < depth.cols; ++x) {
          depth.at<float>(y, x) = (x + y + frame) % 7 == 0 ?
            std::numeric_limits<float>::quiet_NaN() : .3F + (x * 17 + y + frame) * .02F;
        }
      }
      const cv::Vec3d translation(.014, .001 * version, -.002);
      const auto reference = reproject_depth_to_rgb(depth, depth_camera, rgb_camera,
        cv::Matx33d::eye(), translation, .05, 20., 1);
      const auto actual = reproject_depth_to_rgb(depth, depth_camera, rgb_camera,
        cv::Matx33d::eye(), translation, .05, 20., 1, &cache);
      for (int y = 0; y < actual.rows; ++y) {
        for (int x = 0; x < actual.cols; ++x) {
          const float expected = reference.at<float>(y, x), value = actual.at<float>(y, x);
          ASSERT_EQ(std::isfinite(expected), std::isfinite(value));
          if (std::isfinite(expected)) {EXPECT_FLOAT_EQ(expected, value);}
        }
      }
    }
  }
}

TEST(Geometry, RayCacheInvalidatesIntrinsicsDistortionAndRejectsInvalidCalibration)
{
  DepthRayCache cache;
  auto model = camera();
  const double original = cache.rays(model)[3].x;
  model.k(0, 0) *= 2.;
  EXPECT_DOUBLE_EQ(cache.rays(model)[3].x, original / 2.);
  model.distortion_model = "equidistant";
  model.d = {0., 0., 0., 0.};
  const auto expected = deproject_pixel(3., 0., 1., model);
  EXPECT_DOUBLE_EQ(cache.rays(model)[3].x, expected[0]);
  model.k(0, 0) = 0.;
  EXPECT_THROW(cache.rays(model), std::invalid_argument);
}

TEST(Geometry, KeepsZeroCoefficientFisheyeOnTheFisheyePath)
{
  auto model = camera(100, 100, 100.0, 100.0, 50.0, 50.0);
  model.distortion_model = "equidistant";
  model.d = {0.0, 0.0, 0.0, 0.0};
  const cv::Vec3d point = deproject_pixel(80.0, 50.0, 1.0, model);
  EXPECT_NEAR(point[0], std::tan(0.3) * 1.0, 1e-9);
  EXPECT_NEAR(point[1], 0.0, 1e-12);
  EXPECT_DOUBLE_EQ(point[2], 1.0);
}

TEST(Geometry, RejectsInvalidDepthRange)
{
  const auto model = camera();
  cv::Mat depth(5, 5, CV_32FC1, cv::Scalar(1.0F));
  EXPECT_THROW(
    reproject_depth_to_rgb(
      depth, model, model, cv::Matx33d::eye(), cv::Vec3d(0.0, 0.0, 0.0),
      2.0, 1.0),
    std::invalid_argument);
  EXPECT_THROW(
    sample_bbox_center_depth(depth, 1.0, 1.0, 3.0, 3.0, 0.2, 2, 0.0, 1.0),
    std::invalid_argument);
}

TEST(Geometry, SamplesRobustCenterDepth)
{
  cv::Mat depth(20, 20, CV_32FC1, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
  depth(cv::Rect(8, 8, 5, 5)).setTo(2.0F);
  depth.at<float>(10, 10) = 10.0F;
  const auto result = sample_bbox_center_depth(depth, 5.0, 5.0, 15.0, 15.0);
  EXPECT_DOUBLE_EQ(result.center_u, 10.0);
  EXPECT_DOUBLE_EQ(result.center_v, 10.0);
  EXPECT_DOUBLE_EQ(result.depth_m, 2.0);
}

TEST(Geometry, RecoversUprightBottleCenterHoleFromBody)
{
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(0.0F));
  depth(cv::Rect(47, 25, 7, 8)).setTo(.6F);
  depth(cv::Rect(47, 68, 7, 8)).setTo(.6F);
  depth.at<float>(50, 50) = std::numeric_limits<float>::quiet_NaN();
  const auto result = sample_bbox_center_depth(depth, 30, 10, 70, 90);
  EXPECT_TRUE(result.used_body_fallback);
  EXPECT_GT(result.sample_count, 0U);
  EXPECT_NEAR(result.depth_m, .6, 1e-6);
  EXPECT_DOUBLE_EQ(result.center_u, 50);
  EXPECT_DOUBLE_EQ(result.center_v, 50);
}

TEST(Geometry, RecoversHorizontalBottleAndIgnoresBoxEdges)
{
  cv::Mat depth(100, 100, CV_64FC1, cv::Scalar(8.));
  depth(cv::Rect(10, 30, 81, 41)).setTo(0.);
  depth(cv::Rect(25, 47, 8, 7)).setTo(.7);
  depth(cv::Rect(68, 47, 8, 7)).setTo(.7);
  const auto result = sample_bbox_center_depth(depth, 10, 30, 90, 70);
  EXPECT_TRUE(result.used_body_fallback);
  EXPECT_DOUBLE_EQ(result.depth_m, .7);
}

TEST(Geometry, PreservesExistingCenterWhenBodyDepthDiffers)
{
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(4.));
  depth(cv::Rect(46, 42, 9, 17)).setTo(.5F);
  const auto result = sample_bbox_center_depth(depth, 30, 10, 70, 90);
  EXPECT_FALSE(result.used_body_fallback);
  EXPECT_DOUBLE_EQ(result.depth_m, .5);
}

TEST(Geometry, ClipsBodySamplingAtImageBoundary)
{
  cv::Mat depth(80, 80, CV_32FC1, cv::Scalar(0.));
  depth(cv::Rect(0, 16, 3, 6)).setTo(.4F);
  const auto result = sample_bbox_center_depth(depth, -10, -10, 12, 70);
  EXPECT_TRUE(result.used_body_fallback);
  EXPECT_NEAR(result.depth_m, .4, 1e-6);
}

TEST(Geometry, DoesNotUseOutsideBoxForTinyTarget)
{
  cv::Mat depth(20, 20, CV_32FC1, cv::Scalar(1.));
  depth(cv::Rect(9, 9, 3, 3)).setTo(0.);
  EXPECT_THROW(sample_bbox_center_depth(depth, 9, 9, 11, 11), std::invalid_argument);
}

TEST(Geometry, ReportsMissingBodyDepthWithoutInventingDistance)
{
  cv::Mat depth(100, 100, CV_32FC1, cv::Scalar(0.));
  depth.at<float>(25, 50) = 30.;
  try {
    sample_bbox_center_depth(depth, 30, 10, 70, 90);
    FAIL() << "expected missing depth";
  } catch (const std::invalid_argument & error) {
    const std::string message(error.what());
    EXPECT_NE(message.find("center or body"), std::string::npos);
    EXPECT_NE(message.find("out_of_range=1"), std::string::npos);
  }
}

TEST(Geometry, RotatesThenTranslatesPoint)
{
  const double half = std::sqrt(0.5);
  const cv::Vec3d result = transform_point(
    cv::Vec3d(1.0, 0.0, 0.0), cv::Vec3d(1.0, 2.0, 3.0),
    cv::Vec4d(0.0, 0.0, half, half));
  EXPECT_NEAR(result[0], 1.0, 1e-12);
  EXPECT_NEAR(result[1], 3.0, 1e-12);
  EXPECT_NEAR(result[2], 3.0, 1e-12);
}

}  // namespace
}  // namespace x2_rgbd_localizer
