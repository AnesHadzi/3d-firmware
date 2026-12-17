#include <gtest/gtest.h>
#include "calib/calib_report.hpp"
using namespace scanner;

TEST(CalibReport, JsonCarriesTheNumbersTheCellsAndTheViews) {
  CalibResult r;
  r.model.cam0.size = r.model.cam1.size = {1456, 1088};
  r.rms0 = 0.12; r.rms1 = 0.1; r.rms_stereo = 0.14; r.baseline_mm = 189; r.axis_angle_deg = 23.5;
  r.coverage0 = 0.5; r.coverage1 = 0.25;
  r.pts0 = {{10, 10}, {20, 20}, {1450, 1080}};
  r.pts1 = {{700, 500}};
  ViewReport v; v.name = "0001_calib_0"; v.corners0 = 70; v.corners1 = 4; v.used0 = true; v.err0 = 0.1; v.note = "cam1: 4 corners < 12";
  r.views.push_back(v);
  r.warnings = {"cam1 coverage 25% < 75%"};
  const nlohmann::json j = calib_report_json(r, "");
  EXPECT_TRUE(j["ok"].get<bool>());
  EXPECT_EQ(j["images"], 1);
  EXPECT_EQ(j["used0"], 1);
  EXPECT_EQ(j["used1"], 0);
  EXPECT_NEAR(j["baseline_mm"].get<double>(), 189, 1e-9);
  ASSERT_EQ(j["cams"].size(), 2u);
  EXPECT_EQ(j["cams"][0]["cells"][0], 2);
  EXPECT_EQ(j["cams"][0]["cells"][15], 1);
  EXPECT_EQ(j["cams"][1]["cells"][1 * 4 + 1], 1);   // (700, 500): column 1, row 1 on a 1456 x 1088 sensor
  EXPECT_EQ(j["cams"][0]["pts"].size(), 3u);
  EXPECT_EQ(j["views"][0]["note"], "cam1: 4 corners < 12");
  EXPECT_EQ(j["warnings"][0], "cam1 coverage 25% < 75%");
  EXPECT_FALSE(calib_report_json(r, "too few usable stereo pairs: 7")["ok"].get<bool>());
}

TEST(CalibReport, CornersOfAnImageWithoutABoardAreEmpty) {
  const cv::Mat blank(1088, 1456, CV_8UC1, cv::Scalar(30));
  const nlohmann::json j = corners_json(blank, blank, BoardConfig{});
  EXPECT_EQ(j["w"], 1456);
  EXPECT_EQ(j["cam0"]["n"], 0);
  EXPECT_EQ(j["cam1"]["pts"].size(), 0u);
}
