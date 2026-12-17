#pragma once
#include <string>
#include <nlohmann/json.hpp>
#include "calib/calibrate.hpp"
namespace scanner {
// The camera calibration report as JSON for the web UI (calib_report.json next to calib_report.txt): the numbers, the
// warnings, every view's corners and error, and where on the sensor the corners were (4 x 4 cells and the points).
// `error` is empty for a calibration that worked.
nlohmann::json calib_report_json(const CalibResult& r, const std::string& error);
// Corner positions of one captured pose (corners.json in its pair folder, written right after the capture):
// {"w":1456,"h":1088,"cam0":{"n":70,"markers":44,"pts":[[x,y],...]},"cam1":{...}}
nlohmann::json corners_json(const cv::Mat& img0, const cv::Mat& img1, const BoardConfig& board);
// Cell counts (4 columns x 4 rows, row-major) of corner points on a sensor of w x h.
std::vector<int> cell_counts(const std::vector<std::pair<double, double>>& pts, int w, int h);
}
