# Research: ChArUco calibration, stereo, laser triangulation (2026-12-07)

Collected by a research agent from OpenCV 4.10/5.x headers and sources on GitHub (docs.opencv.org was not reachable). Items marked *unconfirmed* were not verified.

## OpenCV on Debian Trixie
- `libopencv-dev` **4.10.0+dfsg-5** (packages.debian.org/trixie/libopencv-dev). ArUco/ChArUco are in **objdetect** since 4.7 (`opencv2/objdetect/aruco_board.hpp`, `charuco_detector.hpp`); contrib not needed.

## ChArUco API (4.10)
```cpp
cv::aruco::CharucoBoard board({11,8}, 0.022f, 0.0165f,
    cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_1000));
// board.setLegacyPattern(false) is the default; DO NOT set true (see below)
cv::aruco::CharucoDetector det(board /*, CharucoParameters, DetectorParameters, RefineParameters */);
det.detectBoard(img, charucoCorners, charucoIds /*, markerCorners, markerIds */);
board.matchImagePoints(charucoCorners, charucoIds, objPoints, imgPoints);
board.generateImage(cv::Size(W,H), out, margin, borderBits);
board.getChessboardCorners();   // std::vector<Point3f>, index = charuco id
```
- **Legacy pattern:** layout changed in 4.6.0; matters for boards with an **even row count** (ours: 8). Default `legacyPattern=false` in 4.10 and 5.x, so boards printed by OpenCV 5.1 Python defaults match 4.10 C++ defaults (inferred from headers, *unconfirmed on a print*). Failure mode with the wrong setting: markers detected but **0 ChArUco corners** (only a debug log). Add a test for that, and a `status`/report warning "markers found but 0 corners: check legacy pattern". Issue: github.com/opencv/opencv/issues/23152.
- `Size(11,8)` = 11 wide × 8 high, as in the Python generator.
- **Different x/y square size:** board takes one `squareLength`; scale object points after `matchImagePoints`: `x *= sx/s`, `y *= sy/s`.
- ~~`detectBoard` already refines corners; no second refinement needed.~~ **Corrected 2026-12-07 (measured in Task 5 review):** OpenCV 4.10 `detectBoard` returns ChArUco corners about +0.5 px off in x and y, even with `CORNER_REFINE_SUBPIX`. An explicit `cornerSubPix` after detection brings the error to under 0.1–0.2 px (synthetic). `detect_charuco` does this.

## Calibration practice
- `calibrateCamera` per camera, then `stereoCalibrate` with `CALIB_FIX_INTRINSIC` (OpenCV docs). Optional joint refinement with `CALIB_USE_INTRINSIC_GUESS`, accepted only if per-view errors improve. 4.10 has a `stereoCalibrate` overload returning `rvecs, tvecs, perViewErrors`. Object points must be identical in both views → intersect ChArUco ids per pair.
- `calibrateCameraRO` needs identical object points in every view (full-board detections only); its `newObjPoints` checks print scale/flatness. Later option.
- Poses (mrcal, mrcal.secretsauce.net/how-to-calibrate.html): fill the frame, tilt ±45°, cover edges and corners, many frames (20–30 minimum, ~100 ideal), suspicious if > ~3% outliers; cross-validate odd vs even frames.
- Targets: RMS < 0.5 px good; expect ~0.1–0.3 px for a sharp mono sensor (estimate). Drop views above ~2× median per-view error, recalibrate.
- Distortion: 5 coefficients first; `CALIB_RATIONAL_MODEL` only if it lowers error on held-out views. Check `stdDeviationsIntrinsics`.

## Laser line and plane
- Horus/Ciclop (github.com/bqlabs/horus): peak = per-row center of mass in a window around the argmax; plane = RANSAC (500 trials, 3-point samples) + SVD refit on inliers, normal = smallest singular vector, `d = n·centroid`.
- Peak literature: Fisher & Naidu BMVC 1991 (Gaussian 3-point / Blais-Rioux among the best, centroid biased on asymmetric windows — *unconfirmed recollection*); Steger TPAMI 1998 for wide/curved lines.
- Undistort the sub-pixel peak points (`cv::undistortPoints`), not the image.
- Checks: plane RMS and inlier share, plane normal vs design (~30° to each camera), stereo gap (midpoint distance), agreement of stereo points with each camera's ray∩plane, flat plate scan.

## Small code to reuse
```cpp
// midpoint triangulation: rays p1+s*d1, p2+t*d2 (unit d)
Vec3d w=p1-p2; double b=d1.dot(d2), d=d1.dot(w), e=d2.dot(w), den=1-b*b;   // den~0 => parallel, reject
double s=(b*e-d)/den, t=(e-b*d)/den;
Vec3d X=0.5*((p1+s*d1)+(p2+t*d2)); double gap=norm((p1+s*d1)-(p2+t*d2));
// ray ∩ plane n·X + c = 0: t = -(n·o + c)/(n·d); reject |n·d|<eps or t<0
```
- PLY: hand-written binary little-endian (header + packed floats) is enough; happly (MIT, header-only) if more is needed.

## Synthetic ChArUco images for tests
- OpenCV's own tests: `modules/objdetect/test/test_charucodetection.cpp` (`projectCharucoBoard`) and `test_aruco_utils.cpp` (`projectMarker`, `getSyntheticRT`).
- Simpler: render `board.generateImage` oversampled; for each output pixel undistort (`undistortPoints(..., K, dist, noArray(), K)`) and sample the render through the inverse board→image homography `H = K·[r1 r2 t]·S`, in one `cv::remap`; add blur and noise. Ground truth: `projectPoints(getChessboardCorners(), rvec, tvec, K, dist)`. Watch the half-pixel convention.
