// 来源：从 radar_station/calibration/camera_calibration.cpp 移植棋盘求解、重投影误差和 OpenCV YAML 输出。
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <stdexcept>
#include <iostream>

using namespace cv;
using namespace std;
// 从参考程序移植棋盘坐标、calibrateCameraRO 求解和逐视图误差计算。
// 每张图使用同一块刚性棋盘，物体点按内角点行、列顺序排列，单位为米。
static void solveAndWrite(const string &output_path, const Size image_size,
                          const Size board_size, const double square_size,
                          const vector<vector<Point2f>> &detected_corners) {
    vector<Point3f> board_points;
    for (int row = 0; row < board_size.height; ++row) {
        for (int column = 0; column < board_size.width; ++column) {
            board_points.emplace_back(column * square_size, row * square_size, 0.0);
        }
    }
    vector<vector<Point3f>> object_points(detected_corners.size(), board_points);
    Mat camera_matrix = Mat::eye(3, 3, CV_64F);
    Mat distortion_coefficients;
    vector<Mat> rotation_vectors, translation_vectors;
    const int calibration_flags = CALIB_FIX_K3 | CALIB_USE_LU;
    calibrateCameraRO(object_points, detected_corners, image_size, -1, camera_matrix,
                      distortion_coefficients, rotation_vectors, translation_vectors,
                      noArray(), calibration_flags);
    if (!checkRange(camera_matrix) || !checkRange(distortion_coefficients))
        throw runtime_error("Non-finite camera parameters");

    vector<double> per_view_errors;
    double total_squared_error = 0.0;
    for (size_t view = 0; view < detected_corners.size(); ++view) {
        vector<Point2f> projected_corners;
        projectPoints(board_points, rotation_vectors[view], translation_vectors[view],
                      camera_matrix, distortion_coefficients, projected_corners);
        const double squared_error = norm(detected_corners[view], projected_corners, NORM_L2SQR);
        total_squared_error += squared_error;
        per_view_errors.push_back(sqrt(squared_error / board_points.size()));
    }
    const size_t corner_count = detected_corners.size() * board_points.size();
    const double mean_reprojection_error = sqrt(total_squared_error / corner_count);
    if (!isfinite(mean_reprojection_error)) throw runtime_error("Invalid reprojection error");

    FileStorage output(output_path, FileStorage::WRITE);
    if (!output.isOpened()) throw runtime_error("Cannot create intrinsic YAML");
    output << "nframes" << static_cast<int>(detected_corners.size());
    output << "image_width" << image_size.width << "image_height" << image_size.height;
    output << "board_width" << board_size.width << "board_height" << board_size.height;
    output << "square_size" << square_size << "flags" << calibration_flags;
    output << "camera_matrix" << camera_matrix;
    output << "distortion_coefficients" << distortion_coefficients;
    output << "avg_reprojection_error" << mean_reprojection_error;
    output << "per_view_reprojection_errors" << Mat(per_view_errors);
    cout << detected_corners.size() << " views, RMS reprojection error "
         << mean_reprojection_error << " pixels" << endl;
}

int main(int argument_count, char **arguments) {
    if (argument_count != 3) {
        cerr << "Usage: intrinsic_solver job.yaml output.yaml\n";
        return 2;
    }
    try {
        FileStorage settings(arguments[1], FileStorage::READ);
        if (!settings.isOpened()) throw runtime_error("Cannot open calibration job");
        Size board_size(static_cast<int>(settings["board_columns"]),
                        static_cast<int>(settings["board_rows"]));
        const double square_size = static_cast<double>(settings["square_size_meters"]);
        const int minimum_views = static_cast<int>(settings["minimum_views"]);
        if (board_size.width < 3 || board_size.height < 3 ||
            !isfinite(square_size) || square_size <= 0 || minimum_views < 4)
            throw runtime_error("Invalid board geometry or minimum_views");
        Size image_size;
        vector<vector<Point2f>> detected_corners;
        for (const auto &image_path : settings["images"]) {
            Mat grayscale = imread(static_cast<string>(image_path), IMREAD_GRAYSCALE);
            if (grayscale.empty()) throw runtime_error("Unreadable calibration image");
            if (image_size.empty()) image_size = grayscale.size();
            if (grayscale.size() != image_size) throw runtime_error("Mixed image resolutions");
            vector<Point2f> corners;
            if (!findChessboardCorners(grayscale, board_size, corners)) continue;
            cornerSubPix(grayscale, corners, Size(11, 11), Size(-1, -1),
                         TermCriteria(TermCriteria::EPS | TermCriteria::COUNT, 30, 0.0001));
            detected_corners.push_back(corners);
        }
        if (detected_corners.size() < static_cast<size_t>(minimum_views))
            throw runtime_error("Too few images with a complete chessboard");
        solveAndWrite(arguments[2], image_size, board_size, square_size, detected_corners);
        return 0;
    } catch (const exception &error) {
        cerr << error.what() << '\n';
        return 1;
    }
}
