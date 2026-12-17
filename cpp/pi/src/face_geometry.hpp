// Geometry of the MediaPipe Face Landmarker pipeline, re-implemented in C++.
//
//   frame -> [face detector 128x128, letterboxed]  (only when not tracking)
//         -> detection -> rotated square ROI (scale 1.5)
//         -> [landmark model 256x256 on the ROI crop] -> 478 landmarks
//         -> next frame's ROI from the landmarks (tracking, detector skipped)
//
// Constants follow MediaPipe's face_detection_short_range / face_landmarker
// graph configs.  Pure math, no ONNX Runtime / OpenCV: unit-tested on a PC.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace h2wake::face {

constexpr float kPi = 3.14159265358979323846f;
constexpr int kDetectorSize = 128;
constexpr int kNumAnchors = 896;
constexpr int kDetectorCoords = 16;     // box(4) + 6 keypoints * 2
constexpr int kLandmarkSize = 256;
constexpr int kNumLandmarks = 478;
constexpr float kRoiScale = 1.5f;
// Landmarks used for the tracking ROI rotation (eye outer corners).
constexpr int kRotationStart = 33;
constexpr int kRotationEnd = 263;

struct Point {
    float x = 0, y = 0;
};

struct Detection {
    float xmin = 0, ymin = 0, width = 0, height = 0;  // normalised to the image
    float score = 0;
    std::array<Point, 6> keypoints{};
};

// Rotated rectangle, centre/size normalised to the image, rotation in radians.
struct Roi {
    float cx = 0, cy = 0, width = 0, height = 0, rotation = 0;
};

struct Anchor {
    float x, y;
};

// SsdAnchorsCalculator for face_detection_short_range (fixed anchor size).
inline std::vector<Anchor> make_anchors() {
    const int strides[] = {8, 16, 16, 16};
    const int num_layers = 4;
    std::vector<Anchor> anchors;
    anchors.reserve(kNumAnchors);
    int layer = 0;
    while (layer < num_layers) {
        int per_cell = 0;
        int last = layer;
        while (last < num_layers && strides[last] == strides[layer]) {
            per_cell += 2;  // aspect ratio 1.0 + interpolated scale
            ++last;
        }
        int grid = static_cast<int>(std::ceil(static_cast<float>(kDetectorSize) / strides[layer]));
        for (int y = 0; y < grid; ++y)
            for (int x = 0; x < grid; ++x)
                for (int a = 0; a < per_cell; ++a)
                    anchors.push_back({(x + 0.5f) / grid, (y + 0.5f) / grid});
        layer = last;
    }
    return anchors;
}

inline float sigmoid(float v) { return 1.0f / (1.0f + std::exp(-v)); }

struct Letterbox {
    float pad_x = 0, pad_y = 0;  // normalised padding on each side
};

// Padding used when an image of w x h is fitted into a square input.
inline Letterbox letterbox_for(int w, int h) {
    Letterbox box;
    if (w > h) box.pad_y = (1.0f - static_cast<float>(h) / w) / 2.0f;
    else box.pad_x = (1.0f - static_cast<float>(w) / h) / 2.0f;
    return box;
}

// TensorsToDetections: decode, threshold (score clipped at +-100, sigmoid),
// then map out of the letterbox into image-normalised coordinates.
inline std::vector<Detection> decode_detections(const float* boxes, const float* scores,
                                                const std::vector<Anchor>& anchors,
                                                const Letterbox& box, float min_score) {
    std::vector<Detection> out;
    const float s = static_cast<float>(kDetectorSize);
    const float sx = 1.0f - 2 * box.pad_x, sy = 1.0f - 2 * box.pad_y;
    auto ux = [&](float v) { return (v - box.pad_x) / sx; };
    auto uy = [&](float v) { return (v - box.pad_y) / sy; };
    for (int i = 0; i < kNumAnchors; ++i) {
        float raw = std::clamp(scores[i], -100.0f, 100.0f);
        float score = sigmoid(raw);
        if (score < min_score) continue;
        const float* r = boxes + i * kDetectorCoords;
        const Anchor& a = anchors[i];
        float cx = r[0] / s + a.x, cy = r[1] / s + a.y;
        float w = r[2] / s, h = r[3] / s;
        Detection d;
        d.score = score;
        d.xmin = ux(cx - w / 2);
        d.ymin = uy(cy - h / 2);
        d.width = w / sx;
        d.height = h / sy;
        for (int k = 0; k < 6; ++k)
            d.keypoints[k] = {ux(r[4 + 2 * k] / s + a.x), uy(r[5 + 2 * k] / s + a.y)};
        out.push_back(d);
    }
    return out;
}

inline float iou(const Detection& a, const Detection& b) {
    float x1 = std::max(a.xmin, b.xmin), y1 = std::max(a.ymin, b.ymin);
    float x2 = std::min(a.xmin + a.width, b.xmin + b.width);
    float y2 = std::min(a.ymin + a.height, b.ymin + b.height);
    float inter = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
    float uni = a.width * a.height + b.width * b.height - inter;
    return uni > 0 ? inter / uni : 0;
}

// Weighted non-max suppression (MediaPipe NonMaxSuppressionCalculator,
// WEIGHTED, IoU 0.3).  Returns the best (merged) detection first.
inline std::vector<Detection> weighted_nms(std::vector<Detection> dets, float threshold = 0.3f) {
    std::sort(dets.begin(), dets.end(),
              [](const Detection& a, const Detection& b) { return a.score > b.score; });
    std::vector<Detection> out;
    std::vector<bool> used(dets.size(), false);
    for (size_t i = 0; i < dets.size(); ++i) {
        if (used[i]) continue;
        Detection merged{};
        float total = 0;
        for (size_t j = i; j < dets.size(); ++j) {
            if (used[j] || iou(dets[i], dets[j]) < threshold) continue;
            used[j] = true;
            float w = dets[j].score;
            total += w;
            merged.xmin += dets[j].xmin * w;
            merged.ymin += dets[j].ymin * w;
            merged.width += dets[j].width * w;
            merged.height += dets[j].height * w;
            for (int k = 0; k < 6; ++k) {
                merged.keypoints[k].x += dets[j].keypoints[k].x * w;
                merged.keypoints[k].y += dets[j].keypoints[k].y * w;
            }
        }
        merged.xmin /= total;
        merged.ymin /= total;
        merged.width /= total;
        merged.height /= total;
        for (auto& k : merged.keypoints) {
            k.x /= total;
            k.y /= total;
        }
        merged.score = dets[i].score;
        out.push_back(merged);
    }
    return out;
}

inline float normalize_radians(float angle) {
    return angle - 2 * kPi * std::floor((angle + kPi) / (2 * kPi));
}

// Rotation that makes the start->end vector horizontal (target angle 0),
// computed in pixel space.
inline float rotation_between(Point start, Point end, int width, int height) {
    float dx = (end.x - start.x) * width, dy = (end.y - start.y) * height;
    return normalize_radians(-std::atan2(-dy, dx));
}

// RectTransformationCalculator: scale 1.5 and make square on the long side
// (in pixels), keeping the centre.
inline Roi transform_rect(float cx, float cy, float w, float h, float rotation, int width,
                          int height) {
    float long_side = std::max(w * width, h * height);
    Roi roi;
    roi.cx = cx;
    roi.cy = cy;
    roi.rotation = rotation;
    roi.width = long_side * kRoiScale / width;
    roi.height = long_side * kRoiScale / height;
    return roi;
}

inline Roi roi_from_detection(const Detection& d, int width, int height) {
    float rotation = rotation_between(d.keypoints[0], d.keypoints[1], width, height);
    return transform_rect(d.xmin + d.width / 2, d.ymin + d.height / 2, d.width, d.height,
                          rotation, width, height);
}

// Next-frame ROI from landmarks (LandmarksToDetection + DetectionsToRects +
// RectTransformation): axis-aligned bounds, rotation from the eye corners,
// scale 1.5 square.
inline Roi roi_from_landmarks(const std::vector<Point>& pts, int width, int height) {
    float rotation = rotation_between(pts[kRotationStart], pts[kRotationEnd], width, height);
    float minx = 1e9f, miny = 1e9f, maxx = -1e9f, maxy = -1e9f;
    for (const auto& p : pts) {
        minx = std::min(minx, p.x);
        maxx = std::max(maxx, p.x);
        miny = std::min(miny, p.y);
        maxy = std::max(maxy, p.y);
    }
    return transform_rect((minx + maxx) / 2, (miny + maxy) / 2, maxx - minx, maxy - miny,
                          rotation, width, height);
}

// 2x3 affine matrix mapping landmark-input pixels (0..size) to image pixels.
inline std::array<float, 6> roi_to_image(const Roi& roi, int width, int height, int size) {
    float w = roi.width * width, h = roi.height * height;
    float c = std::cos(roi.rotation), s = std::sin(roi.rotation);
    float ax = w / size, ay = h / size;
    float cx = roi.cx * width, cy = roi.cy * height;
    // p_img = R * ((u - size/2) * a) + centre
    return {c * ax, -s * ay, cx - c * ax * size / 2 + s * ay * size / 2,
            s * ax, c * ay, cy - s * ax * size / 2 - c * ay * size / 2};
}

// LandmarkProjection: model output (pixels of the 256 input) -> image-normalised.
inline void project_landmarks(const float* raw, const Roi& roi, int width, int height,
                              std::vector<Point>& out) {
    auto m = roi_to_image(roi, width, height, kLandmarkSize);
    out.resize(kNumLandmarks);
    for (int i = 0; i < kNumLandmarks; ++i) {
        float u = raw[i * 3], v = raw[i * 3 + 1];
        out[i] = {(m[0] * u + m[1] * v + m[2]) / width, (m[3] * u + m[4] * v + m[5]) / height};
    }
}

}  // namespace h2wake::face
