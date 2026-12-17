#include "face_mesh.hpp"

#include <stdexcept>

#include <onnxruntime_cxx_api.h>
#include <opencv2/imgproc.hpp>

namespace h2wake {

struct FaceMesh::Impl {
    Ort::Env env{ORT_LOGGING_LEVEL_WARNING, "h2wake"};
    Ort::SessionOptions opts;
    std::unique_ptr<Ort::Session> detector, landmark;
    std::string det_in, lm_in;
    std::vector<std::string> det_out, lm_out;
    Ort::MemoryInfo mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
};

static std::unique_ptr<Ort::Session> open_session(Ort::Env& env, Ort::SessionOptions& opts,
                                                  const std::string& path, std::string* in,
                                                  std::vector<std::string>* outs) {
    auto session = std::make_unique<Ort::Session>(env, path.c_str(), opts);
    Ort::AllocatorWithDefaultOptions alloc;
    *in = session->GetInputNameAllocated(0, alloc).get();
    for (size_t i = 0; i < session->GetOutputCount(); ++i)
        outs->push_back(session->GetOutputNameAllocated(i, alloc).get());
    return session;
}

FaceMesh::FaceMesh(const FaceMeshOptions& options)
    : impl_(std::make_unique<Impl>()), options_(options), anchors_(face::make_anchors()) {
    auto& o = impl_->opts;
    o.SetIntraOpNumThreads(options.threads);
    o.SetInterOpNumThreads(1);
    o.SetExecutionMode(ORT_SEQUENTIAL);
    o.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    o.AddConfigEntry("session.intra_op.allow_spinning", options.spin ? "1" : "0");
    impl_->detector = open_session(impl_->env, o, options.model_dir + "/face_detector.onnx",
                                   &impl_->det_in, &impl_->det_out);
    impl_->landmark = open_session(impl_->env, o, options.model_dir + "/face_landmarks_detector.onnx",
                                   &impl_->lm_in, &impl_->lm_out);
    if (impl_->det_out.size() != 2 || impl_->lm_out.size() < 2)
        throw std::runtime_error("unexpected model outputs in " + options.model_dir);
    det_u8_.create(face::kDetectorSize, face::kDetectorSize, CV_8UC3);
    det_f32_.create(face::kDetectorSize, face::kDetectorSize, CV_32FC3);
    lm_u8_.create(face::kLandmarkSize, face::kLandmarkSize, CV_8UC3);
    lm_f32_.create(face::kLandmarkSize, face::kLandmarkSize, CV_32FC3);
}

FaceMesh::~FaceMesh() = default;

bool FaceMesh::detect(const cv::Mat& rgb, face::Roi* roi) {
    const int size = face::kDetectorSize;
    // Letterbox into 128x128 (keep aspect ratio, zero padding).
    float scale = static_cast<float>(size) / std::max(rgb.cols, rgb.rows);
    int w = std::max(1, static_cast<int>(std::lround(rgb.cols * scale)));
    int h = std::max(1, static_cast<int>(std::lround(rgb.rows * scale)));
    cv::resize(rgb, det_small_, cv::Size(w, h), 0, 0, cv::INTER_LINEAR);
    det_u8_.setTo(cv::Scalar::all(0));
    det_small_.copyTo(det_u8_(cv::Rect((size - w) / 2, (size - h) / 2, w, h)));
    det_u8_.convertTo(det_f32_, CV_32FC3, 1.0 / 127.5, -1.0);

    int64_t shape[] = {1, size, size, 3};
    auto input = Ort::Value::CreateTensor<float>(impl_->mem, det_f32_.ptr<float>(),
                                                 det_f32_.total() * 3, shape, 4);
    const char* in_names[] = {impl_->det_in.c_str()};
    const char* out_names[] = {impl_->det_out[0].c_str(), impl_->det_out[1].c_str()};
    auto outputs = impl_->detector->Run(Ort::RunOptions{nullptr}, in_names, &input, 1, out_names, 2);
    const float* boxes = outputs[0].GetTensorData<float>();
    const float* scores = outputs[1].GetTensorData<float>();
    face::Letterbox box{(1.0f - static_cast<float>(w) / size) / 2,
                        (1.0f - static_cast<float>(h) / size) / 2};
    auto dets = face::weighted_nms(
        face::decode_detections(boxes, scores, anchors_, box, options_.min_detection));
    if (dets.empty()) return false;
    *roi = face::roi_from_detection(dets.front(), rgb.cols, rgb.rows);
    return true;
}

bool FaceMesh::landmarks(const cv::Mat& rgb, const face::Roi& roi, FaceResult* out) {
    const int size = face::kLandmarkSize;
    auto m = face::roi_to_image(roi, rgb.cols, rgb.rows, size);
    cv::Mat affine(2, 3, CV_64F);
    for (int i = 0; i < 6; ++i) affine.at<double>(i / 3, i % 3) = m[i];
    cv::warpAffine(rgb, lm_u8_, affine, cv::Size(size, size),
                   cv::INTER_LINEAR | cv::WARP_INVERSE_MAP, cv::BORDER_REPLICATE);
    lm_u8_.convertTo(lm_f32_, CV_32FC3, 1.0 / 255.0);

    int64_t shape[] = {1, size, size, 3};
    auto input = Ort::Value::CreateTensor<float>(impl_->mem, lm_f32_.ptr<float>(),
                                                 lm_f32_.total() * 3, shape, 4);
    const char* in_names[] = {impl_->lm_in.c_str()};
    const char* out_names[] = {impl_->lm_out[0].c_str(), impl_->lm_out[1].c_str()};
    auto outputs = impl_->landmark->Run(Ort::RunOptions{nullptr}, in_names, &input, 1, out_names, 2);
    out->presence = face::sigmoid(outputs[1].GetTensorData<float>()[0]);
    if (out->presence < options_.min_presence) return false;
    face::project_landmarks(outputs[0].GetTensorData<float>(), roi, rgb.cols, rgb.rows,
                            out->landmarks);
    return true;
}

FaceResult FaceMesh::process(const cv::Mat& bgr) {
    FaceResult result;
    cv::cvtColor(bgr, rgb_, cv::COLOR_BGR2RGB);
    for (int attempt = 0; attempt < 2; ++attempt) {
        if (!tracking_) {
            result.detector_ran = true;
            if (!detect(rgb_, &roi_)) return result;
        }
        if (landmarks(rgb_, roi_, &result)) {
            result.face = true;
            roi_ = face::roi_from_landmarks(result.landmarks, rgb_.cols, rgb_.rows);
            tracking_ = true;
            return result;
        }
        // Tracked face lost: run the detector on this same frame once.
        bool was_tracking = tracking_;
        tracking_ = false;
        if (!was_tracking) return result;
    }
    return result;
}

}  // namespace h2wake
