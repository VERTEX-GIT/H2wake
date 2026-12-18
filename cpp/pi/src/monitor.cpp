#include "monitor.hpp"

#include <algorithm>
#include <cmath>

#include <opencv2/imgproc.hpp>

#include "log.hpp"

namespace h2wake {

constexpr double kFaceWidthMm = 145;  // landmark span cheek to cheek, adult

char state_code(Status s) {
    switch (s) {
        case Status::InvalidEar: return 'I';
        case Status::OneEyeClosed: return 'O';
        case Status::EyesClosed: return 'C';
        case Status::Awake: return 'A';
        case Status::Drowsy: return 'D';
        default: return 'N';  // NoFace, NoCamera, AiError
    }
}

Monitor::Monitor(const Settings& settings, PicoOut* pico)
    : settings_(settings), pico_(pico), detector_(settings.ear_threshold, settings.drowsy_time) {}

void Monitor::send(char code, bool face, double x, double y, bool force) {
    if (pico_) pico_->send_state(code, face, x, y, static_cast<uint32_t>(drowsy_events_), force);
}

void Monitor::stop() {
    set_drowsy(false);
    send('S', false, 0, 0, true);
}

void Monitor::set_drowsy(bool drowsy) {
    if (drowsy != warning_active_) {
        warning_active_ = drowsy;
        if (drowsy && detector_.new_episode()) ++drowsy_events_;
        LOG_I("h2wake", "DROWSY %s", drowsy ? "ON" : "OFF");
    }
}

void Monitor::set_safe(const std::string& reason) {
    if (reason != safe_reason_) {
        if (!reason.empty())
            LOG_W("h2wake", "SAFE STATE: %s (Pico: fan off, no tracking)", reason.c_str());
        else
            LOG_I("h2wake", "Recovered from: %s", safe_reason_.c_str());
        safe_reason_ = reason;
    }
    if (!reason.empty()) {
        detector_.reset();
        set_drowsy(false);
        send('N', false, 0, 0);
    }
}

View Monitor::on_output(const InferenceOutput& out, double now) {
    View view;
    if (previous_time_ >= 0) {
        double delta = now - previous_time_;
        if (delta > 0) fps_ = 0.9 * fps_ + 0.1 / delta;
    }
    previous_time_ = now;

    if (!out.ok) {
        set_safe("inference: " + out.error);
        view.status = Status::AiError;
        view.message = out.error;
        return view;
    }
    const double sample = out.received < 0 ? now : out.received;
    if (!std::isfinite(sample) || sample > now || now - sample > settings_.max_frame_age ||
        sample <= last_sample_) {
        set_safe("stale camera frame");
        view.status = Status::AiError;
        view.message = safe_reason_;
        return view;
    }
    last_sample_ = sample;
    set_safe("");
    const int w = out.frame.cols, h = out.frame.rows;
    Assessment a;
    double x_error = 0, y_error = 0;
    if (out.result.face) {
        view.face = true;
        view.landmarks = out.result.landmarks;
        view.left_ear = ear_of(view.landmarks, kLeftEye, w, h);
        view.right_ear = ear_of(view.landmarks, kRightEye, w, h);
        a = detector_.update(view.left_ear, view.right_ear, sample);

        float minx = 1e9f, miny = 1e9f, maxx = -1e9f, maxy = -1e9f;
        for (const auto& p : view.landmarks) {
            minx = std::min(minx, p.x * w);
            maxx = std::max(maxx, p.x * w);
            miny = std::min(miny, p.y * h);
            maxy = std::max(maxy, p.y * h);
        }
        int x1 = std::max(0, int(minx)), y1 = std::max(0, int(miny));
        int x2 = std::min(w - 1, int(maxx)), y2 = std::min(h - 1, int(maxy));
        view.box = cv::Rect(cv::Point(x1, y1), cv::Point(x2, y2));
        // The frame is mirrored; the camera's pan direction is not.
        x_error = 1.0 - double(x1 + x2) / w;
        y_error = double(y1 + y2) / h - 1.0;
        // The camera sits fan_aim_offset mm above the fan axis.  Keep the face
        // that far below the image centre so the airflow hits the face: at the
        // face's distance the offset spans offset * face_px / face_mm pixels.
        if (settings_.fan_aim_offset > 0 && x2 > x1)
            y_error -= (settings_.fan_aim_offset * (x2 - x1) / kFaceWidthMm) / (h / 2.0);
    } else {
        a = detector_.no_face(sample);
    }
    view.status = a.status;
    view.closed = a.closed_duration;
    set_drowsy(a.drowsy());  // counts the episode before it is sent
    send(state_code(a.status), view.face, x_error, y_error);
    return view;
}

View Monitor::on_idle(double now, double camera_age, const std::string& camera_error,
                      double ai_busy_for, bool ai_ready, const std::string& ai_error) {
    (void)now;
    View view;
    if (camera_age > settings_.camera_timeout) {
        std::string why = camera_error.empty() ? "no frames" : camera_error;
        set_safe("camera: " + why);
        view.status = Status::NoCamera;
        view.message = why;
    } else if (ai_busy_for > settings_.inference_timeout) {
        char why[64];
        std::snprintf(why, sizeof why, "inference stalled for %.1fs", ai_busy_for);
        set_safe(std::string("inference: ") + why);
        view.status = Status::AiError;
        view.message = why;
    } else if (!ai_ready && !ai_error.empty()) {
        set_safe("inference: " + ai_error);
        view.status = Status::AiError;
        view.message = ai_error;
    } else {
        view.status = Status::NoFace;  // waiting for the next result
        if (pico_) pico_->poll();
    }
    return view;
}

static cv::Scalar status_color(Status s) {
    switch (s) {
        case Status::Drowsy: return {0, 0, 255};
        case Status::EyesClosed: return {0, 200, 255};
        case Status::OneEyeClosed: return {255, 180, 0};
        case Status::Awake: return {0, 255, 0};
        default: return {160, 160, 160};
    }
}

void draw(cv::Mat& frame, const View& v, double fps, const std::string& footer, double threshold) {
    const cv::Scalar white(255, 255, 255), grey(160, 160, 160);
    cv::Scalar color = status_color(v.status);
    const int w = frame.cols, h = frame.rows;
    if (v.face) {
        for (const auto* idx : {&kLeftEye, &kRightEye}) {
            auto pts = eye_points(v.landmarks, *idx, w, h);
            double e = ear(pts);
            cv::Scalar c = !std::isfinite(e) ? grey : e < threshold ? cv::Scalar(0, 0, 255) : cv::Scalar(0, 255, 0);
            std::vector<cv::Point> poly;
            for (const auto& p : pts) poly.emplace_back(int(p.x), int(p.y));
            cv::polylines(frame, poly, true, c, 2);
        }
        cv::rectangle(frame, v.box, color, 2);
    }
    auto num = [](double x) {
        char b[16];
        if (std::isfinite(x)) std::snprintf(b, sizeof b, "%.3f", x);
        else std::snprintf(b, sizeof b, "N/A");
        return std::string(b);
    };
    char closed[32], fps_text[32];
    std::snprintf(closed, sizeof closed, "CLOSED: %.1fs", v.closed);
    std::snprintf(fps_text, sizeof fps_text, "FPS: %.1f", fps);
    const std::pair<std::string, cv::Scalar> lines[] = {
        {"H2WAKE", white},
        {std::string("STATUS: ") + status_name(v.status), color},
        {"LEFT EAR: " + num(v.left_ear), white},
        {"RIGHT EAR: " + num(v.right_ear), white},
        {closed, white},
        {fps_text, white},
    };
    for (int i = 0; i < 6; ++i)
        cv::putText(frame, lines[i].first, {15, 30 + i * 27}, cv::FONT_HERSHEY_SIMPLEX, 0.6, lines[i].second, 2);
    cv::putText(frame, footer, {15, h - 15}, cv::FONT_HERSHEY_SIMPLEX, 0.5, white, 1);
}

void draw_message(cv::Mat& frame, const View& v, const std::string& footer) {
    frame.setTo(cv::Scalar::all(0));
    cv::putText(frame, status_name(v.status), {15, 40}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {0, 0, 255}, 2);
    cv::putText(frame, v.message.substr(0, 60), {15, 70}, cv::FONT_HERSHEY_SIMPLEX, 0.6, {255, 255, 255}, 1);
    cv::putText(frame, footer, {15, frame.rows - 15}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {255, 255, 255}, 1);
}

}  // namespace h2wake
