#ifndef BSRW_RGBD_INPUT_LIFECYCLE_H
#define BSRW_RGBD_INPUT_LIFECYCLE_H
#include <opencv2/imgcodecs.hpp>
#include <iostream>
#include <stdexcept>
#include <string>

namespace BSRWOfflinePilot {
// Decode unchanged pixels. No filtering, rescaling, frame skipping or repair.
inline void ReadRgbdPair(const std::string& rgbPath, const std::string& depthPath,
                        cv::Mat& rgb, cv::Mat& depth)
{
    rgb = cv::imread(rgbPath, cv::IMREAD_UNCHANGED);
    depth = cv::imread(depthPath, cv::IMREAD_UNCHANGED);
    if (rgb.empty()) throw std::runtime_error("RGB_DECODE_FAILED: " + rgbPath);
    if (depth.empty()) throw std::runtime_error("DEPTH_DECODE_FAILED: " + depthPath);
    if (rgb.size() != depth.size())
        throw std::runtime_error("RGB_DEPTH_DIMENSION_MISMATCH");
    if (depth.type() != CV_16UC1 && depth.type() != CV_32FC1)
        throw std::runtime_error("UNSUPPORTED_DEPTH_TYPE");
}

// Construct only after System construction has successfully completed.
// Shutdown must finish before any work buffer is flushed. It keeps the native
// Shutdown implementation; an external bounded launcher must handle a hang.
template<class SystemType> class ShutdownThenFlush {
public:
    ShutdownThenFlush(SystemType& system, void (*flush)()) noexcept
        : system_(system), flush_(flush), attempted_(false), complete_(false) {}
    ShutdownThenFlush(const ShutdownThenFlush&) = delete;
    ShutdownThenFlush& operator=(const ShutdownThenFlush&) = delete;
    void Finish() {
        if (complete_) return;
        if (attempted_) throw std::runtime_error("SHUTDOWN_OR_FLUSH_PREVIOUSLY_FAILED");
        attempted_ = true;
        system_.Shutdown();
        flush_();
        complete_ = true;
    }
    ~ShutdownThenFlush() noexcept {
        if (attempted_) return;
        try { Finish(); }
        catch (const std::exception& e) {
            std::cerr << "[OfflinePilot] failure cleanup incomplete: " << e.what() << std::endl;
        }
        catch (...) { std::cerr << "[OfflinePilot] failure cleanup incomplete" << std::endl; }
    }
private:
    SystemType& system_;
    void (*flush_)();
    bool attempted_, complete_;
};
}
#endif
