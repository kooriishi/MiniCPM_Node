#include "minicpm_realtime/webrtc_aec.hpp"

#include <api/scoped_refptr.h>
#include <modules/audio_processing/include/audio_processing.h>

#include <stdexcept>
#include <string>

namespace minicpm_realtime {
namespace {

void checkStatus(int status, const char* operation) {
  if (status != webrtc::AudioProcessing::kNoError) {
    throw std::runtime_error(std::string("WebRTC APM ") + operation +
                             " failed, status=" + std::to_string(status));
  }
}

}  // namespace

class WebRtcAec::Impl {
 public:
  explicit Impl(int stream_delay_ms)
      : stream_delay_ms_(stream_delay_ms),
        stream_config_(kAecSampleRate, 1U, false) {
    if (stream_delay_ms_ < 0) {
      throw std::invalid_argument("stream_delay_ms cannot be negative");
    }

    apm_ = webrtc::AudioProcessingBuilder().Create();
    if (!apm_) {
      throw std::runtime_error("AudioProcessingBuilder().Create() failed");
    }

    webrtc::AudioProcessing::Config config;
    config.echo_canceller.enabled = true;
    config.echo_canceller.mobile_mode = false;
    config.high_pass_filter.enabled = false;
    config.noise_suppression.enabled = false;
    config.gain_controller1.enabled = false;
    config.gain_controller2.enabled = false;
    apm_->ApplyConfig(config);

    webrtc::ProcessingConfig processing_config;
    processing_config.input_stream() = stream_config_;
    processing_config.output_stream() = stream_config_;
    processing_config.reverse_input_stream() = stream_config_;
    processing_config.reverse_output_stream() = stream_config_;
    checkStatus(apm_->Initialize(processing_config), "Initialize");
  }

  AecFrame process(const AecFrame& render, const AecFrame& capture) {
    AecFrame reverse_output{};
    AecFrame output{};
    checkStatus(apm_->ProcessReverseStream(
                    render.data(), stream_config_, stream_config_,
                    reverse_output.data()),
                "ProcessReverseStream");

    const int delay_status = apm_->set_stream_delay_ms(stream_delay_ms_);
    if (delay_status != webrtc::AudioProcessing::kNoError &&
        delay_status != webrtc::AudioProcessing::kBadStreamParameterWarning) {
      checkStatus(delay_status, "set_stream_delay_ms");
    }
    checkStatus(apm_->ProcessStream(
                    capture.data(), stream_config_, stream_config_, output.data()),
                "ProcessStream");
    return output;
  }

  void reset() { checkStatus(apm_->Initialize(), "Initialize(reset)"); }

 private:
  int stream_delay_ms_;
  webrtc::StreamConfig stream_config_;
  rtc::scoped_refptr<webrtc::AudioProcessing> apm_;
};

WebRtcAec::WebRtcAec(int stream_delay_ms)
    : impl_(std::make_unique<Impl>(stream_delay_ms)) {}

WebRtcAec::~WebRtcAec() = default;

AecFrame WebRtcAec::process(const AecFrame& render, const AecFrame& capture) {
  return impl_->process(render, capture);
}

void WebRtcAec::reset() { impl_->reset(); }

}  // namespace minicpm_realtime
