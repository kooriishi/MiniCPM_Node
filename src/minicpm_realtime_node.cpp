#include "minicpm_realtime/audio_utils.hpp"
#include "minicpm_realtime/base64.hpp"
#include "minicpm_realtime/funasr_vad.hpp"
#include "minicpm_realtime/gateway_client.hpp"
#include "minicpm_realtime/msg/audio_frame.hpp"
#include "minicpm_realtime/webrtc_aec.hpp"

#include <json/json.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace minicpm_realtime {
namespace {

enum class SessionState {
  kDisconnected,
  kConnecting,
  kWaitQueue,
  kInitializing,
  kWaitSession,
  kRunning,
  kClosing,
};

const char* stateName(SessionState state) {
  switch (state) {
    case SessionState::kDisconnected: return "DISCONNECTED";
    case SessionState::kConnecting: return "CONNECTING";
    case SessionState::kWaitQueue: return "WAIT_QUEUE";
    case SessionState::kInitializing: return "INITIALIZING";
    case SessionState::kWaitSession: return "WAIT_SESSION";
    case SessionState::kRunning: return "RUNNING";
    case SessionState::kClosing: return "CLOSING";
  }
  return "UNKNOWN";
}

bool isCanonicalTransition(SessionState from, SessionState to) {
  if (to == SessionState::kDisconnected || to == SessionState::kClosing) {
    return true;  // Connection failures and stop() are valid from any live state.
  }
  return (from == SessionState::kDisconnected && to == SessionState::kConnecting) ||
         (from == SessionState::kConnecting && to == SessionState::kWaitQueue) ||
         (from == SessionState::kWaitQueue && to == SessionState::kInitializing) ||
         (from == SessionState::kInitializing && to == SessionState::kWaitSession) ||
         (from == SessionState::kWaitSession && to == SessionState::kRunning);
}

std::string jsonString(const Json::Value& value) {
  Json::StreamWriterBuilder builder;
  builder["indentation"] = "";
  return Json::writeString(builder, value);
}

bool parseJson(const std::string& source, Json::Value& output, std::string& error) {
  Json::CharReaderBuilder builder;
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  return reader->parse(source.data(), source.data() + source.size(), &output, &error);
}

class FrameConverter {
 public:
  std::vector<AecFrame> append(const minicpm_realtime::msg::AudioFrame& message) {
    if (message.sample_rate == 0U) {
      throw std::invalid_argument("sample_rate is zero");
    }
    auto mono = decodeToMonoPcm16(message.data, message.encoding, message.channels);
    const int input_rate = static_cast<int>(message.sample_rate);
    if (!resampler_ || input_rate_ != input_rate) {
      resampler_ = std::make_unique<StreamingResampler>(input_rate, kAecSampleRate);
      input_rate_ = input_rate;
      pending_.clear();
    }
    auto samples = resampler_->process(mono.data(), mono.size());
    pending_.insert(pending_.end(), samples.begin(), samples.end());

    std::vector<AecFrame> frames;
    std::size_t offset = 0U;
    while (pending_.size() - offset >= kAecFrameSamples) {
      AecFrame frame{};
      std::copy_n(pending_.begin() + static_cast<std::ptrdiff_t>(offset),
                  kAecFrameSamples, frame.begin());
      frames.push_back(frame);
      offset += kAecFrameSamples;
    }
    if (offset != 0U) {
      pending_.erase(pending_.begin(),
                     pending_.begin() + static_cast<std::ptrdiff_t>(offset));
    }
    return frames;
  }

 private:
  int input_rate_ = 0;
  std::unique_ptr<StreamingResampler> resampler_;
  std::vector<std::int16_t> pending_;
};

}  // namespace

class MiniCpmRealtimeNode final : public rclcpp::Node {
 public:
  MiniCpmRealtimeNode()
      : Node("minicpm_realtime_node"),
        mic_topic_(declare_parameter<std::string>("mic_topic", "/audio/mic")),
        render_topic_(declare_parameter<std::string>(
            "render_reference_topic", "/audio/render_reference")),
        playback_topic_(declare_parameter<std::string>(
            "playback_topic", "/audio/playback")),
        aec_topic_(declare_parameter<std::string>("aec_topic", "/audio/aec")),
        text_topic_(declare_parameter<std::string>("text_topic", "/minicpm/text")),
        status_topic_(declare_parameter<std::string>("status_topic", "/minicpm/status")),
        gateway_url_(declare_parameter<std::string>(
            "gateway_url", "wss://192.168.45.208:8006/v1/realtime?mode=audio")),
        system_prompt_(declare_parameter<std::string>(
            "system_prompt", "你是机器人上的实时语音助手，请使用简洁自然的中文回答。")),
        verify_tls_(declare_parameter<bool>("verify_tls", false)),
        publish_aec_(declare_parameter<bool>("publish_aec", true)),
        force_listen_(declare_parameter<bool>("force_listen", false)),
        barge_in_enabled_(declare_parameter<bool>("barge_in_enabled", true)),
        vad_model_path_(declare_parameter<std::string>(
            "funasr_vad_model_path",
            "/home/wzc/projects/RobotPro/voiceInterrupt/voicews/my_funasr_demo/model/vad")),
        vad_window_ms_(declare_parameter<int>("barge_in_vad_window_ms", 200)),
        vad_activation_ms_(declare_parameter<int>("barge_in_activation_ms", 150)),
        vad_release_ms_(declare_parameter<int>("barge_in_release_ms", 600)),
        vad_min_rms_(declare_parameter<double>("barge_in_min_rms", 0.008)),
        barge_cloud_timeout_ms_(
            declare_parameter<int>("barge_in_cloud_timeout_ms", 3000)),
        length_penalty_(declare_parameter<double>("length_penalty", 1.1)),
        chunk_ms_(declare_parameter<int>("uplink_chunk_ms", 1000)),
        max_queue_frames_(declare_parameter<int>("max_aec_queue_frames", 200)),
        aec_(declare_parameter<int>("stream_delay_ms", 20)) {
    if (chunk_ms_ <= 0 || (kAecSampleRate * chunk_ms_) % 1000 != 0) {
      throw std::invalid_argument("uplink_chunk_ms must form an integer 16 kHz frame");
    }
    if (max_queue_frames_ <= 0) {
      throw std::invalid_argument("max_aec_queue_frames must be positive");
    }
    if (vad_window_ms_ < 100 || vad_activation_ms_ <= 0 || vad_release_ms_ <= 0 ||
        vad_min_rms_ < 0.0 || barge_cloud_timeout_ms_ <= 0) {
      throw std::invalid_argument("invalid barge-in VAD parameter");
    }
    if (barge_in_enabled_) {
      vad_ = std::make_unique<FunAsrVad>(vad_model_path_, vad_window_ms_);
    }
    uplink_samples_ = static_cast<std::size_t>(kAecSampleRate * chunk_ms_ / 1000);
    uplink_buffer_.reserve(uplink_samples_);

    const auto qos = rclcpp::SensorDataQoS().keep_last(20);
    mic_subscription_ = create_subscription<msg::AudioFrame>(
        mic_topic_, qos,
        [this](msg::AudioFrame::ConstSharedPtr message) { onMic(*message); });
    render_subscription_ = create_subscription<msg::AudioFrame>(
        render_topic_, qos,
        [this](msg::AudioFrame::ConstSharedPtr message) { onRender(*message); });

    const std::string playback_active_topic = declare_parameter<std::string>(
        "playback_active_topic", "/audio/playback_active");
    const std::string playback_clear_topic = declare_parameter<std::string>(
        "playback_clear_topic", "/audio/playback_clear");
    const auto playback_state_qos = rclcpp::QoS(1).reliable().transient_local();
    playback_active_subscription_ = create_subscription<std_msgs::msg::Bool>(
        playback_active_topic, playback_state_qos,
        [this](std_msgs::msg::Bool::ConstSharedPtr message) {
          playback_active_.store(message->data);
        });

    playback_publisher_ = create_publisher<msg::AudioFrame>(playback_topic_, qos);
    playback_clear_publisher_ =
        create_publisher<std_msgs::msg::Empty>(playback_clear_topic, 10);
    aec_publisher_ = create_publisher<msg::AudioFrame>(aec_topic_, qos);
    text_publisher_ = create_publisher<std_msgs::msg::String>(text_topic_, 20);
    status_publisher_ = create_publisher<std_msgs::msg::String>(status_topic_, 20);
    const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
    state_publisher_ = create_publisher<std_msgs::msg::String>("/minicpm/state", state_qos);

    gateway_ = std::make_unique<GatewayClient>(
        gateway_url_, verify_tls_,
        declare_parameter<int>("reconnect_delay_ms", 2000),
        [this](const std::string& message) { onGatewayMessage(message); },
        [this](const std::string& status) { onGatewayStatus(status); });

    processing_thread_ = std::thread([this] { processingLoop(); });
    publishState(SessionState::kDisconnected, "node_started");
    transitionTo(SessionState::kConnecting, "connect()");
    gateway_->start();

    RCLCPP_INFO(
        get_logger(),
        "Ready: %s + %s -> WebRTC AEC3 -> %s (chunk=%d ms, TLS verify=%s)",
        mic_topic_.c_str(), render_topic_.c_str(), gateway_url_.c_str(), chunk_ms_,
        verify_tls_ ? "true" : "false");
    RCLCPP_INFO(
        get_logger(),
        "Barge-in: %s, local FSMN-VAD window=%d ms activation=%d ms release=%d ms "
        "minimum_rms=%.4f cloud_timeout=%d ms",
        barge_in_enabled_ ? "enabled" : "disabled", vad_window_ms_,
        vad_activation_ms_, vad_release_ms_, vad_min_rms_, barge_cloud_timeout_ms_);
  }

  ~MiniCpmRealtimeNode() override {
    if (gateway_) {
      requestSessionClose();
      gateway_->stop();
    }
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      stopping_ = true;
    }
    queue_condition_.notify_all();
    if (processing_thread_.joinable()) {
      processing_thread_.join();
    }
  }

 private:
  void onMic(const msg::AudioFrame& message) {
    try {
      std::lock_guard<std::mutex> converter_lock(mic_converter_mutex_);
      auto frames = mic_converter_.append(message);
      if (frames.empty()) {
        return;
      }
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        for (auto& frame : frames) {
          if (mic_frames_.size() >= static_cast<std::size_t>(max_queue_frames_)) {
            mic_frames_.pop_front();
            ++dropped_mic_frames_;
          }
          mic_frames_.push_back(std::move(frame));
        }
      }
      queue_condition_.notify_one();
    } catch (const std::exception& error) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "Invalid mic audio: %s", error.what());
    }
  }

  void onRender(const msg::AudioFrame& message) {
    try {
      std::lock_guard<std::mutex> converter_lock(render_converter_mutex_);
      auto frames = render_converter_.append(message);
      std::lock_guard<std::mutex> lock(queue_mutex_);
      for (auto& frame : frames) {
        if (render_frames_.size() >= static_cast<std::size_t>(max_queue_frames_)) {
          render_frames_.pop_front();
          ++dropped_render_frames_;
        }
        render_frames_.push_back(std::move(frame));
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "Invalid render reference: %s", error.what());
    }
  }

  void processingLoop() {
    std::uint64_t missing_render_frames = 0U;
    while (true) {
      AecFrame mic{};
      AecFrame render{};
      bool has_render = false;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_condition_.wait(lock, [this] { return stopping_ || !mic_frames_.empty(); });
        if (stopping_) {
          return;
        }
        mic = mic_frames_.front();
        mic_frames_.pop_front();
        if (!render_frames_.empty()) {
          render = render_frames_.front();
          render_frames_.pop_front();
          has_render = true;
        }
      }
      if (!has_render) {
        ++missing_render_frames;
        if (missing_render_frames % 500U == 1U) {
          RCLCPP_WARN(
              get_logger(),
              "No render-reference frame; AEC is using silence. audio_manager must "
              "publish final playback PCM continuously, including silence.");
        }
      } else {
        missing_render_frames = 0U;
      }

      try {
        const AecFrame clean = aec_.process(render, mic);
        if (publish_aec_) {
          msg::AudioFrame output;
          output.header.stamp = now();
          output.header.frame_id = "aec_output";
          output.sample_rate = kAecSampleRate;
          output.channels = 1U;
          output.encoding = "pcm_s16le";
          output.data = pcm16ToBytes(clean.data(), clean.size());
          aec_publisher_->publish(std::move(output));
        }
        processBargeIn(clean);
        appendUplink(clean);
      } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "WebRTC AEC processing failed: %s", error.what());
      }
    }
  }

  double frameRms(const AecFrame& frame) const {
    double sum = 0.0;
    for (const auto sample : frame) {
      const double normalized = static_cast<double>(sample) / 32768.0;
      sum += normalized * normalized;
    }
    return std::sqrt(sum / static_cast<double>(frame.size()));
  }

  void processBargeIn(const AecFrame& clean) {
    if (!barge_in_enabled_ || !vad_) {
      return;
    }
    const bool monitoring = playback_active_.load() || model_speaking_.load() ||
                            barge_in_active_.load();
    if (!monitoring) {
      vad_->reset();
      vad_speech_ms_.store(0);
      vad_silence_ms_.store(0);
      return;
    }

    const double rms = frameRms(clean);
    const bool speech = vad_->detect(clean.data(), clean.size()) && rms >= vad_min_rms_;
    if (!barge_in_active_.load()) {
      const int speech_ms = speech ? vad_speech_ms_.fetch_add(10) + 10 : 0;
      if (!speech) {
        vad_speech_ms_.store(0);
      }
      if (speech_ms >= vad_activation_ms_) {
        barge_in_active_.store(true);
        barge_user_speaking_.store(true);
        dynamic_force_listen_.store(true);
        force_listen_sent_.store(false);
        cloud_listen_confirmed_.store(false);
        suppress_downlink_audio_.store(true);
        vad_silence_ms_.store(0);
        barge_started_at_ = std::chrono::steady_clock::now();
        playback_clear_publisher_->publish(std_msgs::msg::Empty{});
        publishStatus("barge_in_started");
        RCLCPP_WARN(
            get_logger(),
            "BARGE_IN_START: local VAD active for %d ms (rms=%.4f); playback "
            "cleared and cloud force_listen armed",
            speech_ms, rms);
      }
      return;
    }

    if (speech) {
      vad_silence_ms_.store(0);
      barge_user_speaking_.store(true);
    } else {
      const int silence_ms = vad_silence_ms_.fetch_add(10) + 10;
      if (silence_ms >= vad_release_ms_) {
        barge_user_speaking_.store(false);
      }
    }

    if (!barge_user_speaking_.load() && cloud_listen_confirmed_.load() &&
        force_listen_sent_.load()) {
      finishBargeIn("cloud_listen_confirmed");
      return;
    }
    if (!barge_user_speaking_.load() &&
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - barge_started_at_)
                .count() >= barge_cloud_timeout_ms_) {
      finishBargeIn("cloud_listen_timeout");
    }
  }

  void finishBargeIn(const char* reason) {
    if (!barge_in_active_.exchange(false)) {
      return;
    }
    dynamic_force_listen_.store(false);
    force_listen_sent_.store(false);
    cloud_listen_confirmed_.store(false);
    suppress_downlink_audio_.store(false);
    barge_user_speaking_.store(false);
    vad_speech_ms_.store(0);
    vad_silence_ms_.store(0);
    publishStatus(std::string("barge_in_finished:") + reason);
    if (std::string(reason) == "cloud_listen_timeout") {
      RCLCPP_WARN(
          get_logger(),
          "BARGE_IN_END: cloud listen confirmation timed out; downlink audio resumed");
    } else {
      RCLCPP_INFO(get_logger(), "BARGE_IN_END: %s", reason);
    }
  }

  void appendUplink(const AecFrame& frame) {
    if (currentState() != SessionState::kRunning) {
      uplink_buffer_.clear();
      return;
    }
    for (const std::int16_t sample : frame) {
      uplink_buffer_.push_back(static_cast<float>(sample) / 32768.0F);
    }
    while (uplink_buffer_.size() >= uplink_samples_) {
      const auto bytes = float32ToBytes(uplink_buffer_.data(), uplink_samples_);
      Json::Value event;
      event["type"] = "input.append";
      event["input"]["audio"] = base64Encode(bytes.data(), bytes.size());
      const bool dynamic_force = dynamic_force_listen_.load();
      event["input"]["force_listen"] = force_listen_ || dynamic_force;
      gateway_->send(jsonString(event));
      if (dynamic_force) {
        force_listen_sent_.store(true);
      }
      ++uplink_chunks_sent_;
      if (uplink_chunks_sent_ == 1U || uplink_chunks_sent_ % 10U == 0U) {
        RCLCPP_INFO(
            get_logger(), "Uploaded AEC audio chunk #%lu (%d ms, 16 kHz float32)",
            static_cast<unsigned long>(uplink_chunks_sent_), chunk_ms_);
      }
      uplink_buffer_.erase(
          uplink_buffer_.begin(),
          uplink_buffer_.begin() + static_cast<std::ptrdiff_t>(uplink_samples_));
    }
  }

  void onGatewayStatus(const std::string& status) {
    if (status == "connecting") {
      transitionTo(SessionState::kConnecting, "connect()");
    } else if (status == "connected") {
      session_ready_.store(false);
      session_init_sent_.store(false);
      transitionTo(SessionState::kWaitQueue, "websocket_connected");
    } else if (status.rfind("disconnected:", 0U) == 0U) {
      session_ready_.store(false);
      session_init_sent_.store(false);
      model_speaking_.store(false);
      finishBargeIn("gateway_disconnected");
      transitionTo(SessionState::kDisconnected, status);
    }
    publishStatus(status);
    if (status.rfind("disconnected:", 0U) == 0U) {
      RCLCPP_WARN(get_logger(), "Gateway %s", status.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "Gateway %s", status.c_str());
    }
  }

  void onGatewayMessage(const std::string& source) {
    Json::Value event;
    std::string parse_error;
    if (!parseJson(source, event, parse_error)) {
      RCLCPP_WARN(get_logger(), "Gateway returned invalid JSON: %s", parse_error.c_str());
      return;
    }
    const std::string type = event.get("type", "").asString();
    if ((type == "session.queue_done" || type == "queue_done") &&
        !session_init_sent_.exchange(true)) {
      transitionTo(SessionState::kInitializing, "session.queue_done");
      Json::Value init;
      init["type"] = "session.init";
      init["payload"]["system_prompt"] = system_prompt_;
      init["payload"]["config"]["length_penalty"] = length_penalty_;
      gateway_->send(jsonString(init));
      transitionTo(SessionState::kWaitSession, "session.init_sent");
      publishStatus("session_initializing");
      return;
    }
    if (type == "session.created") {
      session_ready_.store(true);
      transitionTo(SessionState::kRunning, "session.created");
      publishStatus("session_ready");
      RCLCPP_INFO(get_logger(), "MiniCPM session created; microphone uplink started");
      return;
    }
    if (type == "session.closed") {
      session_ready_.store(false);
      model_speaking_.store(false);
      finishBargeIn("session_closed");
      transitionTo(SessionState::kDisconnected, "session.closed");
      state_condition_.notify_all();
      publishStatus("session_closed");
      return;
    }
    if (type == "error") {
      session_ready_.store(false);
      model_speaking_.store(false);
      finishBargeIn("gateway_error");
      const std::string message = event.get("message", source).asString();
      RCLCPP_ERROR(get_logger(), "MiniCPM Gateway error: %s", message.c_str());
      publishStatus("gateway_error:" + message);
      return;
    }
    if (type != "response.output.delta") {
      return;
    }

    const std::string kind = event.get("kind", "").asString();
    if (kind == "text") {
      const std::string text = event.get("text", "").asString();
      if (!text.empty()) {
        std_msgs::msg::String output;
        output.data = text;
        text_publisher_->publish(output);
      }
    } else if (kind == "audio") {
      model_speaking_.store(true);
      const std::string encoded = event.get("audio", "").asString();
      if (!encoded.empty()) {
        if (suppress_downlink_audio_.load()) {
          ++suppressed_audio_deltas_;
          RCLCPP_INFO_THROTTLE(
              get_logger(), *get_clock(), 1000,
              "BARGE_IN: dropping stale MiniCPM audio deltas (total=%lu)",
              static_cast<unsigned long>(suppressed_audio_deltas_.load()));
          return;
        }
        try {
          auto bytes = base64Decode(encoded);
          if (bytes.size() % sizeof(float) != 0U) {
            throw std::runtime_error("24 kHz float32 payload has invalid byte length");
          }
          msg::AudioFrame output;
          output.header.stamp = now();
          output.header.frame_id = "minicpm_output";
          output.sample_rate = 24000U;
          output.channels = 1U;
          output.encoding = "pcm_f32le";
          output.data = std::move(bytes);
          playback_publisher_->publish(std::move(output));
        } catch (const std::exception& error) {
          RCLCPP_ERROR(get_logger(), "Invalid MiniCPM audio delta: %s", error.what());
        }
      }
    } else if (kind == "listen") {
      model_speaking_.store(false);
      if (barge_in_active_.load() && force_listen_sent_.load()) {
        cloud_listen_confirmed_.store(true);
        RCLCPP_INFO(get_logger(), "BARGE_IN: cloud acknowledged listen state");
        if (!barge_user_speaking_.load()) {
          finishBargeIn("cloud_listen_confirmed");
        }
      }
      publishStatus("model_listening");
      RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 5000, "MiniCPM response: listen");
    }
  }

  void publishStatus(const std::string& status) {
    std_msgs::msg::String message;
    message.data = status;
    status_publisher_->publish(message);
  }

  SessionState currentState() const {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
  }

  void transitionTo(SessionState next, const std::string& reason) {
    SessionState previous;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      previous = state_;
      if (previous == next) {
        return;
      }
      state_ = next;
    }
    if (!isCanonicalTransition(previous, next)) {
      RCLCPP_WARN(
          get_logger(), "Non-canonical state transition %s -> %s (%s)",
          stateName(previous), stateName(next), reason.c_str());
    }
    publishState(next, reason);
    RCLCPP_INFO(
        get_logger(), "State %s -> %s (%s)", stateName(previous), stateName(next),
        reason.c_str());
  }

  void publishState(SessionState state, const std::string&) {
    if (!state_publisher_) {
      return;
    }
    std_msgs::msg::String message;
    message.data = stateName(state);
    state_publisher_->publish(message);
  }

  void requestSessionClose() {
    const SessionState state = currentState();
    if (state == SessionState::kDisconnected) {
      return;
    }
    transitionTo(SessionState::kClosing, "stop()");
    if (state != SessionState::kConnecting) {
      Json::Value close;
      close["type"] = "session.close";
      close["reason"] = "user_stop";
      gateway_->send(jsonString(close));
      std::unique_lock<std::mutex> lock(state_mutex_);
      state_condition_.wait_for(lock, std::chrono::milliseconds(800), [this] {
        return state_ == SessionState::kDisconnected;
      });
    }
    if (currentState() != SessionState::kDisconnected) {
      transitionTo(SessionState::kDisconnected, "close_timeout");
    }
  }

  const std::string mic_topic_;
  const std::string render_topic_;
  const std::string playback_topic_;
  const std::string aec_topic_;
  const std::string text_topic_;
  const std::string status_topic_;
  const std::string gateway_url_;
  const std::string system_prompt_;
  const bool verify_tls_;
  const bool publish_aec_;
  const bool force_listen_;
  const bool barge_in_enabled_;
  const std::string vad_model_path_;
  const int vad_window_ms_;
  const int vad_activation_ms_;
  const int vad_release_ms_;
  const double vad_min_rms_;
  const int barge_cloud_timeout_ms_;
  const double length_penalty_;
  const int chunk_ms_;
  const int max_queue_frames_;
  std::size_t uplink_samples_ = 0U;

  rclcpp::Subscription<msg::AudioFrame>::SharedPtr mic_subscription_;
  rclcpp::Subscription<msg::AudioFrame>::SharedPtr render_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr playback_active_subscription_;
  rclcpp::Publisher<msg::AudioFrame>::SharedPtr playback_publisher_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr playback_clear_publisher_;
  rclcpp::Publisher<msg::AudioFrame>::SharedPtr aec_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr text_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;

  FrameConverter mic_converter_;
  FrameConverter render_converter_;
  std::mutex mic_converter_mutex_;
  std::mutex render_converter_mutex_;
  WebRtcAec aec_;
  std::unique_ptr<FunAsrVad> vad_;
  std::unique_ptr<GatewayClient> gateway_;

  std::mutex queue_mutex_;
  std::condition_variable queue_condition_;
  std::deque<AecFrame> mic_frames_;
  std::deque<AecFrame> render_frames_;
  std::thread processing_thread_;
  bool stopping_ = false;
  std::uint64_t dropped_mic_frames_ = 0U;
  std::uint64_t dropped_render_frames_ = 0U;

  std::atomic<bool> session_ready_{false};
  std::atomic<bool> session_init_sent_{false};
  std::atomic<bool> playback_active_{false};
  std::atomic<bool> model_speaking_{false};
  std::atomic<bool> barge_in_active_{false};
  std::atomic<bool> barge_user_speaking_{false};
  std::atomic<bool> dynamic_force_listen_{false};
  std::atomic<bool> force_listen_sent_{false};
  std::atomic<bool> cloud_listen_confirmed_{false};
  std::atomic<bool> suppress_downlink_audio_{false};
  std::atomic<std::uint64_t> suppressed_audio_deltas_{0U};
  std::atomic<int> vad_speech_ms_{0};
  std::atomic<int> vad_silence_ms_{0};
  std::chrono::steady_clock::time_point barge_started_at_{};
  std::vector<float> uplink_buffer_;
  std::uint64_t uplink_chunks_sent_ = 0U;
  mutable std::mutex state_mutex_;
  std::condition_variable state_condition_;
  SessionState state_ = SessionState::kDisconnected;
};

}  // namespace minicpm_realtime

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<minicpm_realtime::MiniCpmRealtimeNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("minicpm_realtime_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
