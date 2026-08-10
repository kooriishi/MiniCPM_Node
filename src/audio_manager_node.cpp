#include "minicpm_realtime/audio_utils.hpp"
#include "minicpm_realtime/msg/audio_frame.hpp"

#include <alsa/asoundlib.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace minicpm_realtime {
namespace {

class AlsaPcm {
 public:
  /// @brief 
  /// @param device 控制的声卡
  /// @param stream SND_PCM_STREAM_CAPTURE | SND_PCM_STREAM_PLAYBACK
  /// @param requested_rate 采样率
  /// @param channels 声道数
  /// @param period_ms ALSA每次希望以多大的一块数据作为一个处理周期
  /// @param buffer_ms ALSA硬件缓冲区大概准备多少毫秒
  AlsaPcm(const std::string& device, snd_pcm_stream_t stream, unsigned int requested_rate, unsigned int channels, int period_ms, int buffer_ms)
      : stream_(stream), channels_(channels) {
    int status = snd_pcm_open(&handle_, device.c_str(), stream, 0);     // 0 即 blocking mode，麦克风数据未准备好会阻塞等待
    if (status < 0) {
      throw std::runtime_error("snd_pcm_open(" + device + ") failed: " + snd_strerror(status)); // snd_strerror错误码转成字符串
    }

    snd_pcm_hw_params_t* params = nullptr;    // ALSA PCM Hardware Parameters配置对象
    snd_pcm_hw_params_alloca(&params);        // 用栈空间完成临时参数对象的分配
    check(snd_pcm_hw_params_any(handle_, params), "hw_params_any");   // 先把params初始化成当前设备允许的完整硬件参数空间
    check(snd_pcm_hw_params_set_access(handle_, params, SND_PCM_ACCESS_RW_INTERLEAVED), "set_access");  // RW=使用read/write API; INTERLEAVED=多声道数据交错排列
    check(snd_pcm_hw_params_set_format(handle_, params, SND_PCM_FORMAT_S16_LE), "set_format(S16_LE)");  // S=Signed，16=16bit, LE=Little Endian
    check(snd_pcm_hw_params_set_channels(handle_, params, channels_), "set_channels");

    rate_ = requested_rate;
    int direction = 0;
    check(snd_pcm_hw_params_set_rate_near(handle_, params, &rate_, &direction), "set_rate_near");
    snd_pcm_uframes_t period = static_cast<snd_pcm_uframes_t>(static_cast<std::uint64_t>(rate_) * static_cast<unsigned int>(period_ms) / 1000U);
    check(snd_pcm_hw_params_set_period_size_near(handle_, params, &period, &direction),"set_period_size_near");
    snd_pcm_uframes_t buffer = static_cast<snd_pcm_uframes_t>(static_cast<std::uint64_t>(rate_) * static_cast<unsigned int>(buffer_ms) / 1000U);
    check(snd_pcm_hw_params_set_buffer_size_near(handle_, params, &buffer),"set_buffer_size_near");

    check(snd_pcm_hw_params(handle_, params), "apply_hw_params");  // 把这套hardware parameters应用给PCM设备
    snd_pcm_hw_params_get_period_size(params, &period_frames_, &direction); // 读取最终的period
    snd_pcm_hw_params_get_buffer_size(params, &buffer_frames_);
    check(snd_pcm_prepare(handle_), "prepare"); // 设备进入准备状态
  }

  ~AlsaPcm() {
    if (handle_ != nullptr) {
      snd_pcm_close(handle_);
    }
  }

  AlsaPcm(const AlsaPcm&) = delete;
  AlsaPcm& operator=(const AlsaPcm&) = delete;

  unsigned int rate() const { return rate_; }
  unsigned int channels() const { return channels_; }
  snd_pcm_uframes_t periodFrames() const { return period_frames_; }
  snd_pcm_uframes_t bufferFrames() const { return buffer_frames_; }
  std::uint64_t recoveryCount() const { return recovery_count_.load(); }
  std::uint64_t shortIoCount() const { return short_io_count_.load(); }

  /// @brief 麦克风真正读取数据的函数
  /// @param output 数据写入的位置
  /// @param frames 读取多少PCM frame
  /// @return 
  bool read(std::int16_t* output, snd_pcm_uframes_t frames) {
    snd_pcm_sframes_t result = snd_pcm_readi(handle_, output, frames);
    if (result < 0) {
      recovery_count_.fetch_add(1U);
      result = snd_pcm_recover(handle_, static_cast<int>(result), 1); // ALSA的错误辅助恢复接口
      if (result < 0) {
        return false;
      }
      result = snd_pcm_readi(handle_, output, frames);
    }
    if (result >= 0 && result != static_cast<snd_pcm_sframes_t>(frames)) {
      short_io_count_.fetch_add(1U);
    }
    return result == static_cast<snd_pcm_sframes_t>(frames);
  }

  /// @brief 扬声器写入数据函数
  /// @param input 
  /// @param frames 
  /// @return 
  bool write(const std::int16_t* input, snd_pcm_uframes_t frames) {
    std::lock_guard<std::mutex> lock(write_mutex_);   // write()和resetPlayback()会同时竞争playback
    snd_pcm_uframes_t offset = 0;   // 用于解决short write问题
    while (offset < frames) {
      snd_pcm_sframes_t result = snd_pcm_writei(handle_, input + offset * channels_, frames - offset);

      if (result < 0) {
        recovery_count_.fetch_add(1U);
        result = snd_pcm_recover(handle_, static_cast<int>(result), 1);
        if (result < 0) {
          return false;
        }
        continue;
      }
      if (result == 0) {
        short_io_count_.fetch_add(1U);
        return false;
      }
      if (result != static_cast<snd_pcm_sframes_t>(frames - offset)) {
        short_io_count_.fetch_add(1U);
      }
      offset += static_cast<snd_pcm_uframes_t>(result);
    }
    return true;
  }

  bool resetPlayback() {
    if (stream_ != SND_PCM_STREAM_PLAYBACK) {
      return false;
    }
    std::lock_guard<std::mutex> lock(write_mutex_);
    const int drop_status = snd_pcm_drop(handle_);  // 立即停
    const int prepare_status = snd_pcm_prepare(handle_);  // 立即接上 prepare重新进入可播放状态
    return drop_status >= 0 && prepare_status >= 0;
  }

  /// @brief 用于 Node正在退出
  void interrupt() {
    if (handle_ != nullptr) {
      // abort() is the ALSA operation that also wakes threads blocked inside
      // readi/writei. Some Pulse/default plugins do not unblock capture on
      // drop() alone during ROS shutdown.
      if (snd_pcm_abort(handle_) < 0) {   // abort的目的是把正在阻塞的 readi/writei 唤醒/终止
        snd_pcm_drop(handle_);
      }
    }
  }

 private:
  void check(int status, const char* operation) {
    if (status < 0) {
      throw std::runtime_error(std::string("ALSA ") + operation + " failed: " + snd_strerror(status));
    }
  }

  snd_pcm_stream_t stream_;
  unsigned int channels_;
  snd_pcm_t* handle_ = nullptr;
  unsigned int rate_ = 0U;
  snd_pcm_uframes_t period_frames_ = 0U;
  snd_pcm_uframes_t buffer_frames_ = 0U;
  std::mutex write_mutex_;
  std::atomic<std::uint64_t> recovery_count_{0U};
  std::atomic<std::uint64_t> short_io_count_{0U};
};

}  // namespace

class AudioManagerNode final : public rclcpp::Node {
 public:
  AudioManagerNode()
      : Node("audio_manager_node"),
        capture_device_(declare_parameter<std::string>("capture_device", "hw:CARD=Joy,DEV=0")),
        playback_device_(declare_parameter<std::string>("playback_device", "hw:CARD=Joy,DEV=0")),
        requested_capture_rate_(declare_parameter<int>("capture_sample_rate", 16000)),
        requested_playback_rate_(declare_parameter<int>("playback_sample_rate", 48000)),
        capture_channels_(declare_parameter<int>("capture_channels", 4)),
        playback_channels_(declare_parameter<int>("playback_channels", 2)),
        period_ms_(declare_parameter<int>("period_ms", 10)),
        alsa_buffer_ms_(declare_parameter<int>("alsa_buffer_ms", 50)),
        playback_start_buffer_ms_(declare_parameter<int>("playback_start_buffer_ms", 200)),
        max_playback_buffer_ms_(declare_parameter<int>("max_playback_buffer_ms", 3000)) {

    if (requested_capture_rate_ <= 0 || requested_playback_rate_ <= 0 ||
        capture_channels_ <= 0 || playback_channels_ <= 0 || period_ms_ <= 0 ||
        alsa_buffer_ms_ < period_ms_ || playback_start_buffer_ms_ < 0 ||
        playback_start_buffer_ms_ > max_playback_buffer_ms_ ||
        max_playback_buffer_ms_ < period_ms_) {

      throw std::invalid_argument("invalid ALSA rate/channel/period/buffer parameter");
    }

    const std::string mic_topic = declare_parameter<std::string>("mic_topic", "/audio/mic");
    const std::string playback_topic = declare_parameter<std::string>("playback_topic", "/audio/playback");
    const std::string render_topic = declare_parameter<std::string>("render_reference_topic", "/audio/render_reference");
    const std::string playback_active_topic = declare_parameter<std::string>("playback_active_topic", "/audio/playback_active");
    const std::string playback_clear_topic = declare_parameter<std::string>("playback_clear_topic", "/audio/playback_clear");

    const auto qos = rclcpp::SensorDataQoS().keep_last(20); // 针对传感器数据的QoS
    mic_publisher_ = create_publisher<msg::AudioFrame>(mic_topic, qos);
    render_publisher_ = create_publisher<msg::AudioFrame>(render_topic, qos);

    playback_subscription_ = create_subscription<msg::AudioFrame>(playback_topic, qos,
        [this](msg::AudioFrame::ConstSharedPtr message) { enqueuePlayback(*message); });

    const auto state_qos = rclcpp::QoS(1).reliable().transient_local();
    playback_active_publisher_ = create_publisher<std_msgs::msg::Bool>(playback_active_topic, state_qos);

    playback_clear_subscription_ = create_subscription<std_msgs::msg::Empty>(
        playback_clear_topic, rclcpp::QoS(10).reliable(),
        [this](std_msgs::msg::Empty::ConstSharedPtr) { clearPlayback(); });

    capture_ = std::make_unique<AlsaPcm>(
        capture_device_, SND_PCM_STREAM_CAPTURE,
        static_cast<unsigned int>(requested_capture_rate_),
        static_cast<unsigned int>(capture_channels_), period_ms_, alsa_buffer_ms_);

    playback_ = std::make_unique<AlsaPcm>(
        playback_device_, SND_PCM_STREAM_PLAYBACK,
        static_cast<unsigned int>(requested_playback_rate_),
        static_cast<unsigned int>(playback_channels_), period_ms_, alsa_buffer_ms_);

    capture_rate_ = capture_->rate();
    playback_rate_ = playback_->rate();
    max_playback_samples_ = static_cast<std::size_t>(static_cast<std::uint64_t>(playback_rate_) * max_playback_buffer_ms_ / 1000U);

    publishPlaybackActive(false);

    capture_thread_ = std::thread([this] { captureLoop(); });
    playback_thread_ = std::thread([this] { playbackLoop(); });
    playback_stats_timer_ = create_wall_timer(std::chrono::seconds(5), [this] { logPlaybackStats(); });

    RCLCPP_INFO(get_logger(),
        "ALSA active: capture=%s %u Hz/%u ch period=%lu buffer=%lu frames; "
        "playback=%s %u Hz/%u ch period=%lu buffer=%lu frames; jitter_buffer=%d ms",
        capture_device_.c_str(), capture_rate_, capture_->channels(),
        static_cast<unsigned long>(capture_->periodFrames()),
        static_cast<unsigned long>(capture_->bufferFrames()), playback_device_.c_str(),
        playback_rate_, playback_->channels(),
        static_cast<unsigned long>(playback_->periodFrames()),
        static_cast<unsigned long>(playback_->bufferFrames()), playback_start_buffer_ms_);
  }

  ~AudioManagerNode() override {
    stopping_.store(true);
    if (capture_) {
      capture_->interrupt();
    }
    if (playback_) {
      playback_->interrupt();
    }
    if (capture_thread_.joinable()) {
      capture_thread_.join();
    }
    if (playback_thread_.joinable()) {
      playback_thread_.join();
    }
  }

 private:
  void captureLoop() {
    const auto frames = capture_->periodFrames();
    std::vector<std::int16_t> interleaved(static_cast<std::size_t>(frames) * capture_->channels());

    while (!stopping_.load()) {           // 只要程序还在进行
      if (!capture_->read(interleaved.data(), frames)) {  // 读取10ms麦克风

        if (!stopping_.load()) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "ALSA capture read failed");  // 即使错误连续发生，最多大约每 2 秒打印一次这条错误
        }
        continue;
      }
      msg::AudioFrame message;
      message.header.stamp = now();
      message.header.frame_id = "microphone";
      message.sample_rate = capture_->rate();
      message.channels = static_cast<std::uint8_t>(capture_->channels());
      message.encoding = "pcm_s16le";
      message.data = pcm16ToBytes(interleaved.data(), interleaved.size());
      mic_publisher_->publish(std::move(message));    // 发布10ms麦克风
    }
  }

  /// @brief 负责把 /audio/playback收到的任意支持格式音频统一转成 48kHz、mono、PCM16sample,然后放进软件播放队列
  /// @param message 
  void enqueuePlayback(const msg::AudioFrame& message) {

    try {
      auto mono = decodeToMonoPcm16(message.data, message.encoding, message.channels);  // 将ROS2 AudioFrame中的uint8[] data转换为std::vector<std::int16_t>
      std::lock_guard<std::mutex> lock(playback_mutex_);
      const int input_rate = static_cast<int>(message.sample_rate);
      if (input_rate <= 0) {
        throw std::invalid_argument("playback sample rate is zero");
      }
      if (!playback_resampler_ || playback_input_rate_ != input_rate) {
        playback_resampler_ = std::make_unique<StreamingResampler>(input_rate, static_cast<int>(playback_rate_));
        playback_input_rate_ = input_rate;
      }
      auto samples = playback_resampler_->process(mono.data(), mono.size());

      for (const auto sample : samples) {
        if (playback_samples_.size() >= max_playback_samples_) {
          playback_samples_.pop_front();
          ++dropped_playback_samples_;
        }
        playback_samples_.push_back(sample);
      }
      if (dropped_playback_samples_ != 0U) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Playback queue overflow; dropped oldest samples (total=%lu)", static_cast<unsigned long>(dropped_playback_samples_));
      }
    } catch (const std::exception& error) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 2000, "Invalid playback audio: %s", error.what());
    }
  }

  void clearPlayback() {
    std::size_t discarded_samples = 0U;
    {
      std::lock_guard<std::mutex> lock(playback_mutex_);
      discarded_samples = playback_samples_.size();
      playback_samples_.clear();
      playback_resampler_.reset();
      playback_input_rate_ = 0;
      playback_buffering_ = true;
      playback_started_once_ = false;
      gap_started_at_.reset();
      playback_clear_count_.fetch_add(1U);
      clear_epoch_.fetch_add(1U);
    }
    publishPlaybackActive(false);
    if (!playback_->resetPlayback()) {
      RCLCPP_WARN(get_logger(), "ALSA playback reset reported an error");
    }
    RCLCPP_INFO(
        get_logger(), "Playback cleared immediately; discarded=%lu ms clears=%lu",
        static_cast<unsigned long>(samplesToMilliseconds(discarded_samples)),
        static_cast<unsigned long>(playback_clear_count_.load()));
  }

  void playbackLoop() {
    const auto frames = playback_->periodFrames();
    std::vector<std::int16_t> mono(static_cast<std::size_t>(frames), 0);
    std::vector<std::int16_t> interleaved(static_cast<std::size_t>(frames) * playback_->channels(), 0);

    while (!stopping_.load()) {
      const std::uint64_t block_epoch = clear_epoch_.load();
      std::fill(mono.begin(), mono.end(), 0);
      bool started_playback = false;
      bool resumed_playback = false;
      bool underflow = false;
      std::size_t queued_samples = 0U;
      std::uint64_t underflow_count = 0U;
      std::uint64_t completed_gap_ms = 0U;
      std::uint64_t completed_gap_count = 0U;
      std::size_t drained_tail_samples = 0U;
      {
        std::lock_guard<std::mutex> lock(playback_mutex_);
        const auto now = std::chrono::steady_clock::now();
        if (playback_buffering_ && playback_samples_.size() >= mono.size()) {
          const auto buffered_ms = samplesToMilliseconds(playback_samples_.size());
          if (buffered_ms >= static_cast<std::uint64_t>(playback_start_buffer_ms_)) {
            playback_buffering_ = false;
            if (!playback_started_once_) {
              playback_started_once_ = true;
              started_playback = true;
            } else {
              resumed_playback = true;
              ++playback_gap_count_;

              if (gap_started_at_.has_value()) {
                completed_gap_ms = static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(now - *gap_started_at_).count());
                total_playback_gap_ms_ += completed_gap_ms;
              }
              gap_started_at_.reset();
              completed_gap_count = playback_gap_count_;
            }
          }
        }

        if (!playback_buffering_) {
          if (playback_samples_.size() >= mono.size()) {
            for (std::size_t i = 0; i < mono.size(); ++i) {
              mono[i] = playback_samples_.front();
              playback_samples_.pop_front();
            }
          } else {
            // Drain a final partial period now and pad it with silence. Keeping
            // these samples in the queue would prepend stale audio to the next
            // response after a long model-listening gap.
            drained_tail_samples = playback_samples_.size();
            for (std::size_t i = 0; i < drained_tail_samples; ++i) {
              mono[i] = playback_samples_.front();
              playback_samples_.pop_front();
            }
            partial_tail_samples_drained_ += drained_tail_samples;
            playback_buffering_ = true;
            gap_started_at_ = now;
            ++playback_underflow_count_;
            underflow_count = playback_underflow_count_;
            underflow = true;
          }
        }
        queued_samples = playback_samples_.size();
      }

      const auto queued_ms = samplesToMilliseconds(queued_samples);
      if (started_playback) {
        publishPlaybackActive(true);
        RCLCPP_INFO(get_logger(), "Playback started after jitter buffering; queued=%lu ms", static_cast<unsigned long>(queued_ms));

      } else if (resumed_playback) {
        publishPlaybackActive(true);
        RCLCPP_INFO(
            get_logger(),
            "Playback resumed after gap; gap=%lu ms queued=%lu ms total_gaps=%lu",
            static_cast<unsigned long>(completed_gap_ms),
            static_cast<unsigned long>(queued_ms),
            static_cast<unsigned long>(completed_gap_count));
      }
      if (underflow) {
        publishPlaybackActive(false);
        RCLCPP_WARN(
            get_logger(),
            "Playback underflow #%lu; entering %d ms rebuffering (queued=%lu ms)",
            static_cast<unsigned long>(underflow_count), playback_start_buffer_ms_,
            static_cast<unsigned long>(queued_ms));
        if (drained_tail_samples != 0U) {
          RCLCPP_INFO(get_logger(), "Drained and zero-padded final partial period: %lu samples", static_cast<unsigned long>(drained_tail_samples));
        }
      }
      for (std::size_t frame = 0; frame < mono.size(); ++frame) {
        for (unsigned int channel = 0; channel < playback_->channels(); ++channel) {
          interleaved[frame * playback_->channels() + channel] = mono[frame];
        }
      }
      if (block_epoch != clear_epoch_.load()) {
        std::fill(mono.begin(), mono.end(), 0);
        std::fill(interleaved.begin(), interleaved.end(), 0);
      }
      if (!playback_->write(interleaved.data(), frames)) {
        if (!stopping_.load()) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "ALSA playback write failed");
        }
        continue;
      }

      // Publish exactly the mono PCM block that was just handed to ALSA. This
      // is the far-end reference consumed by WebRTC AEC, including silence.
      msg::AudioFrame reference;
      reference.header.stamp = now();
      reference.header.frame_id = "speaker_render_reference";
      reference.sample_rate = playback_->rate();
      reference.channels = 1U;
      reference.encoding = "pcm_s16le";
      reference.data = pcm16ToBytes(mono.data(), mono.size());
      render_publisher_->publish(std::move(reference));
    }
  }

  std::uint64_t samplesToMilliseconds(std::size_t samples) const {
    return static_cast<std::uint64_t>(samples) * 1000U / playback_rate_;
  }

  void publishPlaybackActive(bool active) {
    const bool already_published = playback_active_published_.exchange(true);
    const bool previous = playback_active_.exchange(active);
    
    if (already_published && previous == active) {
      return;
    }
    std_msgs::msg::Bool message;
    message.data = active;
    playback_active_publisher_->publish(message);
  }

  void logPlaybackStats() {
    std::size_t queued_samples = 0U;
    bool buffering = true;
    std::uint64_t underflows = 0U;
    std::uint64_t gaps = 0U;
    std::uint64_t total_gap_ms = 0U;
    std::uint64_t dropped_samples = 0U;
    std::uint64_t drained_tail_samples = 0U;
    {
      std::lock_guard<std::mutex> lock(playback_mutex_);
      queued_samples = playback_samples_.size();
      buffering = playback_buffering_;
      underflows = playback_underflow_count_;
      gaps = playback_gap_count_;
      total_gap_ms = total_playback_gap_ms_;
      dropped_samples = dropped_playback_samples_;
      drained_tail_samples = partial_tail_samples_drained_;
    }
    RCLCPP_INFO(
        get_logger(),
        "Playback stats: state=%s queued=%lu ms underflows=%lu gaps=%lu "
        "total_gap=%lu ms overflow_dropped=%lu samples clears=%lu active=%s "
        "tail_drained=%lu samples alsa_recoveries=%lu alsa_short_writes=%lu",
        buffering ? "BUFFERING" : "PLAYING",
        static_cast<unsigned long>(samplesToMilliseconds(queued_samples)),
        static_cast<unsigned long>(underflows), static_cast<unsigned long>(gaps),
        static_cast<unsigned long>(total_gap_ms),
        static_cast<unsigned long>(dropped_samples),
        static_cast<unsigned long>(playback_clear_count_.load()),
        playback_active_.load() ? "true" : "false",
        static_cast<unsigned long>(drained_tail_samples),
        static_cast<unsigned long>(playback_->recoveryCount()),
        static_cast<unsigned long>(playback_->shortIoCount()));
  }

  const std::string capture_device_;
  const std::string playback_device_;
  const int requested_capture_rate_;
  const int requested_playback_rate_;
  const int capture_channels_;
  const int playback_channels_;
  const int period_ms_;
  const int alsa_buffer_ms_;
  const int playback_start_buffer_ms_;
  const int max_playback_buffer_ms_;
  unsigned int capture_rate_ = 0U;
  unsigned int playback_rate_ = 0U;
  std::size_t max_playback_samples_ = 0U;

  std::unique_ptr<AlsaPcm> capture_;
  std::unique_ptr<AlsaPcm> playback_;
  rclcpp::Publisher<msg::AudioFrame>::SharedPtr mic_publisher_;
  rclcpp::Publisher<msg::AudioFrame>::SharedPtr render_publisher_;
  rclcpp::Subscription<msg::AudioFrame>::SharedPtr playback_subscription_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr playback_active_publisher_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr playback_clear_subscription_;
  rclcpp::TimerBase::SharedPtr playback_stats_timer_;

  std::atomic<bool> stopping_{false};
  std::thread capture_thread_;
  std::thread playback_thread_;
  std::mutex playback_mutex_;
  std::deque<std::int16_t> playback_samples_;
  std::unique_ptr<StreamingResampler> playback_resampler_;
  int playback_input_rate_ = 0;
  bool playback_buffering_ = true;
  bool playback_started_once_ = false;
  std::optional<std::chrono::steady_clock::time_point> gap_started_at_;
  std::uint64_t playback_underflow_count_ = 0U;
  std::uint64_t playback_gap_count_ = 0U;
  std::uint64_t total_playback_gap_ms_ = 0U;
  std::uint64_t dropped_playback_samples_ = 0U;
  std::uint64_t partial_tail_samples_drained_ = 0U;
  std::atomic<std::uint64_t> playback_clear_count_{0U};
  std::atomic<std::uint64_t> clear_epoch_{0U};
  std::atomic<bool> playback_active_{false};
  std::atomic<bool> playback_active_published_{false};
};

}  // namespace minicpm_realtime

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<minicpm_realtime::AudioManagerNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("audio_manager_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
