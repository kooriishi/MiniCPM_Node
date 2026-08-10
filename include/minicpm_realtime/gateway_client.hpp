#pragma once

#include <functional>
#include <memory>
#include <string>

namespace minicpm_realtime {

class GatewayClient {
 public:
  using MessageCallback = std::function<void(const std::string&)>;
  using StatusCallback = std::function<void(const std::string&)>;

  GatewayClient(
      std::string url,
      bool verify_tls,
      int reconnect_delay_ms,
      MessageCallback message_callback,
      StatusCallback status_callback);
  ~GatewayClient();

  GatewayClient(const GatewayClient&) = delete;
  GatewayClient& operator=(const GatewayClient&) = delete;

  void start();
  void stop();

  // Messages are dropped while disconnected. This intentionally prevents old
  // microphone audio from being replayed into a newly created session.
  void send(std::string message);

 private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace minicpm_realtime
