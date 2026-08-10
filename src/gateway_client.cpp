#include "minicpm_realtime/gateway_client.hpp"

#include <boost/asio/connect.hpp>
#include <boost/asio/dispatch.hpp>
#include <boost/asio/io_context.hpp>
#include <boost/asio/ip/tcp.hpp>
#include <boost/asio/post.hpp>
#include <boost/asio/ssl/context.hpp>
#include <boost/asio/ssl/error.hpp>
#include <boost/asio/ssl/host_name_verification.hpp>
#include <boost/asio/ssl/stream.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/http.hpp>
#include <boost/beast/ssl.hpp>
#include <boost/beast/websocket.hpp>
#include <openssl/ssl.h>
#include <openssl/err.h>

#include <chrono>
#include <atomic>
#include <deque>
#include <mutex>
#include <new>
#include <optional>
#include <regex>
#include <stdexcept>
#include <thread>
#include <utility>

namespace minicpm_realtime {
namespace net = boost::asio;
namespace beast = boost::beast;
namespace websocket = beast::websocket;
namespace ssl = net::ssl;
using tcp = net::ip::tcp;

namespace {

struct ParsedUrl {
  std::string host;
  std::string port;
  std::string target;
};

ParsedUrl parseWssUrl(const std::string& url) {
  static const std::regex pattern(
      R"(^wss://([^/:]+)(?::([0-9]+))?(/.*)?$)",
      std::regex::ECMAScript);
  std::smatch match;

  if (!std::regex_match(url, match, pattern)) {
    throw std::invalid_argument(
        "gateway_url must be wss://host[:port]/path, got: " + url);
  }
  ParsedUrl result;
  result.host = match[1].str();
  result.port = match[2].matched ? match[2].str() : "443";
  result.target = match[3].matched ? match[3].str() : "/";
  return result;
}

}  // namespace

class GatewayClient::Impl {
 public:
  Impl(
      std::string url,
      bool verify_tls,
      int reconnect_delay_ms,
      MessageCallback message_callback,
      StatusCallback status_callback)
      : parsed_(parseWssUrl(url)),
        verify_tls_(verify_tls),
        reconnect_delay_ms_(reconnect_delay_ms),
        ssl_context_(ssl::context::tls_client),
        resolver_(io_context_),
        websocket_(io_context_, ssl_context_),
        reconnect_timer_(io_context_),
        message_callback_(std::move(message_callback)),
        status_callback_(std::move(status_callback)) {
    if (reconnect_delay_ms_ < 100) {
      throw std::invalid_argument("reconnect_delay_ms must be at least 100");
    }

    if (verify_tls_) {
      ssl_context_.set_default_verify_paths();
      websocket_.next_layer().set_verify_mode(ssl::verify_peer);
      websocket_.next_layer().set_verify_callback(ssl::host_name_verification(parsed_.host));
    } else {
      websocket_.next_layer().set_verify_mode(ssl::verify_none);
    }
  }

  ~Impl() { stop(); }

  void start() {
    std::lock_guard<std::mutex> lock(lifecycle_mutex_);
    if (thread_.joinable()) {
      return;
    }

    stopping_ = false;
    work_guard_.emplace(net::make_work_guard(io_context_));
    thread_ = std::thread([this] { io_context_.run(); });
    net::post(io_context_, [this] { resolve(); });
  }

  void stop() {
    std::thread thread;
    {
      std::lock_guard<std::mutex> lock(lifecycle_mutex_);
      if (!thread_.joinable()) {
        return;
      }
      stopping_ = true;
      resolver_.cancel();
      boost::system::error_code ignored;
      reconnect_timer_.cancel(ignored);
      beast::get_lowest_layer(websocket_).socket().cancel(ignored);
      beast::get_lowest_layer(websocket_).socket().close(ignored);
      connected_ = false;
      if (work_guard_) {
        work_guard_->reset();
      }
      io_context_.stop();
      thread = std::move(thread_);
    }
    if (thread.joinable()) {
      thread.join();
    }
  }

  void send(std::string message) {
    net::post(io_context_, [this, message = std::move(message)]() mutable {
      if (!connected_ || stopping_) {
        return;
      }
      constexpr std::size_t kMaxQueuedMessages = 8U;
      if (write_queue_.size() >= kMaxQueuedMessages) {
        write_queue_.pop_front();
        notify("uplink_queue_overflow");
      }
      const bool idle = write_queue_.empty();
      write_queue_.push_back(std::move(message));
      if (idle) {
        writeNext();
      }
    });
  }

 private:
  using WorkGuard = net::executor_work_guard<net::io_context::executor_type>;

  void recreateStream() {
    websocket_.~WebSocketStream();
    new (&websocket_) WebSocketStream(io_context_, ssl_context_);
    if (verify_tls_) {
      websocket_.next_layer().set_verify_mode(ssl::verify_peer);
      websocket_.next_layer().set_verify_callback(ssl::host_name_verification(parsed_.host));
    } else {
      websocket_.next_layer().set_verify_mode(ssl::verify_none);
    }
  }

  void resolve() {
    if (stopping_) {
      return;
    }
    notify("connecting");
    resolver_.async_resolve(
        parsed_.host, parsed_.port,
        [this](beast::error_code error, tcp::resolver::results_type results) {
          if (error) {
            fail("resolve", error);
            return;
          }
          beast::get_lowest_layer(websocket_).expires_after(std::chrono::seconds(5));
          beast::get_lowest_layer(websocket_).async_connect(
              results, [this](beast::error_code connect_error, const tcp::resolver::results_type::endpoint_type&) {
                if (connect_error) {
                  fail("connect", connect_error);
                  return;
                }
                tlsHandshake();
              });
        });
  }

  void tlsHandshake() {
    if (!SSL_set_tlsext_host_name(websocket_.next_layer().native_handle(), parsed_.host.c_str())) {

      beast::error_code error(static_cast<int>(::ERR_get_error()), net::error::get_ssl_category());
      fail("sni", error);
      return;
    }
    websocket_.next_layer().async_handshake(
        ssl::stream_base::client,
        [this](beast::error_code error) {
          if (error) {
            fail("tls_handshake", error);
            return;
          }
          websocketHandshake();
        });
  }

  void websocketHandshake() {

    beast::get_lowest_layer(websocket_).expires_never();
    websocket_.set_option(websocket::stream_base::timeout::suggested(beast::role_type::client));
    websocket_.set_option(websocket::stream_base::decorator(
        [](websocket::request_type& request) {
          request.set(boost::beast::http::field::user_agent,
                      "minicpm_realtime_ros2/0.1");
        }));

    websocket_.read_message_max(32U * 1024U * 1024U);
    const std::string host_header = parsed_.host + ":" + parsed_.port;
    
    websocket_.async_handshake(
        host_header, parsed_.target,
        [this](beast::error_code error) {
          if (error) {
            fail("websocket_handshake", error);
            return;
          }
          connected_ = true;
          notify("connected");
          readNext();
        });
  }

  void readNext() {
    websocket_.async_read(
        read_buffer_, [this](beast::error_code error, std::size_t) {
          if (error) {
            fail("read", error);
            return;
          }
          const std::string message = beast::buffers_to_string(read_buffer_.data());
          read_buffer_.consume(read_buffer_.size());
          if (message_callback_) {
            message_callback_(message);
          }
          readNext();
        });
  }

  void writeNext() {
    websocket_.text(true);
    websocket_.async_write(
        net::buffer(write_queue_.front()),
        [this](beast::error_code error, std::size_t) {
          if (error) {
            fail("write", error);
            return;
          }
          write_queue_.pop_front();
          if (!write_queue_.empty()) {
            writeNext();
          }
        });
  }

  void fail(const std::string& operation, beast::error_code error) {
    if (stopping_ || reconnect_pending_) {
      return;
    }
    reconnect_pending_ = true;
    connected_ = false;
    write_queue_.clear();
    notify("disconnected:" + operation + ":" + error.message());
    boost::system::error_code ignored;
    resolver_.cancel();
    beast::get_lowest_layer(websocket_).socket().close(ignored);
    reconnect_timer_.expires_after(std::chrono::milliseconds(reconnect_delay_ms_));
    reconnect_timer_.async_wait([this](beast::error_code timer_error) {
      if (timer_error || stopping_) {
        return;
      }
      reconnect_pending_ = false;
      read_buffer_.consume(read_buffer_.size());
      recreateStream();
      resolve();
    });
  }

  void notify(const std::string& status) {
    if (status_callback_) {
      status_callback_(status);
    }
  }

  using WebSocketStream = websocket::stream<beast::ssl_stream<beast::tcp_stream>>;

  ParsedUrl parsed_;
  bool verify_tls_;
  int reconnect_delay_ms_;
  net::io_context io_context_;
  ssl::context ssl_context_;
  tcp::resolver resolver_;
  WebSocketStream websocket_;
  beast::flat_buffer read_buffer_;
  net::steady_timer reconnect_timer_;
  std::deque<std::string> write_queue_;
  MessageCallback message_callback_;
  StatusCallback status_callback_;
  std::optional<WorkGuard> work_guard_;
  std::thread thread_;
  std::mutex lifecycle_mutex_;
  bool connected_ = false;
  std::atomic<bool> stopping_{false};
  bool reconnect_pending_ = false;
};

GatewayClient::GatewayClient(
    std::string url,
    bool verify_tls,
    int reconnect_delay_ms,
    MessageCallback message_callback,
    StatusCallback status_callback)
    : impl_(std::make_unique<Impl>(
          std::move(url), verify_tls, reconnect_delay_ms,
          std::move(message_callback), std::move(status_callback))) {}

GatewayClient::~GatewayClient() = default;

void GatewayClient::start() { impl_->start(); }
void GatewayClient::stop() { impl_->stop(); }
void GatewayClient::send(std::string message) { impl_->send(std::move(message)); }

}  // namespace minicpm_realtime
