// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// SPDX-License-Identifier: Apache-2.0

#include "rsf/tcp_socket.hpp"

#include <cstdio>
#include <cstring>
#include <utility>

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  ifdef _MSC_VER
#    pragma comment(lib, "Ws2_32.lib")
#  endif
#else
#  include <arpa/inet.h>
#  include <errno.h>
#  include <fcntl.h>
#  include <netdb.h>
#  include <netinet/in.h>
#  include <netinet/tcp.h>
#  include <poll.h>
#  include <sys/socket.h>
#  include <sys/types.h>
#  include <unistd.h>
// Suppresses SIGPIPE on send(); not defined on every BSD derived platform.
#  ifndef MSG_NOSIGNAL
#    define MSG_NOSIGNAL 0
#  endif
#endif

namespace rsf {
namespace {

#ifdef _WIN32

using NativeHandle = SOCKET;
constexpr std::uintptr_t kInvalidHandle = static_cast<std::uintptr_t>(INVALID_SOCKET);

// Winsock needs process wide initialisation. A function local static keeps it
// thread safe and tied to the process lifetime.
void ensureInitialized() {
  struct Guard {
    Guard() {
      WSADATA data;
      ::WSAStartup(MAKEWORD(2, 2), &data);
    }
    ~Guard() { ::WSACleanup(); }
  };
  static Guard guard;
  (void)guard;
}

int lastErrorCode() {
  return ::WSAGetLastError();
}

std::string errorString(int code) {
  char* buffer = nullptr;
  const DWORD length = ::FormatMessageA(
      FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
      nullptr, static_cast<DWORD>(code), 0, reinterpret_cast<LPSTR>(&buffer), 0, nullptr);
  std::string message;
  if (length != 0 && buffer != nullptr) {
    message.assign(buffer, length);
    while (!message.empty() && (message.back() == '\n' || message.back() == '\r')) {
      message.pop_back();
    }
  } else {
    message = "error " + std::to_string(code);
  }
  if (buffer != nullptr) {
    ::LocalFree(buffer);
  }
  return message;
}

bool wouldBlock(int code) {
  return code == WSAEWOULDBLOCK || code == WSAEINPROGRESS;
}

bool interrupted(int) {
  return false;
}

void closeHandle(std::uintptr_t handle) {
  ::closesocket(static_cast<NativeHandle>(handle));
}

bool setNonBlocking(std::uintptr_t handle, bool enable) {
  u_long mode = enable ? 1 : 0;
  return ::ioctlsocket(static_cast<NativeHandle>(handle), FIONBIO, &mode) == 0;
}

#else

using NativeHandle = int;
constexpr std::uintptr_t kInvalidHandle = static_cast<std::uintptr_t>(-1);

void ensureInitialized() {}

int lastErrorCode() {
  return errno;
}

std::string errorString(int code) {
  return std::string(std::strerror(code));
}

bool wouldBlock(int code) {
  return code == EWOULDBLOCK || code == EAGAIN || code == EINPROGRESS;
}

bool interrupted(int code) {
  return code == EINTR;
}

void closeHandle(std::uintptr_t handle) {
  ::close(static_cast<NativeHandle>(handle));
}

bool setNonBlocking(std::uintptr_t handle, bool enable) {
  const int fd = static_cast<NativeHandle>(handle);
  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags < 0) {
    return false;
  }
  const int updated = enable ? (flags | O_NONBLOCK) : (flags & ~O_NONBLOCK);
  return ::fcntl(fd, F_SETFL, updated) == 0;
}

#endif

NativeHandle native(std::uintptr_t handle) {
  return static_cast<NativeHandle>(handle);
}

// Waits until the handle becomes readable (or writable, during connect).
// Returns 1 on ready, 0 on timeout, -1 on error.
int waitFor(std::uintptr_t handle, bool for_write, std::chrono::milliseconds timeout) {
#ifdef _WIN32
  fd_set set;
  FD_ZERO(&set);
  FD_SET(native(handle), &set);
  fd_set error_set = set;

  timeval tv;
  tv.tv_sec = static_cast<long>(timeout.count() / 1000);
  tv.tv_usec = static_cast<long>((timeout.count() % 1000) * 1000);

  const int result = ::select(0, for_write ? nullptr : &set, for_write ? &set : nullptr,
                              for_write ? &error_set : nullptr, &tv);
  return result;
#else
  pollfd descriptor;
  descriptor.fd = native(handle);
  descriptor.events = static_cast<short>(for_write ? POLLOUT : POLLIN);
  descriptor.revents = 0;

  for (;;) {
    const int result = ::poll(&descriptor, 1, static_cast<int>(timeout.count()));
    if (result < 0 && interrupted(lastErrorCode())) {
      continue;
    }
    return result;
  }
#endif
}

}  // namespace

const char* toString(IoStatus status) {
  switch (status) {
    case IoStatus::kOk:
      return "ok";
    case IoStatus::kTimeout:
      return "timeout";
    case IoStatus::kClosed:
      return "closed";
    case IoStatus::kError:
      return "error";
  }
  return "unknown";
}

TcpSocket::TcpSocket() : handle_(kInvalidHandle) {
  ensureInitialized();
}

TcpSocket::~TcpSocket() {
  close();
}

TcpSocket::TcpSocket(TcpSocket&& other) noexcept
    : handle_(other.handle_),
      last_error_(std::move(other.last_error_)),
      peer_(std::move(other.peer_)) {
  other.handle_ = kInvalidHandle;
}

TcpSocket& TcpSocket::operator=(TcpSocket&& other) noexcept {
  if (this != &other) {
    close();
    handle_ = other.handle_;
    last_error_ = std::move(other.last_error_);
    peer_ = std::move(other.peer_);
    other.handle_ = kInvalidHandle;
  }
  return *this;
}

bool TcpSocket::isOpen() const {
  return handle_ != kInvalidHandle;
}

void TcpSocket::recordError(const char* context) {
  const int code = lastErrorCode();
  last_error_ = std::string(context) + ": " + errorString(code);
}

bool TcpSocket::connect(const std::string& host, std::uint16_t port,
                        std::chrono::milliseconds timeout) {
  close();
  last_error_.clear();
  peer_ = host + ":" + std::to_string(port);

  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_protocol = IPPROTO_TCP;

  const std::string service = std::to_string(port);
  addrinfo* results = nullptr;
  const int rc = ::getaddrinfo(host.c_str(), service.c_str(), &hints, &results);
  if (rc != 0 || results == nullptr) {
    last_error_ = "getaddrinfo(" + host + "): " + std::string(::gai_strerror(rc));
    return false;
  }

  bool connected = false;
  for (addrinfo* it = results; it != nullptr && !connected; it = it->ai_next) {
    const std::uintptr_t handle =
        static_cast<std::uintptr_t>(::socket(it->ai_family, it->ai_socktype, it->ai_protocol));
    if (handle == kInvalidHandle) {
      recordError("socket");
      continue;
    }

    if (!setNonBlocking(handle, true)) {
      recordError("set non-blocking");
      closeHandle(handle);
      continue;
    }

    const int result = ::connect(native(handle), it->ai_addr, static_cast<int>(it->ai_addrlen));
    if (result == 0) {
      connected = true;
    } else if (wouldBlock(lastErrorCode())) {
      const int ready = waitFor(handle, true, timeout);
      if (ready > 0) {
        int error = 0;
#ifdef _WIN32
        int length = static_cast<int>(sizeof(error));
        const int opt = ::getsockopt(native(handle), SOL_SOCKET, SO_ERROR,
                                     reinterpret_cast<char*>(&error), &length);
#else
        socklen_t length = sizeof(error);
        const int opt = ::getsockopt(native(handle), SOL_SOCKET, SO_ERROR, &error, &length);
#endif
        if (opt == 0 && error == 0) {
          connected = true;
        } else {
          last_error_ = "connect: " + errorString(opt == 0 ? error : lastErrorCode());
        }
      } else if (ready == 0) {
        last_error_ = "connect: timed out after " + std::to_string(timeout.count()) + " ms";
      } else {
        recordError("connect");
      }
    } else {
      recordError("connect");
    }

    if (!connected) {
      closeHandle(handle);
      continue;
    }

    if (!setNonBlocking(handle, false)) {
      recordError("restore blocking mode");
      closeHandle(handle);
      connected = false;
      continue;
    }

    handle_ = handle;
  }

  ::freeaddrinfo(results);

  if (!connected && last_error_.empty()) {
    last_error_ = "connect: no usable address for " + host;
  }
  return connected;
}

void TcpSocket::shutdown() {
  if (!isOpen()) {
    return;
  }
#ifdef _WIN32
  ::shutdown(native(handle_), SD_BOTH);
#else
  ::shutdown(native(handle_), SHUT_RDWR);
#endif
}

void TcpSocket::close() {
  if (!isOpen()) {
    return;
  }
  closeHandle(handle_);
  handle_ = kInvalidHandle;
}

IoStatus TcpSocket::waitReadable(std::chrono::milliseconds timeout) {
  const int ready = waitFor(handle_, false, timeout);
  if (ready > 0) {
    return IoStatus::kOk;
  }
  if (ready == 0) {
    return IoStatus::kTimeout;
  }
  recordError("poll");
  return IoStatus::kError;
}

IoStatus TcpSocket::receive(void* buffer, std::size_t size, std::size_t& received,
                            std::chrono::milliseconds timeout) {
  received = 0;
  if (!isOpen()) {
    last_error_ = "receive: socket is not open";
    return IoStatus::kError;
  }
  if (buffer == nullptr || size == 0) {
    return IoStatus::kOk;
  }

  const IoStatus ready = waitReadable(timeout);
  if (ready != IoStatus::kOk) {
    return ready;
  }

  for (;;) {
#ifdef _WIN32
    const int count =
        ::recv(native(handle_), static_cast<char*>(buffer), static_cast<int>(size), 0);
#else
    const ssize_t count = ::recv(native(handle_), buffer, size, 0);
#endif
    if (count > 0) {
      received = static_cast<std::size_t>(count);
      return IoStatus::kOk;
    }
    if (count == 0) {
      last_error_ = "receive: peer closed the connection";
      return IoStatus::kClosed;
    }

    const int code = lastErrorCode();
    if (interrupted(code)) {
      continue;
    }
    if (wouldBlock(code)) {
      return IoStatus::kTimeout;
    }
    recordError("receive");
    return IoStatus::kError;
  }
}

IoStatus TcpSocket::sendAll(const void* data, std::size_t size) {
  if (!isOpen()) {
    last_error_ = "send: socket is not open";
    return IoStatus::kError;
  }
  if (data == nullptr || size == 0) {
    return IoStatus::kOk;
  }

  const char* cursor = static_cast<const char*>(data);
  std::size_t remaining = size;

  while (remaining > 0) {
#ifdef _WIN32
    const int count = ::send(native(handle_), cursor, static_cast<int>(remaining), 0);
#else
    const ssize_t count = ::send(native(handle_), cursor, remaining, MSG_NOSIGNAL);
#endif
    if (count > 0) {
      cursor += count;
      remaining -= static_cast<std::size_t>(count);
      continue;
    }
    if (count == 0) {
      last_error_ = "send: peer closed the connection";
      return IoStatus::kClosed;
    }

    const int code = lastErrorCode();
    if (interrupted(code) || wouldBlock(code)) {
      continue;
    }
    recordError("send");
    return IoStatus::kError;
  }

  return IoStatus::kOk;
}

bool TcpSocket::setNoDelay(bool enable) {
  if (!isOpen()) {
    return false;
  }
  const int value = enable ? 1 : 0;
#ifdef _WIN32
  const int result = ::setsockopt(native(handle_), IPPROTO_TCP, TCP_NODELAY,
                                  reinterpret_cast<const char*>(&value), sizeof(value));
#else
  const int result = ::setsockopt(native(handle_), IPPROTO_TCP, TCP_NODELAY, &value, sizeof(value));
#endif
  if (result != 0) {
    recordError("set TCP_NODELAY");
    return false;
  }
  return true;
}

bool TcpSocket::setReceiveBufferSize(int bytes) {
  if (!isOpen() || bytes <= 0) {
    return false;
  }
#ifdef _WIN32
  const int result = ::setsockopt(native(handle_), SOL_SOCKET, SO_RCVBUF,
                                  reinterpret_cast<const char*>(&bytes), sizeof(bytes));
#else
  const int result = ::setsockopt(native(handle_), SOL_SOCKET, SO_RCVBUF, &bytes, sizeof(bytes));
#endif
  if (result != 0) {
    recordError("set SO_RCVBUF");
    return false;
  }
  return true;
}

}  // namespace rsf
