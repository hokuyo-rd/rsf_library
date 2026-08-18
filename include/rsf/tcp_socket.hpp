// rsf_library - native C++ client for the Hokuyo RSF-X001 localization sensor.
// Protocol reference: RSF-X001 通信仕様書 (C-42-04636), section 2.
//
// SPDX-License-Identifier: Apache-2.0
//
// Minimal blocking TCP client socket with timeouts, implemented for both
// POSIX and Winsock so the library can be developed on Windows and deployed on
// the ROS 2 target.

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

namespace rsf {

enum class IoStatus {
  kOk,       // the requested operation completed
  kTimeout,  // no data arrived within the timeout, connection still up
  kClosed,   // the peer closed the connection
  kError,    // socket error, see TcpSocket::lastError()
};

const char* toString(IoStatus status);

class TcpSocket {
 public:
  TcpSocket();
  ~TcpSocket();

  TcpSocket(const TcpSocket&) = delete;
  TcpSocket& operator=(const TcpSocket&) = delete;
  TcpSocket(TcpSocket&& other) noexcept;
  TcpSocket& operator=(TcpSocket&& other) noexcept;

  // Resolves `host` (dotted quad or name) and connects with a bounded wait.
  bool connect(const std::string& host, std::uint16_t port,
               std::chrono::milliseconds timeout = std::chrono::milliseconds(3000));

  bool isOpen() const;
  void shutdown();
  void close();

  // Waits for readability, then performs a single recv. `received` is set to
  // the number of bytes read and is only meaningful for kOk.
  IoStatus receive(void* buffer, std::size_t size, std::size_t& received,
                   std::chrono::milliseconds timeout);

  // Sends the whole buffer, looping over partial writes.
  IoStatus sendAll(const void* data, std::size_t size);

  // Disables Nagle's algorithm; worth doing for the 1 kHz streams.
  bool setNoDelay(bool enable);

  // Grows the kernel receive buffer. Point cloud frames arrive in bursts and a
  // small buffer makes the sender stall.
  bool setReceiveBufferSize(int bytes);

  const std::string& lastError() const { return last_error_; }
  const std::string& peer() const { return peer_; }

 private:
  IoStatus waitReadable(std::chrono::milliseconds timeout);
  void recordError(const char* context);

  // Held as uintptr_t on every platform so that the header stays free of
  // <winsock2.h>, and so that comparisons against the invalid-handle constant
  // never mix signed and unsigned types. The implementation casts to the
  // platform's native SOCKET / int at the point of use.
  std::uintptr_t handle_;

  std::string last_error_;
  std::string peer_;
};

}  // namespace rsf
