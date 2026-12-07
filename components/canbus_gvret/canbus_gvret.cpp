/*
 gvret.cpp

Based on https://github.com/collin80/ESP32RET
Copyright (c) 2014-2020 Collin Kidder, Michael Neuweiler

Permission is hereby granted, free of charge, to any person obtaining
a copy of this software and associated documentation files (the
"Software"), to deal in the Software without restriction, including
without limitation the rights to use, copy, modify, merge, publish,
distribute, sublicense, and/or sell copies of the Software, and to
permit persons to whom the Software is furnished to do so, subject to
the following conditions:

The above copyright notice and this permission notice shall be included
in all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */

#include "canbus_gvret.h"
#include "esphome/components/socket/socket.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/version.h"

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cstdint>
#include <cstring>
#include <sys/types.h>

namespace esphome {
namespace canbus_gvret {

static const char *const TAG = "canbus_gvret";
static constexpr uint16_t CFG_BUILD_NUM = 618;
static constexpr uint16_t GVRET_UDP_PORT = 17222;

static bool is_would_block(ssize_t ret) {
  if (ret == -1) {
    return errno == EWOULDBLOCK || errno == EAGAIN;
  }
  return ret == 0;
}

// static GVRET broadcast frame
static const uint8_t GVRET_BROADCAST_DATA[4] = {0x1C, 0xEF, 0xAC, 0xED};

uint32_t CanbusGVRET::current_timestamp_us_() const { return micros() - this->time_correction_; }

void CanbusGVRET::setup() {
  if (this->busses_.empty()) {
    ESP_LOGE(TAG, "No CAN buses configured");
    this->mark_failed();
    return;
  }

#ifdef USE_TIME
  if (this->rtc_ != nullptr) {
    this->rtc_->add_on_time_sync_callback([this] {
      // micros() - newTimeCorrection = last_loop_time_ - oldTimeCorrection
      this->time_correction_ += micros() - this->last_loop_time_;
      this->last_loop_time_ = micros();
    });
  }
#endif  // USE_TIME

  if (this->udp_discovery_) {
    ESP_LOGD(TAG, "Initializing UDP broadcast socket");
    this->udp_sock_ = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (this->udp_sock_ < 0) {
      ESP_LOGW(TAG, "Failed to create UDP broadcast socket (errno %d); TCP still active", errno);
    } else {
      int udp_enable = 1;
      lwip_setsockopt(this->udp_sock_, SOL_SOCKET, SO_BROADCAST, &udp_enable, sizeof(udp_enable));
      std::memset(&this->broadcast_addr_, 0, sizeof(this->broadcast_addr_));
      this->broadcast_addr_.sin_family = AF_INET;
      this->broadcast_addr_.sin_port = htons(GVRET_UDP_PORT);
      this->broadcast_addr_.sin_addr.s_addr = inet_addr("255.255.255.255");
    }
  }

  for (size_t index = 0; index < this->busses_.size(); index++) {
    int bus_index = static_cast<int>(index);
#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 12, 0)
    this->busses_[index].bus->add_frame_callback([this, bus_index](const canbus::CanFrame &msg) {
      if (this->active_connection_ == nullptr) {
        return;
      }
      this->displayFrame(msg, bus_index);
    });
#else
    this->busses_[index].bus->add_callback(
        [this, bus_index](uint32_t can_id, bool extended_id, bool rtr, const std::vector<uint8_t> &data) {
          if (this->active_connection_ == nullptr) {
            return;
          }
          CAN_FRAME frame{};
          frame.can_id = can_id;
          frame.use_extended_id = extended_id;
          frame.remote_transmission_request = rtr;
          frame.can_data_length_code = std::min<uint8_t>(data.size(), canbus::CAN_MAX_DATA_LENGTH);
          if (frame.can_data_length_code > 0) {
            std::copy_n(data.begin(), frame.can_data_length_code, frame.data);
          }
          this->displayFrame(frame, bus_index);
        });
#endif
  }

  this->socket_ = socket::socket_ip(SOCK_STREAM, 0);
  if (this->socket_ == nullptr) {
    ESP_LOGE(TAG, "Could not create TCP listening socket");
    this->mark_failed();
    return;
  }

  int enable = 1;
  int err = this->socket_->setsockopt(SOL_SOCKET, SO_REUSEADDR, &enable, sizeof(enable));
  if (err != 0) {
    ESP_LOGW(TAG, "Socket unable to set SO_REUSEADDR: errno %d", errno);
  }

  if (this->socket_->setblocking(false) != 0) {
    ESP_LOGE(TAG, "Socket unable to set nonblocking mode: errno %d", errno);
    this->mark_failed();
    return;
  }

  struct sockaddr_storage server {};
  socklen_t sl = socket::set_sockaddr_any(reinterpret_cast<struct sockaddr *>(&server), sizeof(server), this->port_);
  if (sl == 0) {
    ESP_LOGE(TAG, "Socket unable to set sockaddr: errno %d", errno);
    this->mark_failed();
    return;
  }

  if (this->socket_->bind(reinterpret_cast<struct sockaddr *>(&server), sl) != 0) {
    ESP_LOGE(TAG, "Socket unable to bind port %u: errno %d", this->port_, errno);
    this->mark_failed();
    return;
  }

  if (this->socket_->listen(2) != 0) {
    ESP_LOGE(TAG, "Socket unable to listen on port %u: errno %d", this->port_, errno);
    this->mark_failed();
    return;
  }

  this->transmitBuffer.reserve(512);
}

void CanbusGVRET::dump_config() {
  ESP_LOGCONFIG(TAG, "Canbus GVRET:");
  ESP_LOGCONFIG(TAG, "  TCP Port: %u", this->port_);
  ESP_LOGCONFIG(TAG, "  UDP Auto-Discovery: %s", YESNO(this->udp_discovery_));
  for (size_t i = 0; i < this->busses_.size(); i++) {
    const auto &entry = this->busses_[i];
    ESP_LOGCONFIG(TAG, "  Bus %zu: %" PRIu32 " bps (%s)", i, entry.speed_bps,
                  entry.read_only ? "read-only" : "read/write");
  }
}

void CanbusGVRET::send_udp_broadcast_() {
  if (!this->udp_discovery_ || this->udp_sock_ < 0 || this->active_connection_ != nullptr) {
    return;
  }

  const uint32_t now = millis();
  if (now - this->last_broadcast_ < 1000) {
    return;
  }
  this->last_broadcast_ = now;

  const int sent = lwip_sendto(this->udp_sock_, GVRET_BROADCAST_DATA, sizeof(GVRET_BROADCAST_DATA), 0,
                               reinterpret_cast<const sockaddr *>(&this->broadcast_addr_),
                               sizeof(this->broadcast_addr_));
  if (sent < 0) {
    ESP_LOGV(TAG, "UDP broadcast send failed (errno %d)", errno);
  }
}

void CanbusGVRET::close_client_() {
  if (this->active_connection_ != nullptr) {
    this->active_connection_->close();
    this->active_connection_.reset();
  }
  this->clearBufferedBytes();
  this->setUseBinarySerialComm(false);
  this->state = IDLE;
  this->step = 0;
}

void CanbusGVRET::flush_tx_() {
  if (this->active_connection_ == nullptr || this->transmitBuffer.empty()) {
    return;
  }

  ssize_t written = this->active_connection_->write(this->transmitBuffer.data(), this->transmitBuffer.size());
  if (written > 0) {
    if (static_cast<size_t>(written) >= this->transmitBuffer.size()) {
      this->transmitBuffer.clear();
    } else {
      this->transmitBuffer.erase(this->transmitBuffer.begin(), this->transmitBuffer.begin() + written);
    }
    return;
  }

  if (is_would_block(written)) {
    return;
  }

  ESP_LOGI(TAG, "SavvyCAN client disconnected (write errno %d)", errno);
  this->close_client_();
}

void CanbusGVRET::loop() {
  if (this->socket_ == nullptr) {
    return;
  }

  this->last_loop_time_ = micros();
  this->send_udp_broadcast_();

  for (;;) {
    struct sockaddr_storage source_addr {};
    socklen_t addr_len = sizeof(source_addr);
    auto sock = this->socket_->accept(reinterpret_cast<struct sockaddr *>(&source_addr), &addr_len);
    if (sock == nullptr) {
      break;
    }

    if (this->active_connection_ != nullptr) {
      ESP_LOGW(TAG, "Already connected; closing new SavvyCAN connection");
      sock->close();
      continue;
    }

    sock->setblocking(false);
    int nodelay = 1;
    sock->setsockopt(IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    this->active_connection_ = std::move(sock);
    this->clearBufferedBytes();
    this->setUseBinarySerialComm(false);
    this->state = IDLE;
    this->step = 0;
    ESP_LOGI(TAG, "SavvyCAN client connected");
  }

  if (this->active_connection_ == nullptr) {
    this->clearBufferedBytes();
    return;
  }

  this->flush_tx_();
  if (this->active_connection_ == nullptr) {
    return;
  }

  uint8_t rx_buf[128];
  while (this->active_connection_ != nullptr) {
    ssize_t received = this->active_connection_->read(rx_buf, sizeof(rx_buf));
    if (received > 0) {
      for (ssize_t i = 0; i < received; i++) {
        this->processIncomingByte(rx_buf[i]);
      }
      continue;
    }
    if (received < 0 && (errno == EWOULDBLOCK || errno == EAGAIN)) {
      break;
    }
    ESP_LOGI(TAG, "SavvyCAN client disconnected");
    this->close_client_();
    return;
  }

  this->flush_tx_();
}

void CanbusGVRET::processIncomingByte(uint8_t in_byte) {
  ESP_LOGVV(TAG, "Processing incoming byte 0x%02X in state %d", in_byte, this->state);

  switch (this->state) {
    default:
      ESP_LOGV(TAG, "Unknown state %d", this->state);
      this->state = IDLE;
      this->step = 0;
      break;

    case IDLE:
      if (in_byte == 0xF1) {
        this->state = GET_COMMAND;
      } else if (in_byte == 0xE7) {
        ESP_LOGV(TAG, "Use binary serial comm");
        this->setUseBinarySerialComm(true);
      }
      break;

    case GET_COMMAND:
      switch (in_byte) {
        default:
          ESP_LOGV(TAG, "Unknown GVRET command 0x%02X", in_byte);
          this->state = IDLE;
          break;

        case PROTO_BUILD_CAN_FRAME:
          this->state = BUILD_CAN_FRAME;
          this->buff[0] = 0xF1;
          this->step = 0;
          break;

        case PROTO_TIME_SYNC: {
          uint32_t now = micros();
          this->time_correction_ = 0;
          this->last_loop_time_ = now;
          if (this->transmitBuffer.size() + 6 <= MAX_TX_BUFFER_SIZE) {
            this->transmitBuffer.push_back(0xF1);
            this->transmitBuffer.push_back(PROTO_TIME_SYNC);
            this->transmitBuffer.push_back32(now);
          }
          this->state = IDLE;
          break;
        }

        case PROTO_DIG_INPUTS:
          if (this->transmitBuffer.size() + 4 <= MAX_TX_BUFFER_SIZE) {
            this->transmitBuffer.push_back(0xF1);
            this->transmitBuffer.push_back(PROTO_DIG_INPUTS);
            this->transmitBuffer.push_back(0x00);
            this->transmitBuffer.push_back(0xF3);  // XOR of {0xF1, 0x02, 0x00}
          }
          this->state = IDLE;
          break;

        case PROTO_ANA_INPUTS:
          if (this->transmitBuffer.size() + 17 <= MAX_TX_BUFFER_SIZE) {
            this->transmitBuffer.push_back(0xF1);
            this->transmitBuffer.push_back(PROTO_ANA_INPUTS);
            for (int i = 0; i < 7; i++) {
              this->transmitBuffer.push_back16(0);
            }
            this->transmitBuffer.push_back(0xF2);  // XOR of {0xF1, 0x03, 14x 0x00}
          }
          this->state = IDLE;
          break;

        case PROTO_SET_DIG_OUT:
          this->state = SET_DIG_OUTPUTS;
          this->buff[0] = 0xF1;
          this->step = 0;
          break;

        case PROTO_SETUP_CANBUS:
          this->state = SETUP_CANBUS;
          this->buff[0] = 0xF1;
          this->step = 0;
          break;

        case PROTO_GET_CANBUS_PARAMS:
          if (this->transmitBuffer.size() + 12 <= MAX_TX_BUFFER_SIZE) {
            this->transmitBuffer.push_back(0xF1);
            this->transmitBuffer.push_back(PROTO_GET_CANBUS_PARAMS);
            for (size_t i = 0; i < 2; i++) {
              if (i < this->busses_.size()) {
                uint8_t flags = 0x01 | (this->busses_[i].read_only ? 0x10 : 0x00);
                this->transmitBuffer.push_back(flags);
                this->transmitBuffer.push_back32(this->busses_[i].speed_bps);
              } else {
                this->transmitBuffer.push_back(0x00);
                this->transmitBuffer.push_back32(0);
              }
            }
          }
          this->state = IDLE;
          break;

        case PROTO_GET_DEV_INFO:
          if (this->transmitBuffer.size() + 7 <= MAX_TX_BUFFER_SIZE) {
            this->transmitBuffer.push_back(0xF1);
            this->transmitBuffer.push_back(PROTO_GET_DEV_INFO);
            this->transmitBuffer.push_back16(CFG_BUILD_NUM);
            this->transmitBuffer.push_back(0x20);
            this->transmitBuffer.push_back(0x00);
            this->transmitBuffer.push_back(0x00);
            this->transmitBuffer.push_back(0x00);
          }
          this->state = IDLE;
          break;

        case PROTO_SET_SW_MODE:
          this->buff[0] = 0xF1;
          this->state = SET_SINGLEWIRE_MODE;
          this->step = 0;
          break;

        case PROTO_KEEPALIVE:
          if (this->transmitBuffer.size() + 4 <= MAX_TX_BUFFER_SIZE) {
            this->transmitBuffer.push_back(0xF1);
            this->transmitBuffer.push_back(PROTO_KEEPALIVE);
            this->transmitBuffer.push_back(0xDE);
            this->transmitBuffer.push_back(0xAD);
          }
          this->state = IDLE;
          break;

        case PROTO_SET_SYSTYPE:
          this->buff[0] = 0xF1;
          this->state = SET_SYSTYPE;
          this->step = 0;
          break;

        case PROTO_ECHO_CAN_FRAME:
          this->state = ECHO_CAN_FRAME;
          this->buff[0] = 0xF1;
          this->step = 0;
          break;

        case PROTO_GET_NUMBUSES:
          if (this->transmitBuffer.size() + 3 <= MAX_TX_BUFFER_SIZE) {
            this->transmitBuffer.push_back(0xF1);
            this->transmitBuffer.push_back(PROTO_GET_NUMBUSES);
            this->transmitBuffer.push_back(static_cast<uint8_t>(std::min<size_t>(this->busses_.size(), 255)));
          }
          this->state = IDLE;
          break;

        case PROTO_GET_EXT_BUSES:
          if (this->transmitBuffer.size() + 17 <= MAX_TX_BUFFER_SIZE) {
            this->transmitBuffer.push_back(0xF1);
            this->transmitBuffer.push_back(PROTO_GET_EXT_BUSES);
            for (int u = 0; u < 15; u++) {
              this->transmitBuffer.push_back(0x00);
            }
          }
          this->state = IDLE;
          break;

        case PROTO_SET_EXT_BUSES:
          this->state = SETUP_EXT_BUSES;
          this->buff[0] = 0xF1;
          this->step = 0;
          break;
      }
      break;

    case BUILD_CAN_FRAME:
      if (1 + this->step < static_cast<int>(sizeof(this->buff))) {
        this->buff[1 + this->step] = in_byte;
      }
      switch (this->step) {
        case 0:
          this->build_out_frame.can_id = in_byte;
          break;
        case 1:
          this->build_out_frame.can_id |= static_cast<uint32_t>(in_byte) << 8;
          break;
        case 2:
          this->build_out_frame.can_id |= static_cast<uint32_t>(in_byte) << 16;
          break;
        case 3:
          this->build_out_frame.can_id |= static_cast<uint32_t>(in_byte) << 24;
          if (this->build_out_frame.can_id & 0x80000000UL) {
            this->build_out_frame.can_id &= 0x7FFFFFFFUL;
            this->build_out_frame.use_extended_id = true;
          } else {
            this->build_out_frame.use_extended_id = false;
          }
          break;
        case 4:
          this->out_bus = in_byte & 0x03;
          break;
        case 5:
          this->build_out_frame.can_data_length_code =
              std::min<uint8_t>(in_byte & 0x0F, canbus::CAN_MAX_DATA_LENGTH);
          break;
        default:
          if (this->step < this->build_out_frame.can_data_length_code + 6) {
            this->build_out_frame.data[this->step - 6] = in_byte;
          } else {
            this->state = IDLE;
            this->step = 0;
            this->build_out_frame.remote_transmission_request = false;
            if (this->out_bus < 0 || static_cast<size_t>(this->out_bus) >= this->busses_.size()) {
              ESP_LOGW(TAG, "Ignoring TX frame for unconfigured CAN bus %d", this->out_bus);
            } else if (this->busses_[this->out_bus].read_only) {
              ESP_LOGW(TAG, "Blocked TX frame on read-only CAN bus %d (id=0x%" PRIX32 ")", this->out_bus,
                       this->build_out_frame.can_id);
            } else {
              ESP_LOGD(TAG, "Sending CAN frame on bus %d (id=0x%" PRIX32 ", dlc=%u)", this->out_bus,
                       this->build_out_frame.can_id, this->build_out_frame.can_data_length_code);
#if ESPHOME_VERSION_CODE >= VERSION_CODE(2026, 12, 0)
              this->busses_[this->out_bus].bus->send_data(this->build_out_frame);
#else
              std::vector<uint8_t> payload(
                  this->build_out_frame.data,
                  this->build_out_frame.data + this->build_out_frame.can_data_length_code);
              this->busses_[this->out_bus].bus->send_data(
                  this->build_out_frame.can_id, this->build_out_frame.use_extended_id, false, payload);
#endif
            }
            return;
          }
          break;
      }
      this->step++;
      break;

    case SET_DIG_OUTPUTS:
      this->buff[1] = in_byte;
      for (uint8_t c = 0; c < 8; c++) {
        this->setOutput(c, (in_byte & (1 << c)) != 0);
      }
      this->state = IDLE;
      this->step = 0;
      break;

    case SETUP_CANBUS:
      switch (this->step) {
        case 0:
        case 4:
          this->build_int = in_byte;
          break;
        case 1:
        case 5:
          this->build_int |= static_cast<uint32_t>(in_byte) << 8;
          break;
        case 2:
        case 6:
          this->build_int |= static_cast<uint32_t>(in_byte) << 16;
          break;
        case 3:
          this->build_int |= static_cast<uint32_t>(in_byte) << 24;
          ESP_LOGD(TAG, "Ignoring runtime SETUP_CANBUS for bus 0 (0x%08" PRIX32 "); configured via ESPHome YAML",
                   this->build_int);
          break;
        case 7:
          this->build_int |= static_cast<uint32_t>(in_byte) << 24;
          ESP_LOGD(TAG, "Ignoring runtime SETUP_CANBUS for bus 1 (0x%08" PRIX32 "); configured via ESPHome YAML",
                   this->build_int);
          this->state = IDLE;
          this->step = 0;
          return;
      }
      this->step++;
      break;

    case SET_SINGLEWIRE_MODE:
      this->state = IDLE;
      this->step = 0;
      break;

    case SET_SYSTYPE:
      ESP_LOGD(TAG, "SET_SYSTYPE (0x%02X) is not supported", in_byte);
      this->state = IDLE;
      this->step = 0;
      break;

    case ECHO_CAN_FRAME:
      if (1 + this->step < static_cast<int>(sizeof(this->buff))) {
        this->buff[1 + this->step] = in_byte;
      }
      switch (this->step) {
        case 0:
          this->build_out_frame.can_id = in_byte;
          break;
        case 1:
          this->build_out_frame.can_id |= static_cast<uint32_t>(in_byte) << 8;
          break;
        case 2:
          this->build_out_frame.can_id |= static_cast<uint32_t>(in_byte) << 16;
          break;
        case 3:
          this->build_out_frame.can_id |= static_cast<uint32_t>(in_byte) << 24;
          if (this->build_out_frame.can_id & 0x80000000UL) {
            this->build_out_frame.can_id &= 0x7FFFFFFFUL;
            this->build_out_frame.use_extended_id = true;
          } else {
            this->build_out_frame.use_extended_id = false;
          }
          break;
        case 4:
          this->out_bus = in_byte & 0x03;
          break;
        case 5:
          this->build_out_frame.can_data_length_code =
              std::min<uint8_t>(in_byte & 0x0F, canbus::CAN_MAX_DATA_LENGTH);
          break;
        default:
          if (this->step < this->build_out_frame.can_data_length_code + 6) {
            this->build_out_frame.data[this->step - 6] = in_byte;
          } else {
            this->state = IDLE;
            this->step = 0;
            this->build_out_frame.remote_transmission_request = false;
            if (this->out_bus >= 0 && static_cast<size_t>(this->out_bus) < this->busses_.size()) {
              this->displayFrame(this->build_out_frame, this->out_bus);
            }
            return;
          }
          break;
      }
      this->step++;
      break;

    case SETUP_EXT_BUSES:
      if (this->step >= 11) {
        this->state = IDLE;
        this->step = 0;
        return;
      }
      this->step++;
      break;
  }
}

uint8_t CanbusGVRET::checksumCalc(const uint8_t *buffer, int length) {
  uint8_t value = 0;
  for (int c = 0; c < length; c++) {
    value ^= buffer[c];
  }
  return value;
}

void CanbusGVRET::setOutput(uint8_t which, bool active) {
  (void) which;
  (void) active;
}

void CanbusGVRET::displayFrame(const CAN_FRAME &frame, int whichBus) {
  this->sendFrameToBuffer(frame, whichBus, this->current_timestamp_us_());
}

}  // namespace canbus_gvret
}  // namespace esphome
