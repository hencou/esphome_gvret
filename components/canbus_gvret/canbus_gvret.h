#pragma once

#include "esphome/core/defines.h"
#include "esphome/core/component.h"
#include "esphome/components/canbus/canbus.h"
#include "esphome/components/socket/socket.h"

#include <lwip/inet.h>
#include <lwip/sockets.h>

#include "commbuffer.h"

#include <cstdint>
#include <memory>
#include <vector>

#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#endif

namespace esphome {
namespace canbus_gvret {

enum STATE : uint8_t {
  IDLE,
  GET_COMMAND,
  BUILD_CAN_FRAME,
  TIME_SYNC,
  GET_DIG_INPUTS,
  GET_ANALOG_INPUTS,
  SET_DIG_OUTPUTS,
  SETUP_CANBUS,
  GET_CANBUS_PARAMS,
  GET_DEVICE_INFO,
  SET_SINGLEWIRE_MODE,
  SET_SYSTYPE,
  ECHO_CAN_FRAME,
  SETUP_EXT_BUSES,
};

enum GVRET_PROTOCOL : uint8_t {
  PROTO_BUILD_CAN_FRAME = 0,
  PROTO_TIME_SYNC = 1,
  PROTO_DIG_INPUTS = 2,
  PROTO_ANA_INPUTS = 3,
  PROTO_SET_DIG_OUT = 4,
  PROTO_SETUP_CANBUS = 5,
  PROTO_GET_CANBUS_PARAMS = 6,
  PROTO_GET_DEV_INFO = 7,
  PROTO_SET_SW_MODE = 8,
  PROTO_KEEPALIVE = 9,
  PROTO_SET_SYSTYPE = 10,
  PROTO_ECHO_CAN_FRAME = 11,
  PROTO_GET_NUMBUSES = 12,
  PROTO_GET_EXT_BUSES = 13,
  PROTO_SET_EXT_BUSES = 14,
  PROTO_BUILD_FD_FRAME = 20,
  PROTO_SETUP_FD = 21,
  PROTO_GET_FD = 22,
};

struct BusEntry {
  canbus::Canbus *bus;
  uint32_t speed_bps;
  bool read_only;
};

class CanbusGVRET : public Component, public CommBuffer {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void add_canbus(canbus::Canbus *canbus, uint32_t speed_bps = 500000, bool read_only = false) {
    this->busses_.push_back({canbus, speed_bps, read_only});
  }
  void set_port(uint16_t port) { this->port_ = port; }
  void set_udp_discovery(bool enabled) { this->udp_discovery_ = enabled; }
#ifdef USE_TIME
  void set_real_time_clock(time::RealTimeClock *rtc) { this->rtc_ = rtc; }
#endif

 protected:
  void displayFrame(const CAN_FRAME &frame, int whichBus);
  void processIncomingByte(uint8_t in_byte);
  uint8_t checksumCalc(const uint8_t *buffer, int length);
  void setOutput(uint8_t which, bool active);
  void send_udp_broadcast_();
  void close_client_();
  void flush_tx_();
  uint32_t current_timestamp_us_() const;

  std::vector<BusEntry> busses_;
#ifdef USE_TIME
  time::RealTimeClock *rtc_{nullptr};
#endif
  uint32_t last_loop_time_{0};
  uint32_t time_correction_{0};

  uint16_t port_{23};
  bool udp_discovery_{true};
  std::unique_ptr<socket::Socket> socket_{nullptr};
  std::unique_ptr<socket::Socket> active_connection_{nullptr};

  int udp_sock_{-1};
  sockaddr_in broadcast_addr_{};
  uint32_t last_broadcast_{0};

  CAN_FRAME build_out_frame{};
#ifdef USE_GVRET_CANFD
  CAN_FRAME_FD build_out_fd_frame{};
#endif
  int out_bus{0};
  uint8_t buff[20]{};

  int step{0};
  STATE state{IDLE};
  uint32_t build_int{0};
};

}  // namespace canbus_gvret
}  // namespace esphome
