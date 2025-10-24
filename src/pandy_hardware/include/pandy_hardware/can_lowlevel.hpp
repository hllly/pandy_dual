// 作者: hll（联系: 1757853547@qq.com）
#pragma once
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <cstring>
#include <string>
#include <stdexcept>
#include <cstdint>

namespace pandy_hardware {

struct CanSocket {
  int fd{-1};
  explicit CanSocket(const std::string & ifname) {
    fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) throw std::runtime_error("socket PF_CAN failed");
    struct ifreq ifr;
    std::memset(&ifr, 0, sizeof(ifr));
    std::snprintf(ifr.ifr_name, IFNAMSIZ, "%s", ifname.c_str());
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) { ::close(fd); throw std::runtime_error("SIOCGIFINDEX failed"); }
    sockaddr_can addr{}; addr.can_family = AF_CAN; addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) { ::close(fd); throw std::runtime_error("can bind failed"); }
    // 读写操作超时时间 100ms
    timeval tv; tv.tv_sec = 0; tv.tv_usec = 100000;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
  }
  ~CanSocket(){ if (fd>=0) ::close(fd); }
  bool send(const can_frame & f) {
    ssize_t n = ::write(fd, &f, sizeof(f));
    return n == sizeof(f);
  }
  bool recv(can_frame & f) {
    ssize_t n = ::read(fd, &f, sizeof(f));
    if (n < 0) return false;
    return n == sizeof(f);
  }
};

inline uint16_t compose_id(uint8_t can_id, uint8_t cmd_id) {
  return static_cast<uint16_t>((static_cast<uint16_t>(can_id) << 5) | (cmd_id & 0x1F));
}

enum DataType : uint16_t { DT_FLOAT=0, DT_U16=1, DT_S16=2, DT_U32=3, DT_S32=4 };

inline void put_u16(uint8_t* d, uint16_t v){ d[0]=uint8_t(v & 0xFF); d[1]=uint8_t((v>>8)&0xFF); }
inline void put_u32(uint8_t* d, uint32_t v){ d[0]=uint8_t(v & 0xFF); d[1]=uint8_t((v>>8)&0xFF); d[2]=uint8_t((v>>16)&0xFF); d[3]=uint8_t((v>>24)&0xFF); }
inline uint16_t get_u16(const uint8_t* d){ return (uint16_t)d[0] | ((uint16_t)d[1]<<8); }
inline uint32_t get_u32(const uint8_t* d){ return (uint32_t)d[0] | ((uint32_t)d[1]<<8) | ((uint32_t)d[2]<<16) | ((uint32_t)d[3]<<24); }
inline float get_f32(const uint8_t* d){ uint32_t u=get_u32(d); float f; std::memcpy(&f,&u,4); return f; }
inline void put_f32(uint8_t* d, float f){ uint32_t u; std::memcpy(&u,&f,4); put_u32(d,u); }

inline can_frame make_frame(uint8_t node_id, uint8_t cmd_id, const uint8_t payload[8]) {
  can_frame f{};
  f.can_id = compose_id(node_id, cmd_id);
  f.can_dlc = 8;
  std::memcpy(f.data, payload, 8);
  return f;
}

} // 命名空间终止
