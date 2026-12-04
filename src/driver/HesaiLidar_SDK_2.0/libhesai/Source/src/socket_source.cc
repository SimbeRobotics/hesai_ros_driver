/************************************************************************************************
Copyright (C) 2023 Hesai Technology Co., Ltd.
Copyright (C) 2023 Original Authors
All rights reserved.

All code in this repository is released under the terms of the following Modified BSD License. 
Redistribution and use in source and binary forms, with or without modification, are permitted 
provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this list of conditions and 
  the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice, this list of conditions and 
  the following disclaimer in the documentation and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its contributors may be used to endorse or 
  promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED 
WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A 
PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR 
ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT 
LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS 
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR 
TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF 
ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
************************************************************************************************/

/*
 * File:   socket_source.cc
 * Author: Felix Zou<zouke@hesaitech.com>
 */

#include "socket_source.h"
#include "logger.h" 
#include <stdio.h>
#include <sstream>
#include <iostream>
#include <cstring>
#include <algorithm>
#ifdef __linux__
#include <netinet/udp.h>
#endif
using namespace hesai::lidar;

#ifdef __linux__
namespace {
#ifndef SOL_UDP
#define SOL_UDP 17
#endif
#ifndef UDP_GRO
#define UDP_GRO 104
#endif
// Datagrams per recvmmsg call; with GRO each one can hold many lidar packets
constexpr size_t kBatchDatagrams = 64;
constexpr size_t kGroBatchDatagrams = 16;
// Room for any datagram on a 1500 MTU link, or for the largest UDP payload once GRO coalesces them
constexpr size_t kDatagramSize = 2048;
constexpr size_t kGroDatagramSize = 65536;
}  // namespace
#endif
SocketSource::SocketSource(const uint16_t port, const std::string& localIp, const std::string& multicastIp) {
  client_ip_.clear();
  udp_port_ = port;
  udp_sock_ = -1;
  multicast_ip_ = multicastIp;
  is_select_ = false;
  localIp_ = localIp;
}

SocketSource::~SocketSource() { Close(); }

void SocketSource::Close() {
  LogInfo("SocketSource::Close()");

  // client_ip_.clear();
  // udp_port_ = 0;

  if (udp_sock_ != -1) {
#ifdef _MSC_VER
    closesocket(udp_sock_);
    WSACleanup();
#else
    close(udp_sock_);
#endif
    udp_sock_ = -1;
  }
#ifdef __linux__
  pending_.clear();
  next_pending_ = 0;
#endif
}


bool SocketSource::Open() {
#ifdef _MSC_VER
    WSADATA wsaData;
    WORD version = MAKEWORD(2, 2);
    int res = WSAStartup(version, &wsaData);  // win sock start up
    if (res) {
        LogError("Initilize winsock error !");
        return false;
    }
#endif
  int retVal = 0;
  struct sockaddr_in serverAddr;

  udp_sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

  if (udp_sock_ == -1) return false;

  memset(&serverAddr, 0, sizeof(serverAddr));

  serverAddr.sin_family = AF_INET;
  if (localIp_ == "") serverAddr.sin_addr.s_addr = htonl(INADDR_ANY);
  else serverAddr.sin_addr.s_addr = inet_addr(localIp_.c_str());
  serverAddr.sin_port = htons(udp_port_);

  int reuseaddr = 1;
  retVal = setsockopt(udp_sock_, SOL_SOCKET, SO_REUSEADDR, (char*)&reuseaddr,
                      sizeof(reuseaddr));
  int nRecvBuf = 400000000;
  setsockopt(udp_sock_, SOL_SOCKET, SO_RCVBUF, (const char *)&nRecvBuf,
             sizeof(int));
  int curRcvBufSize = -1;
  socklen_t optlen = sizeof(curRcvBufSize);
  if (getsockopt(udp_sock_, SOL_SOCKET, SO_RCVBUF, (char*)&curRcvBufSize, &optlen) <
      0) {
    LogWarning("getsockopt error=%d(%s)!!!", errno, strerror(errno));
  }
  LogInfo("OS current udp socket recv buff size is: %d", curRcvBufSize); 

  if (retVal == 0) {
#ifdef _MSC_VER
    int timeout_ms = 20;
    retVal = setsockopt(udp_sock_, SOL_SOCKET, SO_RCVTIMEO, (char*)&timeout_ms,
        sizeof(timeout_ms));
    // SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#else
    struct timeval timeout;
    timeout.tv_sec = 0;
    timeout.tv_usec = 20000;

    retVal = setsockopt(udp_sock_, SOL_SOCKET, SO_RCVTIMEO, (char*)&timeout,
                        sizeof(struct timeval));
#endif
    if (retVal == 0) {
      if (bind(udp_sock_, (sockaddr*)&serverAddr, sizeof(sockaddr)) == -1) {
        if (EINPROGRESS != errno && EWOULDBLOCK != errno) {
#ifdef _MSC_VER
          closesocket(udp_sock_);
#else
          close(udp_sock_);
#endif
          udp_sock_ = -1;
          LogError("SocketSource::Open(), bind failed, errno: %d", errno);
          return false;
        }
      } else {
        LogInfo("SocketSource::Open succeed, sock:%d", udp_sock_);
      }
    } else {
      LogError("setsockopt SO_RCVTIMEO failed, errno:%d", errno);
    }
  } else {
    LogError("setsockopt SO_REUSEADDR failed, errno:%d", errno);
  }
#ifdef _MSC_VER
  unsigned long nonBlockingMode = 1;
  if (ioctlsocket(udp_sock_, FIONBIO, &nonBlockingMode) != 0) {
      LogError("non-block");
  }
#else
  if (fcntl(udp_sock_, F_SETFL, O_NONBLOCK | FASYNC) < 0) {
    LogError("non-block");
  }
#endif

  int32_t rcvBufSize = kUDPBufferSize;
  setsockopt(udp_sock_, SOL_SOCKET, SO_RCVBUF, (char*)&rcvBufSize,
      sizeof(rcvBufSize));
#ifdef __linux__
  SetUpBatch();
#endif

  if(multicast_ip_ != ""){
    struct ip_mreq mreq;                    
    mreq.imr_multiaddr.s_addr = inet_addr(multicast_ip_.c_str());
    if (localIp_ == "")
      mreq.imr_interface.s_addr = htonl(INADDR_ANY);
    else
      mreq.imr_interface.s_addr = inet_addr(localIp_.c_str());
    int ret = setsockopt(udp_sock_, IPPROTO_IP, IP_ADD_MEMBERSHIP, (const char *)&mreq, sizeof(mreq));
    if (ret < 0) {
      LogError("Multicast IP error, set correct multicast ip address or keep it empty");
    } 
    else {
      LogInfo("Recive data from multicast ip address %s", multicast_ip_.c_str());
    }
  }
  return retVal == 0;
}

bool SocketSource::IsOpened() {
  bool ret = true;

  if (udp_sock_ == -1) {
    ret = false;
    LogWarning("SocketSource::IsOpened(), port %d, sock %d is not open", udp_port_,
           udp_sock_);
  }

  return ret;
}

int SocketSource::Send(uint8_t* u8Buf, uint16_t u16Len, int flags) {
  int len = -1;
  if (!IsOpened()) {
    LogError("SocketSource::Send, port %d, sock %d is not open", udp_port_,
           udp_sock_);
    return len;
  }
  if (client_ip_.empty()) {
    LogError("SocketSource::Send, client ip is empty");
    return len;
  }

  len = sendto(udp_sock_, (char*)u8Buf, u16Len, flags, (const struct sockaddr*)&send_addr_, sizeof(send_addr_));
  if (len == -1) {
    LogError("SocketSource::Send, errno:%d", errno);
    Close();
  }
  return len;
}

bool isTimeout = false;

#ifdef __linux__
void SocketSource::SetUpBatch() {
  int on = 1;
  gro_ = setsockopt(udp_sock_, SOL_UDP, UDP_GRO, &on, sizeof(on)) == 0;
  const size_t datagrams = gro_ ? kGroBatchDatagrams : kBatchDatagrams;
  batch_slot_size_ = gro_ ? kGroDatagramSize : kDatagramSize;
  const size_t control_size = CMSG_SPACE(sizeof(int));
  batch_buffer_.assign(datagrams * batch_slot_size_, 0);
  batch_control_.assign(datagrams * control_size, 0);
  batch_messages_.assign(datagrams, mmsghdr{});
  batch_iovecs_.assign(datagrams, iovec{});
  batch_addresses_.assign(datagrams, sockaddr_in{});
  for (size_t i = 0; i < datagrams; ++i) {
    batch_iovecs_[i].iov_base = batch_buffer_.data() + i * batch_slot_size_;
    batch_iovecs_[i].iov_len = batch_slot_size_;
    batch_messages_[i].msg_hdr.msg_iov = &batch_iovecs_[i];
    batch_messages_[i].msg_hdr.msg_iovlen = 1;
  }
  pending_.clear();
  pending_.reserve(gro_ ? datagrams * (kGroDatagramSize / 1000) : datagrams);
  next_pending_ = 0;
  LogInfo("SocketSource: port %u receives up to %zu datagrams per call, GRO %s", udp_port_, datagrams, gro_ ? "on" : "off");
}

bool SocketSource::ReceiveBatch(int flags) {
  const size_t control_size = CMSG_SPACE(sizeof(int));
  for (size_t i = 0; i < batch_messages_.size(); ++i) {
    msghdr& header = batch_messages_[i].msg_hdr;
    header.msg_name = &batch_addresses_[i];
    header.msg_namelen = sizeof(sockaddr_in);
    header.msg_control = gro_ ? batch_control_.data() + i * control_size : nullptr;
    header.msg_controllen = gro_ ? control_size : 0;
    header.msg_flags = 0;
  }
  const int received = recvmmsg(udp_sock_, batch_messages_.data(), static_cast<unsigned int>(batch_messages_.size()), flags | MSG_DONTWAIT, nullptr);
  pending_.clear();
  next_pending_ = 0;
  if (received <= 0) return false;
  for (int i = 0; i < received; ++i) {
    const msghdr& header = batch_messages_[i].msg_hdr;
    const uint8_t* data = static_cast<const uint8_t*>(batch_iovecs_[i].iov_base);
    const size_t length = std::min<size_t>(batch_messages_[i].msg_len, batch_slot_size_);
    size_t segment_size = length;
    for (const cmsghdr* cmsg = CMSG_FIRSTHDR(&header); gro_ && cmsg != nullptr; cmsg = CMSG_NXTHDR(const_cast<msghdr*>(&header), const_cast<cmsghdr*>(cmsg))) {
      if (cmsg->cmsg_level == SOL_UDP && cmsg->cmsg_type == UDP_GRO) {
        int gso_size = 0;
        std::memcpy(&gso_size, CMSG_DATA(cmsg), sizeof(gso_size));
        if (gso_size > 0) segment_size = static_cast<size_t>(gso_size);
      }
    }
    const uint32_t ip = batch_addresses_[i].sin_addr.s_addr;
    const uint16_t port = ntohs(batch_addresses_[i].sin_port);
    if (segment_size == 0 || segment_size >= length) {
      pending_.push_back({data, static_cast<uint16_t>(std::min<size_t>(length, UINT16_MAX)), ip, port});
      continue;
    }
    for (size_t offset = 0; offset < length; offset += segment_size) {
      pending_.push_back({data + offset, static_cast<uint16_t>(std::min(segment_size, length - offset)), ip, port});
    }
  }
  return true;
}

// Linux: datagrams come in batches (recvmmsg, GRO when the kernel offers it) and are handed out one per call; the rest as before
int SocketSource::Receive(UdpPacket& udpPacket, uint16_t u16Len, int flags,
                       int iTimeout) {
  if (!IsOpened() && !Open()) return -1;
  if (next_pending_ >= pending_.size()) {
    if (!is_select_) {
      if (!ReceiveBatch(flags)) {
        is_select_ = true;
        return -1;
      }
    } else {
      fd_set rfd;
      FD_ZERO(&rfd);
      FD_SET(udp_sock_, &rfd);
      timeval timeout;
      timeout.tv_sec = 0;
      timeout.tv_usec = iTimeout;
      int cnt = select(udp_sock_ + 1, &rfd, NULL, NULL, &timeout);
      if (cnt == 0) {
        udpPacket.is_timeout = true;
        return 0;
      }
      if (cnt < 0) {
        LogWarning("Select timeout error");
        return -1;
      }
      is_select_ = false;
      if (!ReceiveBatch(flags)) return -1;
    }
  }
  const PendingDatagram& datagram = pending_[next_pending_++];
  const uint16_t len = std::min(datagram.len, u16Len);
  std::memcpy(udpPacket.buffer, datagram.data, len);
  udpPacket.ip = datagram.ip;
  udpPacket.port = datagram.port;
  return len;
}
#else
int SocketSource::Receive(UdpPacket& udpPacket, uint16_t u16Len, int flags,
                       int iTimeout) {  
  int len = -1;
  bool ret = true;
  if (!IsOpened()) ret = Open();

  if (ret) {
    fd_set rfd;
    timeval timeout;

    timeout.tv_sec = 0;
    timeout.tv_usec = iTimeout;
    FD_ZERO(&rfd);

    FD_SET(udp_sock_, &rfd);
    if (!is_select_) {
      sockaddr_in clientAddr;
      socklen_t addrLen = sizeof(sockaddr);
      len = recvfrom(udp_sock_, (char*)udpPacket.buffer, u16Len, flags,
                      (sockaddr*)&clientAddr, &addrLen);
      if(len == -1) { is_select_ = true; }
      else {
        udpPacket.ip = clientAddr.sin_addr.s_addr;
        udpPacket.port = ntohs(clientAddr.sin_port);
      }
    } else {
      int cnt = select(udp_sock_ + 1, &rfd, NULL, NULL, &timeout);
      if (cnt > 0) {
        is_select_ = false;
        sockaddr_in clientAddr;
        socklen_t addrLen = sizeof(sockaddr);
        len = recvfrom(udp_sock_, (char*)udpPacket.buffer, u16Len, flags,
                     (sockaddr*)&clientAddr, &addrLen);      
        udpPacket.ip = clientAddr.sin_addr.s_addr;
        udpPacket.port = ntohs(clientAddr.sin_port);  
      } else if (cnt == 0) {
        len = 0;
        udpPacket.is_timeout = true;        
      } else {
        LogWarning("Select timeout error");
      }
    } 
  }

  return len;
}
#endif

void SocketSource::SetSocketBufferSize(uint32_t u32BufSize) {
  setsockopt(udp_sock_, SOL_SOCKET, SO_RCVBUF, (char*)&u32BufSize,
      sizeof(u32BufSize));
}

void SocketSource::SetClientIp(std::string client_ip) {
  client_ip_ = client_ip;

  if (!IsOpened()) Open();

  if(udp_sock_ < 0) {
      LogError("Error creating socket");
  }

  if(client_ip.substr(client_ip.length() - 3) == "255") {
    int on = 1;
    int ret = setsockopt(udp_sock_, SOL_SOCKET, SO_BROADCAST, (char*)&on, sizeof(on));
    if(ret < 0){
      LogError("SocketSource::Send setsocketopt failed!");
    }
  }
  std::memset(&send_addr_, 0, sizeof(send_addr_));
  send_addr_.sin_family = AF_INET;
  send_addr_.sin_port = htons(udp_port_);
  send_addr_.sin_addr.s_addr = inet_addr(client_ip_.c_str());
}
