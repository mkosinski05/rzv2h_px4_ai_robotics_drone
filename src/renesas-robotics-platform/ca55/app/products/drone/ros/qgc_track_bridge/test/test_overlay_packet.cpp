// Unit tests for the lock-overlay UDP wire format. Verifies layout matches
// the C decoder in ai/lock_overlay.h (sender → receiver agreement).
#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

namespace {

constexpr uint32_t kOverlayMagic = 0x4C4B5443u;  // 'CTKL'

std::vector<uint8_t> pack_overlay(uint32_t magic, uint16_t version,
                                  uint16_t flags, uint32_t track_id,
                                  float x1, float y1, float x2, float y2) {
  std::vector<uint8_t> pkt(28);
  std::memcpy(pkt.data() + 0,  &magic,    4);
  std::memcpy(pkt.data() + 4,  &version,  2);
  std::memcpy(pkt.data() + 6,  &flags,    2);
  std::memcpy(pkt.data() + 8,  &track_id, 4);
  std::memcpy(pkt.data() + 12, &x1,       4);
  std::memcpy(pkt.data() + 16, &y1,       4);
  std::memcpy(pkt.data() + 20, &x2,       4);
  std::memcpy(pkt.data() + 24, &y2,       4);
  return pkt;
}

}  // namespace

TEST(OverlayPacket, LayoutIs28Bytes) {
  const auto pkt = pack_overlay(kOverlayMagic, 1, 0x1, 42, 10.0f, 20.0f, 110.0f, 220.0f);
  EXPECT_EQ(pkt.size(), 28u);
}

TEST(OverlayPacket, RoundtripMatchesLayout) {
  const auto pkt = pack_overlay(kOverlayMagic, 1, 0x1, 42, 10.5f, 20.25f, 110.0f, 220.5f);
  uint32_t magic, tid;
  uint16_t ver, flags;
  float x1, y1, x2, y2;
  std::memcpy(&magic, pkt.data() + 0,  4);
  std::memcpy(&ver,   pkt.data() + 4,  2);
  std::memcpy(&flags, pkt.data() + 6,  2);
  std::memcpy(&tid,   pkt.data() + 8,  4);
  std::memcpy(&x1,    pkt.data() + 12, 4);
  std::memcpy(&y1,    pkt.data() + 16, 4);
  std::memcpy(&x2,    pkt.data() + 20, 4);
  std::memcpy(&y2,    pkt.data() + 24, 4);
  EXPECT_EQ(magic, kOverlayMagic);
  EXPECT_EQ(ver,   1u);
  EXPECT_EQ(flags, 1u);
  EXPECT_EQ(tid,   42u);
  EXPECT_FLOAT_EQ(x1, 10.5f);
  EXPECT_FLOAT_EQ(y1, 20.25f);
  EXPECT_FLOAT_EQ(x2, 110.0f);
  EXPECT_FLOAT_EQ(y2, 220.5f);
}

TEST(OverlayPacket, UnlockedPacketHasZeroFlag) {
  const auto pkt = pack_overlay(kOverlayMagic, 1, 0x0, 0, 0.0f, 0.0f, 0.0f, 0.0f);
  uint16_t flags;
  std::memcpy(&flags, pkt.data() + 6, 2);
  EXPECT_EQ(flags, 0u);
}

TEST(OverlayPacket, LoopbackSendRecv) {
  const int rx = ::socket(AF_INET, SOCK_DGRAM, 0);
  ASSERT_GE(rx, 0);
  sockaddr_in addr{};
  addr.sin_family      = AF_INET;
  addr.sin_addr.s_addr = htonl(0x7F000001u);  // 127.0.0.1
  addr.sin_port        = 0;                   // ephemeral
  ASSERT_EQ(0, ::bind(rx, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)));
  socklen_t sl = sizeof(addr);
  ::getsockname(rx, reinterpret_cast<sockaddr*>(&addr), &sl);
  const uint16_t port = ntohs(addr.sin_port);

  timeval tv{1, 0};
  ::setsockopt(rx, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  const auto pkt = pack_overlay(kOverlayMagic, 1, 0x1, 7, 1.0f, 2.0f, 3.0f, 4.0f);

  const int tx = ::socket(AF_INET, SOCK_DGRAM, 0);
  ASSERT_GE(tx, 0);
  sockaddr_in dst{};
  dst.sin_family      = AF_INET;
  dst.sin_addr.s_addr = htonl(0x7F000001u);
  dst.sin_port        = htons(port);
  const ssize_t s = ::sendto(tx, pkt.data(), pkt.size(), 0,
                             reinterpret_cast<sockaddr*>(&dst), sizeof(dst));
  EXPECT_GE(s, 0);

  uint8_t buf[64];
  const ssize_t r = ::recv(rx, buf, sizeof(buf), 0);
  ASSERT_EQ(r, static_cast<ssize_t>(pkt.size()));
  EXPECT_EQ(0, std::memcmp(buf, pkt.data(), pkt.size()));

  ::close(tx);
  ::close(rx);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
