// The b-CAP codec against fixed bytes, not only against itself (design §3). The expected frames
// are what DENSO WAVE's own Python encoder (orin_bcap, _serialize) produces; they are the same
// vectors the Web app's arm-server/bcap.test.ts holds.
#include <gtest/gtest.h>

#include <cstdio>
#include <string>

#include "cobotta_driver/bcap.hpp"

using namespace cobotta_driver;

namespace
{
std::string hex(const std::string & bytes)
{
  std::string out;
  char two[3];
  for (unsigned char c : bytes) {
    std::snprintf(two, sizeof(two), "%02x", c);
    out += two;
  }
  return out;
}

std::string bytes_of_hex(const std::string & text)
{
  std::string out;
  for (std::size_t i = 0; i + 1 < text.size(); i += 2) {
    out.push_back(static_cast<char>(std::stoi(text.substr(i, 2), nullptr, 16)));
  }
  return out;
}
}  // namespace

TEST(BcapEncode, ServiceStartAsDensoEncodesIt)
{
  EXPECT_EQ(
    hex(bcap::encode_request(1, 0, 1, {bcap::bstr("")})),
    "011e000000010000000100000001000a0000000800010000000000000004");
}

TEST(BcapEncode, ControllerConnectAsDensoEncodesIt)
{
  // UTF-16LE, and a BYTE count before each string.
  EXPECT_EQ(
    hex(bcap::encode_request(2, 0, 3, {bcap::bstr(""), bcap::bstr("CaoProv.DENSO.VRC"),
      bcap::bstr("localhost"), bcap::bstr("")})),
    "017c000000020000000300000004000a000000080001000000000000002c0000000800"
    "0100000022000000430061006f00500072006f0076002e00440045004e0053004f002e"
    "005600520043001c000000080001000000120000006c006f00630061006c0068006f00"
    "730074000a0000000800010000000000000004");
}

TEST(BcapEncode, RobotExecuteCurJntAsDensoEncodesIt)
{
  // None is VT_EMPTY with a count of one, not an absent argument.
  EXPECT_EQ(
    hex(bcap::encode_request(3, 0, 64, {bcap::i4(1), bcap::bstr("CurJnt"), bcap::empty()})),
    "0142000000030000004000000003000a00000003000100000001000000160000000800"
    "010000000c0000004300750072004a006e00740006000000000001000000"
    "04");
}

TEST(BcapEncode, ArrayOfDoublesAsDensoEncodesIt)
{
  EXPECT_EQ(
    hex(bcap::encode_request(4, 0, 72, {bcap::i4(1), bcap::i4(1),
      bcap::r8_array({10.5, -20.25, 0.0, 90.0, 0.5, -0.125}), bcap::bstr("SPEED=10")})),
    "0184000000040000004800000004000a0000000300010000000100000"
    "00a0000000300010000000100000036000000052006000000000000000000254000000"
    "000004034c000000000000000000000000000805640000000000000e03f00000000000"
    "0c0bf1a00000008000100000010000000530050004500450044003d0031003000"
    "04");
}

TEST(BcapEncode, NegativeI4AsDensoEncodesIt)
{
  EXPECT_EQ(
    hex(bcap::encode_request(5, 0, 74, {bcap::i4(1), bcap::i4(-1), bcap::r8(12.5)})),
    "013e000000050000004a00000003000a000000030001000000010000000a00000003000"
    "1000000ffffffff0e00000005000100000000000000000029"
    "4004");
}

TEST(BcapDecode, TakesSerialResultAndValues)
{
  auto r = bcap::decode_reply(bcap::encode_reply(7, 0, {bcap::r8_array({1.5, -2.5, 0.0})}));
  EXPECT_EQ(r.serial, 7);
  EXPECT_EQ(r.hresult, 0);
  ASSERT_EQ(r.values.size(), 1u);
  EXPECT_EQ(r.values[0].numbers, (std::vector<double>{1.5, -2.5, 0.0}));
  auto s = bcap::decode_reply(bcap::encode_reply(8, 0, {bcap::bstr("CVR038A1-NV6-NN")}));
  EXPECT_EQ(s.values[0].strings.at(0), "CVR038A1-NV6-NN");
}

TEST(BcapDecode, TopBitIsAFailure)
{
  EXPECT_TRUE(bcap::failed(static_cast<std::int32_t>(0x80004005)));
  EXPECT_FALSE(bcap::failed(0));
  EXPECT_FALSE(bcap::failed(bcap::kExecuting));
  EXPECT_EQ(bcap::hresult_text(static_cast<std::int32_t>(0x80004005)), "0x80004005");
}

TEST(BcapDecode, RefusesWhatIsMalformed)
{
  const std::string good = bcap::encode_reply(9, 0, {bcap::r8(1.0)});
  // Short: the length does not match what arrived.
  EXPECT_THROW(bcap::decode_reply(good.substr(0, good.size() - 1)), bcap::Malformed);
  // No SOH.
  std::string bad = good;
  bad[0] = 0x02;
  EXPECT_THROW(bcap::decode_reply(bad), bcap::Malformed);
  // No EOT.
  bad = good;
  bad.back() = 0x00;
  EXPECT_THROW(bcap::decode_reply(bad), bcap::Malformed);
  // An unknown type tag (0x00ff in place of R8).
  bad = good;
  const auto at = good.find(bytes_of_hex("0500" "01000000"));
  ASSERT_NE(at, std::string::npos);
  bad[at] = static_cast<char>(0xff);
  EXPECT_THROW(bcap::decode_reply(bad), bcap::Malformed);
  // A single value claiming two elements.
  bad = good;
  bad[at + 2] = 2;
  EXPECT_THROW(bcap::decode_reply(bad), bcap::Malformed);
  // An argument length that disagrees with its value.
  bad = good;
  bad[at - 4] = static_cast<char>(bad[at - 4] + 1);
  EXPECT_THROW(bcap::decode_reply(bad), bcap::Malformed);
  // A frame length that is absurd.
  EXPECT_THROW(bcap::frame_length(bytes_of_hex("01ffffffff")), bcap::Malformed);
}
