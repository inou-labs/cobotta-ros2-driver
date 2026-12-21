// b-CAP on the wire: the frame, the function numbers and the VARIANT encoding that DENSO WAVE
// publish (the MIT reference implementations, github.com/DENSORobot/orin_bcap). Design §3.
//
// Nothing here decides what the robot is asked to do. Which command string asks for the joint
// angles, the units, what moves the arm: cobotta_session and cobotta_system.
//
// The same encoder is used by the fake COBOTTA, so the tests also compare it with fixed byte
// strings taken from DENSO's own Python encoder (test_bcap.cpp), not only with itself.
#ifndef COBOTTA_DRIVER__BCAP_HPP_
#define COBOTTA_DRIVER__BCAP_HPP_

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace cobotta_driver
{
namespace bcap
{

// VARIANT type tags (variant.py in the reference).
enum Vt : std::uint16_t
{
  kEmpty = 0,
  kNull = 1,
  kI2 = 2,
  kI4 = 3,
  kR4 = 4,
  kR8 = 5,
  kBstr = 8,
  kBool = 11,
  kVariant = 12,
  kUi1 = 17,
  kUi2 = 18,
  kUi4 = 19,
  kArray = 0x2000,
};

// The function numbers this driver uses (bcap_funcid.h). Only those it calls.
enum Func : std::int32_t
{
  kServiceStart = 1,
  kServiceStop = 2,
  kControllerConnect = 3,
  kControllerDisconnect = 4,
  kControllerGetRobot = 7,
  kControllerGetVariable = 9,
  kControllerExecute = 17,
  kRobotExecute = 64,
  kRobotRelease = 84,
  kVariableGetValue = 101,
  kVariablePutValue = 102,
  kVariableRelease = 111,
};

// The reply the controller sends while a call is still running; the real answer follows.
constexpr std::int32_t kExecuting = 0x0000F001;

inline bool failed(std::int32_t hresult) {return hresult < 0;}
std::string hresult_text(std::int32_t hresult);  // "0x80004005"

// One VARIANT. A scalar has one element; an array has `array` set.
struct Value
{
  std::uint16_t vt = kEmpty;  // without kArray
  bool array = false;
  std::vector<double> numbers;       // I2, I4, R4, R8, UI1, UI2, UI4, BOOL (0 or 1)
  std::vector<std::string> strings;  // BSTR (UTF-16 on the wire, ASCII here)
  std::vector<Value> variants;       // VARIANT arrays

  std::size_t count() const;
};

Value empty();
Value i4(std::int32_t v);
Value ui4(std::uint32_t v);
Value r8(double v);
Value bstr(const std::string & v);
Value r8_array(const std::vector<double> & v);
Value i4_array(const std::vector<std::int32_t> & v);
Value boolean(bool v);  // VT_BOOL: -1 true, 0 false on the wire
Value variant_array(const std::vector<Value> & v);  // VT_VARIANT | VT_ARRAY (HandMoveA's arguments)

struct Reply
{
  std::uint16_t serial = 0;
  std::int32_t hresult = 0;
  std::vector<Value> values;
};

// Anything malformed: thrown rather than turned into a plausible number.
class Malformed : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

// A request frame. `version` is the reference's retry/version field (0).
std::string encode_request(
  std::uint16_t serial, std::int16_t version, std::int32_t func, const std::vector<Value> & args);
// A reply frame: the same layout with the HRESULT where the function number was. For the fake.
std::string encode_reply(
  std::uint16_t serial, std::int32_t hresult, const std::vector<Value> & values);

// How long the frame starting at `bytes` says it is, once 5 bytes have come; nullopt before.
std::optional<std::uint32_t> frame_length(const std::string & bytes);
// Exactly one whole frame. Throws Malformed.
Reply decode_reply(const std::string & frame);
// The fake's side: a request read back. `hresult` of the result holds the function number.
Reply decode_request(const std::string & frame);

// The numbers of a value, or nullopt if it is not numeric (a scalar gives one element).
std::optional<std::vector<double>> numbers_of(const Value & v);

}  // namespace bcap
}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__BCAP_HPP_
