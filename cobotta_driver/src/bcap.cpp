#include "cobotta_driver/bcap.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace cobotta_driver
{
namespace bcap
{

namespace
{
constexpr std::uint8_t kSoh = 0x01;
constexpr std::uint8_t kEot = 0x04;
// SOH(1) length(4) serial(2) version(2) id(4) argc(2) ... EOT(1)
constexpr std::size_t kSmallestFrame = 1 + 4 + 2 + 2 + 4 + 2 + 1;
// Far above anything this driver sends or reads; a corrupt length must not make it wait for 4 GB.
constexpr std::uint32_t kLargestFrame = 1 << 20;

class Writer
{
public:
  void u8(std::uint8_t v) {out_.push_back(static_cast<char>(v));}
  void u16(std::uint16_t v) {put(&v, 2);}
  void i16(std::int16_t v) {put(&v, 2);}
  void u32(std::uint32_t v) {put(&v, 4);}
  void i32(std::int32_t v) {put(&v, 4);}
  void f32(float v) {put(&v, 4);}
  void f64(double v) {put(&v, 8);}
  void raw(const std::string & s) {out_ += s;}
  void patch_u32(std::size_t at, std::uint32_t v) {std::memcpy(&out_[at], &v, 4);}
  std::size_t size() const {return out_.size();}
  std::string take() {return std::move(out_);}

private:
  // Little-endian on the wire; this driver builds only for little-endian hosts (x86_64, arm64).
  void put(const void * p, std::size_t n) {out_.append(static_cast<const char *>(p), n);}
  std::string out_;
};

class Reader
{
public:
  explicit Reader(const std::string & bytes) : bytes_(bytes) {}
  std::uint8_t u8() {need(1); return static_cast<std::uint8_t>(bytes_[at_++]);}
  std::uint16_t u16() {std::uint16_t v; get(&v, 2); return v;}
  std::int16_t i16() {std::int16_t v; get(&v, 2); return v;}
  std::uint32_t u32() {std::uint32_t v; get(&v, 4); return v;}
  std::int32_t i32() {std::int32_t v; get(&v, 4); return v;}
  float f32() {float v; get(&v, 4); return v;}
  double f64() {double v; get(&v, 8); return v;}
  std::string take(std::size_t n) {need(n); auto s = bytes_.substr(at_, n); at_ += n; return s;}
  std::size_t at() const {return at_;}

private:
  void need(std::size_t n)
  {
    if (at_ + n > bytes_.size()) {throw Malformed("b-CAP: the packet ended mid-value");}
  }
  void get(void * p, std::size_t n) {need(n); std::memcpy(p, bytes_.data() + at_, n); at_ += n;}
  const std::string & bytes_;
  std::size_t at_ = 0;
};

std::string utf16_of(const std::string & ascii)
{
  std::string out;
  for (unsigned char c : ascii) {
    out.push_back(static_cast<char>(c));
    out.push_back('\0');
  }
  return out;
}

std::string ascii_of(const std::string & utf16)
{
  if (utf16.size() % 2 != 0) {
    throw Malformed("b-CAP: a BSTR is not a whole number of UTF-16 units");
  }
  std::string out;
  for (std::size_t i = 0; i < utf16.size(); i += 2) {
    const unsigned lo = static_cast<unsigned char>(utf16[i]);
    const unsigned hi = static_cast<unsigned char>(utf16[i + 1]);
    const unsigned unit = lo | (hi << 8);
    out.push_back(unit < 0x80 ? static_cast<char>(unit) : '?');
  }
  return out;
}

void write_scalar(Writer & w, std::uint16_t vt, double v)
{
  switch (vt) {
    case kI2: w.i16(static_cast<std::int16_t>(v)); return;
    case kI4: w.i32(static_cast<std::int32_t>(v)); return;
    case kUi4: w.u32(static_cast<std::uint32_t>(v)); return;
    case kR4: w.f32(static_cast<float>(v)); return;
    case kR8: w.f64(v); return;
    case kBool: w.i16(v != 0.0 ? -1 : 0); return;
    case kUi1: w.u8(static_cast<std::uint8_t>(v)); return;
    case kUi2: w.u16(static_cast<std::uint16_t>(v)); return;
    default: throw Malformed("b-CAP: no encoding for VARIANT type " + std::to_string(vt));
  }
}

void write_value(Writer & w, const Value & value)
{
  if (value.vt == kEmpty || value.vt == kNull) {
    w.u16(value.vt);
    w.u32(1);
    return;
  }
  w.u16(static_cast<std::uint16_t>(value.vt | (value.array ? kArray : 0)));
  w.u32(static_cast<std::uint32_t>(value.count()));
  if (value.vt == kVariant) {
    if (!value.array) {throw Malformed("b-CAP: a VARIANT of VARIANT must be an array");}
    for (const auto & each : value.variants) {write_value(w, each);}
    return;
  }
  if (value.vt == kBstr) {
    for (const auto & s : value.strings) {
      const auto bytes = utf16_of(s);
      w.u32(static_cast<std::uint32_t>(bytes.size()));
      w.raw(bytes);
    }
    return;
  }
  for (double n : value.numbers) {write_scalar(w, value.vt, n);}
}

double read_scalar(Reader & r, std::uint16_t vt)
{
  switch (vt) {
    case kI2: return r.i16();
    case kI4: return r.i32();
    case kR4: return r.f32();
    case kR8: return r.f64();
    case kUi1: return r.u8();
    case kUi2: return r.u16();
    case kUi4: return r.u32();
    case kBool: return r.i16() != 0 ? 1.0 : 0.0;
    default: throw Malformed("b-CAP: no decoding for VARIANT type " + std::to_string(vt));
  }
}

Value read_value(Reader & r, int depth)
{
  if (depth > 4) {throw Malformed("b-CAP: VARIANTs nested too deep");}
  const std::uint16_t tag = r.u16();
  const std::uint32_t count = r.u32();
  Value v;
  v.vt = static_cast<std::uint16_t>(tag & ~kArray);
  v.array = (tag & kArray) != 0;
  if (!v.array && count != 1) {
    throw Malformed("b-CAP: a single value says it has " + std::to_string(count) + " elements");
  }
  if (count > kLargestFrame) {throw Malformed("b-CAP: an array that cannot fit in a frame");}
  if (v.vt == kEmpty || v.vt == kNull) {return v;}
  for (std::uint32_t i = 0; i < count; ++i) {
    if (v.vt == kVariant) {
      if (!v.array) {throw Malformed("b-CAP: a VARIANT of VARIANT must be an array");}
      v.variants.push_back(read_value(r, depth + 1));
    } else if (v.vt == kBstr) {
      const std::uint32_t n = r.u32();
      v.strings.push_back(ascii_of(r.take(n)));
    } else {
      v.numbers.push_back(read_scalar(r, v.vt));
    }
  }
  return v;
}

std::string encode(
  std::uint16_t serial, std::int16_t version, std::int32_t id, const std::vector<Value> & args)
{
  if (args.size() > 0xFFFF) {throw Malformed("b-CAP: too many arguments");}
  Writer w;
  w.u8(kSoh);
  const std::size_t length_at = w.size();
  w.u32(0);
  w.u16(serial);
  w.i16(version);
  w.i32(id);
  w.u16(static_cast<std::uint16_t>(args.size()));
  for (const auto & arg : args) {
    Writer sub;
    write_value(sub, arg);
    const auto bytes = sub.take();
    w.u32(static_cast<std::uint32_t>(bytes.size()));
    w.raw(bytes);
  }
  w.u8(kEot);
  w.patch_u32(length_at, static_cast<std::uint32_t>(w.size()));
  return w.take();
}

Reply decode(const std::string & frame)
{
  if (frame.size() < kSmallestFrame) {throw Malformed("b-CAP: a frame cannot be this short");}
  Reader r(frame);
  if (r.u8() != kSoh) {throw Malformed("b-CAP: the frame does not begin with SOH");}
  const std::uint32_t length = r.u32();
  if (length != frame.size()) {
    throw Malformed(
      "b-CAP: the frame says " + std::to_string(length) + " bytes and " +
      std::to_string(frame.size()) + " arrived");
  }
  if (static_cast<std::uint8_t>(frame.back()) != kEot) {
    throw Malformed("b-CAP: the frame does not end with EOT");
  }
  Reply reply;
  reply.serial = r.u16();
  r.i16();
  reply.hresult = r.i32();
  const std::uint16_t argc = r.u16();
  for (std::uint16_t i = 0; i < argc; ++i) {
    const std::uint32_t declared = r.u32();
    const std::size_t began = r.at();
    reply.values.push_back(read_value(r, 0));
    if (r.at() - began != declared) {
      throw Malformed(
        "b-CAP: argument " + std::to_string(i) + " says it is " + std::to_string(declared) +
        " bytes and its value used " + std::to_string(r.at() - began));
    }
  }
  if (r.at() != frame.size() - 1) {
    throw Malformed("b-CAP: bytes are left between the last argument and EOT");
  }
  return reply;
}
}  // namespace

std::size_t Value::count() const
{
  if (vt == kEmpty || vt == kNull) {return 1;}
  if (vt == kVariant) {return variants.size();}
  if (vt == kBstr) {return strings.size();}
  return numbers.size();
}

std::string hresult_text(std::int32_t hresult)
{
  char text[16];
  std::snprintf(text, sizeof(text), "0x%08x", static_cast<std::uint32_t>(hresult));
  return text;
}

Value empty() {return Value{};}
Value i4(std::int32_t v) {Value x; x.vt = kI4; x.numbers = {static_cast<double>(v)}; return x;}
Value ui4(std::uint32_t v) {Value x; x.vt = kUi4; x.numbers = {static_cast<double>(v)}; return x;}
Value r8(double v) {Value x; x.vt = kR8; x.numbers = {v}; return x;}
Value bstr(const std::string & v) {Value x; x.vt = kBstr; x.strings = {v}; return x;}
Value r8_array(const std::vector<double> & v)
{
  Value x; x.vt = kR8; x.array = true; x.numbers = v; return x;
}
Value i4_array(const std::vector<std::int32_t> & v)
{
  Value x; x.vt = kI4; x.array = true;
  for (auto n : v) {x.numbers.push_back(n);}
  return x;
}

Value boolean(bool v) {Value x; x.vt = kBool; x.numbers = {v ? 1.0 : 0.0}; return x;}
Value variant_array(const std::vector<Value> & v)
{
  Value x; x.vt = kVariant; x.array = true; x.variants = v; return x;
}

std::string encode_request(
  std::uint16_t serial, std::int16_t version, std::int32_t func, const std::vector<Value> & args)
{
  return encode(serial, version, func, args);
}

std::string encode_reply(
  std::uint16_t serial, std::int32_t hresult, const std::vector<Value> & values)
{
  return encode(serial, 0, hresult, values);
}

std::optional<std::uint32_t> frame_length(const std::string & bytes)
{
  if (bytes.size() < 5) {return std::nullopt;}
  if (static_cast<std::uint8_t>(bytes[0]) != kSoh) {
    throw Malformed("b-CAP: the frame does not begin with SOH");
  }
  std::uint32_t n;
  std::memcpy(&n, bytes.data() + 1, 4);
  if (n < kSmallestFrame || n > kLargestFrame) {
    throw Malformed("b-CAP: a frame length of " + std::to_string(n) + " bytes");
  }
  return n;
}

Reply decode_reply(const std::string & frame) {return decode(frame);}
Reply decode_request(const std::string & frame) {return decode(frame);}

std::optional<std::vector<double>> numbers_of(const Value & v)
{
  if (v.vt == kEmpty || v.vt == kNull || v.vt == kBstr) {return std::nullopt;}
  if (v.vt == kVariant) {
    std::vector<double> out;
    for (const auto & each : v.variants) {
      auto n = numbers_of(each);
      if (!n || n->size() != 1) {return std::nullopt;}
      out.push_back(n->front());
    }
    return out;
  }
  return v.numbers;
}

}  // namespace bcap
}  // namespace cobotta_driver
