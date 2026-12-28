// the constants a draw's shaders read, and the D3D11 buffers they are uploaded to. a dynamic buffer keeps nothing
// across a discarding map, so what decides an upload is what the last one wrote.
#pragma once
#include "d3d9_common.hpp"
#include <algorithm>
#include <bit>
#include <vector>

namespace mullion::d3d9 {

// writes the first `used` of the `size` bytes at `data` into `buffer`, which is made `size` bytes long by the first
// call
HRESULT update_constants(
    ID3D11Device *device, ID3D11DeviceContext *context, ComPtr<ID3D11Buffer> &buffer, const void *data, UINT size,
    UINT used
);

// the registers of one type a Set*ShaderConstant* call writes and a stage's program reads
template <typename T, UINT Width> class ConstantTable {
public:
  explicit ConstantTable(UINT registers) : values_(size_t(registers) * Width) {}

  UINT
  registers() const {
    return UINT(values_.size() / Width);
  }

  bool
  holds(UINT start, UINT count) const {
    return count <= registers() && start <= registers() - count;
  }

  // one past the last register that is not zero, at most
  UINT
  written() const {
    return written_;
  }

  const T *
  read(UINT start) const {
    return &values_[size_t(start) * Width];
  }

  // games set the values a register already has: that is no change
  void
  write(UINT start, const T *data, UINT count) {
    T *registers = &values_[size_t(start) * Width];
    const size_t bytes = size_t(count) * Width * sizeof(T);
    if (!memcmp(registers, data, bytes))
      return;
    memcpy(registers, data, bytes);
    for (auto &b : buckets_)
      b.current = std::min(b.current, start);
    // a state block restores the whole table, most of it registers no one wrote
    const auto zero = [](T value) { return value == T{}; };
    UINT end = start + count;
    while (end > written_ && std::all_of(read(end - 1), read(end - 1) + Width, zero))
      end--;
    written_ = std::max(written_, end);
  }

  void
  reset() {
    std::ranges::fill(values_, T{});
    for (auto &b : buckets_)
      b.current = 0;
    written_ = 0;
  }

  void
  discard_device() {
    for (auto &b : buckets_) {
      b.buffer.Reset();
      b.capacity = b.current = 0;
    }
    active_ = 0;
  }

  // the buffer with its first `registers` registers up to date, which are all the program reads
  HRESULT
  upload(ID3D11Device *device, ID3D11DeviceContext *context, UINT registers) {
    // Power-of-2 buckets (16, 32, 64, 128, 256, >256) keep dynamic constant uploads sized to what the bound shader
    // actually reads instead of always shipping the largest table seen so far over Neptune.
    UINT idx = 0;
    UINT want_cap = 16;
    if (registers > 256) {
      idx = 5;
      want_cap = std::min(this->registers(), std::bit_ceil(registers));
    } else if (registers > 128) {
      idx = 4;
      want_cap = 256;
    } else if (registers > 64) {
      idx = 3;
      want_cap = 128;
    } else if (registers > 32) {
      idx = 2;
      want_cap = 64;
    } else if (registers > 16) {
      idx = 1;
      want_cap = 32;
    }
    want_cap = std::min(this->registers(), want_cap);
    active_ = idx;
    auto &b = buckets_[idx];
    if (registers <= b.current)
      return S_OK;
    constexpr UINT stride = Width * sizeof(T);
    if (!b.buffer || registers > b.capacity) {
      ComPtr<ID3D11Buffer> next;
      HRESULT hr = update_constants(device, context, next, values_.data(), want_cap * stride, want_cap * stride);
      if (FAILED(hr))
        return hr;
      b.buffer = std::move(next);
      b.capacity = b.current = want_cap;
      return S_OK;
    }
    HRESULT hr = update_constants(device, context, b.buffer, values_.data(), b.capacity * stride, registers * stride);
    if (SUCCEEDED(hr))
      b.current = registers;
    return hr;
  }

  ID3D11Buffer *
  buffer() const {
    return buckets_[active_].buffer.Get();
  }

private:
  struct Bucket {
    ComPtr<ID3D11Buffer> buffer;
    UINT capacity = 0;
    UINT current = 0;
  };
  std::vector<T> values_;
  Bucket buckets_[6];
  UINT active_ = 0;
  UINT written_ = 0;
};

inline constexpr UINT kFloatConstants = 256, kIntConstants = 16, kBoolConstants = 16;

// and those of a vertex shader under software vertex processing (Microsoft Learn, "vs_2_sw")
inline constexpr UINT kSoftwareFloatConstants = 8192, kSoftwareIntConstants = 2048, kSoftwareBoolConstants = 2048;

struct ShaderConstants {
  explicit ShaderConstants(bool software = false)
      : floats(software ? kSoftwareFloatConstants : kFloatConstants),
        ints(software ? kSoftwareIntConstants : kIntConstants),
        bools(software ? kSoftwareBoolConstants : kBoolConstants) {}

  ConstantTable<float, 4> floats;
  ConstantTable<int32_t, 4> ints;
  ConstantTable<WINBOOL, 1> bools;

  void
  reset() {
    floats.reset();
    ints.reset();
    bools.reset();
  }

  void
  discard_device() {
    floats.discard_device();
    ints.discard_device();
    bools.discard_device();
  }
};

// a block the draw path works out whole for each draw, uploaded when its bytes differ from the last draw's
class ConstantBlock {
public:
  HRESULT update(ID3D11Device *device, ID3D11DeviceContext *context, const void *data, UINT size);

  ID3D11Buffer *
  buffer() const {
    return buffer_.Get();
  }

private:
  ComPtr<ID3D11Buffer> buffer_;
  std::vector<char> contents_;
};

} // namespace mullion::d3d9
