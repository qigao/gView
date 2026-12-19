#pragma once

#include <cstddef>

namespace gcanvas::rhi
{

// C++17 stand-in for std::span: a non-owning contiguous view used by the frame packet
// contract. When the repository moves to C++20 this alias can forward to std::span.
template <typename T> class Span
{
  public:
    constexpr Span() noexcept = default;
    constexpr Span(T *data, std::size_t size) noexcept : data_(data), size_(size)
    {
    }
    template <std::size_t N> constexpr Span(T (&array)[N]) noexcept : data_(array), size_(N)
    {
    }
    constexpr Span(const Span &) noexcept = default;
    constexpr Span &operator=(const Span &) noexcept = default;

    constexpr T *data() const noexcept
    {
        return data_;
    }
    constexpr std::size_t size() const noexcept
    {
        return size_;
    }
    constexpr bool empty() const noexcept
    {
        return size_ == 0;
    }
    constexpr T *begin() const noexcept
    {
        return data_;
    }
    constexpr T *end() const noexcept
    {
        return size_ ? data_ + size_ : data_;
    }
    constexpr T &operator[](std::size_t index) const noexcept
    {
        return data_[index];
    }

  private:
    T *data_ = nullptr;
    std::size_t size_ = 0;
};

} // namespace gcanvas::rhi
