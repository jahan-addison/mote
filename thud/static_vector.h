/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#pragma once

#include <algorithm> // for move, move_backward
#include <array>     // for array
#include <cassert>   // for assert
#include <cstddef>   // for size_t

/****************************************************************************
 * Static Vector
 *
 * A vector with a fixed capacity, stored in place. Adding to a full vector
 * returns false and leaves the vector unchanged.
 *
 *  Example:
 *
 *    thud::Static_Vector<int, 2> v;
 *    v.push_back(1); // true
 *    v.push_back(2); // true
 *    v.push_back(3); // false
 *    v.size();       // 2
 *
 ****************************************************************************/

namespace thud {

/**
 * @brief Vector with a fixed capacity, where its size never exceeds N
 */
template<typename T, std::size_t N>
class Static_Vector
{
  public:
    using value_type = T;
    using iterator = T*;
    using const_iterator = T const*;

  public:
    constexpr iterator begin() { return data_.data(); }
    constexpr iterator end() { return data_.data() + size_; }
    constexpr const_iterator begin() const { return data_.data(); }
    constexpr const_iterator end() const { return data_.data() + size_; }

    constexpr T& operator[](std::size_t i) { return data_[i]; }
    constexpr T const& operator[](std::size_t i) const { return data_[i]; }

    constexpr std::size_t size() const { return size_; }
    constexpr bool empty() const { return size_ == 0; }
    constexpr bool full() const { return size_ == N; }
    static constexpr std::size_t capacity() { return N; }

  public:
    /**
     * @brief Add a value to the end, or return false if the vector is full
     */
    constexpr bool push_back(T const& value)
    {
        if (full())
            return false;
        data_[size_++] = value;
        return true;
    }

    /**
     * @brief Insert a value before a position, or return false if the vector
     * is full
     */
    bool insert(iterator position, T const& value)
    {
        assert(position >= begin() and position <= end());
        if (full())
            return false;
        std::move_backward(position, end(), end() + 1);
        *position = value;
        ++size_;
        return true;
    }

    /**
     * @brief Erase the value at a position, and get the position after it
     */
    iterator erase(iterator position)
    {
        assert(position >= begin() and position < end());
        std::move(position + 1, end(), position);
        --size_;
        return position;
    }

    /**
     * @brief Erase the value at a position by moving the last value there
     */
    iterator swap_erase(iterator position)
    {
        assert(position >= begin() and position < end());
        *position = data_[size_ - 1];
        --size_;
        return position;
    }

    constexpr void clear() { size_ = 0; }

  private:
    std::array<T, N> data_{};
    std::size_t size_{ 0 };
};

} // namespace thud
