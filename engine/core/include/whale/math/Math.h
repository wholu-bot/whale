#pragma once

#include <algorithm>
#include <cmath>

#include "whale/core/Config.h"

#include "whale/math/Vec.h"
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <iterator>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <string_view>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace whale {

namespace lincol { struct LinColor; } // forward declaration (full definition in the lincol section below)
namespace swatch { struct Rgba8; } // forward declaration (full definition in the swatch section below)
struct Mat4; // forward declaration (full definition in whale/math/Mat4.h)

inline constexpr f32 kPi = 3.14159265358979323846f;
inline constexpr f32 kTwoPi = 2.0f * kPi;
inline constexpr f32 kHalfPi = 0.5f * kPi;
inline constexpr f32 kEpsilon = 1.0e-6f;


[[nodiscard]] constexpr f32 radians(f32 degrees) { return degrees * (kPi / 180.0f); }
[[nodiscard]] constexpr f32 degrees(f32 radians_value) { return radians_value * (180.0f / kPi); }

// A NaN fails both ordered comparisons, so the naive `value < low ? low : value > high ? high :
// value` form let it straight through. Every module that clamps before narrowing a value into an
// index, a shader constant or a texture coordinate relies on the opposite: a non-finite input has
// to fail safe, and the low edge is the safe end (see the CPU ray tracer, the Glint volume
// sampler and the sprout height field). `!(value >= low)` is true for NaN as well as for a value
// below low, and is exactly `value < low` for the integral overloads.
template <typename T>
[[nodiscard]] constexpr T clamp(T value, T low, T high) {
    if (!(value >= low)) {
        return low;
    }
    return value > high ? high : value;
}

template <typename T>
[[nodiscard]] constexpr T min_value(T a, T b) { return a < b ? a : b; }

template <typename T>
[[nodiscard]] constexpr T max_value(T a, T b) { return a > b ? a : b; }

template <typename T>
[[nodiscard]] constexpr T lerp(T a, T b, f32 t) {
    return a + (b - a) * t;
}

[[nodiscard]] inline bool approx_equal(f32 a, f32 b, f32 epsilon = kEpsilon) {
    return std::fabs(a - b) <= epsilon;
}


// ==== bigint (merged into Math.h) ====

// Bigint: fixed-width multi-word integers in the spirit of the
// engine's TBigInt -- NumBits bits of 32-bit words, least
// significant word first, two's complement when signed, silent
// wraparound on overflow ("use a bigger bit count").
//
// Semantics carried over from the engine version:
//  - Construction from zero (default), an i64, a word array, a
//    byte span (little-endian), or a hex string.
//  - In-place add/subtract/multiply/divide/modulo, shifts,
//    bitwise ops, increment/decrement, comparisons, bit access,
//    integer square root, hex to_string()/parse().
//  - to_int64() truncates to the low 64 bits reinterpreted.
//  - Hex rendering is "0x" plus every word from the highest
//    nonzero word down, eight lowercase hex digits per word.
//
// Documented corrections where the engine version is wrong:
//  - set(i64) sign-extends negative values across all words
//    (the engine only fills the low two words, turning -1 at
//    128 bits into a large positive).
//  - Signed comparisons are straightforward (the engine's
//    >= on two negatives unconditionally returns false).
//  - Signed right shift is arithmetic (the engine zero-fills).
//  - Division/modulo by zero saturate to the dividend instead
//    of looping forever (the engine's bit loop never ends).
//  - Sqrt of a negative yields zero (the engine's bit loop
//    silently degenerates the same way, without saying so).
//  - NumBits must be a multiple of 32 (the engine truncates).
//  - get_bit/set_bit are bounds-safe (0 / ignored out of range).
//  - parse() validates strictly and leaves *this unchanged on
//    failure (the engine checks/crashes); hex digits are
//    case-insensitive with an optional 0x prefix.
//
// Omitted deliberately: the engine's RSA-style key generation,
// byte encryption, and signature helpers that follow the
// integer type in its header -- an application layer, not part
// of the integer. Serialization is likewise left to callers
// via words()/from_words().



namespace bigint {

template <int NumBits, bool Signed = true>
class BigInt {
    static_assert(NumBits >= 64, "bigint::BigInt needs at least 64 bits");
    static_assert(NumBits % 32 == 0, "bigint::BigInt width must be a multiple of 32");

public:
    static constexpr int num_bits = NumBits;
    static constexpr int num_words = NumBits / 32;
    static constexpr bool is_signed = Signed;

    BigInt() noexcept = default;

    // From a 64-bit value, sign-extended when signed and
    // negative (see header note).
    BigInt(i64 value) noexcept { set(value); }

    // Copy the low num_words words (extra words are dropped,
    // missing words zero-filled), little-endian word order.
    explicit BigInt(std::span<const u32> words) noexcept { *this = from_words(words); }

    // Little-endian bytes into the low words; excess truncated.
    explicit BigInt(std::span<const u8> bytes) noexcept { *this = from_bytes(bytes); }

    [[nodiscard]] static BigInt one() noexcept {
        BigInt result;
        result.bits_[0] = 1;
        return result;
    }

    [[nodiscard]] static BigInt from_words(std::span<const u32> words) noexcept {
        BigInt result;
        const usize count = words.size() < static_cast<usize>(num_words)
                                ? words.size()
                                : static_cast<usize>(num_words);
        for (usize i = 0; i < count; ++i) {
            result.bits_[i] = words[i];
        }
        return result;
    }

    [[nodiscard]] static BigInt from_bytes(std::span<const u8> bytes) noexcept {
        BigInt result;
        const usize count = bytes.size() < sizeof(result.bits_)
                                ? bytes.size()
                                : sizeof(result.bits_);
        for (usize i = 0; i < count; ++i) {
            result.bits_[i / 4] |= static_cast<u32>(bytes[i]) << ((i % 4) * 8);
        }
        return result;
    }

    // Parses hex (optional 0x prefix, case-insensitive). At most
    // NumBits/4 digits; nullopt on any invalid input.
    [[nodiscard]] static std::optional<BigInt> from_hex(std::string_view text) noexcept {
        BigInt result;
        if (result.parse(text)) {
            return result;
        }
        return std::nullopt;
    }

    void set(i64 value) noexcept {
        zero();
        const u64 bits = static_cast<u64>(value);
        bits_[0] = static_cast<u32>(bits);
        bits_[1] = static_cast<u32>(bits >> 32);
        if constexpr (Signed) {
            if (value < 0) {
                // Sign-extend into the higher words (the engine
                // leaves them zero; see header note).
                for (int i = 2; i < num_words; ++i) {
                    bits_[static_cast<usize>(i)] = 0xFFFFFFFFu;
                }
            }
        }
    }

    void zero() noexcept { bits_.fill(0); }

    [[nodiscard]] std::span<const u32> words() const noexcept { return bits_; }
    [[nodiscard]] std::span<u32> words() noexcept { return bits_; }

    [[nodiscard]] bool is_zero() const noexcept {
        for (const u32 word : bits_) {
            if (word != 0) {
                return false;
            }
        }
        return true;
    }
    [[nodiscard]] bool is_negative() const noexcept {
        if constexpr (Signed) {
            return (bits_[static_cast<usize>(num_words - 1)] >> 31) != 0;
        } else {
            return false;
        }
    }
    [[nodiscard]] bool is_greater_than_zero() const noexcept {
        return !is_negative() && !is_zero();
    }
    [[nodiscard]] bool is_less_than_zero() const noexcept {
        return is_negative() && !is_zero();
    }
    [[nodiscard]] bool is_first_bit_set() const noexcept { return (bits_[0] & 1u) != 0; }

    // -1 / 0 / +1 (the engine returns +1 for zero; see header).
    [[nodiscard]] int sign() const noexcept {
        if (is_zero()) {
            return 0;
        }
        return is_negative() ? -1 : 1;
    }

    void negate() noexcept {
        for (u32& word : bits_) {
            word = ~word;
        }
        add_words(one());
    }

    void add(const BigInt& other) noexcept { add_words(other); }
    void subtract(const BigInt& other) noexcept {
        BigInt negated = other;
        negated.negate();
        add_words(negated);
    }
    void multiply(const BigInt& other) noexcept { *this = *this * other; }

    // Truncating division with remainder (C++ semantics):
    // quotient truncates toward zero, remainder takes the
    // dividend's sign. Division by zero saturates: *this and
    // remainder both become the original dividend.
    void divide_with_remainder(const BigInt& divisor, BigInt& remainder) noexcept {
        if (divisor.is_zero()) {
            remainder = *this;
            return;
        }
        const bool negative_result = is_negative() != divisor.is_negative();
        BigInt dividend = magnitude();
        BigInt denominator = divisor.magnitude();
        BigInt quotient;
        BigInt rem;
        // Binary long division over magnitudes.
        const int highest = dividend.get_highest_non_zero_bit();
        for (int bit = highest; bit >= 0; --bit) {
            rem.shift_left_by_one();
            if (dividend.get_bit(bit) != 0) {
                rem.set_bit(0, 1);
            }
            if (compare_unsigned(rem, denominator) >= 0) {
                rem.subtract_words(denominator);
                quotient.set_bit(bit, 1);
            }
        }
        if constexpr (Signed) {
            if (negative_result && !quotient.is_zero()) {
                quotient.negate();
            }
            if (is_negative() && !rem.is_zero()) {
                rem.negate();
            }
        }
        remainder = rem;
        *this = quotient;
    }

    void divide(const BigInt& divisor) noexcept {
        BigInt remainder;
        divide_with_remainder(divisor, remainder);
    }

    // Remainder with the dividend's sign (C++ % semantics);
    // modulo by zero saturates to the dividend.
    void modulo(const BigInt& modulus) noexcept {
        if (modulus.is_zero()) {
            return;
        }
        BigInt remainder;
        divide_with_remainder(modulus, remainder);
        *this = remainder;
    }

    // Floor of the square root; zero for negative inputs.
    void sqrt() noexcept {
        if (is_negative()) {
            zero();
            return;
        }
        BigInt number = *this;
        BigInt result;
        BigInt bit = one();
        const int highest = number.get_highest_non_zero_bit();
        bit.shift_left(highest & ~1);
        while (!bit.is_zero()) {
            BigInt trial = result;
            trial.add_words(bit);
            if (compare_unsigned(number, trial) >= 0) {
                number.subtract_words(trial);
                result.shift_right_by_one();
                result.add_words(bit);
            } else {
                result.shift_right_by_one();
            }
            bit.shift_right(2);
        }
        *this = result;
    }

    void shift_left_by_one() noexcept {
        for (int i = num_words - 1; i > 0; --i) {
            const usize idx = static_cast<usize>(i);
            bits_[idx] = (bits_[idx] << 1) | (bits_[idx - 1] >> 31);
        }
        bits_[0] <<= 1;
    }
    void shift_right_by_one() noexcept {
        for (int i = 0; i < num_words - 1; ++i) {
            const usize idx = static_cast<usize>(i);
            bits_[idx] = (bits_[idx] >> 1) | (bits_[idx + 1] << 31);
        }
        if constexpr (Signed) {
            if (is_negative()) {
                bits_[static_cast<usize>(num_words - 1)] |= 0x80000000u;
            } else {
                bits_[static_cast<usize>(num_words - 1)] >>= 1;
            }
        } else {
            bits_[static_cast<usize>(num_words - 1)] >>= 1;
        }
    }

    // Negative counts shift the other way; counts beyond the
    // width zero the result (arithmetic fill when signed right).
    // Returns *this for chaining (the engine's are void).
    BigInt& shift_left(int count) noexcept {
        if (count == 0) {
            return *this;
        }
        if (count < 0) {
            shift_right(-count);
            return *this;
        }
        if (count >= NumBits) {
            zero();
            return *this;
        }
        const int words = count / 32;
        const int bits = count % 32;
        std::array<u32, static_cast<usize>(num_words)> shifted{};
        for (int i = num_words - 1; i >= 0; --i) {
            const usize idx = static_cast<usize>(i);
            u32 value = 0;
            if (i - words >= 0) {
                value = bits_[static_cast<usize>(i - words)] << bits;
                if (bits != 0 && i - words - 1 >= 0) {
                    value |= bits_[static_cast<usize>(i - words - 1)] >> (32 - bits);
                }
            }
            shifted[idx] = value;
        }
        bits_ = shifted;
        return *this;
    }

    BigInt& shift_right(int count) noexcept {
        if (count == 0) {
            return *this;
        }
        if (count < 0) {
            shift_left(-count);
            return *this;
        }
        if (count >= NumBits) {
            if constexpr (Signed) {
                if (is_negative()) {
                    bits_.fill(0xFFFFFFFFu);
                } else {
                    zero();
                }
            } else {
                zero();
            }
            return *this;
        }
        const int words = count / 32;
        const int bits = count % 32;
        const bool negative = is_negative();
        std::array<u32, static_cast<usize>(num_words)> shifted{};
        for (int i = 0; i < num_words; ++i) {
            const usize idx = static_cast<usize>(i);
            u32 value = 0;
            if (i + words < num_words) {
                value = bits_[static_cast<usize>(i + words)] >> bits;
                if (bits != 0 && i + words + 1 < num_words) {
                    value |= bits_[static_cast<usize>(i + words + 1)] << (32 - bits);
                } else if (bits != 0 && negative) {
                    value |= 0xFFFFFFFFu << (32 - bits);
                }
            } else if (negative) {
                value = 0xFFFFFFFFu;
            }
            shifted[idx] = value;
        }
        bits_ = shifted;
        return *this;
    }

    void bitwise_or(const BigInt& other) noexcept {
        for (int i = 0; i < num_words; ++i) {
            bits_[static_cast<usize>(i)] |= other.bits_[static_cast<usize>(i)];
        }
    }
    void bitwise_and(const BigInt& other) noexcept {
        for (int i = 0; i < num_words; ++i) {
            bits_[static_cast<usize>(i)] &= other.bits_[static_cast<usize>(i)];
        }
    }
    void bitwise_xor(const BigInt& other) noexcept {
        for (int i = 0; i < num_words; ++i) {
            bits_[static_cast<usize>(i)] ^= other.bits_[static_cast<usize>(i)];
        }
    }
    void bitwise_not() noexcept {
        for (u32& word : bits_) {
            word = ~word;
        }
    }

    [[nodiscard]] int get_highest_non_zero_word() const noexcept {
        for (int i = num_words - 1; i >= 0; --i) {
            if (bits_[static_cast<usize>(i)] != 0) {
                return i;
            }
        }
        return -1;
    }

    [[nodiscard]] int get_highest_non_zero_bit() const noexcept {
        const int word = get_highest_non_zero_word();
        if (word < 0) {
            return -1;
        }
        u32 value = bits_[static_cast<usize>(word)];
        int bit = 31;
        while (bit > 0 && (value & (1u << bit)) == 0) {
            --bit;
        }
        return word * 32 + bit;
    }

    // Out-of-range reads return 0; writes are ignored.
    [[nodiscard]] int get_bit(int bit_index) const noexcept {
        if (bit_index < 0 || bit_index >= NumBits) {
            return 0;
        }
        const u32 word = bits_[static_cast<usize>(bit_index / 32)];
        return ((word >> (bit_index % 32)) & 1u) != 0 ? 1 : 0;
    }
    void set_bit(int bit_index, int value) noexcept {
        if (bit_index < 0 || bit_index >= NumBits) {
            return;
        }
        u32& word = bits_[static_cast<usize>(bit_index / 32)];
        const u32 mask = 1u << (bit_index % 32);
        if (value != 0) {
            word |= mask;
        } else {
            word &= ~mask;
        }
    }

    [[nodiscard]] bool operator[](int bit_index) const noexcept {
        return get_bit(bit_index) != 0;
    }

    [[nodiscard]] bool is_equal(const BigInt& other) const noexcept {
        return bits_ == other.bits_;
    }
    [[nodiscard]] bool is_less(const BigInt& other) const noexcept {
        return compare(other) < 0;
    }
    [[nodiscard]] bool is_less_or_equal(const BigInt& other) const noexcept {
        return compare(other) <= 0;
    }
    [[nodiscard]] bool is_greater(const BigInt& other) const noexcept {
        return compare(other) > 0;
    }
    [[nodiscard]] bool is_greater_or_equal(const BigInt& other) const noexcept {
        return compare(other) >= 0;
    }

    // Signed ordering (unsigned when Signed == false). Within
    // one sign class the raw word order already matches the
    // signed order (two's complement), so only the sign split
    // needs handling.
    [[nodiscard]] int compare(const BigInt& other) const noexcept {
        if constexpr (Signed) {
            const bool neg = is_negative();
            const bool other_neg = other.is_negative();
            if (neg != other_neg) {
                return neg ? -1 : 1;
            }
        }
        return compare_unsigned(*this, other);
    }

    [[nodiscard]] BigInt operator+(const BigInt& other) const noexcept {
        BigInt result = *this;
        result.add_words(other);
        return result;
    }
    [[nodiscard]] BigInt operator-() const noexcept {
        BigInt result = *this;
        result.negate();
        return result;
    }
    [[nodiscard]] BigInt operator-(const BigInt& other) const noexcept {
        BigInt result = *this;
        result.subtract(other);
        return result;
    }
    [[nodiscard]] BigInt operator*(const BigInt& other) const noexcept {
        BigInt left = *this;
        BigInt right = other;
        if constexpr (Signed) {
            const bool negative = left.is_negative() != right.is_negative();
            left = left.magnitude();
            right = right.magnitude();
            BigInt product = left.multiply_magnitudes(right);
            if (negative && !product.is_zero()) {
                product.negate();
            }
            return product;
        } else {
            return left.multiply_magnitudes(right);
        }
    }
    [[nodiscard]] BigInt operator/(const BigInt& other) const noexcept {
        BigInt result = *this;
        result.divide(other);
        return result;
    }
    [[nodiscard]] BigInt operator%(const BigInt& other) const noexcept {
        BigInt result = *this;
        result.modulo(other);
        return result;
    }
    [[nodiscard]] BigInt operator<<(int count) const noexcept {
        BigInt result = *this;
        result.shift_left(count);
        return result;
    }
    [[nodiscard]] BigInt operator>>(int count) const noexcept {
        BigInt result = *this;
        result.shift_right(count);
        return result;
    }
    [[nodiscard]] BigInt operator&(const BigInt& other) const noexcept {
        BigInt result = *this;
        result.bitwise_and(other);
        return result;
    }
    [[nodiscard]] BigInt operator|(const BigInt& other) const noexcept {
        BigInt result = *this;
        result.bitwise_or(other);
        return result;
    }
    [[nodiscard]] BigInt operator^(const BigInt& other) const noexcept {
        BigInt result = *this;
        result.bitwise_xor(other);
        return result;
    }
    [[nodiscard]] BigInt operator~() const noexcept {
        BigInt result = *this;
        result.bitwise_not();
        return result;
    }

    BigInt& operator+=(const BigInt& other) noexcept {
        add_words(other);
        return *this;
    }
    BigInt& operator-=(const BigInt& other) noexcept {
        subtract(other);
        return *this;
    }
    BigInt& operator*=(const BigInt& other) noexcept {
        *this = *this * other;
        return *this;
    }
    BigInt& operator/=(const BigInt& other) noexcept {
        divide(other);
        return *this;
    }
    BigInt& operator%=(const BigInt& other) noexcept {
        modulo(other);
        return *this;
    }
    BigInt& operator<<=(int count) noexcept {
        shift_left(count);
        return *this;
    }
    BigInt& operator>>=(int count) noexcept {
        shift_right(count);
        return *this;
    }
    BigInt& operator&=(const BigInt& other) noexcept {
        bitwise_and(other);
        return *this;
    }
    BigInt& operator|=(const BigInt& other) noexcept {
        bitwise_or(other);
        return *this;
    }
    BigInt& operator^=(const BigInt& other) noexcept {
        bitwise_xor(other);
        return *this;
    }

    BigInt& operator++() noexcept {
        add_words(one());
        return *this;
    }
    BigInt operator++(int) noexcept {
        BigInt copy = *this;
        ++(*this);
        return copy;
    }
    BigInt& operator--() noexcept {
        subtract(one());
        return *this;
    }
    BigInt operator--(int) noexcept {
        BigInt copy = *this;
        --(*this);
        return copy;
    }

    BigInt& operator=(i64 other) noexcept {
        set(other);
        return *this;
    }

    [[nodiscard]] bool operator==(const BigInt& other) const noexcept {
        return is_equal(other);
    }
    [[nodiscard]] bool operator!=(const BigInt& other) const noexcept {
        return !is_equal(other);
    }
    [[nodiscard]] bool operator<(const BigInt& other) const noexcept { return is_less(other); }
    [[nodiscard]] bool operator<=(const BigInt& other) const noexcept {
        return is_less_or_equal(other);
    }
    [[nodiscard]] bool operator>(const BigInt& other) const noexcept {
        return is_greater(other);
    }
    [[nodiscard]] bool operator>=(const BigInt& other) const noexcept {
        return is_greater_or_equal(other);
    }

    // Low 64 bits reinterpreted as i64 (truncating, engine parity).
    [[nodiscard]] i64 to_int64() const noexcept {
        const u64 low = static_cast<u64>(bits_[0]) |
                        (static_cast<u64>(bits_[1]) << 32);
        return static_cast<i64>(low);
    }

    // "0x" plus words from the highest nonzero word down,
    // eight lowercase hex digits each ("%08x" per word).
    [[nodiscard]] std::string to_string() const {
        std::string text = "0x";
        int word_index = get_highest_non_zero_word();
        if (word_index < 0) {
            word_index = 0;
        }
        char buffer[16];
        for (int i = word_index; i >= 0; --i) {
            std::snprintf(buffer, sizeof(buffer), "%08x",
                          bits_[static_cast<usize>(i)]);
            text += buffer;
        }
        return text;
    }

    // Parses hex with optional 0x prefix. Returns false (and
    // leaves *this unchanged) on empty input, more than
    // NumBits/4 digits, or a non-hex digit.
    bool parse(std::string_view text) noexcept {
        std::string_view digits = text;
        if (digits.size() >= 2 && digits[0] == '0' &&
            (digits[1] == 'x' || digits[1] == 'X')) {
            digits = digits.substr(2);
        }
        if (digits.empty() || digits.size() > static_cast<usize>(NumBits / 4)) {
            return false;
        }
        BigInt result;
        for (usize pos = 0; pos < digits.size(); ++pos) {
            const char c = digits[pos];
            int value = 0;
            if (c >= '0' && c <= '9') {
                value = c - '0';
            } else if (c >= 'a' && c <= 'f') {
                value = c - 'a' + 10;
            } else if (c >= 'A' && c <= 'F') {
                value = c - 'A' + 10;
            } else {
                return false;
            }
            const int from_right = static_cast<int>(digits.size() - 1 - pos);
            const int word = from_right / 8;
            const int shift = (from_right % 8) * 4;
            result.bits_[static_cast<usize>(word)] |=
                static_cast<u32>(value) << shift;
        }
        *this = result;
        return true;
    }

private:
    void add_words(const BigInt& other) noexcept {
        u64 carry = 0;
        for (int i = 0; i < num_words; ++i) {
            const usize idx = static_cast<usize>(i);
            const u64 sum = static_cast<u64>(bits_[idx]) + other.bits_[idx] + carry;
            bits_[idx] = static_cast<u32>(sum);
            carry = sum >> 32;
        }
    }
    void subtract_words(const BigInt& other) noexcept {
        u64 borrow = 0;
        for (int i = 0; i < num_words; ++i) {
            const usize idx = static_cast<usize>(i);
            const u64 sub = static_cast<u64>(other.bits_[idx]) + borrow;
            const u64 current = bits_[idx];
            bits_[idx] = static_cast<u32>(current - sub);
            borrow = current < sub ? 1 : 0;
        }
    }

    [[nodiscard]] BigInt magnitude() const noexcept {
        BigInt copy = *this;
        if (copy.is_negative()) {
            copy.negate();
        }
        return copy;
    }

    [[nodiscard]] BigInt multiply_magnitudes(const BigInt& other) const noexcept {
        std::array<u32, static_cast<usize>(num_words * 2)> wide{};
        const int words_a = get_highest_non_zero_word() + 1;
        const int words_b = other.get_highest_non_zero_word() + 1;
        for (int i = 0; i < words_a; ++i) {
            u64 carry = 0;
            for (int j = 0; j < words_b; ++j) {
                const usize idx = static_cast<usize>(i + j);
                const u64 product = static_cast<u64>(wide[idx]) + carry +
                                    static_cast<u64>(bits_[static_cast<usize>(i)]) *
                                        other.bits_[static_cast<usize>(j)];
                wide[idx] = static_cast<u32>(product);
                carry = product >> 32;
            }
            wide[static_cast<usize>(i + words_b)] += static_cast<u32>(carry);
        }
        BigInt result;
        for (int i = 0; i < num_words; ++i) {
            result.bits_[static_cast<usize>(i)] = wide[static_cast<usize>(i)];
        }
        return result;
    }

    [[nodiscard]] static int compare_unsigned(const BigInt& a, const BigInt& b) noexcept {
        for (int i = num_words - 1; i >= 0; --i) {
            const usize idx = static_cast<usize>(i);
            if (a.bits_[idx] != b.bits_[idx]) {
                return a.bits_[idx] < b.bits_[idx] ? -1 : 1;
            }
        }
        return 0;
    }

    std::array<u32, static_cast<usize>(num_words)> bits_{};
};

} // namespace whale::bigint


// ==== int128 (merged into Math.h) ====

// Int128: an unsigned 128-bit integer over two 64-bit limbs, in
// the spirit of the engine's FUInt128. All arithmetic wraps
// modulo 2^128 (two's complement bit patterns; signed use is
// the caller's reinterpretation).
//
// Semantics carried over from the engine version:
//  - Construction from nothing (zero), one u64, a (hi, lo) u64
//    pair, or four u32 quad parts (most significant first).
//  - Quad-part access (32-bit limbs 0=least significant..3).
//  - add/subtract/multiply/divide by a single u32, implemented
//    limb-wise with u64 intermediates; divide also yields the
//    remainder.
//  - Comparisons are lexicographic on (hi, lo).
//
// Own additions, documented:
//  - Full 128x128 arithmetic (+, -, *, /, %, unary -, ++/--,
//    shifts, bitwise ops) -- the engine only offers u32 ops.
//  - hi()/lo() accessors, to_u64() truncation and
//    to_u64_checked() (the engine's implicit conversion asserts
//    hi == 0 instead), decimal to_string()/from_string().
//  - Fail-safe edges instead of the engine's checks: quad
//    access out of range returns nullopt/false, division or
//    modulo by zero returns the dividend unchanged (remainder
//    out-parameter untouched for divide_u32), shifts by >= 128
//    yield zero.



namespace int128 {

class UInt128 {
public:
    UInt128() noexcept = default;
    explicit UInt128(u64 low) noexcept : lo_(low) {}
    UInt128(u64 hi, u64 lo) noexcept : hi_(hi), lo_(lo) {}
    UInt128(u32 part3, u32 part2, u32 part1, u32 part0) noexcept
        : hi_((static_cast<u64>(part3) << 32) | part2),
          lo_((static_cast<u64>(part1) << 32) | part0) {}

    [[nodiscard]] static constexpr UInt128 max() noexcept {
        return UInt128{0xFFFFFFFFFFFFFFFFull, 0xFFFFFFFFFFFFFFFFull};
    }

    [[nodiscard]] u64 hi() const noexcept { return hi_; }
    [[nodiscard]] u64 lo() const noexcept { return lo_; }

    void set(u64 hi, u64 lo) noexcept {
        hi_ = hi;
        lo_ = lo;
    }
    void set_zero() noexcept {
        hi_ = 0;
        lo_ = 0;
    }

    // Quad parts: 0 = least significant 32 bits .. 3 = most.
    [[nodiscard]] std::optional<u32> get_quad_part(u32 part) const noexcept {
        switch (part) {
            case 0: return static_cast<u32>(lo_);
            case 1: return static_cast<u32>(lo_ >> 32);
            case 2: return static_cast<u32>(hi_);
            case 3: return static_cast<u32>(hi_ >> 32);
            default: return std::nullopt;
        }
    }
    bool set_quad_part(u32 part, u32 value) noexcept {
        switch (part) {
            case 0: lo_ = (lo_ & 0xFFFFFFFF00000000ull) | value; return true;
            case 1: lo_ = (lo_ & 0x00000000FFFFFFFFull) | (static_cast<u64>(value) << 32); return true;
            case 2: hi_ = (hi_ & 0xFFFFFFFF00000000ull) | value; return true;
            case 3: hi_ = (hi_ & 0x00000000FFFFFFFFull) | (static_cast<u64>(value) << 32); return true;
            default: return false;
        }
    }

    [[nodiscard]] bool is_zero() const noexcept { return (hi_ | lo_) == 0; }
    [[nodiscard]] bool is_nonzero() const noexcept { return !is_zero(); }

    // Engine-parity narrowing: false when the value exceeds u64
    // instead of asserting (hi == 0) like the implicit cast.
    [[nodiscard]] std::optional<u64> to_u64_checked() const noexcept {
        return hi_ == 0 ? std::optional<u64>{lo_} : std::nullopt;
    }
    // Truncating narrowing to the low 64 bits.
    [[nodiscard]] u64 to_u64() const noexcept { return lo_; }

    // --- engine-parity u32 operations -------------------------------
    [[nodiscard]] UInt128 add_u32(u32 value) const noexcept {
        UInt128 result = *this;
        result += value;
        return result;
    }
    [[nodiscard]] UInt128 sub_u32(u32 value) const noexcept {
        UInt128 result = *this;
        result -= value;
        return result;
    }
    [[nodiscard]] UInt128 multiply_u32(u32 multiplier) const noexcept {
        UInt128 result = *this;
        result *= multiplier;
        return result;
    }
    // Divisor 0: quotient is *this unchanged, remainder untouched.
    [[nodiscard]] UInt128 divide_u32(u32 divisor, u32& remainder) const noexcept {
        if (divisor == 0) {
            return *this;
        }
        u64 rem = 0;
        const std::array<u32, 4> parts = quads();
        std::array<u32, 4> quotient{};
        for (int i = 3; i >= 0; --i) {
            const u64 dividend = (rem << 32) | parts[static_cast<usize>(i)];
            quotient[static_cast<usize>(i)] = static_cast<u32>(dividend / divisor);
            rem = dividend % divisor;
        }
        remainder = static_cast<u32>(rem);
        return from_quads(quotient);
    }

    // --- full 128-bit arithmetic (own additions) --------------------
    UInt128& operator+=(u32 value) noexcept {
        u64 carry = value;
        const std::array<u32, 4> parts = quads();
        std::array<u32, 4> out{};
        for (usize i = 0; i < 4; ++i) {
            const u64 sum = static_cast<u64>(parts[i]) + carry;
            out[i] = static_cast<u32>(sum);
            carry = sum >> 32;
        }
        *this = from_quads(out);
        return *this;
    }
    UInt128& operator-=(u32 value) noexcept {
        return *this -= UInt128{static_cast<u64>(value)};
    }
    UInt128& operator*=(u32 multiplier) noexcept {
        u64 carry = 0;
        const std::array<u32, 4> parts = quads();
        std::array<u32, 4> out{};
        for (usize i = 0; i < 4; ++i) {
            const u64 product =
                static_cast<u64>(parts[i]) * multiplier + carry;
            out[i] = static_cast<u32>(product);
            carry = product >> 32;
        }
        *this = from_quads(out);
        return *this;
    }
    UInt128& operator/=(u32 divisor) noexcept {
        u32 ignored = 0;
        *this = divide_u32(divisor, ignored);
        return *this;
    }
    UInt128& operator%=(u32 divisor) noexcept {
        u32 remainder = 0;
        (void)divide_u32(divisor, remainder);
        if (divisor != 0) {
            *this = UInt128{remainder};
        }
        return *this;
    }

    UInt128& operator+=(const UInt128& other) noexcept {
        u64 carry = 0;
        const std::array<u32, 4> a = quads();
        const std::array<u32, 4> b = other.quads();
        std::array<u32, 4> out{};
        for (usize i = 0; i < 4; ++i) {
            const u64 sum = static_cast<u64>(a[i]) + b[i] + carry;
            out[i] = static_cast<u32>(sum);
            carry = sum >> 32;
        }
        *this = from_quads(out);
        return *this;
    }
    UInt128& operator-=(const UInt128& other) noexcept {
        *this += ~other + UInt128{1};
        return *this;
    }
    UInt128& operator*=(const UInt128& other) noexcept {
        *this = *this * other;
        return *this;
    }
    UInt128& operator/=(const UInt128& other) noexcept {
        *this = divide(other).first;
        return *this;
    }
    UInt128& operator%=(const UInt128& other) noexcept {
        *this = divide(other).second;
        return *this;
    }

    [[nodiscard]] UInt128 operator+(const UInt128& other) const noexcept {
        UInt128 result = *this;
        result += other;
        return result;
    }
    [[nodiscard]] UInt128 operator-(const UInt128& other) const noexcept {
        UInt128 result = *this;
        result -= other;
        return result;
    }
    [[nodiscard]] UInt128 operator*(const UInt128& other) const noexcept {
        const std::array<u32, 4> a = quads();
        const std::array<u32, 4> b = other.quads();
        std::array<u32, 4> out{};
        for (usize i = 0; i < 4; ++i) {
            u64 carry = 0;
            for (usize j = 0; j < 4 - i; ++j) {
                const u64 product = static_cast<u64>(a[i]) * b[j] +
                                    out[i + j] + carry;
                out[i + j] = static_cast<u32>(product);
                carry = product >> 32;
            }
        }
        return from_quads(out);
    }
    [[nodiscard]] UInt128 operator/(const UInt128& other) const noexcept {
        return divide(other).first;
    }
    [[nodiscard]] UInt128 operator%(const UInt128& other) const noexcept {
        return divide(other).second;
    }

    [[nodiscard]] UInt128 operator-() const noexcept { return ~*this + UInt128{1}; }

    [[nodiscard]] UInt128 operator~() const noexcept { return UInt128{~hi_, ~lo_}; }
    [[nodiscard]] UInt128 operator&(const UInt128& other) const noexcept {
        return UInt128{hi_ & other.hi_, lo_ & other.lo_};
    }
    [[nodiscard]] UInt128 operator|(const UInt128& other) const noexcept {
        return UInt128{hi_ | other.hi_, lo_ | other.lo_};
    }
    [[nodiscard]] UInt128 operator^(const UInt128& other) const noexcept {
        return UInt128{hi_ ^ other.hi_, lo_ ^ other.lo_};
    }
    UInt128& operator&=(const UInt128& other) noexcept {
        hi_ &= other.hi_;
        lo_ &= other.lo_;
        return *this;
    }
    UInt128& operator|=(const UInt128& other) noexcept {
        hi_ |= other.hi_;
        lo_ |= other.lo_;
        return *this;
    }
    UInt128& operator^=(const UInt128& other) noexcept {
        hi_ ^= other.hi_;
        lo_ ^= other.lo_;
        return *this;
    }

    [[nodiscard]] UInt128 operator<<(u32 shift) const noexcept {
        if (shift >= 128) {
            return UInt128{};
        }
        if (shift == 0) {
            return *this;
        }
        const usize words = shift / 32;
        const u32 bits = shift % 32;
        std::array<u32, 4> parts = quads();
        std::array<u32, 4> out{};
        for (usize i = 0; i < 4; ++i) {
            u32 low = 0;
            if (i >= words) {
                low = parts[i - words];
            }
            u32 high = 0;
            if (bits != 0 && i > words && i - words - 1 < 4) {
                high = parts[i - words - 1] >> (32 - bits);
            }
            out[i] = static_cast<u32>(low << bits) | high;
            if (bits == 0) {
                out[i] = low;
            }
        }
        return from_quads(out);
    }
    [[nodiscard]] UInt128 operator>>(u32 shift) const noexcept {
        if (shift >= 128) {
            return UInt128{};
        }
        if (shift == 0) {
            return *this;
        }
        const usize words = shift / 32;
        const u32 bits = shift % 32;
        const std::array<u32, 4> parts = quads();
        std::array<u32, 4> out{};
        for (usize i = 0; i < 4; ++i) {
            u32 low = 0;
            if (i + words < 4) {
                low = parts[i + words] >> bits;
            }
            u32 high = 0;
            if (bits != 0 && i + words + 1 < 4) {
                high = parts[i + words + 1] << (32 - bits);
            }
            out[i] = low | high;
        }
        return from_quads(out);
    }

    UInt128& operator++() noexcept {
        *this += UInt128{1};
        return *this;
    }
    UInt128 operator++(int) noexcept {
        UInt128 copy = *this;
        ++(*this);
        return copy;
    }
    UInt128& operator--() noexcept {
        *this -= UInt128{1};
        return *this;
    }
    UInt128 operator--(int) noexcept {
        UInt128 copy = *this;
        --(*this);
        return copy;
    }

    // Division by zero is saturated: quotient and remainder both
    // come back as *this (documented Whale guard).
    [[nodiscard]] std::pair<UInt128, UInt128> divide(const UInt128& other) const noexcept {
        if (other.is_zero()) {
            return {*this, *this};
        }
        UInt128 quotient{};
        UInt128 remainder{};
        for (int bit = 127; bit >= 0; --bit) {
            remainder = remainder << 1;
            if (bit_at(static_cast<u32>(bit))) {
                remainder.set_quad_part(0, remainder.get_quad_part(0).value_or(0) | 1u);
            }
            if (remainder >= other) {
                remainder -= other;
                quotient.set_bit(static_cast<u32>(bit));
            }
        }
        return {quotient, remainder};
    }

    [[nodiscard]] bool bit_at(u32 bit) const noexcept {
        if (bit >= 128) {
            return false;
        }
        const std::optional<u32> part = get_quad_part(bit / 32);
        return part.has_value() && (((*part) >> (bit % 32)) & 1u) != 0;
    }
    void set_bit(u32 bit) noexcept {
        if (bit >= 128) {
            return;
        }
        const u32 part = bit / 32;
        const std::optional<u32> current = get_quad_part(part);
        if (current.has_value()) {
            (void)set_quad_part(part, *current | (1u << (bit % 32)));
        }
    }

    // Decimal rendering (own addition; the engine prints limbs).
    [[nodiscard]] std::string to_string() const {
        if (is_zero()) {
            return "0";
        }
        UInt128 remaining = *this;
        std::string digits;
        while (!remaining.is_zero()) {
            u32 remainder = 0;
            remaining = remaining.divide_u32(1000000000u, remainder);
            char chunk[16];
            if (remaining.is_zero()) {
                std::snprintf(chunk, sizeof(chunk), "%u", remainder);
            } else {
                std::snprintf(chunk, sizeof(chunk), "%09u", remainder);
            }
            digits = std::string{chunk} + digits;
        }
        return digits;
    }

    // Parses a decimal string; nullopt on empty input, any
    // non-digit, or a value above 2^128 - 1.
    [[nodiscard]] static std::optional<UInt128> from_string(const std::string& text) noexcept {
        if (text.empty()) {
            return std::nullopt;
        }
        UInt128 result{};
        u32 ignored_remainder = 0;
        const UInt128 limit = max().divide_u32(10u, ignored_remainder);
        for (const char c : text) {
            if (c < '0' || c > '9') {
                return std::nullopt;
            }
            const u32 digit = static_cast<u32>(c - '0');
            if (result > limit) {
                return std::nullopt;
            }
            result *= 10u;
            if (result > max() - UInt128{digit}) {
                return std::nullopt;
            }
            result += digit;
        }
        return result;
    }

    friend auto operator<=>(const UInt128&, const UInt128&) noexcept = default;
    friend bool operator==(const UInt128&, const UInt128&) noexcept = default;

private:
    [[nodiscard]] std::array<u32, 4> quads() const noexcept {
        return {static_cast<u32>(lo_), static_cast<u32>(lo_ >> 32),
                static_cast<u32>(hi_), static_cast<u32>(hi_ >> 32)};
    }
    [[nodiscard]] static UInt128 from_quads(const std::array<u32, 4>& parts) noexcept {
        return UInt128{parts[3], parts[2], parts[1], parts[0]};
    }
    u64 hi_ = 0;
    u64 lo_ = 0;
};

} // namespace whale::int128


// ==== guarded (merged into Math.h) ====

// Guarded: overflow- and error-checked integers in the spirit
// of the engine's TGuardedInt, for arithmetic on untrusted data
// (imported sizes, offsets, counts). A guarded value is either
// valid and holds an IntType, or invalid. The default state is
// invalid; converting from a raw integer is valid exactly when
// the value fits IntType. Every operation on invalid operands
// -- and every overflow, division by zero, MinValue / -1, or
// bad shift -- produces an invalid result, so a whole
// computation can be written straight-line and checked once at
// the end:
//
//   GuardedInt<i64> bytes = GuardedInt<i64>(width) * height * bpp;
//   if (!bytes.is_valid()) { report_error(); }
//
// Semantics carried over from the engine version:
//  - Equality: distinct valid flags never compare equal; two
//    invalids compare equal; valids compare by value.
//  - No raw ordered comparisons (validity ambiguity): use the
//    valid_and_* / invalid_or_* families instead.
//  - Shifts are invalid for negative amounts or amounts >= the
//    type width; signed left shift must keep the result in
//    range. Right shift is arithmetic for signed types.
//  - Mixed guarded/raw arithmetic and compound assignment in
//    both operand orders, exactly like the base operators.
//
// Own deviations, documented:
//  - Checks are computed in __int128 (signed/unsigned by
//    IntType) and range-checked, instead of the engine's
//    platform overflow helpers; results are identical.
//  - get_checked() does not assert-crash on invalid values; it
//    returns the default like get() (fail-safe house style).
//  - bool is excluded (integral but not a numeric payload).



namespace guarded {

template <typename IntType>
class GuardedInt {
    static_assert(std::is_integral_v<IntType> && !std::is_same_v<IntType, bool>,
                  "guarded::GuardedInt requires a non-bool integral type");

    static constexpr IntType kMin = std::numeric_limits<IntType>::min();
    static constexpr IntType kMax = std::numeric_limits<IntType>::max();
    static constexpr int kNumBits = static_cast<int>(sizeof(IntType) * 8);

    using WideSigned = __int128;
    using WideUnsigned = unsigned __int128;

public:
    using value_type = IntType;

    GuardedInt() noexcept = default;

    // Valid iff the source value fits IntType exactly.
    template <typename Source>
        requires std::is_integral_v<Source>
    explicit GuardedInt(Source source) noexcept {
        init_from_source(source);
    }

    [[nodiscard]] bool is_valid() const noexcept { return valid_; }

    // The stored value when valid, otherwise the default.
    [[nodiscard]] IntType get(IntType fallback) const noexcept {
        return valid_ ? value_ : fallback;
    }

    // Like get(), kept under the engine's name; Whale returns the
    // default on invalid instead of asserting (see header).
    [[nodiscard]] IntType get_checked(IntType fallback = 0) const noexcept {
        return get(fallback);
    }

    friend bool operator==(const GuardedInt& a, const GuardedInt& b) noexcept {
        if (a.valid_ != b.valid_) {
            return false;
        }
        return !a.valid_ || a.value_ == b.value_;
    }
    friend bool operator!=(const GuardedInt& a, const GuardedInt& b) noexcept {
        return !(a == b);
    }

    [[nodiscard]] bool comparison_valid(const GuardedInt& other) const noexcept {
        return valid_ && other.valid_;
    }

    template <typename Source>
        requires std::is_integral_v<Source>
    [[nodiscard]] bool valid_and_less_than(Source other) const noexcept {
        const GuardedInt checked_other{other};
        return comparison_valid(checked_other) && value_ < checked_other.value_;
    }
    template <typename Source>
        requires std::is_integral_v<Source>
    [[nodiscard]] bool valid_and_less_or_equal(Source other) const noexcept {
        const GuardedInt checked_other{other};
        return comparison_valid(checked_other) && value_ <= checked_other.value_;
    }
    template <typename Source>
        requires std::is_integral_v<Source>
    [[nodiscard]] bool valid_and_greater_than(Source other) const noexcept {
        const GuardedInt checked_other{other};
        return comparison_valid(checked_other) && value_ > checked_other.value_;
    }
    template <typename Source>
        requires std::is_integral_v<Source>
    [[nodiscard]] bool valid_and_greater_or_equal(Source other) const noexcept {
        const GuardedInt checked_other{other};
        return comparison_valid(checked_other) && value_ >= checked_other.value_;
    }
    template <typename Source>
        requires std::is_integral_v<Source>
    [[nodiscard]] bool invalid_or_less_than(Source other) const noexcept {
        const GuardedInt checked_other{other};
        return !comparison_valid(checked_other) || value_ < checked_other.value_;
    }
    template <typename Source>
        requires std::is_integral_v<Source>
    [[nodiscard]] bool invalid_or_less_or_equal(Source other) const noexcept {
        const GuardedInt checked_other{other};
        return !comparison_valid(checked_other) || value_ <= checked_other.value_;
    }
    template <typename Source>
        requires std::is_integral_v<Source>
    [[nodiscard]] bool invalid_or_greater_than(Source other) const noexcept {
        const GuardedInt checked_other{other};
        return !comparison_valid(checked_other) || value_ > checked_other.value_;
    }
    template <typename Source>
        requires std::is_integral_v<Source>
    [[nodiscard]] bool invalid_or_greater_or_equal(Source other) const noexcept {
        const GuardedInt checked_other{other};
        return !comparison_valid(checked_other) || value_ >= checked_other.value_;
    }

    [[nodiscard]] GuardedInt operator-() const noexcept {
        if (!valid_) {
            return {};
        }
        if constexpr (std::is_signed_v<IntType>) {
            return value_ > kMin ? GuardedInt{static_cast<IntType>(-value_)} : GuardedInt{};
        } else {
            return value_ == 0 ? GuardedInt{IntType{0}} : GuardedInt{};
        }
    }

    [[nodiscard]] GuardedInt operator+(const GuardedInt& other) const noexcept {
        if (!valid_ || !other.valid_) {
            return {};
        }
        if constexpr (std::is_signed_v<IntType>) {
            return from_wide_signed(static_cast<WideSigned>(value_) + other.value_);
        } else {
            return from_wide_unsigned(static_cast<WideUnsigned>(value_) + other.value_);
        }
    }
    [[nodiscard]] GuardedInt operator-(const GuardedInt& other) const noexcept {
        if (!valid_ || !other.valid_) {
            return {};
        }
        if constexpr (std::is_signed_v<IntType>) {
            return from_wide_signed(static_cast<WideSigned>(value_) - other.value_);
        } else {
            return value_ >= other.value_
                       ? from_wide_unsigned(static_cast<WideUnsigned>(value_) - other.value_)
                       : GuardedInt{};
        }
    }
    [[nodiscard]] GuardedInt operator*(const GuardedInt& other) const noexcept {
        if (!valid_ || !other.valid_) {
            return {};
        }
        if constexpr (std::is_signed_v<IntType>) {
            return from_wide_signed(static_cast<WideSigned>(value_) * other.value_);
        } else {
            return from_wide_unsigned(static_cast<WideUnsigned>(value_) * other.value_);
        }
    }
    [[nodiscard]] GuardedInt operator/(const GuardedInt& other) const noexcept {
        if (!valid_ || !other.valid_ || other.value_ == 0 ||
            (std::is_signed_v<IntType> && value_ == kMin && other.value_ == -1)) {
            return {};
        }
        return GuardedInt{static_cast<IntType>(value_ / other.value_)};
    }
    [[nodiscard]] GuardedInt operator%(const GuardedInt& other) const noexcept {
        if (!valid_ || !other.valid_ || other.value_ == 0 ||
            (std::is_signed_v<IntType> && value_ == kMin && other.value_ == -1)) {
            return {};
        }
        return GuardedInt{static_cast<IntType>(value_ % other.value_)};
    }
    [[nodiscard]] GuardedInt operator<<(const GuardedInt& other) const noexcept {
        if (!valid_ || !other.valid_ || !shift_amount_valid(other.value_)) {
            return {};
        }
        const int shift = static_cast<int>(other.value_);
        if constexpr (std::is_signed_v<IntType>) {
            return from_wide_signed(static_cast<WideSigned>(value_) << shift);
        } else {
            return from_wide_unsigned(static_cast<WideUnsigned>(value_) << shift);
        }
    }
    [[nodiscard]] GuardedInt operator>>(const GuardedInt& other) const noexcept {
        if (!valid_ || !other.valid_ || !shift_amount_valid(other.value_)) {
            return {};
        }
        return GuardedInt{static_cast<IntType>(value_ >> static_cast<int>(other.value_))};
    }

    [[nodiscard]] GuardedInt absolute() const noexcept {
        if (!valid_) {
            return {};
        }
        if constexpr (std::is_signed_v<IntType>) {
            return value_ < 0 ? -*this : *this;
        } else {
            return *this;
        }
    }

    // Mixed raw-operand forms (both sides) and compound assigns.
    GuardedInt operator+(IntType raw) const noexcept { return *this + GuardedInt{raw}; }
    GuardedInt operator-(IntType raw) const noexcept { return *this - GuardedInt{raw}; }
    GuardedInt operator*(IntType raw) const noexcept { return *this * GuardedInt{raw}; }
    GuardedInt operator/(IntType raw) const noexcept { return *this / GuardedInt{raw}; }
    GuardedInt operator%(IntType raw) const noexcept { return *this % GuardedInt{raw}; }
    GuardedInt operator<<(IntType raw) const noexcept { return *this << GuardedInt{raw}; }
    GuardedInt operator>>(IntType raw) const noexcept { return *this >> GuardedInt{raw}; }

    GuardedInt& operator+=(const GuardedInt& other) noexcept { return *this = *this + other; }
    GuardedInt& operator+=(IntType raw) noexcept { return *this = *this + GuardedInt{raw}; }
    GuardedInt& operator-=(const GuardedInt& other) noexcept { return *this = *this - other; }
    GuardedInt& operator-=(IntType raw) noexcept { return *this = *this - GuardedInt{raw}; }
    GuardedInt& operator*=(const GuardedInt& other) noexcept { return *this = *this * other; }
    GuardedInt& operator*=(IntType raw) noexcept { return *this = *this * GuardedInt{raw}; }
    GuardedInt& operator/=(const GuardedInt& other) noexcept { return *this = *this / other; }
    GuardedInt& operator/=(IntType raw) noexcept { return *this = *this / GuardedInt{raw}; }
    GuardedInt& operator%=(const GuardedInt& other) noexcept { return *this = *this % other; }
    GuardedInt& operator%=(IntType raw) noexcept { return *this = *this % GuardedInt{raw}; }
    GuardedInt& operator<<=(const GuardedInt& other) noexcept { return *this = *this << other; }
    GuardedInt& operator<<=(IntType raw) noexcept { return *this = *this << GuardedInt{raw}; }
    GuardedInt& operator>>=(const GuardedInt& other) noexcept { return *this = *this >> other; }
    GuardedInt& operator>>=(IntType raw) noexcept { return *this = *this >> GuardedInt{raw}; }

private:
    template <typename Source>
    void init_from_source(Source source) noexcept {
        if constexpr (std::is_signed_v<Source>) {
            const WideSigned wide = static_cast<WideSigned>(source);
            if (wide >= static_cast<WideSigned>(kMin) &&
                wide <= static_cast<WideSigned>(kMax)) {
                value_ = static_cast<IntType>(source);
                valid_ = true;
            }
        } else {
            const WideUnsigned wide = static_cast<WideUnsigned>(source);
            if (wide <= static_cast<WideUnsigned>(kMax)) {
                value_ = static_cast<IntType>(source);
                valid_ = true;
            }
        }
    }

    [[nodiscard]] static GuardedInt from_wide_signed(WideSigned wide) noexcept {
        GuardedInt result;
        if (wide >= static_cast<WideSigned>(kMin) &&
            wide <= static_cast<WideSigned>(kMax)) {
            result.value_ = static_cast<IntType>(wide);
            result.valid_ = true;
        }
        return result;
    }

    [[nodiscard]] static GuardedInt from_wide_unsigned(WideUnsigned wide) noexcept {
        GuardedInt result;
        if (wide <= static_cast<WideUnsigned>(kMax)) {
            result.value_ = static_cast<IntType>(wide);
            result.valid_ = true;
        }
        return result;
    }

    [[nodiscard]] static bool shift_amount_valid(IntType amount) noexcept {
        if constexpr (std::is_signed_v<IntType>) {
            return amount >= 0 && amount < kNumBits;
        } else {
            return amount < static_cast<IntType>(kNumBits);
        }
    }

    IntType value_{};
    bool valid_ = false;
};

// Free mixed forms with the raw operand on the left.
template <typename IntType>
[[nodiscard]] GuardedInt<IntType> operator+(IntType raw, const GuardedInt<IntType>& guarded) {
    return guarded + raw;
}
template <typename IntType>
[[nodiscard]] GuardedInt<IntType> operator-(IntType raw, const GuardedInt<IntType>& guarded) {
    return GuardedInt<IntType>{raw} - guarded;
}
template <typename IntType>
[[nodiscard]] GuardedInt<IntType> operator*(IntType raw, const GuardedInt<IntType>& guarded) {
    return guarded * raw;
}
template <typename IntType>
[[nodiscard]] GuardedInt<IntType> operator/(IntType raw, const GuardedInt<IntType>& guarded) {
    return GuardedInt<IntType>{raw} / guarded;
}
template <typename IntType>
[[nodiscard]] GuardedInt<IntType> operator%(IntType raw, const GuardedInt<IntType>& guarded) {
    return GuardedInt<IntType>{raw} % guarded;
}
template <typename IntType>
[[nodiscard]] GuardedInt<IntType> operator<<(IntType raw, const GuardedInt<IntType>& guarded) {
    return GuardedInt<IntType>{raw} << guarded;
}
template <typename IntType>
[[nodiscard]] GuardedInt<IntType> operator>>(IntType raw, const GuardedInt<IntType>& guarded) {
    return GuardedInt<IntType>{raw} >> guarded;
}

using GuardedInt32 = GuardedInt<i32>;
using GuardedInt64 = GuardedInt<i64>;

} // namespace whale::guarded


// ==== half (merged into Math.h) ====

// Half: IEEE 754 binary16 (half precision) bit conversions.
//
// float_to_half_bits rounds to nearest even, flushes overflow to
// infinity at the 65520 tie point, preserves infinities and NaNs
// (quieted), and keeps signed zero. half_to_float_bits is exact.
// clamp_finite / clamp_nonnegative_finite map infinities to the largest
// finite half (sign preserved) and NaNs to zero — the same hygiene the
// engine's half type applies before data reaches shaders that cannot
// digest non-finite values.


namespace half {

[[nodiscard]] u16 float_to_half_bits(f32 value);
[[nodiscard]] f32 half_to_float_bits(u16 bits);

struct Half {
    u16 bits = 0;

    [[nodiscard]] static Half from_float(f32 value);
    [[nodiscard]] f32 to_float() const { return half_to_float_bits(bits); }

    bool operator==(const Half& other) const { return bits == other.bits; }
    bool operator!=(const Half& other) const { return bits != other.bits; }
};

[[nodiscard]] Half clamp_finite(Half value);
[[nodiscard]] Half clamp_nonnegative_finite(Half value);

inline constexpr u16 kMaxFinite = 0x7BFFu;
inline constexpr u16 kInfinity = 0x7C00u;

} // namespace whale::half


// ==== halfvec (merged into Math.h) ====

// Halfvec: packed aggregates of half-precision values. HalfVec2
// stores two halves in one u32 (x in the low half); HalfColor stores
// RGBA halves in one u64 (r lowest). These are the wire formats for
// half-precision vertex attributes and HDR texture texels, where
// the packing is the contract.
//
// Conversions go through whale::half (round-to-nearest-even), so
// values above 65504 flush to infinity exactly like the scalar type.
// The clamped_finite() variants apply the shader-safe hygiene
// (infinite -> largest finite, NaN -> zero) per channel.


namespace halfvec {

struct HalfVec2 {
    half::Half x{};
    half::Half y{};

    [[nodiscard]] static HalfVec2 from_vec2(const Vec2& value);
    [[nodiscard]] static HalfVec2 from_bits(u32 packed);
    [[nodiscard]] Vec2 to_vec2() const;

    // x in the low 16 bits, y in the high 16.
    [[nodiscard]] u32 to_bits() const;
    [[nodiscard]] HalfVec2 clamped_finite() const;

    bool operator==(const HalfVec2& other) const { return x == other.x && y == other.y; }
    bool operator!=(const HalfVec2& other) const { return !(*this == other); }
};

struct HalfColor {
    half::Half r{};
    half::Half g{};
    half::Half b{};
    half::Half a{};

    [[nodiscard]] static HalfColor from_lincolor(const lincol::LinColor& color);
    [[nodiscard]] static HalfColor from_bits(u64 packed);
    [[nodiscard]] lincol::LinColor to_lincolor() const;

    // r in the lowest 16 bits, then g, b, a ascending.
    [[nodiscard]] u64 to_bits() const;
    [[nodiscard]] HalfColor clamped_finite() const;

    bool operator==(const HalfColor& other) const {
        return r == other.r && g == other.g && b == other.b && a == other.a;
    }
    bool operator!=(const HalfColor& other) const { return !(*this == other); }
};

} // namespace whale::halfvec


// ==== floatpacker (merged into Math.h) ====

// Floatpacker: narrow float encodings in the spirit of the
// engine's TFloatPacker -- a sign bit, a reduced exponent field
// with its own bias, and a truncated/rounded mantissa, packed
// into one integer (vertex compression, small float formats).
//
// Semantics carried over from the engine version:
//  - Layout: [sign][exponent][mantissa] with the sign at bit
//    NumExponentBits + NumMantissaBits.
//  - Packed exponent bias is 2^(E-1) - 1, so the unbiased range
//    is [-(2^(E-1)), 2^(E-1) - 1] (min_exponent..max_exponent).
//  - encode(0) is 0 (negative zero loses its sign too);
//    magnitudes below the range flush to 0, magnitudes above
//    clamp to max_exponent (saturating to the format's max).
//  - With rounding enabled, half a mantissa ULP is added before
//    truncation, carrying into the exponent on overflow.
//
// Own deviations, documented:
//  - std::bit_cast replaces the engine's pointer punning.
//  - Static asserts bound the template parameters (total bits
//    <= 32, mantissa <= 23) where the engine would hit
//    undefined shifts; rounding is skipped at full mantissa
//    width instead of shifting by -1.
//  - The engine's disabled (#if 0) no-sign variants are omitted.



namespace floatpacker {

struct FloatInfoIeee32 {
    static constexpr int mantissa_bits = 23;
    static constexpr int exponent_bits = 8;
    static constexpr int sign_shift = 31;
    static constexpr int exponent_bias = 127;

    static constexpr u32 mantissa_mask = 0x007FFFFFu;
    static constexpr u32 exponent_mask = 0x7F800000u;
    static constexpr u32 sign_mask = 0x80000000u;

    using float_type = f32;
    using packed_type = u32;

    [[nodiscard]] static constexpr packed_type to_packed(f32 value) noexcept {
        return std::bit_cast<packed_type>(value);
    }
    [[nodiscard]] static constexpr float_type to_float(packed_type value) noexcept {
        return std::bit_cast<float_type>(value);
    }
};

template <u32 NumExponentBits, u32 NumMantissaBits, bool Round = true,
          typename FloatInfo = FloatInfoIeee32>
class FloatPacker {
    static_assert(NumExponentBits >= 1, "floatpacker needs at least 1 exponent bit");
    static_assert(NumMantissaBits >= 1 && NumMantissaBits <= 23,
                  "floatpacker mantissa bits must fit the IEEE32 source");
    static_assert(NumExponentBits + NumMantissaBits + 1 <= 32,
                  "floatpacker total width must fit 32 bits");

public:
    static constexpr u32 num_output_bits = NumExponentBits + NumMantissaBits + 1;
    static constexpr int mantissa_shift =
        static_cast<int>(FloatInfo::mantissa_bits) - static_cast<int>(NumMantissaBits);
    static constexpr int exponent_bias = (1 << (NumExponentBits - 1)) - 1;
    static constexpr u32 sign_shift = NumExponentBits + NumMantissaBits;

    static constexpr u32 mantissa_mask = (1u << NumMantissaBits) - 1u;
    static constexpr u32 exponent_mask = ((1u << NumExponentBits) - 1u) << NumMantissaBits;
    static constexpr u32 sign_mask = 1u << sign_shift;

    static constexpr int min_exponent = -exponent_bias - 1;
    static constexpr int max_exponent = exponent_bias;

    using packed_type = typename FloatInfo::packed_type;
    using float_type = typename FloatInfo::float_type;

    [[nodiscard]] packed_type encode(float_type value) const noexcept {
        if (value == static_cast<float_type>(0.0f)) {
            return 0;
        }
        const packed_type packed = FloatInfo::to_packed(value);
        packed_type mantissa = packed & FloatInfo::mantissa_mask;
        int exponent = static_cast<int>((packed & FloatInfo::exponent_mask) >>
                                        FloatInfo::mantissa_bits);
        const packed_type sign = packed >> FloatInfo::sign_shift;

        exponent -= FloatInfo::exponent_bias;

        if constexpr (Round) {
            if constexpr (NumMantissaBits < 23) {
                mantissa += (1u << (mantissa_shift - 1));
                if ((mantissa & (1u << FloatInfo::mantissa_bits)) != 0) {
                    mantissa = 0;
                    ++exponent;
                }
            }
        }
        mantissa >>= mantissa_shift;

        if (exponent < min_exponent) {
            return 0;
        }
        if (exponent > max_exponent) {
            exponent = max_exponent;
        }
        exponent -= min_exponent;
        return static_cast<packed_type>((sign << sign_shift) |
                                        (static_cast<packed_type>(exponent) << NumMantissaBits) |
                                        mantissa);
    }

    [[nodiscard]] float_type decode(packed_type value) const noexcept {
        if (value == 0) {
            return 0.0f;
        }
        packed_type mantissa = value & mantissa_mask;
        int exponent = static_cast<int>((value & exponent_mask) >> NumMantissaBits);
        const packed_type sign = value >> sign_shift;

        exponent += min_exponent;
        exponent += FloatInfo::exponent_bias;
        mantissa <<= mantissa_shift;

        return FloatInfo::to_float(static_cast<packed_type>(
            (sign << FloatInfo::sign_shift) |
            (static_cast<packed_type>(exponent) << FloatInfo::mantissa_bits) | mantissa));
    }
};

// Common field widths (same sign/exponent/mantissa arrangement
// as the IEEE half / bfloat16 encodings, but the exponent field
// sits one step higher: stored = unbiased + 2^(E-1), whereas
// IEEE uses bias 2^(E-1)-1 -- so these are NOT bit-compatible
// with native half/bfloat16, and Inf/NaN saturate to the
// format maximum finite instead of round-tripping).
using FloatPackerHalf = FloatPacker<5, 10, true>;
using FloatPackerBfloat = FloatPacker<8, 7, true>;

} // namespace whale::floatpacker


// ==== polyroots (merged into Math.h) ====

// Polyroots: real roots of a polynomial inside an open interval,
// in the spirit of the engine's TPolynomialRootSolver.
//
// Coefficients are low-to-high: coeffs[i] multiplies x^i. The
// method is derivative isolation: the roots of the derivative
// split the interval into monotonic segments, each holding at
// most one root, found by a Newton/bisection hybrid when the
// segment's endpoints change sign. A segment boundary (a
// critical point) whose value is within near_root_tolerance of
// zero counts as a grazing (touching) root even without a sign
// change. Roots exactly at the interval ends are excluded
// (open interval), matching the engine version.
//
// Own deviations, documented:
//  - The degree is a runtime property of the coefficient span
//    (leading zeros are trimmed) rather than a template
//    parameter; invalid input (fewer than two coefficients, an
//    empty or inverted interval, non-finite values) yields no
//    roots instead of an ensure failure.
//  - The graze test uses fabs(value) <= near_root_tolerance.
//    The engine compares the signed value <= tolerance, which
//    also accepts large negative values at a boundary.
//  - max_iterations defaults to 50 (engine: 20).



namespace polyroots {

// Horner evaluation of sum(coeffs[i] * x^i).
[[nodiscard]] f64 evaluate(std::span<const f64> coeffs, f64 x);

// Coefficients of the formal derivative, low-to-high. A constant
// (or empty) input yields an empty result.
[[nodiscard]] std::vector<f64> derivative_coefficients(std::span<const f64> coeffs);

// All real roots in the OPEN interval (range_start, range_end),
// sorted ascending. tolerance bounds the final Newton/bisection
// step size; near_root_tolerance governs grazing roots at
// critical points.
[[nodiscard]] std::vector<f64> find_roots(std::span<const f64> coeffs, f64 range_start,
                                          f64 range_end, f64 tolerance = 1e-12,
                                          int max_iterations = 50,
                                          f64 near_root_tolerance = 1e-10);

} // namespace whale::polyroots


// ==== interpcurve (merged into Math.h) ====

// Interpcurve: keyframe interpolation curves in the spirit of
// the engine's FInterpCurve, specialized to scalar f64 values
// (the engine templates over float/vector/quat/color; the
// scalar algorithm -- binary-search segment lookup, per-point
// interpolation modes, Hermite evaluation -- is identical).
//
// Semantics carried over from the engine version:
//  - Points are kept sorted by input key; add_point inserts
//    before the first key >= the new one and returns its index.
//    move_point re-inserts preserving mode/tangents and returns
//    the new index (out-of-range index returns unchanged).
//  - Modes: Linear, Constant (hold the left value), and the
//    cubic-Hermite family (CurveAuto / CurveAutoClamped /
//    CurveUser / CurveBreak) evaluated with leave/arrive
//    tangents scaled by the segment width.
//  - eval outside the key range clamps to the end values;
//    empty curve and NaN input yield the caller's fallback.
//    Derivatives: before the first key the first leave tangent,
//    beyond the last the last arrive tangent; constant segments
//    and linear second derivatives are zero.
//  - Looping: set_loop_key(in) past the last key enables a
//    wrap segment back to point 0 of length LoopKeyOffset;
//    eval at/past last+offset returns point 0's value (the
//    engine does not wrap multiple loops).
//  - auto_set_tangents: curve-auto points get the centered
//    difference tangent (optionally clamped, crest-zeroed),
//    following a non-curve point copies its tangents, linear
//    points derive from neighbours, constant points zero out;
//    stationary endpoints (default) zero the end tangents.
//  - calc_bounds considers segment extrema (derivative roots),
//    find_nearest solves the cubic distance quintic per
//    segment (the engine uses its polynomial root solver; so
//    does this port, via whale::polyroots).
//
// Own deviations, documented:
//  - Scalar f64 only (no vector/quat/color instantiations).
//  - find_nearest returns a result struct instead of out
//    parameters, and invalid segments are clamped instead of
//    checked; an empty curve reports key 0 / infinite distance.
//  - get_key_interval() returns std::optional (nullopt empty).



namespace interpcurve {

enum class InterpMode : int {
    Linear,
    CurveAuto,
    Constant,
    CurveUser,
    CurveBreak,
    CurveAutoClamped,
    Unknown,
};

struct CurvePoint {
    f64 in = 0.0;
    f64 out = 0.0;
    f64 arrive_tangent = 0.0;
    f64 leave_tangent = 0.0;
    InterpMode mode = InterpMode::Linear;

    [[nodiscard]] bool is_curve_key() const noexcept {
        return mode == InterpMode::CurveAuto || mode == InterpMode::CurveAutoClamped ||
               mode == InterpMode::CurveUser || mode == InterpMode::CurveBreak;
    }

    friend bool operator==(const CurvePoint&, const CurvePoint&) noexcept = default;
    friend bool operator!=(const CurvePoint&, const CurvePoint&) noexcept = default;
};

class Curve {
public:
    Curve() = default;

    // Inserts (in, out) keeping keys sorted; returns the index.
    int add_point(f64 in, f64 out) {
        return add_point(CurvePoint{in, out, 0.0, 0.0, InterpMode::Linear});
    }
    int add_point(const CurvePoint& point) {
        int index = 0;
        while (index < static_cast<int>(points_.size()) && points_[index].in < point.in) {
            ++index;
        }
        points_.insert(points_.begin() + index, point);
        return index;
    }

    // Moves a key to a new input value, preserving its data.
    // Out-of-range index: returned unchanged, curve untouched.
    int move_point(int point_index, f64 new_in) {
        if (point_index < 0 || point_index >= static_cast<int>(points_.size())) {
            return point_index;
        }
        CurvePoint moved = points_[static_cast<usize>(point_index)];
        points_.erase(points_.begin() + point_index);
        moved.in = new_in;
        return add_point(moved);
    }

    void reset() noexcept { points_.clear(); }

    // Enables looping when in_loop_key is past the last key;
    // otherwise looping is turned off. No points: loop off.
    void set_loop_key(f64 in_loop_key) noexcept {
        if (points_.empty()) {
            looped_ = false;
            return;
        }
        const f64 last_in = points_.back().in;
        if (in_loop_key > last_in) {
            looped_ = true;
            loop_key_offset_ = in_loop_key - last_in;
        } else {
            looped_ = false;
        }
    }
    void clear_loop_key() noexcept { looped_ = false; }
    [[nodiscard]] bool is_looped() const noexcept { return looped_; }
    [[nodiscard]] f64 loop_key_offset() const noexcept { return loop_key_offset_; }

    [[nodiscard]] const std::vector<CurvePoint>& points() const noexcept { return points_; }
    [[nodiscard]] usize size() const noexcept { return points_.size(); }
    [[nodiscard]] bool empty() const noexcept { return points_.empty(); }

    // Segment lookup (engine GetPointIndexForInputValue):
    // -1 before the first key, last index at/past the last key,
    // -2 when the curve is empty (Whale guard).
    [[nodiscard]] int point_index_for_input(f64 value) const noexcept {
        if (points_.empty()) {
            return -2;
        }
        if (value < points_.front().in) {
            return -1;
        }
        const int last = static_cast<int>(points_.size()) - 1;
        if (value >= points_.back().in) {
            return last;
        }
        int lo = 0;
        int hi = static_cast<int>(points_.size());
        while (hi - lo > 1) {
            const int mid = (lo + hi) / 2;
            if (points_[static_cast<usize>(mid)].in <= value) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    [[nodiscard]] f64 eval(f64 in, f64 fallback = 0.0) const noexcept {
        if (points_.empty() || std::isnan(in)) {
            return fallback;
        }
        const int index = point_index_for_input(in);
        if (index == -1) {
            return points_.front().out;
        }
        const int last = static_cast<int>(points_.size()) - 1;
        if (index == last) {
            if (!looped_) {
                return points_.back().out;
            }
            if (in >= points_.back().in + loop_key_offset_) {
                return points_.front().out;
            }
        }
        const Segment segment = segment_at(index);
        if (!(segment.diff > 0.0) || segment.from.mode == InterpMode::Constant) {
            return segment.from.out;
        }
        const f64 alpha = (in - segment.from.in) / segment.diff;
        if (segment.from.mode == InterpMode::Linear) {
            return segment.from.out + (segment.to.out - segment.from.out) * alpha;
        }
        return cubic_value(segment, alpha);
    }

    [[nodiscard]] f64 eval_derivative(f64 in, f64 fallback = 0.0) const noexcept {
        if (points_.empty() || std::isnan(in)) {
            return fallback;
        }
        const int index = point_index_for_input(in);
        if (index == -1) {
            return points_.front().leave_tangent;
        }
        const int last = static_cast<int>(points_.size()) - 1;
        if (index == last) {
            if (!looped_) {
                return points_.back().arrive_tangent;
            }
            if (in >= points_.back().in + loop_key_offset_) {
                return points_.front().arrive_tangent;
            }
        }
        const Segment segment = segment_at(index);
        if (!(segment.diff > 0.0) || segment.from.mode == InterpMode::Constant) {
            return 0.0;
        }
        if (segment.from.mode == InterpMode::Linear) {
            return (segment.to.out - segment.from.out) / segment.diff;
        }
        const f64 alpha = (in - segment.from.in) / segment.diff;
        return cubic_derivative(segment, alpha) / segment.diff;
    }

    [[nodiscard]] f64 eval_second_derivative(f64 in, f64 fallback = 0.0) const noexcept {
        if (points_.empty() || std::isnan(in)) {
            return fallback;
        }
        const int index = point_index_for_input(in);
        if (index == -1) {
            return 0.0;
        }
        const int last = static_cast<int>(points_.size()) - 1;
        if (index == last && (!looped_ || in >= points_.back().in + loop_key_offset_)) {
            return 0.0;
        }
        const Segment segment = segment_at(index);
        if (!(segment.diff > 0.0) || segment.from.mode == InterpMode::Constant ||
            segment.from.mode == InterpMode::Linear) {
            return 0.0;
        }
        const f64 alpha = (in - segment.from.in) / segment.diff;
        return cubic_second_derivative(segment, alpha) / (segment.diff * segment.diff);
    }

    // Recomputes tangents for auto mode points (engine parity,
    // including the following-noncurve copy and linear rules).
    void auto_set_tangents(f64 tension = 0.0, bool stationary_endpoints = true);

    // Min/max output over the whole curve (extrema included).
    // Empty curve: both outputs take the fallback.
    void calc_bounds(f64& out_min, f64& out_max, f64 fallback = 0.0) const noexcept;

    [[nodiscard]] std::optional<std::pair<f64, f64>> get_key_interval() const noexcept {
        if (points_.empty()) {
            return std::nullopt;
        }
        return std::pair{f64{points_.front().in}, f64{points_.back().in}};
        // (pair lives in <utility>; included transitively above)
    }

    struct NearestResult {
        f64 key = 0.0;
        f64 distance_sq = 0.0;
        int segment = 0;
    };

    // Nearest point on the (scalar) curve to a target value.
    // Empty curve: {0, +inf, 0}.
    [[nodiscard]] NearestResult find_nearest(f64 point_in_space) const noexcept;

    // Nearest point on one segment (index clamped into range).
    [[nodiscard]] std::pair<f64, f64> find_nearest_on_segment(f64 point_in_space,
                                                              int segment_index) const noexcept;

private:
    struct Segment {
        CurvePoint from{};
        CurvePoint to{};
        f64 diff = 0.0; // next.in - from.in (loop offset on wrap)
    };

    [[nodiscard]] Segment segment_at(int index) const noexcept {
        const int last = static_cast<int>(points_.size()) - 1;
        const bool loop_segment = looped_ && index == last;
        Segment segment;
        segment.from = points_[static_cast<usize>(index)];
        segment.to = loop_segment ? points_.front() : points_[static_cast<usize>(index + 1)];
        segment.diff = loop_segment ? loop_key_offset_
                                    : segment.to.in - segment.from.in;
        return segment;
    }

    [[nodiscard]] static f64 cubic_value(const Segment& segment, f64 alpha) noexcept {
        const f64 a2 = alpha * alpha;
        const f64 a3 = a2 * alpha;
        const f64 t0 = segment.from.leave_tangent * segment.diff;
        const f64 t1 = segment.to.arrive_tangent * segment.diff;
        return segment.from.out * (2.0 * a3 - 3.0 * a2 + 1.0) +
               t0 * (a3 - 2.0 * a2 + alpha) +
               segment.to.out * (-2.0 * a3 + 3.0 * a2) +
               t1 * (a3 - a2);
    }
    [[nodiscard]] static f64 cubic_derivative(const Segment& segment, f64 alpha) noexcept {
        const f64 a2 = alpha * alpha;
        const f64 t0 = segment.from.leave_tangent * segment.diff;
        const f64 t1 = segment.to.arrive_tangent * segment.diff;
        return segment.from.out * (6.0 * a2 - 6.0 * alpha) +
               t0 * (3.0 * a2 - 4.0 * alpha + 1.0) +
               segment.to.out * (-6.0 * a2 + 6.0 * alpha) +
               t1 * (3.0 * a2 - 2.0 * alpha);
    }
    [[nodiscard]] static f64 cubic_second_derivative(const Segment& segment,
                                                     f64 alpha) noexcept {
        const f64 t0 = segment.from.leave_tangent * segment.diff;
        const f64 t1 = segment.to.arrive_tangent * segment.diff;
        return segment.from.out * (12.0 * alpha - 6.0) +
               t0 * (6.0 * alpha - 4.0) +
               segment.to.out * (-12.0 * alpha + 6.0) +
               t1 * (6.0 * alpha - 2.0);
    }

    std::vector<CurvePoint> points_;
    bool looped_ = false;
    f64 loop_key_offset_ = 0.0;
};

} // namespace whale::interpcurve


// ==== statfloat (merged into Math.h) ====

// Movingwindow: a sliding-window moving average in the spirit
// of the engine's FMovingWindowAverageFast. Values push into a
// fixed-size ring; once full, each push evicts the oldest value
// (FIFO) and the running total/average update incrementally, so
// get_average() is O(1) and always current. Designed for floats
// and doubles, where it is used one push per sample (or per
// batch of samples against the same current average).
//
// Semantics carried over from the engine version:
//  - Until the window fills, the average divides by the number
//    of values seen so far; after that, by the window size.
//  - The maintained average starts at T{} before any push, and
//    for integral T the division truncates (total / count in T).
//
// Own additions, documented:
//  - get_count()/is_full()/get_total()/reset() accessors the
//    engine version lacks.
//  - MovingWindowAverage<T>: a runtime-sized twin (vector ring)
//    with freeze-on-zero-size behaviour (pushes are ignored and
//    the average stays T{}), where the compile-time version
//    requires a positive size.



namespace statfloat {

template <typename T, int ArraySize>
class MovingWindowAverageFast {
    static_assert(ArraySize > 0, "statfloat::MovingWindowAverageFast size must be positive");

public:
    using value_type = T;
    static constexpr int capacity = ArraySize;

    void push_value(T value) {
        T removed = T{};
        if (count_ == ArraySize) {
            removed = values_[static_cast<usize>(remove_next_)];
            values_[static_cast<usize>(remove_next_)] = value;
            remove_next_ = (remove_next_ + 1) % ArraySize;
        } else {
            values_[static_cast<usize>(count_)] = value;
            ++count_;
        }
        total_ = static_cast<T>(total_ - removed + value);
        average_ = static_cast<T>(total_ / static_cast<T>(count_));
    }

    [[nodiscard]] T get_average() const noexcept { return average_; }
    [[nodiscard]] T get_total() const noexcept { return total_; }
    [[nodiscard]] int get_count() const noexcept { return count_; }
    [[nodiscard]] bool is_full() const noexcept { return count_ == ArraySize; }
    [[nodiscard]] bool empty() const noexcept { return count_ == 0; }

    void reset() noexcept {
        values_.fill(T{});
        total_ = T{};
        average_ = T{};
        remove_next_ = 0;
        count_ = 0;
    }

private:
    std::array<T, static_cast<usize>(ArraySize)> values_{};
    T total_{};
    T average_{};
    int remove_next_ = 0;
    int count_ = 0;
};

// Runtime-sized twin: same incremental algorithm over a vector
// ring that grows in place at construction. A zero window size
// freezes the average at T{} (pushes ignored).
template <typename T>
class MovingWindowAverage {
public:
    using value_type = T;

    explicit MovingWindowAverage(usize window_size = 0) : values_(window_size) {}

    void push_value(T value) {
        if (values_.empty()) {
            return;
        }
        T removed = T{};
        if (count_ == static_cast<int>(values_.size())) {
            removed = values_[static_cast<usize>(remove_next_)];
            values_[static_cast<usize>(remove_next_)] = value;
            remove_next_ = (remove_next_ + 1) % static_cast<int>(values_.size());
        } else {
            values_[static_cast<usize>(count_)] = value;
            ++count_;
        }
        total_ = static_cast<T>(total_ - removed + value);
        average_ = static_cast<T>(total_ / static_cast<T>(count_));
    }

    void resize_window(usize window_size) {
        values_.assign(window_size, T{});
        reset();
    }

    [[nodiscard]] T get_average() const noexcept { return average_; }
    [[nodiscard]] T get_total() const noexcept { return total_; }
    [[nodiscard]] int get_count() const noexcept { return count_; }
    [[nodiscard]] usize capacity() const noexcept { return values_.size(); }
    [[nodiscard]] bool is_full() const noexcept {
        return !values_.empty() && count_ == static_cast<int>(values_.size());
    }
    [[nodiscard]] bool empty() const noexcept { return count_ == 0; }

    void reset() noexcept {
        std::fill(values_.begin(), values_.end(), T{});
        total_ = T{};
        average_ = T{};
        remove_next_ = 0;
        count_ = 0;
    }

private:
    std::vector<T> values_;
    T total_{};
    T average_{};
    int remove_next_ = 0;
    int count_ = 0;
};

} // namespace whale::statfloat


// Statfloat: running distribution statistics in the spirit of
// the engine's FStatisticalValue -- min, max, mean, and count
// over a stream of samples, in O(1) memory.
//
// Semantics carried over from the engine version:
//  - The first sample seeds both min and max.
//  - get_avg_value() is accumulator / count, or T{} when empty.
//  - On an empty accumulator get_min_value()/get_max_value()
//    return T{} (0 for floating point types), not a sentinel.
//
// Own additions, documented:
//  - Welford variance/sample_variance/stddev maintained
//    alongside the naive accumulator (which still drives the
//    engine-parity average), plus merge() via the parallel
//    Welford combine, reset(), and empty().
//  - The count is i64 (the engine's is int32).
//  - NaN samples are not special-cased (they poison the
//    accumulator and leave min/max to comparison semantics),
//    matching the engine's stance.



namespace statfloat {

template <typename T>
class StatisticalValue {
public:
    using value_type = T;

    void add_sample(T value) {
        if (count_ == 0) {
            min_ = value;
            max_ = value;
        } else {
            if (value < min_) {
                min_ = value;
            }
            if (value > max_) {
                max_ = value;
            }
        }
        accumulator_ = static_cast<T>(accumulator_ + value);
        ++count_;

        const f64 delta = static_cast<f64>(value) - welford_mean_;
        welford_mean_ += delta / static_cast<f64>(count_);
        const f64 delta2 = static_cast<f64>(value) - welford_mean_;
        m2_ += delta * delta2;
    }

    [[nodiscard]] T get_min_value() const noexcept { return min_; }
    [[nodiscard]] T get_max_value() const noexcept { return max_; }

    [[nodiscard]] T get_avg_value() const noexcept {
        return count_ > 0
                   ? static_cast<T>(static_cast<f64>(accumulator_) /
                                    static_cast<f64>(count_))
                   : T{};
    }

    [[nodiscard]] i64 get_count() const noexcept { return count_; }
    [[nodiscard]] bool empty() const noexcept { return count_ == 0; }

    // Population variance (Welford); 0 when empty.
    [[nodiscard]] f64 variance() const noexcept {
        return count_ > 0 ? m2_ / static_cast<f64>(count_) : 0.0;
    }
    // Unbiased sample variance; 0 with fewer than two samples.
    [[nodiscard]] f64 sample_variance() const noexcept {
        return count_ > 1 ? m2_ / static_cast<f64>(count_ - 1) : 0.0;
    }
    [[nodiscard]] f64 stddev() const noexcept { return std::sqrt(variance()); }

    // Parallel-combines another accumulator into this one
    // (Chan et al.): min/max/count/accumulator fold directly,
    // Welford mean and M2 combine by the weighted formula.
    void merge(const StatisticalValue& other) {
        if (other.count_ == 0) {
            return;
        }
        if (count_ == 0) {
            *this = other;
            return;
        }
        if (other.min_ < min_) {
            min_ = other.min_;
        }
        if (other.max_ > max_) {
            max_ = other.max_;
        }
        accumulator_ = static_cast<T>(accumulator_ + other.accumulator_);

        const f64 delta = other.welford_mean_ - welford_mean_;
        const f64 total = static_cast<f64>(count_ + other.count_);
        const f64 new_mean = welford_mean_ +
                             delta * (static_cast<f64>(other.count_) / total);
        m2_ += other.m2_ + delta * delta * (static_cast<f64>(count_) *
                                            static_cast<f64>(other.count_) / total);
        welford_mean_ = new_mean;
        count_ += other.count_;
    }

    void reset() noexcept {
        min_ = T{};
        max_ = T{};
        accumulator_ = T{};
        count_ = 0;
        welford_mean_ = 0.0;
        m2_ = 0.0;
    }

private:
    T min_{};
    T max_{};
    T accumulator_{};
    i64 count_ = 0;
    f64 welford_mean_ = 0.0;
    f64 m2_ = 0.0;
};

using StatisticalFloat = StatisticalValue<f64>;

} // namespace whale::statfloat


// ==== scalar (merged into Math.h) ====

// Scalar: interpolation/wrapping utilities for single values — the
// kind of helpers lighting ramps, animation curves and angle code
// reach for constantly. Everything is defined on doubles with float
// convenience overloads; non-finite inputs fail safe (documented per
// function) instead of propagating NaN into shader constants.
//
//  - mix() uses the convex form a*(1-t) + b*t (stable for large
//    endpoints, unlike a + t*(b-a)) and sanitizes t: NaN reads as 0,
//    +inf as 1, -inf as 0. mix_clamped additionally clamps t to [0,1].
//  - inverse_mix() inverts mix(); a degenerate range (a == b) returns
//    the nearer endpoint's coordinate (0 below/at a, 1 above it).
//  - smoothstep() is the Hermite curve, clamped outside the edges;
//    reversed edges (edge1 < edge0) work downward.
//  - wrap() is inclusive on both ends: values landing exactly on a
//    multiple join the end they approached from. A zero-size range
//    returns its single value; inverted bounds are swapped.


namespace scalar {

// Convex-form interpolation; t is sanitized, not clamped (t outside
// [0,1] extrapolates). NaN t reads as 0.
[[nodiscard]] f64 mix(f64 a, f64 b, f64 t);
// mix with t clamped to [0, 1].
[[nodiscard]] f64 mix_clamped(f64 a, f64 b, f64 t);

// (x - a) / (b - a); unclamped (may extrapolate).
[[nodiscard]] f64 inverse_mix(f64 a, f64 b, f64 x);
[[nodiscard]] f64 inverse_mix_clamped(f64 a, f64 b, f64 x);

// Maps x from [in_min, in_max] into [out_min, out_max], clamped.
[[nodiscard]] f64 remap(f64 x, f64 in_min, f64 in_max, f64 out_min, f64 out_max);

// Hermite 3t^2 - 2t^3 with t clamped to [0, 1].
[[nodiscard]] f64 smoothstep01(f64 t);
// Hermite between two edges, clamped outside; reversed edges descend.
[[nodiscard]] f64 smoothstep(f64 edge0, f64 edge1, f64 x);

// Positive remainder of x modulo `base` (base is taken absolute;
// base == 0 yields 0). Result lies in [0, base).
[[nodiscard]] f64 positive_modulo(f64 x, f64 base);

// Inclusive wrap into [lo, hi] (bounds swapped when inverted).
[[nodiscard]] f64 wrap(f64 x, f64 lo, f64 hi);
[[nodiscard]] f64 wrap_degrees(f64 degrees);
[[nodiscard]] f64 wrap_radians(f64 radians);

// Smallest signed delta from `from` to `to`, in [-180, 180] degrees
// or [-pi, pi] radians respectively.
[[nodiscard]] f64 delta_degrees(f64 from, f64 to);
[[nodiscard]] f64 delta_radians(f64 from, f64 to);

// -1, 0 or +1 (NaN reads as 0).
[[nodiscard]] int sign(f64 x);
// 1 when x >= edge, else 0.
[[nodiscard]] f64 step(f64 edge, f64 x);

// ---- float overloads (computed in double, rounded back) ----
[[nodiscard]] inline f32 mix(f32 a, f32 b, f32 t) {
    return static_cast<f32>(mix(static_cast<f64>(a), static_cast<f64>(b), static_cast<f64>(t)));
}
[[nodiscard]] inline f32 mix_clamped(f32 a, f32 b, f32 t) {
    return static_cast<f32>(
        mix_clamped(static_cast<f64>(a), static_cast<f64>(b), static_cast<f64>(t)));
}
[[nodiscard]] inline f32 inverse_mix_clamped(f32 a, f32 b, f32 x) {
    return static_cast<f32>(
        inverse_mix_clamped(static_cast<f64>(a), static_cast<f64>(b), static_cast<f64>(x)));
}
[[nodiscard]] inline f32 remap(f32 x, f32 in_min, f32 in_max, f32 out_min, f32 out_max) {
    return static_cast<f32>(remap(static_cast<f64>(x), static_cast<f64>(in_min),
                                   static_cast<f64>(in_max), static_cast<f64>(out_min),
                                   static_cast<f64>(out_max)));
}
[[nodiscard]] inline f32 smoothstep01(f32 t) {
    return static_cast<f32>(smoothstep01(static_cast<f64>(t)));
}
[[nodiscard]] inline f32 smoothstep(f32 edge0, f32 edge1, f32 x) {
    return static_cast<f32>(smoothstep(static_cast<f64>(edge0), static_cast<f64>(edge1),
                                       static_cast<f64>(x)));
}
[[nodiscard]] inline f32 wrap(f32 x, f32 lo, f32 hi) {
    return static_cast<f32>(
        wrap(static_cast<f64>(x), static_cast<f64>(lo), static_cast<f64>(hi)));
}
[[nodiscard]] inline f32 wrap_degrees(f32 degrees_value) {
    return static_cast<f32>(wrap_degrees(static_cast<f64>(degrees_value)));
}
[[nodiscard]] inline f32 wrap_radians(f32 radians_value) {
    return static_cast<f32>(wrap_radians(static_cast<f64>(radians_value)));
}
[[nodiscard]] inline f32 delta_degrees(f32 from, f32 to) {
    return static_cast<f32>(
        delta_degrees(static_cast<f64>(from), static_cast<f64>(to)));
}
[[nodiscard]] inline f32 delta_radians(f32 from, f32 to) {
    return static_cast<f32>(
        delta_radians(static_cast<f64>(from), static_cast<f64>(to)));
}

} // namespace whale::scalar


// ==== meridian (merged into Math.h) ====

// Meridian: working with angles that wrap.
//
// Headings, yaw, and phase all live on a circle, where 359 degrees and
// -1 degree are the same direction and the average of 350 and 10 is 0, not
// 180. This module is the small set of operations that stay correct under
// that wraparound, in both radians and degrees:
//
//  - wrapping into a full turn [0, 2pi) / [0, 360), or a half turn
//    (-pi, pi] / (-180, 180];
//  - the smallest signed difference between two angles, in (-pi, pi];
//  - shortest-arc interpolation, which travels the short way across the
//    wrap seam instead of sweeping the long way around;
//  - tolerant equality on the circle.
//
// Non-finite angles propagate as NaN through the wrapping arithmetic;
// nearly_equal is the exception and reports false for them. Interpolation
// parameters clamp to [0, 1] (a non-finite t reads as 0).



namespace meridian {

inline constexpr f64 kPi = std::numbers::pi;
inline constexpr f64 kTwoPi = 2.0 * std::numbers::pi;

[[nodiscard]] f64 degrees_to_radians(f64 degrees);
[[nodiscard]] f64 radians_to_degrees(f64 radians);

// Wrapped into [0, 2pi).
[[nodiscard]] f64 to_full_turn_radians(f64 angle);
// Wrapped into (-pi, pi].
[[nodiscard]] f64 to_half_turn_radians(f64 angle);
// Wrapped into [0, 360).
[[nodiscard]] f64 to_full_turn_degrees(f64 angle);
// Wrapped into (-180, 180].
[[nodiscard]] f64 to_half_turn_degrees(f64 angle);

// Signed rotation from `from` to `to` along the shortest arc, in (-pi, pi].
[[nodiscard]] f64 smallest_difference_radians(f64 from, f64 to);
[[nodiscard]] f64 smallest_difference_degrees(f64 from, f64 to);

// Shortest-arc interpolation; the result is half-turn wrapped.
[[nodiscard]] f64 lerp_shortest_radians(f64 from, f64 to, f64 t);
[[nodiscard]] f64 lerp_shortest_degrees(f64 from, f64 to, f64 t);

// True when the shortest-arc distance between the angles is within
// `tolerance`. False for non-finite inputs or a negative/non-finite
// tolerance.
[[nodiscard]] bool nearly_equal_radians(f64 a, f64 b, f64 tolerance);
[[nodiscard]] bool nearly_equal_degrees(f64 a, f64 b, f64 tolerance);

} // namespace whale::meridian


// ==== numlimits (merged into Math.h) ====

// Numlimits: per-type numeric limits behind one trait. The values
// come from std::numeric_limits; the parts worth re-homing are a
// single entry point that is transparent to cv-qualifiers
// (NumLimits<const int> works without specializations), variable
// templates for the common limits, and smallest_positive() — the
// smallest normal for floats, 1 for integers (where std's min() is
// the most negative value, which is rarely what "small positive"
// code wants).



namespace numlimits {

template <typename T>
struct NumLimits {
    using type = std::remove_cv_t<T>;
    using lim = std::numeric_limits<type>;

    static constexpr bool is_specialized = lim::is_specialized;
    static constexpr bool is_signed = lim::is_signed;
    static constexpr bool is_integer = lim::is_integer;
    static constexpr bool is_exact = lim::is_exact;

    [[nodiscard]] static constexpr type min() noexcept { return lim::min(); }
    [[nodiscard]] static constexpr type max() noexcept { return lim::max(); }
    [[nodiscard]] static constexpr type lowest() noexcept { return lim::lowest(); }
    [[nodiscard]] static constexpr type epsilon() noexcept { return lim::epsilon(); }
    [[nodiscard]] static constexpr type round_error() noexcept { return lim::round_error(); }
    [[nodiscard]] static constexpr int digits() noexcept { return lim::digits; }
    [[nodiscard]] static constexpr int digits10() noexcept { return lim::digits10; }
    [[nodiscard]] static constexpr int max_digits10() noexcept { return lim::max_digits10; }

    // Smallest positive value: smallest normal for floating point,
    // 1 for integers, false for bool.
    [[nodiscard]] static constexpr type smallest_positive() noexcept {
        if constexpr (std::is_floating_point_v<type>) {
            return lim::min();
        } else if constexpr (std::is_same_v<type, bool>) {
            return true;
        } else {
            return static_cast<type>(1);
        }
    }
};

template <typename T>
inline constexpr NumLimits<T>::type limit_min = NumLimits<T>::min();

template <typename T>
inline constexpr NumLimits<T>::type limit_max = NumLimits<T>::max();

template <typename T>
inline constexpr NumLimits<T>::type limit_lowest = NumLimits<T>::lowest();

template <typename T>
inline constexpr NumLimits<T>::type limit_epsilon = NumLimits<T>::epsilon();

template <typename T>
inline constexpr NumLimits<T>::type limit_smallest_positive =
    NumLimits<T>::smallest_positive();

// True for every finite value; integers always qualify.
template <typename T>
[[nodiscard]] constexpr bool is_finite_value(T value) noexcept {
    if constexpr (std::is_floating_point_v<std::remove_cv_t<T>>) {
        return std::isfinite(value);
    } else {
        (void)value;
        return true;
    }
}

} // namespace whale::numlimits


// ==== enumrange (merged into Math.h) ====

// Enumrange: make enum types iterable. Declare the iteration
// semantics once next to the enum:
//
//   enum class Thing { First, Second, Third, Count };
//   WHALE_ENUM_RANGE_BY_COUNT(Thing, Thing::Count);
//
//   for (Thing value : EnumRange<Thing>{}) { ... }
//
// Contiguous ranges iterate underlying values Begin..End-1 (a
// sub-range can be requested as EnumRange<Thing>{first, last},
// clamped to the declared range). Explicit ranges iterate the
// listed values in order. flags_range(flags) iterates the set bits
// of a flags enum from lowest to highest.



namespace enumrange::detail {

// Primary traits: range_type -1 means "not declared".
template <typename E>
struct EnumRangeTraits {
    static constexpr int range_type = -1;
};

template <typename T>
inline constexpr bool always_false = false;

template <typename E>
struct ContiguousIter {
    using int_type = std::underlying_type_t<E>;
    int_type value{};

    ContiguousIter& operator++() {
        ++value;
        return *this;
    }
    [[nodiscard]] E operator*() const { return static_cast<E>(value); }
    friend bool operator!=(const ContiguousIter& lhs, const ContiguousIter& rhs) {
        return lhs.value != rhs.value;
    }
    friend bool operator==(const ContiguousIter& lhs, const ContiguousIter& rhs) {
        return lhs.value == rhs.value;
    }
};

template <typename E>
struct ValueArrayIter {
    const E* ptr = nullptr;

    ValueArrayIter& operator++() {
        ++ptr;
        return *this;
    }
    [[nodiscard]] E operator*() const { return *ptr; }
    friend bool operator!=(const ValueArrayIter& lhs, const ValueArrayIter& rhs) {
        return lhs.ptr != rhs.ptr;
    }
    friend bool operator==(const ValueArrayIter& lhs, const ValueArrayIter& rhs) {
        return lhs.ptr == rhs.ptr;
    }
};

template <typename E, int RangeType>
struct EnumRangeImpl {
    static_assert(always_false<E>,
                  "enumrange: undeclared enum type - use a WHALE_ENUM_RANGE_* macro "
                  "to define iteration semantics");
};

template <typename E>
struct EnumRangeImpl<E, 0> {
    using int_type = std::underlying_type_t<E>;
    using Traits = EnumRangeTraits<E>;

    int_type begin_value = Traits::Begin;
    int_type end_value = Traits::End;

    EnumRangeImpl() = default;

    // Sub-range; clamped into the declared [Begin, End) window.
    EnumRangeImpl(E first, E last) {
        const int_type lo = static_cast<int_type>(first);
        const int_type hi_plus_one = static_cast<int_type>(static_cast<int_type>(last) + 1);
        begin_value = std::clamp(lo, Traits::Begin, Traits::End);
        end_value = std::clamp(hi_plus_one, Traits::Begin, Traits::End);
        if (end_value < begin_value) {
            end_value = begin_value;
        }
    }

    [[nodiscard]] ContiguousIter<E> begin() const {
        return ContiguousIter<E>{begin_value};
    }
    [[nodiscard]] ContiguousIter<E> end() const { return ContiguousIter<E>{end_value}; }
    [[nodiscard]] int size() const { return static_cast<int>(end_value - begin_value); }
};

template <typename E>
struct EnumRangeImpl<E, 1> {
    using Traits = EnumRangeTraits<E>;

    EnumRangeImpl() = default;
    EnumRangeImpl(E, E) = delete;

    [[nodiscard]] ValueArrayIter<E> begin() const {
        return ValueArrayIter<E>{Traits::values};
    }
    [[nodiscard]] ValueArrayIter<E> end() const {
        return ValueArrayIter<E>{Traits::values + Traits::value_count};
    }
    [[nodiscard]] int size() const { return Traits::value_count; }
};

} // namespace whale::enumrange::detail

// The WHALE_ENUM_RANGE_* macros reopen this namespace to specialize
// the traits, so invoke them at namespace scope (global or inside
// whale::), not inside an anonymous namespace or a function.

// Declares a contiguous range [0, Count).
#define WHALE_ENUM_RANGE_BY_COUNT(EnumType, Count)                                                 \
    namespace whale::enumrange::detail {                                                           \
    template <>                                                                                    \
    struct EnumRangeTraits<EnumType> {                                                             \
        static constexpr int range_type = 0;                                                       \
        static constexpr std::underlying_type_t<EnumType> Begin = 0;                               \
        static constexpr std::underlying_type_t<EnumType> End =                                    \
            static_cast<std::underlying_type_t<EnumType>>(Count);                                  \
    };                                                                                             \
    }

// Declares a contiguous range [First, Last] inclusive.
#define WHALE_ENUM_RANGE_BY_FIRST_AND_LAST(EnumType, First, Last)                                  \
    namespace whale::enumrange::detail {                                                           \
    template <>                                                                                    \
    struct EnumRangeTraits<EnumType> {                                                             \
        static constexpr int range_type = 0;                                                       \
        static constexpr std::underlying_type_t<EnumType> Begin =                                  \
            static_cast<std::underlying_type_t<EnumType>>(First);                                  \
        static constexpr std::underlying_type_t<EnumType> End =                                    \
            static_cast<std::underlying_type_t<EnumType>>(                                         \
                static_cast<std::underlying_type_t<EnumType>>(Last) + 1);                          \
    };                                                                                             \
    }

// Declares an explicit ordered value list.
#define WHALE_ENUM_RANGE_BY_VALUES(EnumType, ...)                                                  \
    namespace whale::enumrange::detail {                                                           \
    template <>                                                                                    \
    struct EnumRangeTraits<EnumType> {                                                             \
        static constexpr int range_type = 1;                                                       \
        static constexpr EnumType values[] = {__VA_ARGS__};                                        \
        static constexpr int value_count =                                                         \
            static_cast<int>(sizeof(values) / sizeof(EnumType));                                   \
    };                                                                                             \
    }

namespace enumrange {

template <typename E>
struct EnumRange
    : detail::EnumRangeImpl<E, detail::EnumRangeTraits<E>::range_type> {
    using Super = detail::EnumRangeImpl<E, detail::EnumRangeTraits<E>::range_type>;
    using Super::Super;
};

// Iterates the set bits of a flags enum, lowest first.
template <typename E>
struct FlagRange {
    using bits_type = std::make_unsigned_t<std::underlying_type_t<E>>;

    struct Iter {
        bits_type remaining = 0;

        Iter& operator++() {
            remaining &= static_cast<bits_type>(remaining - 1);
            return *this;
        }
        [[nodiscard]] E operator*() const {
            const bits_type lowest = static_cast<bits_type>(remaining & (~remaining + 1));
            return static_cast<E>(static_cast<std::underlying_type_t<E>>(lowest));
        }
        friend bool operator!=(const Iter& lhs, const Iter& rhs) {
            return lhs.remaining != rhs.remaining;
        }
        friend bool operator==(const Iter& lhs, const Iter& rhs) {
            return lhs.remaining == rhs.remaining;
        }
    };

    explicit FlagRange(E flags)
        : remaining_(static_cast<bits_type>(flags)) {}

    [[nodiscard]] Iter begin() const { return Iter{remaining_}; }
    [[nodiscard]] Iter end() const { return Iter{0}; }

    bits_type remaining_ = 0;
};

template <typename E>
[[nodiscard]] FlagRange<E> flags_range(E flags) {
    return FlagRange<E>{flags};
}

} // namespace whale::enumrange


// ==== enumarray (merged into Math.h) ====

// Enumarray: a fixed-size array indexed by a scoped enum class, in
// the spirit of the engine's TEnumArray:
//
//   enum class ECategory { Cat1, Cat2, Cat3 };
//   EnumArray<int, ECategory, 3> counts = {1, 2, 3};
//   counts[ECategory::Cat1] += 5; // {6, 2, 3}
//
// Own deviations from the engine version, documented:
//  - The element count is an explicit template argument (the
//    engine deduces it by counting enumerators with compiler
//    magic; Whale spells the size out so refactors stay visible).
//    Enumerators must still start at zero and be contiguous.
//  - operator[] keeps the engine's precondition (index in range);
//    get() is the fail-safe form returning nullptr out of range.
//  - A zero-size EnumArray is a valid, empty container here
//    (the engine needs a special unconvertible empty type).
//  - Brace lists shorter than Num leave the tail default-filled
//    instead of failing to compile.



namespace enumarray {

template <typename T, typename E, usize Num>
class EnumArray {
    static_assert(std::is_enum_v<E>, "enumarray::EnumArray needs an enum index type");
    static_assert(std::is_scoped_enum_v<E>, "enumarray::EnumArray needs a scoped enum (enum class)");

public:
    using element_type = T;
    using enum_type = E;

    EnumArray() = default;

    EnumArray(std::initializer_list<T> values) {
        usize i = 0;
        for (const T& value : values) {
            if (i >= Num) {
                break;
            }
            elements_[i++] = value;
        }
    }

    explicit EnumArray(const std::array<T, Num>& values) : elements_(values) {}

    [[nodiscard]] static constexpr usize size() noexcept { return Num; }
    [[nodiscard]] constexpr bool empty() const noexcept { return Num == 0; }

    // Unchecked access: precondition (underlying value of index) in
    // [0, Num). Like the engine version this is a contract, not a
    // guard; use get() when the index comes from untrusted input.
    constexpr T& operator[](E index) noexcept {
        return elements_[static_cast<usize>(static_cast<std::underlying_type_t<E>>(index))];
    }
    constexpr const T& operator[](E index) const noexcept {
        return elements_[static_cast<usize>(static_cast<std::underlying_type_t<E>>(index))];
    }

    // Fail-safe access by enum value or raw ordinal.
    [[nodiscard]] constexpr T* get(E index) noexcept {
        const auto raw = static_cast<std::underlying_type_t<E>>(index);
        if (raw < 0 || static_cast<usize>(raw) >= Num) {
            return nullptr;
        }
        return &elements_[static_cast<usize>(raw)];
    }
    [[nodiscard]] constexpr const T* get(E index) const noexcept {
        const auto raw = static_cast<std::underlying_type_t<E>>(index);
        if (raw < 0 || static_cast<usize>(raw) >= Num) {
            return nullptr;
        }
        return &elements_[static_cast<usize>(raw)];
    }
    [[nodiscard]] constexpr T* get_at(usize ordinal) noexcept {
        return ordinal < Num ? &elements_[ordinal] : nullptr;
    }
    [[nodiscard]] constexpr const T* get_at(usize ordinal) const noexcept {
        return ordinal < Num ? &elements_[ordinal] : nullptr;
    }

    // The enum value for a storage ordinal (precondition: in range).
    [[nodiscard]] static constexpr E enum_at(usize ordinal) noexcept {
        return static_cast<E>(static_cast<std::underlying_type_t<E>>(ordinal));
    }

    constexpr void fill(const T& value) { elements_.fill(value); }
    constexpr void reset() { elements_ = std::array<T, Num>{}; }

    [[nodiscard]] constexpr T* data() noexcept { return elements_.data(); }
    [[nodiscard]] constexpr const T* data() const noexcept { return elements_.data(); }
    [[nodiscard]] constexpr const std::array<T, Num>& values() const noexcept { return elements_; }

    constexpr T* begin() noexcept { return elements_.data(); }
    constexpr const T* begin() const noexcept { return elements_.data(); }
    constexpr T* end() noexcept { return Num == 0 ? elements_.data() : elements_.data() + Num; }
    constexpr const T* end() const noexcept {
        return Num == 0 ? elements_.data() : elements_.data() + Num;
    }
    [[nodiscard]] constexpr std::reverse_iterator<T*> rbegin() noexcept {
        return std::reverse_iterator<T*>{end()};
    }
    [[nodiscard]] constexpr std::reverse_iterator<const T*> rbegin() const noexcept {
        return std::reverse_iterator<const T*>{end()};
    }
    [[nodiscard]] constexpr std::reverse_iterator<T*> rend() noexcept {
        return std::reverse_iterator<T*>{begin()};
    }
    [[nodiscard]] constexpr std::reverse_iterator<const T*> rend() const noexcept {
        return std::reverse_iterator<const T*>{begin()};
    }

    constexpr bool operator==(const EnumArray&) const noexcept = default;

    // FNV-1a over the element bytes (padding-sensitive; meant for
    // map/set keying of trivially copyable element types).
    [[nodiscard]] u32 type_hash() const noexcept {
        u32 hash = 2166136261u;
        const auto* bytes = reinterpret_cast<const unsigned char*>(elements_.data());
        const usize byte_count = Num * sizeof(T);
        for (usize i = 0; i < byte_count; ++i) {
            hash ^= bytes[i];
            hash *= 16777619u;
        }
        return hash;
    }

private:
    std::array<T, Num> elements_{};
};

} // namespace whale::enumarray


// ==== flagset (merged into Math.h) ====

// Flagset: working with enum-class flag sets without hand-writing
// casts at every call site. All bit tricks run on the unsigned twin
// of the enum's underlying type, so signed underlying types behave
// (two's complement) instead of invoking UB.
//
// WHALE_FLAG_OPERATORS(MyFlags) at namespace scope defines |=, &=,
// ^=, |, &, ^, ! and ~ for the enum, letting it be used like a
// regular flags type.



#define WHALE_FLAG_OPERATORS(EnumType)                                                              \
    constexpr EnumType& operator|=(EnumType& lhs, EnumType rhs) {                                   \
        using U = std::underlying_type_t<EnumType>;                                                 \
        return lhs = static_cast<EnumType>(static_cast<U>(lhs) | static_cast<U>(rhs));              \
    }                                                                                               \
    constexpr EnumType& operator&=(EnumType& lhs, EnumType rhs) {                                   \
        using U = std::underlying_type_t<EnumType>;                                                 \
        return lhs = static_cast<EnumType>(static_cast<U>(lhs) & static_cast<U>(rhs));              \
    }                                                                                               \
    constexpr EnumType& operator^=(EnumType& lhs, EnumType rhs) {                                   \
        using U = std::underlying_type_t<EnumType>;                                                 \
        return lhs = static_cast<EnumType>(static_cast<U>(lhs) ^ static_cast<U>(rhs));              \
    }                                                                                               \
    constexpr EnumType operator|(EnumType lhs, EnumType rhs) {                                      \
        using U = std::underlying_type_t<EnumType>;                                                 \
        return static_cast<EnumType>(static_cast<U>(lhs) | static_cast<U>(rhs));                    \
    }                                                                                                 \
    constexpr EnumType operator&(EnumType lhs, EnumType rhs) {                                      \
        using U = std::underlying_type_t<EnumType>;                                                 \
        return static_cast<EnumType>(static_cast<U>(lhs) & static_cast<U>(rhs));                    \
    }                                                                                                 \
    constexpr EnumType operator^(EnumType lhs, EnumType rhs) {                                      \
        using U = std::underlying_type_t<EnumType>;                                                 \
        return static_cast<EnumType>(static_cast<U>(lhs) ^ static_cast<U>(rhs));                    \
    }                                                                                                 \
    constexpr bool operator!(EnumType value) {                                                      \
        using U = std::underlying_type_t<EnumType>;                                                 \
        return static_cast<U>(value) == 0;                                                          \
    }                                                                                                 \
    constexpr EnumType operator~(EnumType value) {                                                  \
        using U = std::underlying_type_t<EnumType>;                                                 \
        return static_cast<EnumType>(~static_cast<U>(value));                                       \
    }

namespace flagset {

template <typename E>
using underlying_t = std::underlying_type_t<E>;

template <typename E>
using bits_t = std::make_unsigned_t<std::underlying_type_t<E>>;

template <typename E>
[[nodiscard]] constexpr underlying_t<E> to_underlying(E value) noexcept {
    return static_cast<underlying_t<E>>(value);
}

template <typename E>
[[nodiscard]] constexpr E from_underlying(underlying_t<E> value) noexcept {
    return static_cast<E>(value);
}

// Equality through the underlying values (immune to a custom
// operator== on the enum).
template <typename E>
[[nodiscard]] constexpr bool equals(E lhs, E rhs) noexcept {
    return to_underlying(lhs) == to_underlying(rhs);
}

// Every bit of `required` is present in `flags`.
template <typename E>
[[nodiscard]] constexpr bool has_all_flags(E flags, E required) noexcept {
    const bits_t<E> f = static_cast<bits_t<E>>(flags);
    const bits_t<E> r = static_cast<bits_t<E>>(required);
    return (f & r) == r;
}

// At least one bit of `probe` is present in `flags`.
template <typename E>
[[nodiscard]] constexpr bool has_any_flags(E flags, E probe) noexcept {
    const bits_t<E> f = static_cast<bits_t<E>>(flags);
    const bits_t<E> p = static_cast<bits_t<E>>(probe);
    return (f & p) != 0;
}

// `flags` contains nothing outside `allowed` (vacuously true when
// flags is empty).
template <typename E>
[[nodiscard]] constexpr bool only_contains_flags(E flags, E allowed) noexcept {
    return has_all_flags(allowed, flags);
}

// Exactly one bit set (a power of two; zero does not count).
template <typename E>
[[nodiscard]] constexpr bool has_one_flag(E flags) noexcept {
    const bits_t<E> f = static_cast<bits_t<E>>(flags);
    return f != 0 && (f & (f - 1)) == 0;
}

// Exactly one of the `one_of` bits is set in `flags`.
template <typename E>
[[nodiscard]] constexpr bool has_any_one_flag(E flags, E one_of) noexcept {
    const bits_t<E> both = static_cast<bits_t<E>>(flags) & static_cast<bits_t<E>>(one_of);
    return has_one_flag(from_underlying<E>(static_cast<underlying_t<E>>(both)));
}

template <typename E>
constexpr void add_flags(E& flags, E to_add) noexcept {
    flags = from_underlying<E>(static_cast<underlying_t<E>>(
        static_cast<bits_t<E>>(flags) | static_cast<bits_t<E>>(to_add)));
}

template <typename E>
constexpr void remove_flags(E& flags, E to_remove) noexcept {
    flags = from_underlying<E>(static_cast<underlying_t<E>>(
        static_cast<bits_t<E>>(flags) & ~static_cast<bits_t<E>>(to_remove)));
}

template <typename E>
constexpr void toggle_flags(E& flags, E to_toggle) noexcept {
    flags = from_underlying<E>(static_cast<underlying_t<E>>(
        static_cast<bits_t<E>>(flags) ^ static_cast<bits_t<E>>(to_toggle)));
}

// The lowest set bit alone (zero when no bit is set).
template <typename E>
[[nodiscard]] constexpr E lowest_set_flag(E flags) noexcept {
    const bits_t<E> f = static_cast<bits_t<E>>(flags);
    const bits_t<E> lowest = static_cast<bits_t<E>>(f & (~f + 1));
    return from_underlying<E>(static_cast<underlying_t<E>>(lowest));
}

// `flags` with its lowest set bit cleared.
template <typename E>
[[nodiscard]] constexpr E without_lowest_set_flag(E flags) noexcept {
    const bits_t<E> f = static_cast<bits_t<E>>(flags);
    return from_underlying<E>(static_cast<underlying_t<E>>(f & (f - 1)));
}

// Number of set bits.
template <typename E>
[[nodiscard]] constexpr int num_set_flags(E flags) noexcept {
    bits_t<E> value = static_cast<bits_t<E>>(flags);
    int count = 0;
    while (value != 0) {
        ++count;
        value &= static_cast<bits_t<E>>(value - 1);
    }
    return count;
}

} // namespace whale::flagset


// ==== frange (merged into Math.h) ====

// Frange: ranges over an ordered element type with three bound
// flavours — inclusive, exclusive, and open (no limit). The
// canonical form is half-open [A, B): the two-argument constructor
// builds exactly that, and the single-argument constructor builds
// the degenerate [A, A]. Representations are NOT normalized:
// [2, 6), (1, 5] and [2, 5] compare unequal as continuous ranges
// even though they agree on integers (the same stance the engine
// type takes). Empty ranges compare equal to each other.



namespace frange {

template <typename T>
struct RangeBound {
    enum class Type { Exclusive, Inclusive, Open };

    Type type = Type::Open;
    T value{};

    [[nodiscard]] static constexpr RangeBound open() noexcept { return RangeBound{}; }
    [[nodiscard]] static constexpr RangeBound inclusive(const T& v) noexcept {
        return RangeBound{Type::Inclusive, v};
    }
    [[nodiscard]] static constexpr RangeBound exclusive(const T& v) noexcept {
        return RangeBound{Type::Exclusive, v};
    }

    [[nodiscard]] constexpr bool is_open() const noexcept { return type == Type::Open; }
    [[nodiscard]] constexpr bool is_closed() const noexcept { return type != Type::Open; }
    [[nodiscard]] constexpr bool is_inclusive() const noexcept { return type == Type::Inclusive; }
    [[nodiscard]] constexpr bool is_exclusive() const noexcept { return type == Type::Exclusive; }

    // Precondition: is_closed().
    [[nodiscard]] constexpr const T& get_value() const noexcept { return value; }
    void set_value(const T& v) { value = v; }

    friend constexpr bool operator==(const RangeBound& a, const RangeBound& b) noexcept {
        return a.type == b.type && (a.is_open() || a.value == b.value);
    }
    friend constexpr bool operator!=(const RangeBound& a, const RangeBound& b) noexcept {
        return !(a == b);
    }

    // Inclusion flipped (open bounds unchanged).
    [[nodiscard]] static constexpr RangeBound flip_inclusion(const RangeBound& bound) noexcept {
        if (bound.is_exclusive()) {
            return inclusive(bound.value);
        }
        if (bound.is_inclusive()) {
            return exclusive(bound.value);
        }
        return bound;
    }

    // Greater / lesser of two lower bounds (ties prefer the more
    // restrictive inclusion for max, the more permissive for min).
    [[nodiscard]] static constexpr RangeBound max_lower(const RangeBound& a,
                                                        const RangeBound& b) noexcept {
        if (a.is_open()) {
            return b;
        }
        if (b.is_open()) {
            return a;
        }
        if (b.value < a.value) {
            return a;
        }
        if (a.value < b.value) {
            return b;
        }
        return a.is_exclusive() ? a : b;
    }
    [[nodiscard]] static constexpr RangeBound min_lower(const RangeBound& a,
                                                        const RangeBound& b) noexcept {
        if (a.is_open()) {
            return a;
        }
        if (b.is_open()) {
            return b;
        }
        if (a.value < b.value) {
            return a;
        }
        if (b.value < a.value) {
            return b;
        }
        return a.is_inclusive() ? a : b;
    }
    [[nodiscard]] static constexpr RangeBound max_upper(const RangeBound& a,
                                                        const RangeBound& b) noexcept {
        if (a.is_open()) {
            return a;
        }
        if (b.is_open()) {
            return b;
        }
        if (b.value < a.value) {
            return a;
        }
        if (a.value < b.value) {
            return b;
        }
        return a.is_inclusive() ? a : b;
    }
    [[nodiscard]] static constexpr RangeBound min_upper(const RangeBound& a,
                                                        const RangeBound& b) noexcept {
        if (a.is_open()) {
            return b;
        }
        if (b.is_open()) {
            return a;
        }
        if (a.value < b.value) {
            return a;
        }
        if (b.value < a.value) {
            return b;
        }
        return a.is_exclusive() ? a : b;
    }
};

template <typename T>
class Range {
    using Bound = RangeBound<T>;

public:
    // Unbounded (open/open), like the engine default construction.
    Range() = default;
    // [A, A]
    explicit Range(const T& a) : lower_(Bound::inclusive(a)), upper_(Bound::inclusive(a)) {}
    // [A, B)
    Range(const T& a, const T& b) : lower_(Bound::inclusive(a)), upper_(Bound::exclusive(b)) {}
    Range(const Bound& lower, const Bound& upper) : lower_(lower), upper_(upper) {}

    [[nodiscard]] bool operator==(const Range& other) const {
        if (is_empty() && other.is_empty()) {
            return true;
        }
        return lower_ == other.lower_ && upper_ == other.upper_;
    }
    [[nodiscard]] bool operator!=(const Range& other) const { return !(*this == other); }

    [[nodiscard]] bool contains(const T& element) const {
        if (!lower_.is_open()) {
            if (element < lower_.value) {
                return false;
            }
            if (element == lower_.value && lower_.is_exclusive()) {
                return false;
            }
        }
        if (!upper_.is_open()) {
            if (element > upper_.value) {
                return false;
            }
            if (element == upper_.value && upper_.is_exclusive()) {
                return false;
            }
        }
        return true;
    }
    [[nodiscard]] bool contains(const Range& other) const {
        return Bound::min_lower(lower_, other.lower_) == lower_ &&
               Bound::max_upper(upper_, other.upper_) == upper_;
    }

    [[nodiscard]] bool overlaps(const Range& other) const {
        if (is_empty() || other.is_empty()) {
            return false;
        }
        bool upper_ok = true;
        bool lower_ok = true;
        if (!upper_.is_open() && !other.lower_.is_open()) {
            const bool both_inclusive = upper_.is_inclusive() && other.lower_.is_inclusive();
            upper_ok = both_inclusive ? !(upper_.value < other.lower_.value)
                                      : (other.lower_.value < upper_.value);
        }
        if (!lower_.is_open() && !other.upper_.is_open()) {
            const bool both_inclusive = lower_.is_inclusive() && other.upper_.is_inclusive();
            lower_ok = both_inclusive ? !(lower_.value > other.upper_.value)
                                      : (lower_.value < other.upper_.value);
        }
        return upper_ok && lower_ok;
    }

    // Touching at exactly one endpoint value with complementary
    // inclusion ([A,B) and [B,C) adjoin; [A,B] and [B,C] overlap).
    [[nodiscard]] bool adjoins(const Range& other) const {
        if (is_empty() || other.is_empty()) {
            return false;
        }
        if (!upper_.is_open() && !other.lower_.is_open() && upper_.value == other.lower_.value) {
            return (upper_.is_inclusive() && other.lower_.is_exclusive()) ||
                   (upper_.is_exclusive() && other.lower_.is_inclusive());
        }
        if (!other.upper_.is_open() && !lower_.is_open() && other.upper_.value == lower_.value) {
            return (other.upper_.is_inclusive() && lower_.is_exclusive()) ||
                   (other.upper_.is_exclusive() && lower_.is_inclusive());
        }
        return false;
    }
    [[nodiscard]] bool conjoins(const Range& x, const Range& y) const {
        return !x.overlaps(y) && adjoins(x) && adjoins(y);
    }
    [[nodiscard]] bool contiguous(const Range& other) const {
        return overlaps(other) || adjoins(other);
    }

    [[nodiscard]] bool is_empty() const {
        if (lower_.is_closed() && upper_.is_closed()) {
            if (upper_.value < lower_.value) {
                return true;
            }
            return lower_.value == upper_.value && (lower_.is_exclusive() || upper_.is_exclusive());
        }
        return false;
    }
    [[nodiscard]] bool is_degenerate() const {
        return lower_.is_inclusive() && lower_ == upper_;
    }

    [[nodiscard]] const Bound& lower_bound() const { return lower_; }
    [[nodiscard]] const Bound& upper_bound() const { return upper_; }
    void set_lower_bound(const Bound& bound) { lower_ = bound; }
    void set_upper_bound(const Bound& bound) { upper_ = bound; }
    void set_lower_bound_value(const T& value) { lower_.set_value(value); }
    void set_upper_bound_value(const T& value) { upper_.set_value(value); }
    [[nodiscard]] bool has_lower_bound() const { return lower_.is_closed(); }
    [[nodiscard]] bool has_upper_bound() const { return upper_.is_closed(); }
    // Precondition: has_lower_bound() / has_upper_bound().
    [[nodiscard]] const T& lower_bound_value() const { return lower_.get_value(); }
    [[nodiscard]] const T& upper_bound_value() const { return upper_.get_value(); }

    // Upper minus lower; zero when either bound is open (the
    // engine version asserts instead).
    template <typename Difference>
    [[nodiscard]] Difference size() const {
        if (!lower_.is_closed() || !upper_.is_closed()) {
            return Difference{};
        }
        return static_cast<Difference>(upper_.value) - static_cast<Difference>(lower_.value);
    }

    // Splits at an element: [lower, x) and [x, upper]; the whole
    // range when x is not contained.
    [[nodiscard]] std::vector<Range> split(const T& element) const {
        if (contains(element)) {
            return std::vector<Range>{Range{lower_, Bound::exclusive(element)},
                                      Range{Bound::inclusive(element), upper_}};
        }
        return std::vector<Range>{*this};
    }

    [[nodiscard]] static Range all() { return Range{Bound::open(), Bound::open()}; }
    [[nodiscard]] static Range at_least(const T& value) {
        return Range{Bound::inclusive(value), Bound::open()};
    }
    [[nodiscard]] static Range at_most(const T& value) {
        return Range{Bound::open(), Bound::inclusive(value)};
    }
    [[nodiscard]] static Range greater_than(const T& value) {
        return Range{Bound::exclusive(value), Bound::open()};
    }
    [[nodiscard]] static Range less_than(const T& value) {
        return Range{Bound::open(), Bound::exclusive(value)};
    }
    [[nodiscard]] static Range inclusive(const T& lo, const T& hi) {
        return Range{Bound::inclusive(lo), Bound::inclusive(hi)};
    }
    [[nodiscard]] static Range exclusive(const T& lo, const T& hi) {
        return Range{Bound::exclusive(lo), Bound::exclusive(hi)};
    }
    [[nodiscard]] static Range empty() {
        return Range{Bound::exclusive(T{}), Bound::exclusive(T{})};
    }

    [[nodiscard]] static Range hull(const Range& x, const Range& y) {
        if (x.is_empty()) {
            return y;
        }
        if (y.is_empty()) {
            return x;
        }
        return Range{Bound::min_lower(x.lower_, y.lower_), Bound::max_upper(x.upper_, y.upper_)};
    }
    [[nodiscard]] static Range hull(std::span<const Range> ranges) {
        if (ranges.empty()) {
            return empty();
        }
        Range result = ranges[0];
        for (std::size_t i = 1; i < ranges.size(); ++i) {
            result = hull(result, ranges[i]);
        }
        return result;
    }

    [[nodiscard]] static Range intersection(const Range& x, const Range& y) {
        if (x.is_empty() || y.is_empty()) {
            return empty();
        }
        return Range{Bound::max_lower(x.lower_, y.lower_), Bound::min_upper(x.upper_, y.upper_)};
    }
    [[nodiscard]] static Range intersection(std::span<const Range> ranges) {
        if (ranges.empty()) {
            return empty();
        }
        Range result = ranges[0];
        for (std::size_t i = 1; i < ranges.size(); ++i) {
            result = intersection(result, ranges[i]);
        }
        return result;
    }

    // One range when contiguous, else both (empties dropped).
    [[nodiscard]] static std::vector<Range> union_ranges(const Range& x, const Range& y) {
        std::vector<Range> out;
        if (x.contiguous(y)) {
            out.push_back(Range{Bound::min_lower(x.lower_, y.lower_),
                                Bound::max_upper(x.upper_, y.upper_)});
        } else {
            if (!x.is_empty()) {
                out.push_back(x);
            }
            if (!y.is_empty()) {
                out.push_back(y);
            }
        }
        return out;
    }

    // X minus Y: 0, 1 or 2 ranges. (If Y covers X the result is
    // empty even when Y's bounds are open — the plain flip-based
    // construction needs those guards to stay correct there.)
    [[nodiscard]] static std::vector<Range> difference(const Range& x, const Range& y) {
        std::vector<Range> out;
        if (x.is_empty()) {
            return out;
        }
        if (y.contains(x)) {
            return out;
        }
        if (x.overlaps(y)) {
            if (y.lower_.is_closed()) {
                const Range lower_piece{x.lower_, Bound::flip_inclusion(y.lower_)};
                if (!lower_piece.is_empty()) {
                    out.push_back(lower_piece);
                }
            }
            if (y.upper_.is_closed()) {
                const Range upper_piece{Bound::flip_inclusion(y.upper_), x.upper_};
                if (!upper_piece.is_empty()) {
                    out.push_back(upper_piece);
                }
            }
        } else {
            out.push_back(x);
        }
        return out;
    }

private:
    Bound lower_ = Bound::open();
    Bound upper_ = Bound::open();
};

} // namespace whale::frange


// ==== rangeset (merged into Math.h) ====

// Rangeset: a set of disjoint ranges over an ordered element
// type, in the spirit of the engine's TRangeSet. Ranges live in
// whale::frange::Range (inclusive/exclusive/open bounds).
//
// Semantics carried over from the engine version:
//  - add() merges every range that overlaps OR adjoins the new
//    one into a single hull (bounds via min-lower / max-upper).
//  - merge() folds another set in range by range.
//  - contains(element) / contains(range) / overlaps() probe the
//    stored ranges.
//
// Own deviations, documented:
//  - Storage is always kept sorted and coalesced (the engine
//    appends and swap-removes, leaving insertion order).
//    ranges() therefore reads in ascending order.
//  - remove() is implemented (the engine's Remove is entirely
//    commented out): each stored range is replaced by its
//    frange difference pieces, splitting where needed.
//  - Adding an empty range is a no-op (the engine would store
//    it). min_bound()/max_bound() return std::optional instead
//    of a default open bound on an empty set.
//  - Whale additions: intersect()/difference() between sets,
//    contains_covered() (coverage by the union, which for this
//    coalesced storage equals contains() for non-empty ranges),
//    size() and total_measure().



namespace rangeset {

template <typename T>
class RangeSet {
    using Bound = frange::RangeBound<T>;
    using Range = frange::Range<T>;

public:
    using value_type = T;
    using range_type = Range;
    using bound_type = Bound;

    RangeSet() = default;

    RangeSet(std::initializer_list<Range> ranges) {
        for (const Range& range : ranges) {
            add(range);
        }
    }

    [[nodiscard]] bool empty() const noexcept { return ranges_.empty(); }
    [[nodiscard]] usize size() const noexcept { return ranges_.size(); }

    // Adds a range, coalescing all overlapping/adjoining ranges.
    // Empty ranges are ignored.
    void add(const Range& range) {
        if (range.is_empty()) {
            return;
        }
        std::vector<Range> all = ranges_;
        all.push_back(range);
        ranges_ = coalesce(std::move(all));
    }

    // Folds every range of other into this set.
    void merge(const RangeSet& other) {
        if (this == &other) {
            return;
        }
        for (const Range& range : other.ranges_) {
            add(range);
        }
    }

    // Removes a range, splitting stored ranges where needed.
    void remove(const Range& range) {
        if (range.is_empty() || ranges_.empty()) {
            return;
        }
        std::vector<Range> pieces;
        pieces.reserve(ranges_.size());
        for (const Range& stored : ranges_) {
            std::vector<Range> diff = Range::difference(stored, range);
            pieces.insert(pieces.end(), diff.begin(), diff.end());
        }
        ranges_ = coalesce(std::move(pieces));
    }

    void clear() noexcept { ranges_.clear(); }

    [[nodiscard]] bool contains(const T& element) const {
        for (const Range& range : ranges_) {
            if (range.contains(element)) {
                return true;
            }
            // Sorted storage: once a range starts past the
            // element and its lower bound is closed, stop.
            if (range.lower_bound().is_closed() && range.lower_bound_value() > element) {
                break;
            }
        }
        return false;
    }

    // True when a single stored range contains the whole range
    // (engine Contains semantics).
    [[nodiscard]] bool contains(const Range& range) const {
        for (const Range& stored : ranges_) {
            if (stored.contains(range)) {
                return true;
            }
        }
        return false;
    }

    // True when the union covers the whole range. For coalesced
    // storage this agrees with contains(range) on non-empty
    // ranges, but stays correct by construction.
    [[nodiscard]] bool contains_covered(const Range& range) const {
        std::vector<Range> remaining{range};
        for (const Range& stored : ranges_) {
            std::vector<Range> next;
            for (const Range& piece : remaining) {
                std::vector<Range> diff = Range::difference(piece, stored);
                next.insert(next.end(), diff.begin(), diff.end());
            }
            remaining = std::move(next);
            if (remaining.empty()) {
                return true;
            }
        }
        return !range.is_empty() && remaining.empty();
    }

    [[nodiscard]] bool overlaps(const Range& range) const {
        for (const Range& stored : ranges_) {
            if (stored.overlaps(range)) {
                return true;
            }
        }
        return false;
    }

    [[nodiscard]] bool overlaps(const RangeSet& other) const {
        for (const Range& range : other.ranges_) {
            if (overlaps(range)) {
                return true;
            }
        }
        return false;
    }

    [[nodiscard]] std::optional<Bound> min_bound() const {
        if (ranges_.empty()) {
            return std::nullopt;
        }
        return ranges_.front().lower_bound();
    }
    [[nodiscard]] std::optional<Bound> max_bound() const {
        if (ranges_.empty()) {
            return std::nullopt;
        }
        return ranges_.back().upper_bound();
    }
    [[nodiscard]] std::optional<T> min_bound_value() const {
        const std::optional<Bound> bound = min_bound();
        return (bound.has_value() && bound->is_closed())
                   ? std::optional<T>{bound->value}
                   : std::nullopt;
    }
    [[nodiscard]] std::optional<T> max_bound_value() const {
        const std::optional<Bound> bound = max_bound();
        return (bound.has_value() && bound->is_closed())
                   ? std::optional<T>{bound->value}
                   : std::nullopt;
    }
    [[nodiscard]] bool has_min_bound() const {
        return min_bound().has_value() && min_bound()->is_closed();
    }
    [[nodiscard]] bool has_max_bound() const {
        return max_bound().has_value() && max_bound()->is_closed();
    }

    // Pairwise-intersection set (own addition).
    [[nodiscard]] RangeSet intersect(const RangeSet& other) const {
        std::vector<Range> pieces;
        for (const Range& mine : ranges_) {
            for (const Range& theirs : other.ranges_) {
                Range part = Range::intersection(mine, theirs);
                if (!part.is_empty()) {
                    pieces.push_back(part);
                }
            }
        }
        RangeSet result;
        result.ranges_ = coalesce(std::move(pieces));
        return result;
    }

    // This set minus every range of other (own addition).
    [[nodiscard]] RangeSet difference(const RangeSet& other) const {
        RangeSet result = *this;
        for (const Range& range : other.ranges_) {
            result.remove(range);
        }
        return result;
    }

    // Sum of the stored ranges' sizes (frange size semantics:
    // open-bounded pieces contribute zero).
    template <typename Difference>
    [[nodiscard]] Difference total_measure() const {
        Difference total{};
        for (const Range& range : ranges_) {
            total = static_cast<Difference>(total + range.template size<Difference>());
        }
        return total;
    }

    [[nodiscard]] const std::vector<Range>& ranges() const noexcept { return ranges_; }

    bool operator==(const RangeSet&) const = default;

private:
    // Ascending order by lower bound: open first, then value,
    // inclusive before exclusive at equal values.
    static bool lower_less(const Bound& a, const Bound& b) {
        if (a.is_open() || b.is_open()) {
            return a.is_open() && !b.is_open();
        }
        if (a.value != b.value) {
            return a.value < b.value;
        }
        return a.is_inclusive() && b.is_exclusive();
    }

    // Sorts by lower bound and folds overlapping/adjoining
    // neighbours into single hulls. Input pieces must be
    // non-empty (callers guarantee; filtered again defensively).
    static std::vector<Range> coalesce(std::vector<Range> input) {
        std::vector<Range> sorted;
        sorted.reserve(input.size());
        for (const Range& range : input) {
            if (!range.is_empty()) {
                sorted.push_back(range);
            }
        }
        std::sort(sorted.begin(), sorted.end(),
                  [](const Range& a, const Range& b) {
                      return lower_less(a.lower_bound(), b.lower_bound());
                  });
        std::vector<Range> out;
        out.reserve(sorted.size());
        for (const Range& range : sorted) {
            if (!out.empty() && out.back().contiguous(range)) {
                Range& tail = out.back();
                tail = Range{Bound::min_lower(tail.lower_bound(), range.lower_bound()),
                             Bound::max_upper(tail.upper_bound(), range.upper_bound())};
            } else {
                out.push_back(range);
            }
        }
        return out;
    }

    std::vector<Range> ranges_;
};

} // namespace whale::rangeset


// ==== chclass (merged into Math.h) ====

// Chclass: ASCII character classification, the locale-free way.
// Every predicate works on the unsigned code of the character and
// is false outside ASCII (except the case converters, which leave
// non-ASCII codes untouched). This is deterministic across locales
// and platforms — the same answers as the C locale everywhere,
// unlike the CRT-backed predicates this API is modelled on.



namespace chclass {

// Unsigned code of a character value, avoiding sign extension
// (a signed char 0xD6 reads as 214, not -42).
template <typename C>
[[nodiscard]] constexpr u32 to_unsigned(C c) noexcept {
    static_assert(std::is_integral_v<C>, "chclass needs an integral character type");
    using Unsigned = std::make_unsigned_t<C>;
    return static_cast<u32>(static_cast<Unsigned>(c));
}

template <typename C>
[[nodiscard]] constexpr bool is_ascii(C c) noexcept {
    return to_unsigned(c) < 128u;
}
template <typename C>
[[nodiscard]] constexpr bool is_upper(C c) noexcept {
    const u32 code = to_unsigned(c);
    return code - static_cast<u32>('A') < 26u;
}
template <typename C>
[[nodiscard]] constexpr bool is_lower(C c) noexcept {
    const u32 code = to_unsigned(c);
    return code - static_cast<u32>('a') < 26u;
}
template <typename C>
[[nodiscard]] constexpr bool is_alpha(C c) noexcept {
    return is_upper(c) || is_lower(c);
}
template <typename C>
[[nodiscard]] constexpr bool is_digit(C c) noexcept {
    return to_unsigned(c) - static_cast<u32>('0') < 10u;
}
template <typename C>
[[nodiscard]] constexpr bool is_oct_digit(C c) noexcept {
    return to_unsigned(c) - static_cast<u32>('0') < 8u;
}
template <typename C>
[[nodiscard]] constexpr bool is_hex_digit(C c) noexcept {
    const u32 code = to_unsigned(c);
    return is_digit(c) || (code - static_cast<u32>('a') < 6u) || (code - static_cast<u32>('A') < 6u);
}
template <typename C>
[[nodiscard]] constexpr bool is_alphanumeric(C c) noexcept {
    return is_alpha(c) || is_digit(c);
}
template <typename C>
[[nodiscard]] constexpr bool is_whitespace(C c) noexcept {
    const u32 code = to_unsigned(c);
    // space, \t, \n, \v, \f, \r
    return code == ' ' || (code - static_cast<u32>('\t') < 5u);
}
template <typename C>
[[nodiscard]] constexpr bool is_linebreak(C c) noexcept {
    // \n, \v, \f, \r
    return to_unsigned(c) - static_cast<u32>('\n') < 4u;
}
template <typename C>
[[nodiscard]] constexpr bool is_control(C c) noexcept {
    return to_unsigned(c) < 32u || to_unsigned(c) == 127u;
}
template <typename C>
[[nodiscard]] constexpr bool is_print(C c) noexcept {
    const u32 code = to_unsigned(c);
    return code - 32u < 95u; // 32..126
}
template <typename C>
[[nodiscard]] constexpr bool is_graph(C c) noexcept {
    const u32 code = to_unsigned(c);
    return code - 33u < 94u; // 33..126
}
template <typename C>
[[nodiscard]] constexpr bool is_punct(C c) noexcept {
    return is_print(c) && !is_alphanumeric(c) && !is_whitespace(c);
}
template <typename C>
[[nodiscard]] constexpr bool is_underscore(C c) noexcept {
    return to_unsigned(c) == static_cast<u32>('_');
}
template <typename C>
[[nodiscard]] constexpr bool is_identifier_start(C c) noexcept {
    return is_alpha(c) || is_underscore(c);
}
template <typename C>
[[nodiscard]] constexpr bool is_identifier(C c) noexcept {
    return is_alphanumeric(c) || is_underscore(c);
}

// Case conversion, ASCII-only (other codes pass through).
template <typename C>
[[nodiscard]] constexpr C to_upper(C c) noexcept {
    const u32 code = to_unsigned(c);
    const u32 adjusted = code - ((code - static_cast<u32>('a') < 26u) << 5u);
    return static_cast<C>(adjusted);
}
template <typename C>
[[nodiscard]] constexpr C to_lower(C c) noexcept {
    const u32 code = to_unsigned(c);
    const u32 adjusted = code + ((code - static_cast<u32>('A') < 26u) << 5u);
    return static_cast<C>(adjusted);
}
template <typename C>
[[nodiscard]] constexpr C swap_case(C c) noexcept {
    return is_upper(c) ? to_lower(c) : (is_lower(c) ? to_upper(c) : c);
}

// Digit value for 0-9/a-z/A-Z (radix-style), or -1 when not a digit
// char at all.
template <typename C>
[[nodiscard]] constexpr i32 digit_value(C c) noexcept {
    const u32 code = to_unsigned(c);
    if (code - static_cast<u32>('0') < 10u) {
        return static_cast<i32>(code - static_cast<u32>('0'));
    }
    if (code - static_cast<u32>('a') < 26u) {
        return static_cast<i32>(code - static_cast<u32>('a')) + 10;
    }
    if (code - static_cast<u32>('A') < 26u) {
        return static_cast<i32>(code - static_cast<u32>('A')) + 10;
    }
    return -1;
}

} // namespace whale::chclass


// ==== kelvin (merged into Math.h) ====

// Kelvin: colour temperature as a working tool, not a number on a dial.
//
// blackbody_color approximates the Planckian locus with the standard
// piecewise polynomial fit (temperature/100 = t):
//   red   = clamp(t <= 66 ? 255 : 329.698727446 * (t-60)^-0.1332047592)
//   green = clamp(t <= 66 ? 99.4708025861*ln t - 161.1195681661
//                       : 288.1221695283 * (t-60)^-0.0755148492)
//   blue  = clamp(t >= 66 ? 255 : t <= 19 ? 0
//                       : 138.5177312231*ln(t-10) - 305.0447927307)
// normalized to [0, 1]. Temperatures clamp to [1000, 40000] K.
//
// white_balance_gains(source, target) converts "this shot was lit at
// source K, render as if target K" into per-channel multipliers with
// the green channel pinned to 1 (the usual grade convention: green is
// the reference, red/blue do the warming/cooling). Channels whose
// source blackbody component is ~0 (deep-blue at 1000 K) clamp their
// gain instead of exploding.



namespace kelvin {

// Blackbody colour at `kelvin`, channels in [0, 1] (raw, not renormalized:
// deep temperatures legitimately sit below 1 in green/blue).
[[nodiscard]] Vec3 blackbody_color(f32 kelvin);

// Per-channel gains to remap light from `source_kelvin` to `target_kelvin`,
// green normalized to 1, each gain clamped to [0, 8].
[[nodiscard]] Vec3 white_balance_gains(f32 source_kelvin, f32 target_kelvin);

// Applies gains to a colour.
[[nodiscard]] Vec3 apply_gains(const Vec3& color, const Vec3& gains);

// Convenience whole-buffer white balance. A size mismatch leaves it
// untouched.
void apply_white_balance(std::vector<Vec3>& image, int width, int height, f32 source_kelvin,
                         f32 target_kelvin);

} // namespace whale::kelvin


// ==== lincol (merged into Math.h) ====

// Lincol: linear-space float colour (RGBA, channels unbounded —
// HDR values above 1 and negatives are representable and preserved by
// arithmetic). This is the working type for lighting/PBR math; the
// byte sibling lives in swatch (sRGB-encoded Rgba8).
//
// Conventions chosen for fail-safe behaviour:
//  - Byte conversions clamp to [0,1] first; NaN reads as 0.
//  - lerp()/lerp_hsv() clamp t to [0,1]; desaturate() keeps alpha.
//  - Division by zero (scalar or channel) yields 0 for that channel
//    instead of inf/NaN.
//  - temperature colour clamps kelvin to [1000, 15000] (non-finite
//    reads as 6500) and clamps negative channels to 0, with no upper
//    clamp (values can exceed 1).


namespace lincol {

struct HsvCoord {
    f32 hue_degrees = 0.0f; // [0, 360)
    f32 saturation = 0.0f;  // [0, 1]
    f32 value = 0.0f;       // max channel, may exceed 1 (HDR)
    f32 alpha = 1.0f;
};

struct LinColor {
    f32 r = 0.0f;
    f32 g = 0.0f;
    f32 b = 0.0f;
    f32 a = 1.0f;

    // sRGB bytes -> linear (proper sRGB decode; alpha /255).
    [[nodiscard]] static LinColor from_srgb8(const swatch::Rgba8& color);
    // Bytes divided by 255 with no gamma (the UNORM view).
    [[nodiscard]] static LinColor reinterpret8(const swatch::Rgba8& color);
    // HSV with hue in degrees; saturation clamps to [0,1], value free.
    [[nodiscard]] static LinColor from_hsv(const HsvCoord& hsv);
    [[nodiscard]] static LinColor from_hsv(f32 hue_degrees, f32 saturation, f32 value,
                                           f32 alpha = 1.0f);
    // Byte HSV: hue byte spans [0,360) as h * 360/256.
    [[nodiscard]] static LinColor make_from_hsv8(u8 h, u8 s, u8 v, f32 alpha = 1.0f);
    // Planckian-locus colour for a kelvin temperature.
    [[nodiscard]] static LinColor from_temperature(f32 kelvin);

    // Linear -> sRGB bytes (encode, round-to-nearest).
    [[nodiscard]] swatch::Rgba8 to_srgb8() const;
    // Clamp to [0,1] and round-to-nearest, no gamma (GPU UNORM match).
    [[nodiscard]] swatch::Rgba8 quantize_round() const;
    // Clamp to [0,1] and truncate.
    [[nodiscard]] swatch::Rgba8 quantize_floor() const;

    [[nodiscard]] HsvCoord to_hsv() const;

    // Per-channel clamp (bounds swapped when inverted; NaN -> lo).
    [[nodiscard]] LinColor clamped(f32 lo = 0.0f, f32 hi = 1.0f) const;
    [[nodiscard]] LinColor with_alpha(f32 alpha) const { return LinColor{r, g, b, alpha}; }

    // Rec.709 weighted luminance (0.2126/0.7152/0.0722). Non-finite
    // channels contribute 0.
    [[nodiscard]] f64 luminance() const;
    // Largest RGB channel (alpha excluded; non-finite reads as 0).
    [[nodiscard]] f32 max_rgb() const;
    [[nodiscard]] bool is_almost_black(f32 tolerance = 1e-3f) const;

    // Blend toward the grey of equal luminance; alpha preserved.
    [[nodiscard]] LinColor desaturate(f32 amount) const;

    // RGB scaled by alpha (alpha itself unchanged), and back.
    [[nodiscard]] LinColor premultiplied() const;
    [[nodiscard]] LinColor unpremultiplied() const;

    // Euclidean RGBA distance.
    [[nodiscard]] f32 distance_to(const LinColor& other) const;

    // Channel by index, wrapping modulo 4 (r,g,b,a).
    [[nodiscard]] f32 component(int index) const;
    f32& component(int index);

    [[nodiscard]] bool equals(const LinColor& other, f32 tolerance = 1e-4f) const;

    LinColor operator+(const LinColor& other) const {
        return LinColor{r + other.r, g + other.g, b + other.b, a + other.a};
    }
    LinColor operator-(const LinColor& other) const {
        return LinColor{r - other.r, g - other.g, b - other.b, a - other.a};
    }
    LinColor operator*(const LinColor& other) const {
        return LinColor{r * other.r, g * other.g, b * other.b, a * other.a};
    }
    LinColor operator/(const LinColor& other) const;
    LinColor operator*(f32 scalar) const {
        return LinColor{r * scalar, g * scalar, b * scalar, a * scalar};
    }
    LinColor operator/(f32 scalar) const;

    LinColor& operator+=(const LinColor& other) {
        *this = *this + other;
        return *this;
    }
    LinColor& operator-=(const LinColor& other) {
        *this = *this - other;
        return *this;
    }
    LinColor& operator*=(const LinColor& other) {
        *this = *this * other;
        return *this;
    }
    LinColor& operator/=(const LinColor& other) {
        *this = *this / other;
        return *this;
    }
    LinColor& operator*=(f32 scalar) {
        *this = *this * scalar;
        return *this;
    }
    LinColor& operator/=(f32 scalar) {
        *this = *this / scalar;
        return *this;
    }

    bool operator==(const LinColor& other) const {
        return r == other.r && g == other.g && b == other.b && a == other.a;
    }
    bool operator!=(const LinColor& other) const { return !(*this == other); }
};

// Channel-linear interpolation, t clamped to [0, 1].
[[nodiscard]] LinColor lerp(const LinColor& from, const LinColor& to, f32 t);
// Interpolation through HSV space along the shortest hue path.
[[nodiscard]] LinColor lerp_hsv(const LinColor& from, const LinColor& to, f32 t);

} // namespace whale::lincol


// ==== normmat (merged into Math.h) ====

// Normmat: transforming directions correctly under non-uniform
// scale. Normals need the inverse-transpose of the model matrix;
// tangents use the plain linear part and are then re-orthogonalized
// against the transformed normal (the PBR tangent-frame step).
//
// Singular or non-finite matrices fail safe: normal_matrix() falls
// back to the identity, and the inverse transforms return their
// input unchanged. Outputs are normalized; degenerate inputs give
// the zero vector (or, for the tangent fallback, an arbitrary unit
// perpendicular to the normal).


namespace normmat {

// transpose(inverse(m)); identity when m is singular.
[[nodiscard]] Mat4 normal_matrix(const Mat4& matrix);

// Normal transformed by the normal matrix, normalized.
[[nodiscard]] Vec3 transform_normal(const Mat4& matrix, const Vec3& normal);

// Tangent transformed by the plain linear part, normalized
// (zero when the tangent collapses).
[[nodiscard]] Vec3 transform_tangent(const Mat4& matrix, const Vec3& tangent);

// Tangent frame step: transform both, orthogonalize the tangent
// against the transformed normal, normalize. When the tangent
// collapses, returns a unit perpendicular to the normal.
[[nodiscard]] Vec3 orthonormalized_tangent(const Mat4& matrix, const Vec3& tangent,
                                           const Vec3& normal);

// Inverse point/direction transforms (input unchanged when singular).
[[nodiscard]] Vec3 inverse_transform_position(const Mat4& matrix, const Vec3& point);
[[nodiscard]] Vec3 inverse_transform_direction(const Mat4& matrix, const Vec3& direction);

// Cofactor matrix of the upper-left 3x3 (embedded in a 4x4 with no
// translation). For invertible matrices its rows transform normals
// like the normal matrix, scaled by the determinant.
[[nodiscard]] Mat4 cofactor_matrix(const Mat4& matrix);

} // namespace whale::normmat


// ==== perlin (merged into Math.h) ====

// Perlin: Ken Perlin's improved gradient noise, seeded permutations.
//
// Gradient noise differs from the value noise in mottle in one crucial
// way: lattice points contribute *directional* gradients dotted with the
// offset to the sample, which is why Perlin fields look like flowing
// smoke instead of blurred checkerboards — and why the value is exactly
// zero at every lattice point. This implementation follows the improved
// noise construction (256-entry permutation table doubled, quintic
// smootherstep fade, cube-edge-midpoint gradients for 2D) with the table
// shuffled from the caller's seed, so different seeds give different
// fields from the same code path. Outputs span roughly [-1, 1]; fbm
// normalizes by total amplitude so it stays in that range too.


namespace perlin {

[[nodiscard]] f32 noise1d(f32 x, u32 seed = 0);
[[nodiscard]] f32 noise2d(f32 x, f32 y, u32 seed = 0);

// Amplitude-normalized octaves of noise2d: lacunarity > 1, gain in [0, 1]
// (both clamped/sanitized), octaves clamped to [1, 16].
[[nodiscard]] f32 fbm2d(f32 x, f32 y, int octaves, f32 lacunarity, f32 gain, u32 seed = 0);

} // namespace whale::perlin


// ==== radix (merged into Math.h) ====

// Radix: bytes as text — base64 and hex, the two encodings every format
// ends up needing (the automation host currently hand-rolls its own
// base64; this is the shared, tested home for both).
//
// Base64 decoding is strict and canonical: input length must be a
// multiple of 4, '=' padding may only appear as the final one or two
// characters, the unused trailing bits must be zero, and whitespace or
// any other character is an error carrying its byte offset. Hex decoding
// likewise requires even length and only hex digits (either case).



namespace radix {

struct DecodeError {
    usize offset = 0;
};

enum class Base64Alphabet : u8 {
    Standard, // '+', '/' (RFC 4648 Table 1)
    UrlSafe,  // '-', '_' (RFC 4648 Table 2)
};

[[nodiscard]] std::string base64_encode(std::span<const u8> bytes);
[[nodiscard]] std::string base64_encode(std::span<const u8> bytes, Base64Alphabet alphabet);
[[nodiscard]] bool base64_decode(std::string_view text, std::vector<u8>& out,
                                 DecodeError* error = nullptr);
[[nodiscard]] bool base64_decode(std::string_view text, std::vector<u8>& out,
                                 Base64Alphabet alphabet, DecodeError* error = nullptr);

[[nodiscard]] std::string hex_encode(std::span<const u8> bytes, bool uppercase = false);
[[nodiscard]] bool hex_decode(std::string_view text, std::vector<u8>& out,
                              DecodeError* error = nullptr);

// RFC 4648 base32 (alphabet A-Z2-7, '=' padding to a multiple of 8
// chars). Decoding is strict/canonical like base64: valid padding counts
// only (0/1/3/4/6), trailing bits zero, no whitespace.
[[nodiscard]] std::string base32_encode(std::span<const u8> bytes);
[[nodiscard]] bool base32_decode(std::string_view text, std::vector<u8>& out,
                                 DecodeError* error = nullptr);

// Percent-encoding (URI style): unreserved [A-Za-z0-9-_.~] pass through,
// everything else becomes %XX uppercase. Decoding accepts either hex
// case; '+' is literal (not a space) — this is path/segment encoding,
// not form encoding.
[[nodiscard]] std::string percent_encode(std::string_view text);
[[nodiscard]] bool percent_decode(std::string_view text, std::string& out,
                                  DecodeError* error = nullptr);

} // namespace whale::radix


// ==== endian (merged into Math.h) ====

// Endian: byte-order conversions. The swap primitives are plain
// shift/mask code (portable, no intrinsics required); the to/from_
// helpers convert between host order and little/big/network order
// conditional on the host the code was compiled for. Buffer IO is
// unaligned-safe (assembled byte by byte) and the span readers are
// checked: a short span yields nullopt instead of reading past the
// end. Pointer writers/readers assume enough room (documented
// precondition at each function).



namespace endian {

[[nodiscard]] constexpr bool host_is_little_endian() noexcept {
    return std::endian::native == std::endian::little;
}

[[nodiscard]] constexpr u16 swap16(u16 value) noexcept {
    return static_cast<u16>((value >> 8u) | (value << 8u));
}
[[nodiscard]] constexpr u32 swap32(u32 value) noexcept {
    return ((value >> 24u) & 0xFFu) | ((value >> 8u) & 0xFF00u) |
           ((value << 8u) & 0xFF0000u) | ((value << 24u) & 0xFF000000u);
}
[[nodiscard]] constexpr u64 swap64(u64 value) noexcept {
    value = ((value << 8u) & 0xFF00FF00FF00FF00ull) | ((value >> 8u) & 0x00FF00FF00FF00FFull);
    value = ((value << 16u) & 0xFFFF0000FFFF0000ull) | ((value >> 16u) & 0x0000FFFF0000FFFFull);
    return (value << 32u) | (value >> 32u);
}

// Generic swap for 1/2/4/8-byte integers and floats (floats swap
// their bit patterns). Other types are a compile error.
template <typename T>
[[nodiscard]] constexpr T byte_swap(T value) noexcept {
    static_assert(std::is_arithmetic_v<T>, "endian::byte_swap needs an arithmetic type");
    if constexpr (sizeof(T) == 1) {
        return value;
    } else if constexpr (std::is_floating_point_v<T>) {
        if constexpr (sizeof(T) == 4) {
            return std::bit_cast<T>(swap32(std::bit_cast<u32>(value)));
        } else {
            static_assert(sizeof(T) == 8, "endian::byte_swap supports float and double");
            return std::bit_cast<T>(swap64(std::bit_cast<u64>(value)));
        }
    } else if constexpr (sizeof(T) == 2) {
        return static_cast<T>(swap16(static_cast<u16>(value)));
    } else if constexpr (sizeof(T) == 4) {
        return static_cast<T>(swap32(static_cast<u32>(value)));
    } else if constexpr (sizeof(T) == 8) {
        return static_cast<T>(swap64(static_cast<u64>(value)));
    } else {
        static_assert(sizeof(T) == 1 || sizeof(T) == 2 || sizeof(T) == 4 || sizeof(T) == 8,
                      "endian::byte_swap supports only 1/2/4/8-byte types");
        return value;
    }
}

// Host <-> fixed-order conversions (identity when already in order).
[[nodiscard]] constexpr u16 to_little16(u16 value) noexcept {
    return host_is_little_endian() ? value : swap16(value);
}
[[nodiscard]] constexpr u16 from_little16(u16 value) noexcept { return to_little16(value); }
[[nodiscard]] constexpr u32 to_little32(u32 value) noexcept {
    return host_is_little_endian() ? value : swap32(value);
}
[[nodiscard]] constexpr u32 from_little32(u32 value) noexcept { return to_little32(value); }
[[nodiscard]] constexpr u64 to_little64(u64 value) noexcept {
    return host_is_little_endian() ? value : swap64(value);
}
[[nodiscard]] constexpr u64 from_little64(u64 value) noexcept { return to_little64(value); }

[[nodiscard]] constexpr u16 to_big16(u16 value) noexcept {
    return host_is_little_endian() ? swap16(value) : value;
}
[[nodiscard]] constexpr u16 from_big16(u16 value) noexcept { return to_big16(value); }
[[nodiscard]] constexpr u32 to_big32(u32 value) noexcept {
    return host_is_little_endian() ? swap32(value) : value;
}
[[nodiscard]] constexpr u32 from_big32(u32 value) noexcept { return to_big32(value); }
[[nodiscard]] constexpr u64 to_big64(u64 value) noexcept {
    return host_is_little_endian() ? swap64(value) : value;
}
[[nodiscard]] constexpr u64 from_big64(u64 value) noexcept { return to_big64(value); }

// Network order is big-endian.
[[nodiscard]] constexpr u16 to_network16(u16 value) noexcept { return to_big16(value); }
[[nodiscard]] constexpr u16 from_network16(u16 value) noexcept { return from_big16(value); }
[[nodiscard]] constexpr u32 to_network32(u32 value) noexcept { return to_big32(value); }
[[nodiscard]] constexpr u32 from_network32(u32 value) noexcept { return from_big32(value); }

// ---- Unaligned buffer IO. Pointer forms require enough room. ----
[[nodiscard]] inline u16 read_u16_le(const u8* data) noexcept {
    return static_cast<u16>(data[0] | (static_cast<u16>(data[1]) << 8u));
}
[[nodiscard]] inline u16 read_u16_be(const u8* data) noexcept {
    return static_cast<u16>((static_cast<u16>(data[0]) << 8u) | data[1]);
}
[[nodiscard]] inline u32 read_u32_le(const u8* data) noexcept {
    return static_cast<u32>(data[0]) | (static_cast<u32>(data[1]) << 8u) |
           (static_cast<u32>(data[2]) << 16u) | (static_cast<u32>(data[3]) << 24u);
}
[[nodiscard]] inline u32 read_u32_be(const u8* data) noexcept {
    return (static_cast<u32>(data[0]) << 24u) | (static_cast<u32>(data[1]) << 16u) |
           (static_cast<u32>(data[2]) << 8u) | static_cast<u32>(data[3]);
}
[[nodiscard]] inline u64 read_u64_le(const u8* data) noexcept {
    u64 value = 0;
    for (int i = 0; i < 8; ++i) {
        value |= static_cast<u64>(data[i]) << (8 * i);
    }
    return value;
}
[[nodiscard]] inline u64 read_u64_be(const u8* data) noexcept {
    u64 value = 0;
    for (int i = 0; i < 8; ++i) {
        value = (value << 8u) | data[i];
    }
    return value;
}
// Sign-extended 24-bit reads (audio samples and packed formats).
[[nodiscard]] inline i32 read_i24_le(const u8* data) noexcept {
    const i32 raw = static_cast<i32>(data[0]) | (static_cast<i32>(data[1]) << 8) |
                    (static_cast<i32>(data[2]) << 16);
    return (raw << 8) >> 8;
}
[[nodiscard]] inline i32 read_i24_be(const u8* data) noexcept {
    const i32 raw = (static_cast<i32>(data[0]) << 16) | (static_cast<i32>(data[1]) << 8) |
                    static_cast<i32>(data[2]);
    return (raw << 8) >> 8;
}

inline void write_u16_le(u8* data, u16 value) noexcept {
    data[0] = static_cast<u8>(value);
    data[1] = static_cast<u8>(value >> 8u);
}
inline void write_u16_be(u8* data, u16 value) noexcept {
    data[0] = static_cast<u8>(value >> 8u);
    data[1] = static_cast<u8>(value);
}
inline void write_u32_le(u8* data, u32 value) noexcept {
    data[0] = static_cast<u8>(value);
    data[1] = static_cast<u8>(value >> 8u);
    data[2] = static_cast<u8>(value >> 16u);
    data[3] = static_cast<u8>(value >> 24u);
}
inline void write_u32_be(u8* data, u32 value) noexcept {
    data[0] = static_cast<u8>(value >> 24u);
    data[1] = static_cast<u8>(value >> 16u);
    data[2] = static_cast<u8>(value >> 8u);
    data[3] = static_cast<u8>(value);
}
inline void write_u64_le(u8* data, u64 value) noexcept {
    for (int i = 0; i < 8; ++i) {
        data[i] = static_cast<u8>(value >> (8 * i));
    }
}
inline void write_u64_be(u8* data, u64 value) noexcept {
    for (int i = 0; i < 8; ++i) {
        data[i] = static_cast<u8>(value >> (8 * (7 - i)));
    }
}
// Low 24 bits of the value, sign preserved on read-back.
inline void write_i24_le(u8* data, i32 value) noexcept {
    const u32 bits = static_cast<u32>(value);
    data[0] = static_cast<u8>(bits);
    data[1] = static_cast<u8>(bits >> 8u);
    data[2] = static_cast<u8>(bits >> 16u);
}
inline void write_i24_be(u8* data, i32 value) noexcept {
    const u32 bits = static_cast<u32>(value);
    data[0] = static_cast<u8>(bits >> 16u);
    data[1] = static_cast<u8>(bits >> 8u);
    data[2] = static_cast<u8>(bits);
}

// Checked span readers: nullopt when the span is too short.
[[nodiscard]] inline std::optional<u16> read_u16_le_span(std::span<const u8> data) noexcept {
    if (data.size() < 2) {
        return std::nullopt;
    }
    return read_u16_le(data.data());
}
[[nodiscard]] inline std::optional<u16> read_u16_be_span(std::span<const u8> data) noexcept {
    if (data.size() < 2) {
        return std::nullopt;
    }
    return read_u16_be(data.data());
}
[[nodiscard]] inline std::optional<u32> read_u32_le_span(std::span<const u8> data) noexcept {
    if (data.size() < 4) {
        return std::nullopt;
    }
    return read_u32_le(data.data());
}
[[nodiscard]] inline std::optional<u32> read_u32_be_span(std::span<const u8> data) noexcept {
    if (data.size() < 4) {
        return std::nullopt;
    }
    return read_u32_be(data.data());
}
[[nodiscard]] inline std::optional<u64> read_u64_le_span(std::span<const u8> data) noexcept {
    if (data.size() < 8) {
        return std::nullopt;
    }
    return read_u64_le(data.data());
}
[[nodiscard]] inline std::optional<u64> read_u64_be_span(std::span<const u8> data) noexcept {
    if (data.size() < 8) {
        return std::nullopt;
    }
    return read_u64_be(data.data());
}
[[nodiscard]] inline std::optional<i32> read_i24_le_span(std::span<const u8> data) noexcept {
    if (data.size() < 3) {
        return std::nullopt;
    }
    return read_i24_le(data.data());
}
[[nodiscard]] inline std::optional<i32> read_i24_be_span(std::span<const u8> data) noexcept {
    if (data.size() < 3) {
        return std::nullopt;
    }
    return read_i24_be(data.data());
}

// In-place byte reversal of a whole buffer.
inline void reverse_bytes(std::span<u8> data) noexcept {
    std::size_t i = 0;
    std::size_t j = data.size();
    while (j > 0 && i < --j) {
        const u8 tmp = data[i];
        data[i] = data[j];
        data[j] = tmp;
        ++i;
    }
}

} // namespace whale::endian


// ==== bits (merged into Math.h) ====

// Bits: a growable array of bits with the usual set algebra.
//
// Unlike std::bitset the size is a runtime value. Bits past the end read
// as zero on get(), and set/clear/toggle outside the current size are
// ignored (resize() first if you need them). Bitwise compound ops work
// on the overlapping prefix when sizes differ and leave this set's size
// unchanged. Words beyond the last valid bit are always kept zeroed, so
// count()/operator== never see garbage padding.



namespace bits {

class BitSet {
public:
    BitSet() = default;
    explicit BitSet(usize bit_count) { resize(bit_count, false); }

    [[nodiscard]] usize size() const { return bit_count_; }
    [[nodiscard]] bool empty() const { return bit_count_ == 0; }

    // Resizes, preserving existing bits; new bits take `fill`.
    void resize(usize bit_count, bool fill = false);

    [[nodiscard]] bool get(usize index) const;
    void set(usize index, bool value = true);
    void clear_bit(usize index) { set(index, false); }
    void toggle(usize index);
    void flip_all();

    [[nodiscard]] usize count() const;
    [[nodiscard]] bool any() const { return count() > 0; }
    [[nodiscard]] bool all() const { return bit_count_ > 0 && count() == bit_count_; }
    [[nodiscard]] bool none() const { return count() == 0; }

    void clear_all();

    BitSet& operator&=(const BitSet& other);
    BitSet& operator|=(const BitSet& other);
    BitSet& operator^=(const BitSet& other);

    bool operator==(const BitSet& other) const;
    bool operator!=(const BitSet& other) const { return !(*this == other); }

    // Raw words (size = ceil(bits/64)); exposed for serialization.
    [[nodiscard]] const std::vector<u64>& words() const { return words_; }

private:
    [[nodiscard]] usize word_count_for(usize bits) const { return (bits + 63) / 64; }

    std::vector<u64> words_;
    usize bit_count_ = 0;
};

} // namespace whale::bits


// ==== swatch (merged into Math.h) ====

// Swatch: packed 8-bit RGBA colour and its conversions — the byte-sized
// companion to the float Vec3 colours used everywhere else.
//
// Stored channels are sRGB-encoded bytes (the usual texture/display
// convention). Two ways back to linear, mirroring the distinction the
// engine color types draw:
//  - decode_srgb(): proper sRGB electro-optical decode per channel.
//  - reinterpret_linear(): raw /255 with no gamma (the UNORM view).
// quantize_round() goes the other way without gamma (round-to-nearest,
// matching GPU UNORM conversion); from_linear_srgb() encodes first.
//
// HSV here operates on the stored byte channels normalized, with hue in
// degrees. distinct_color spins hue by the golden angle per seed step
// (seed * phi * hue_rotation), the classic palette-scatter trick.


namespace swatch {

struct Rgba8 {
    u8 r = 0;
    u8 g = 0;
    u8 b = 0;
    u8 a = 255;

    bool operator==(const Rgba8& other) const {
        return r == other.r && g == other.g && b == other.b && a == other.a;
    }
    bool operator!=(const Rgba8& other) const { return !(*this == other); }
};

struct Hsv {
    f64 hue = 0.0;        // degrees [0, 360)
    f64 saturation = 0.0; // [0, 1]
    f64 value = 0.0;      // [0, 1]
};

// Round-to-nearest UNORM quantization (no gamma), NaNs read as 0.
[[nodiscard]] Rgba8 quantize_round(const Vec3& linear_rgb, f32 alpha = 1.0f);
// sRGB-encode then quantize round.
[[nodiscard]] Rgba8 from_linear_srgb(const Vec3& linear_rgb, f32 alpha = 1.0f);

// Byte channels divided by 255, no gamma.
[[nodiscard]] Vec3 reinterpret_linear(const Rgba8& color);
// sRGB-decoded channels (alpha also /255).
[[nodiscard]] Vec3 decode_srgb(const Rgba8& color);

[[nodiscard]] Hsv to_hsv(const Rgba8& color);
[[nodiscard]] Rgba8 from_hsv(const Hsv& hsv, u8 alpha = 255);

// Deterministic scatter colour: hue = seed * phi * hue_rotation (deg).
[[nodiscard]] Rgba8 distinct_color(i32 seed, f64 saturation = 1.0, f64 value = 1.0,
                                   f64 hue_rotation = 180.0);

// Packed (r<<24)|(g<<16)|(b<<8)|a and back.
[[nodiscard]] u32 pack(const Rgba8& color);
[[nodiscard]] Rgba8 unpack(u32 packed);

// Per-channel byte-space lerp, rounded (t clamped to [0, 1]).
[[nodiscard]] Rgba8 lerp(const Rgba8& from, const Rgba8& to, f64 t);

} // namespace whale::swatch


// ==== bezier (merged into Math.h) ====

// Bezier: the cubic and quadratic Bezier curves, templated over the
// core vector types (Vec2 and Vec3 both work).
//
// Evaluation follows de Casteljau's algorithm (numerically kind at the
// ends), tangents are analytic derivatives, subdivision splits a cubic
// at t into two cubics that retrace the same curve exactly, and length
// integrates the speed numerically (Simpson-free plane sampling of the
// derivative magnitude — deterministic for a given sample count).
// t clamps to [0, 1]; non-finite input reads as 0.



namespace bezier {

namespace detail {
inline f32 clamp01_or_zero(f32 value) {
    if (!std::isfinite(value)) {
        return 0.0f;
    }
    return std::clamp(value, 0.0f, 1.0f);
}
} // namespace detail

template <typename V>
[[nodiscard]] V cubic_point(const V& p0, const V& p1, const V& p2, const V& p3, f32 t) {
    const f32 clamped = detail::clamp01_or_zero(t);
    const V a = p0 + (p1 - p0) * clamped;
    const V b = p1 + (p2 - p1) * clamped;
    const V c = p2 + (p3 - p2) * clamped;
    const V ab = a + (b - a) * clamped;
    const V bc = b + (c - b) * clamped;
    return ab + (bc - ab) * clamped;
}

template <typename V>
[[nodiscard]] V cubic_tangent(const V& p0, const V& p1, const V& p2, const V& p3, f32 t) {
    const f32 clamped = detail::clamp01_or_zero(t);
    const f32 u = 1.0f - clamped;
    return (p1 - p0) * (3.0f * u * u) + (p2 - p1) * (6.0f * u * clamped) + (p3 - p2) * (3.0f * clamped * clamped);
}

template <typename V>
[[nodiscard]] V quadratic_point(const V& p0, const V& p1, const V& p2, f32 t) {
    const f32 clamped = detail::clamp01_or_zero(t);
    const V a = p0 + (p1 - p0) * clamped;
    const V b = p1 + (p2 - p1) * clamped;
    return a + (b - a) * clamped;
}

template <typename V>
[[nodiscard]] V quadratic_tangent(const V& p0, const V& p1, const V& p2, f32 t) {
    const f32 clamped = detail::clamp01_or_zero(t);
    return (p1 - p0) * (2.0f * (1.0f - clamped)) + (p2 - p1) * (2.0f * clamped);
}

// Splits a cubic at t into {left, right} cubics retracing the same curve.
template <typename V>
[[nodiscard]] std::pair<std::array<V, 4>, std::array<V, 4>> subdivide_cubic(const V& p0, const V& p1,
                                                                            const V& p2, const V& p3,
                                                                            f32 t) {
    const f32 clamped = detail::clamp01_or_zero(t);
    const V a = p0 + (p1 - p0) * clamped;
    const V b = p1 + (p2 - p1) * clamped;
    const V c = p2 + (p3 - p2) * clamped;
    const V ab = a + (b - a) * clamped;
    const V bc = b + (c - b) * clamped;
    const V mid = ab + (bc - ab) * clamped;
    return {std::array<V, 4>{p0, a, ab, mid}, std::array<V, 4>{mid, bc, c, p3}};
}

// Arc length by midpoint sampling of |dP/dt| (`samples` clamped [1, 4096]).
template <typename V>
[[nodiscard]] f32 cubic_length(const V& p0, const V& p1, const V& p2, const V& p3, int samples = 32) {
    const int taps = std::clamp(samples, 1, 4096);
    f32 total = 0.0f;
    for (int i = 0; i < taps; ++i) {
        const f32 t = (static_cast<f32>(i) + 0.5f) / static_cast<f32>(taps);
        total += length(cubic_tangent(p0, p1, p2, p3, t));
    }
    return total / static_cast<f32>(taps);
}

} // namespace whale::bezier


} // namespace whale
