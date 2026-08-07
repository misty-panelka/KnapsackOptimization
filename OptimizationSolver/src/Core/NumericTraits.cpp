#include "solver/Core/NumericTraits.hpp"

#include <algorithm>
#include <cmath>

namespace solver::core {

    bool Tolerance::is_equal(double a, double b) const noexcept {
        const double scale = std::max({1.0, std::abs(a), std::abs(b)});
        return std::abs(a - b) <= epsilon_ * scale;
    }

    bool Tolerance::is_less_than(double a, double b) const noexcept {
        return a < b && !is_equal(a, b);
    }

    bool Tolerance::is_greater_than(double a, double b) const noexcept {
        return a > b && !is_equal(a, b);
    }

    bool Tolerance::is_less_or_equal(double a, double b) const noexcept {
        return a < b || is_equal(a, b);
    }

    bool Tolerance::is_greater_or_equal(double a, double b) const noexcept {
        return a > b || is_equal(a, b);
    }

    bool Tolerance::is_zero(double a) const noexcept {
        return std::abs(a) <= epsilon_;
    }

    bool Tolerance::is_integral(double value) const noexcept {
        return is_zero(value - std::round(value));
    }

    double Tolerance::snap_to_integer_if_close(double value) const noexcept {
        const double rounded = std::round(value);
        return is_zero(value - rounded) ? rounded : value;
    }

}
