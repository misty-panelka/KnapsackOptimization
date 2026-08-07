#ifndef SOLVER_CORE_NUMERICTRAITS_HPP
#define SOLVER_CORE_NUMERICTRAITS_HPP

#include <Eigen/Core>

#include "solver/Core/Types.hpp"

namespace solver::core {

    class Tolerance {
    public:
        explicit constexpr Tolerance(double epsilon = Eigen::NumTraits<double>::dummy_precision())
            : epsilon_(epsilon) {}

        [[nodiscard]] constexpr double epsilon() const noexcept { return epsilon_; }

        [[nodiscard]] bool is_equal(double a, double b) const noexcept;
        [[nodiscard]] bool is_less_than(double a, double b) const noexcept;
        [[nodiscard]] bool is_greater_than(double a, double b) const noexcept;
        [[nodiscard]] bool is_less_or_equal(double a, double b) const noexcept;
        [[nodiscard]] bool is_greater_or_equal(double a, double b) const noexcept;
        [[nodiscard]] bool is_zero(double a) const noexcept;
        [[nodiscard]] bool is_integral(double value) const noexcept;
        [[nodiscard]] double snap_to_integer_if_close(double value) const noexcept;

    private:
        double epsilon_;
    };

    inline constexpr Tolerance default_tolerance{};

}

#endif
