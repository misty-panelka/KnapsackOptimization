#ifndef SOLVER_MODEL_LINEAREXPRESSION_HPP
#define SOLVER_MODEL_LINEAREXPRESSION_HPP

#include <unordered_map>

#include "solver/Core/Types.hpp"
#include "solver/Model/Variable.hpp"

namespace solver::model {

    class LinearExpression {
    public:
        LinearExpression() = default;
        explicit LinearExpression(double constant) : constant_(constant) {}

        LinearExpression& add_term(core::Index variable_index, double coefficient);

        LinearExpression& set_constant(double constant) noexcept;

        [[nodiscard]] double constant() const noexcept { return constant_; }

        [[nodiscard]] const std::unordered_map<core::Index, double>& terms() const noexcept {
            return terms_;
        }

        [[nodiscard]] double coefficient_of(core::Index variable_index) const noexcept;

        [[nodiscard]] double evaluate(const core::Vector& values) const;

        LinearExpression& operator+=(const LinearExpression& other);

        LinearExpression& operator-=(const LinearExpression& other);

        [[nodiscard]] LinearExpression operator-() const;

    private:
        std::unordered_map<core::Index, double> terms_;
        double constant_ = 0.0;
    };

    [[nodiscard]] LinearExpression operator*(double coefficient, const Variable& variable);
    [[nodiscard]] LinearExpression operator*(const Variable& variable, double coefficient);

    [[nodiscard]] LinearExpression operator+(const Variable& lhs, const Variable& rhs);
    [[nodiscard]] LinearExpression operator+(LinearExpression lhs, const Variable& rhs);
    [[nodiscard]] LinearExpression operator+(const Variable& lhs, LinearExpression rhs);
    [[nodiscard]] LinearExpression operator+(LinearExpression lhs, LinearExpression rhs);
    [[nodiscard]] LinearExpression operator+(const Variable& lhs, double constant);
    [[nodiscard]] LinearExpression operator+(double constant, const Variable& rhs);
    [[nodiscard]] LinearExpression operator+(LinearExpression lhs, double constant);
    [[nodiscard]] LinearExpression operator+(double constant, LinearExpression rhs);

    [[nodiscard]] LinearExpression operator-(const Variable& variable);
    [[nodiscard]] LinearExpression operator-(const Variable& lhs, const Variable& rhs);
    [[nodiscard]] LinearExpression operator-(LinearExpression lhs, const Variable& rhs);
    [[nodiscard]] LinearExpression operator-(const Variable& lhs, LinearExpression rhs);
    [[nodiscard]] LinearExpression operator-(LinearExpression lhs, LinearExpression rhs);
    [[nodiscard]] LinearExpression operator-(const Variable& lhs, double constant);
    [[nodiscard]] LinearExpression operator-(double constant, const Variable& rhs);
    [[nodiscard]] LinearExpression operator-(LinearExpression lhs, double constant);
    [[nodiscard]] LinearExpression operator-(double constant, LinearExpression rhs);

}

#endif
