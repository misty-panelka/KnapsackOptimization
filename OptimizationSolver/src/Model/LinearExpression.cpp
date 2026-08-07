#include "solver/Model/LinearExpression.hpp"

#include <utility>

namespace solver::model {

    LinearExpression& LinearExpression::add_term(core::Index variable_index, double coefficient) {
        terms_[variable_index] += coefficient;
        return *this;
    }

    LinearExpression& LinearExpression::set_constant(double constant) noexcept {
        constant_ = constant;
        return *this;
    }

    double LinearExpression::coefficient_of(core::Index variable_index) const noexcept {
        const auto it = terms_.find(variable_index);
        return it == terms_.end() ? 0.0 : it->second;
    }

    double LinearExpression::evaluate(const core::Vector& values) const {
        double sum = constant_;
        for (const auto& [variable_index, coefficient] : terms_) {
            sum += coefficient * values(variable_index);
        }
        return sum;
    }

    LinearExpression& LinearExpression::operator+=(const LinearExpression& other) {
        for (const auto& [variable_index, coefficient] : other.terms_) {
            terms_[variable_index] += coefficient;
        }
        constant_ += other.constant_;
        return *this;
    }

    LinearExpression& LinearExpression::operator-=(const LinearExpression& other) {
        for (const auto& [variable_index, coefficient] : other.terms_) {
            terms_[variable_index] -= coefficient;
        }
        constant_ -= other.constant_;
        return *this;
    }

    LinearExpression LinearExpression::operator-() const {
        LinearExpression result;
        for (const auto& [variable_index, coefficient] : terms_) {
            result.terms_[variable_index] = -coefficient;
        }
        result.constant_ = -constant_;
        return result;
    }

    LinearExpression operator*(double coefficient, const Variable& variable) {
        LinearExpression expression;
        expression.add_term(variable.index(), coefficient);
        return expression;
    }

    LinearExpression operator*(const Variable& variable, double coefficient) {
        return coefficient * variable;
    }

    LinearExpression operator+(const Variable& lhs, const Variable& rhs) {
        LinearExpression result;
        result.add_term(lhs.index(), 1.0);
        result.add_term(rhs.index(), 1.0);
        return result;
    }

    LinearExpression operator+(LinearExpression lhs, const Variable& rhs) {
        lhs.add_term(rhs.index(), 1.0);
        return lhs;
    }

    LinearExpression operator+(const Variable& lhs, LinearExpression rhs) {
        rhs.add_term(lhs.index(), 1.0);
        return rhs;
    }

    LinearExpression operator+(LinearExpression lhs, LinearExpression rhs) {
        lhs += rhs;
        return lhs;
    }

    LinearExpression operator+(const Variable& lhs, double constant) {
        LinearExpression result;
        result.add_term(lhs.index(), 1.0);
        result.set_constant(constant);
        return result;
    }

    LinearExpression operator+(double constant, const Variable& rhs) {
        return rhs + constant;
    }

    LinearExpression operator+(LinearExpression lhs, double constant) {
        lhs.set_constant(lhs.constant() + constant);
        return lhs;
    }

    LinearExpression operator+(double constant, LinearExpression rhs) {
        return std::move(rhs) + constant;
    }

    LinearExpression operator-(const Variable& variable) {
        LinearExpression result;
        result.add_term(variable.index(), -1.0);
        return result;
    }

    LinearExpression operator-(const Variable& lhs, const Variable& rhs) {
        LinearExpression result;
        result.add_term(lhs.index(), 1.0);
        result.add_term(rhs.index(), -1.0);
        return result;
    }

    LinearExpression operator-(LinearExpression lhs, const Variable& rhs) {
        lhs.add_term(rhs.index(), -1.0);
        return lhs;
    }

    LinearExpression operator-(const Variable& lhs, LinearExpression rhs) {
        LinearExpression result = -std::move(rhs);
        result.add_term(lhs.index(), 1.0);
        return result;
    }

    LinearExpression operator-(LinearExpression lhs, LinearExpression rhs) {
        lhs -= rhs;
        return lhs;
    }

    LinearExpression operator-(const Variable& lhs, double constant) {
        LinearExpression result;
        result.add_term(lhs.index(), 1.0);
        result.set_constant(-constant);
        return result;
    }

    LinearExpression operator-(double constant, const Variable& rhs) {
        LinearExpression result = -rhs;
        result.set_constant(result.constant() + constant);
        return result;
    }

    LinearExpression operator-(LinearExpression lhs, double constant) {
        lhs.set_constant(lhs.constant() - constant);
        return lhs;
    }

    LinearExpression operator-(double constant, LinearExpression rhs) {
        LinearExpression result = -std::move(rhs);
        result.set_constant(result.constant() + constant);
        return result;
    }

}
