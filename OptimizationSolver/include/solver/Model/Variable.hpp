#ifndef SOLVER_MODEL_VARIABLE_HPP
#define SOLVER_MODEL_VARIABLE_HPP

#include <string>

#include "solver/Core/Types.hpp"

namespace solver::model {

    struct VariableBounds {
        double lower = 0.0;
        double upper = core::infinity;

        [[nodiscard]] static constexpr VariableBounds non_negative() noexcept {
            return VariableBounds{0.0, core::infinity};
        }

        [[nodiscard]] static constexpr VariableBounds free() noexcept {
            return VariableBounds{-core::infinity, core::infinity};
        }

        [[nodiscard]] static constexpr VariableBounds binary() noexcept {
            return VariableBounds{0.0, 1.0};
        }

        [[nodiscard]] static constexpr VariableBounds fixed(double value) noexcept {
            return VariableBounds{value, value};
        }
    };

    class Variable {
    public:
        Variable(std::string name,
            core::Index index,
            VariableBounds bounds,
            core::VariableType type = core::VariableType::Continuous)
            : name_(std::move(name)), index_(index), bounds_(bounds), type_(type) {}

        [[nodiscard]] const std::string& name() const noexcept { return name_; }
        [[nodiscard]] core::Index index() const noexcept { return index_; }
        [[nodiscard]] const VariableBounds& bounds() const noexcept { return bounds_; }
        [[nodiscard]] core::VariableType type() const noexcept { return type_; }

        [[nodiscard]] bool is_integer() const noexcept {
            return type_ == core::VariableType::Integer || type_ == core::VariableType::Binary;
        }

    private:
        std::string name_;
        core::Index index_;
        VariableBounds bounds_;
        core::VariableType type_;
    };

}

#endif
