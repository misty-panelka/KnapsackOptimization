#ifndef SOLVER_MODEL_CONSTRAINT_HPP
#define SOLVER_MODEL_CONSTRAINT_HPP

#include <string>
#include <utility>

#include "solver/Core/Types.hpp"
#include "solver/Model/LinearExpression.hpp"

namespace solver::model {

    class LinearConstraint {
    public:
        LinearConstraint(std::string name,
            LinearExpression expression,
            core::ConstraintSense sense,
            double rhs)
            : name_(std::move(name)),
            expression_(std::move(expression)),
            sense_(sense),
            rhs_(rhs) {}

        [[nodiscard]] const std::string& name() const noexcept { return name_; }
        [[nodiscard]] const LinearExpression& expression() const noexcept { return expression_; }
        [[nodiscard]] core::ConstraintSense sense() const noexcept { return sense_; }
        [[nodiscard]] double rhs() const noexcept { return rhs_; }

    private:
        std::string name_;
        LinearExpression expression_;
        core::ConstraintSense sense_;
        double rhs_;
    };

}

#endif
