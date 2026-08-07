#ifndef SOLVER_MODEL_OBJECTIVE_HPP
#define SOLVER_MODEL_OBJECTIVE_HPP

#include "solver/Core/Types.hpp"
#include "solver/Model/LinearExpression.hpp"

namespace solver::model {

    class ObjectiveFunction {
    public:
        ObjectiveFunction() = default;

        ObjectiveFunction(LinearExpression expression, core::ObjectiveSense sense)
            : expression_(std::move(expression)), sense_(sense) {}

        [[nodiscard]] const LinearExpression& expression() const noexcept { return expression_; }
        [[nodiscard]] core::ObjectiveSense sense() const noexcept { return sense_; }

    private:
        LinearExpression expression_;
        core::ObjectiveSense sense_ = core::ObjectiveSense::Minimize;
    };

}

#endif
