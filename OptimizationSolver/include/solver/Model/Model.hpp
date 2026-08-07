#ifndef SOLVER_MODEL_MODEL_HPP
#define SOLVER_MODEL_MODEL_HPP

#include <string>
#include <vector>

#include "solver/Core/Types.hpp"
#include "solver/Model/Constraint.hpp"
#include "solver/Model/Objective.hpp"
#include "solver/Model/Variable.hpp"

namespace solver::model {

    class Model {
    public:
        Model() = default;
        explicit Model(std::string name) : name_(std::move(name)) {}

        core::Index add_variable(std::string name,
            VariableBounds bounds,
            core::VariableType type = core::VariableType::Continuous);

        core::Index add_constraint(std::string name,
            LinearExpression expression,
            core::ConstraintSense sense,
            double rhs);

        void set_objective(LinearExpression expression, core::ObjectiveSense sense);

        [[nodiscard]] const std::string& name() const noexcept { return name_; }
        [[nodiscard]] const std::vector<Variable>& variables() const noexcept { return variables_; }
        [[nodiscard]] const std::vector<LinearConstraint>& constraints() const noexcept {
            return constraints_;
        }
        [[nodiscard]] const ObjectiveFunction& objective() const noexcept { return objective_; }

        [[nodiscard]] const Variable& variable(core::Index index) const { return variables_.at(static_cast<std::size_t>(index)); }
        [[nodiscard]] core::Index num_variables() const noexcept {
            return static_cast<core::Index>(variables_.size());
        }
        [[nodiscard]] core::Index num_constraints() const noexcept {
            return static_cast<core::Index>(constraints_.size());
        }

        [[nodiscard]] bool has_integer_variables() const noexcept;

    private:
        std::string name_;
        std::vector<Variable> variables_;
        std::vector<LinearConstraint> constraints_;
        ObjectiveFunction objective_;
    };

}

#endif
