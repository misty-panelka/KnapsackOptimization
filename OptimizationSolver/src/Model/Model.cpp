#include "solver/Model/Model.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace solver::model {

    namespace {

        void validate_referenced_variables(const LinearExpression& expression,
            core::Index num_variables,
            const char* caller_name) {
            for (const auto& [variable_index, coefficient] : expression.terms()) {
                (void)coefficient;
                if (variable_index < 0 || variable_index >= num_variables) {
                    throw std::out_of_range(std::string(caller_name) +
                        ": expression references unknown variable index " +
                        std::to_string(variable_index));
                }
            }
        }

    }

    core::Index Model::add_variable(std::string name, VariableBounds bounds, core::VariableType type) {
        const bool name_already_used = std::any_of(
            variables_.begin(), variables_.end(),
            [&name](const Variable& existing) { return existing.name() == name; });
        if (name_already_used) {
            throw std::invalid_argument("Model::add_variable: duplicate variable name '" + name + "'");
        }

        const core::Index index = static_cast<core::Index>(variables_.size());
        variables_.emplace_back(std::move(name), index, bounds, type);
        return index;
    }

    core::Index Model::add_constraint(std::string name,
        LinearExpression expression,
        core::ConstraintSense sense,
        double rhs) {
        validate_referenced_variables(expression, num_variables(), "Model::add_constraint");

        const core::Index index = static_cast<core::Index>(constraints_.size());
        constraints_.emplace_back(std::move(name), std::move(expression), sense, rhs);
        return index;
    }

    void Model::set_objective(LinearExpression expression, core::ObjectiveSense sense) {
        validate_referenced_variables(expression, num_variables(), "Model::set_objective");
        objective_ = ObjectiveFunction(std::move(expression), sense);
    }

    bool Model::has_integer_variables() const noexcept {
        return std::any_of(variables_.begin(), variables_.end(),
            [](const Variable& variable) { return variable.is_integer(); });
    }

}
