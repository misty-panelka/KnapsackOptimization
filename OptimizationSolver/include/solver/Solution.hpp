#ifndef SOLVER_SOLUTION_HPP
#define SOLVER_SOLUTION_HPP

#include <string>

#include "solver/Core/Types.hpp"

namespace solver {

    struct Solution {
        core::SolverStatus status = core::SolverStatus::NotSolved;
        double objective_value = 0.0;
        core::Vector variable_values;
        int iterations = 0;
        std::string message;

        [[nodiscard]] bool is_optimal() const noexcept {
            return status == core::SolverStatus::Optimal;
        }
    };

}

#endif
