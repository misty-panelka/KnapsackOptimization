#ifndef SOLVER_ISOLVER_HPP
#define SOLVER_ISOLVER_HPP

#include <memory>
#include <vector>

#include "solver/Model/Variable.hpp"
#include "solver/Solution.hpp"

namespace solver::model {
    class Model;
}

namespace solver {

    class ISolver {
    public:
        virtual ~ISolver() = default;

        [[nodiscard]] virtual Solution solve(std::shared_ptr<const model::Model> problem) = 0;
    };

    class ILinearRelaxationSolver : public ISolver {
    public:
        [[nodiscard]] virtual Solution solve_relaxation(
            std::shared_ptr<const model::Model> problem,
            const std::vector<model::VariableBounds>& bound_overrides) = 0;
    };

}

#endif
