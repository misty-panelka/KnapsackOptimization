#ifndef SOLVER_SIMPLEX_SIMPLEXSOLVER_HPP
#define SOLVER_SIMPLEX_SIMPLEXSOLVER_HPP

#include <memory>
#include <vector>

#include "solver/Core/NumericTraits.hpp"
#include "solver/ISolver.hpp"
#include "solver/Model/Model.hpp"
#include "solver/Simplex/SimplexTableau.hpp"
#include "solver/Solution.hpp"

namespace solver::simplex {

    struct SimplexConfig {
        core::Tolerance tolerance = core::default_tolerance;
        int max_iterations = 10'000;
    };

    class SimplexSolver final : public ILinearRelaxationSolver {
    public:
        explicit SimplexSolver(SimplexConfig config = {});

        [[nodiscard]] Solution solve(std::shared_ptr<const model::Model> problem) override;

        [[nodiscard]] Solution solve_relaxation(
            std::shared_ptr<const model::Model> problem,
            const std::vector<model::VariableBounds>& bound_overrides) override;

    private:
        [[nodiscard]] std::unique_ptr<SimplexTableau> build_tableau(
            const model::Model& problem,
            const std::vector<model::VariableBounds>* bound_overrides) const;

        [[nodiscard]] bool run_phase_one(SimplexTableau& tableau, core::SolverStatus& out_status) const;

        [[nodiscard]] bool run_phase_two(SimplexTableau& tableau, core::SolverStatus& out_status) const;

        [[nodiscard]] Solution extract_solution(const SimplexTableau& tableau,
            const model::Model& problem) const;

        SimplexConfig config_;

        mutable int iteration_count_ = 0;
    };

}

#endif
