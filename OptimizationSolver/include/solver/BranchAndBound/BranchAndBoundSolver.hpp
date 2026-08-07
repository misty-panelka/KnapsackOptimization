#ifndef SOLVER_BRANCHANDBOUND_BRANCHANDBOUNDSOLVER_HPP
#define SOLVER_BRANCHANDBOUND_BRANCHANDBOUNDSOLVER_HPP

#include <memory>
#include <optional>
#include <queue>
#include <utility>

#include "solver/BranchAndBound/BnBNode.hpp"
#include "solver/Core/NumericTraits.hpp"
#include "solver/ISolver.hpp"
#include "solver/Model/Model.hpp"
#include "solver/Solution.hpp"

namespace solver::branchandbound {

    struct BranchAndBoundConfig {
        core::Tolerance tolerance = core::default_tolerance;
        int max_nodes = 100'000;
        double optimality_gap_tolerance = 1e-6;
    };

    class BranchAndBoundSolver final : public ISolver {
    public:
        BranchAndBoundSolver(std::unique_ptr<ILinearRelaxationSolver> relaxation_solver,
            BranchAndBoundConfig config = {});

        [[nodiscard]] Solution solve(std::shared_ptr<const model::Model> problem) override;

    private:
        [[nodiscard]] bool is_integer_feasible(const Solution& solution,
            const model::Model& problem) const;

        [[nodiscard]] std::optional<core::Index> select_branching_variable(
            const Solution& solution, const model::Model& problem) const;

        [[nodiscard]] std::pair<std::unique_ptr<BnBNode>, std::unique_ptr<BnBNode>> branch(
            const BnBNode& node,
            core::Index variable_index,
            double fractional_value,
            double node_relaxation_bound) const;

        [[nodiscard]] bool is_pruned_by_bound(double candidate_bound,
            const model::Model& problem) const;

        std::unique_ptr<ILinearRelaxationSolver> relaxation_solver_;
        BranchAndBoundConfig config_;

        std::shared_ptr<const model::Model> problem_;
        std::optional<Solution> incumbent_;
        int nodes_explored_ = 0;
    };

}

#endif
