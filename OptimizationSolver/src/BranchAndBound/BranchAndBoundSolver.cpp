#include "solver/BranchAndBound/BranchAndBoundSolver.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <utility>

namespace solver::branchandbound {

    BranchAndBoundSolver::BranchAndBoundSolver(std::unique_ptr<ILinearRelaxationSolver> relaxation_solver,
        BranchAndBoundConfig config)
        : relaxation_solver_(std::move(relaxation_solver)), config_(std::move(config)) {
        assert(relaxation_solver_ != nullptr && "BranchAndBoundSolver requires a relaxation solver");
    }

    bool BranchAndBoundSolver::is_integer_feasible(const Solution& solution,
        const model::Model& problem) const {
        for (const model::Variable& variable : problem.variables()) {
            if (!variable.is_integer()) {
                continue;
            }
            const double value = solution.variable_values(variable.index());
            if (!config_.tolerance.is_integral(value)) {
                return false;
            }
        }
        return true;
    }

    std::optional<core::Index> BranchAndBoundSolver::select_branching_variable(
        const Solution& solution, const model::Model& problem) const {
        std::optional<core::Index> best;
        double best_distance_from_integral = -1.0;

        for (const model::Variable& variable : problem.variables()) {
            if (!variable.is_integer()) {
                continue;
            }
            const double value = solution.variable_values(variable.index());
            if (config_.tolerance.is_integral(value)) {
                continue;
            }
            const double fractional_part = value - std::floor(value);
            const double distance_from_integral = std::min(fractional_part, 1.0 - fractional_part);
            if (distance_from_integral > best_distance_from_integral) {
                best_distance_from_integral = distance_from_integral;
                best = variable.index();
            }
        }
        return best;
    }

    std::pair<std::unique_ptr<BnBNode>, std::unique_ptr<BnBNode>> BranchAndBoundSolver::branch(
        const BnBNode& node,
        core::Index variable_index,
        double fractional_value,
        double node_relaxation_bound) const {
        const model::VariableBounds& current_override =
            node.bound_overrides()[static_cast<std::size_t>(variable_index)];

        model::VariableBounds floor_bounds = current_override;
        floor_bounds.upper = std::floor(fractional_value);

        model::VariableBounds ceil_bounds = current_override;
        ceil_bounds.lower = std::ceil(fractional_value);

        std::unique_ptr<BnBNode> floor_child =
            node.with_tightened_bound(variable_index, floor_bounds, node_relaxation_bound);
        std::unique_ptr<BnBNode> ceil_child =
            node.with_tightened_bound(variable_index, ceil_bounds, node_relaxation_bound);

        return {std::move(floor_child), std::move(ceil_child)};
    }

    bool BranchAndBoundSolver::is_pruned_by_bound(double candidate_bound, const model::Model& problem) const {
        if (!incumbent_.has_value()) {
            return false;
        }
        const double incumbent_value = incumbent_->objective_value;

        if (problem.objective().sense() == core::ObjectiveSense::Minimize) {
            return config_.tolerance.is_greater_or_equal(candidate_bound, incumbent_value);
        }
        return config_.tolerance.is_less_or_equal(candidate_bound, incumbent_value);
    }

    Solution BranchAndBoundSolver::solve(std::shared_ptr<const model::Model> problem) {
        if (problem == nullptr) {
            Solution result;
            result.status = core::SolverStatus::Error;
            result.message = "BranchAndBoundSolver::solve called with a null problem.";
            return result;
        }

        problem_ = std::move(problem);
        incumbent_.reset();
        nodes_explored_ = 0;

        std::vector<std::unique_ptr<BnBNode>> stack;
        stack.push_back(BnBNode::make_root(problem_->num_variables()));

        bool node_limit_reached = false;
        bool solver_anomaly_encountered = false;
        bool root_relaxation_unbounded = false;

        while (!stack.empty()) {
            if (nodes_explored_ >= config_.max_nodes) {
                node_limit_reached = true;
                break;
            }

            std::unique_ptr<BnBNode> node = std::move(stack.back());
            stack.pop_back();
            const bool is_root = (node->depth() == 0);
            ++nodes_explored_;

            if (!is_root && is_pruned_by_bound(node->parent_relaxation_bound(), *problem_)) {
                continue;
            }

            const Solution relaxation = relaxation_solver_->solve_relaxation(problem_, node->bound_overrides());

            if (relaxation.status == core::SolverStatus::Infeasible) {
                continue;
            }
            if (relaxation.status == core::SolverStatus::Unbounded) {
                if (is_root) {
                    root_relaxation_unbounded = true;
                    break;
                }
                solver_anomaly_encountered = true;
                continue;
            }
            if (relaxation.status != core::SolverStatus::Optimal) {
                solver_anomaly_encountered = true;
                continue;
            }

            if (is_pruned_by_bound(relaxation.objective_value, *problem_)) {
                continue;
            }

            if (is_integer_feasible(relaxation, *problem_)) {
                incumbent_ = relaxation;
                continue;
            }

            const std::optional<core::Index> branch_variable = select_branching_variable(relaxation, *problem_);
            assert(branch_variable.has_value() &&
                "is_integer_feasible() was false, so a fractional integer variable must exist");
            const double fractional_value = relaxation.variable_values(*branch_variable);

            auto [floor_child, ceil_child] = branch(*node, *branch_variable, fractional_value,
                relaxation.objective_value);
            stack.push_back(std::move(floor_child));
            stack.push_back(std::move(ceil_child));
        }

        Solution result;
        if (incumbent_.has_value()) {
            result = *incumbent_;
            result.status = (node_limit_reached || solver_anomaly_encountered) ? core::SolverStatus::IterationLimit
                : core::SolverStatus::Optimal;
        }
        else {
            result.variable_values = core::Vector::Zero(problem_->num_variables());
            if (root_relaxation_unbounded) {
                result.status = core::SolverStatus::Unbounded;
            }
            else if (node_limit_reached || solver_anomaly_encountered) {
                result.status = core::SolverStatus::IterationLimit;
            }
            else {
                result.status = core::SolverStatus::Infeasible;
            }
        }
        result.iterations = nodes_explored_;
        return result;
    }

}
