#include "solver/Simplex/SimplexSolver.hpp"

#include <algorithm>
#include <cassert>
#include <utility>

namespace solver::simplex {

    namespace {

        core::Vector build_objective_coefficients(const model::Model& problem) {
            core::Vector coeffs = core::Vector::Zero(problem.num_variables());
            for (const auto& [variable_index, coefficient] : problem.objective().expression().terms()) {
                coeffs(variable_index) = coefficient;
            }
            if (problem.objective().sense() == core::ObjectiveSense::Maximize) {
                coeffs = -coeffs;
            }
            return coeffs;
        }

        Solution make_failure_result(core::SolverStatus status, core::Index num_variables, int iterations) {
            Solution result;
            result.status = status;
            result.variable_values = core::Vector::Zero(num_variables);
            result.iterations = iterations;
            return result;
        }

    }

    SimplexSolver::SimplexSolver(SimplexConfig config) : config_(std::move(config)) {}

    std::unique_ptr<SimplexTableau> SimplexSolver::build_tableau(
        const model::Model& problem,
        const std::vector<model::VariableBounds>* bound_overrides) const {
        const core::Index num_vars = problem.num_variables();
        const core::Index num_model_constraints = problem.num_constraints();

        if (bound_overrides != nullptr) {
            assert(static_cast<core::Index>(bound_overrides->size()) == num_vars &&
                "bound_overrides must have exactly one entry per Model variable");
        }

        std::vector<model::VariableBounds> effective_bounds(static_cast<std::size_t>(num_vars));
        core::Index num_upper_rows = 0;
        core::Index num_lower_rows = 0;
        for (core::Index i = 0; i < num_vars; ++i) {
            model::VariableBounds bounds = problem.variable(i).bounds();
            if (bound_overrides != nullptr) {
                const model::VariableBounds& override_bounds = (*bound_overrides)[static_cast<std::size_t>(i)];
                bounds.lower = std::max(bounds.lower, override_bounds.lower);
                bounds.upper = std::min(bounds.upper, override_bounds.upper);
            }
            effective_bounds[static_cast<std::size_t>(i)] = bounds;

            if (bounds.upper < core::infinity) {
                ++num_upper_rows;
            }
            if (bounds.lower > 0.0 && bounds.lower < core::infinity) {
                ++num_lower_rows;
            }
        }

        const core::Index num_rows = num_model_constraints + num_upper_rows + num_lower_rows;
        core::Matrix constraint_matrix = core::Matrix::Zero(num_rows, num_vars);
        core::Vector rhs(num_rows);
        std::vector<core::ConstraintSense> senses(static_cast<std::size_t>(num_rows));

        core::Index row = 0;
        for (const model::LinearConstraint& constraint : problem.constraints()) {
            const model::LinearExpression& expression = constraint.expression();
            for (const auto& [variable_index, coefficient] : expression.terms()) {
                constraint_matrix(row, variable_index) = coefficient;
            }
            rhs(row) = constraint.rhs() - expression.constant();
            senses[static_cast<std::size_t>(row)] = constraint.sense();
            ++row;
        }

        for (core::Index i = 0; i < num_vars; ++i) {
            const double upper = effective_bounds[static_cast<std::size_t>(i)].upper;
            if (upper < core::infinity) {
                constraint_matrix(row, i) = 1.0;
                rhs(row) = upper;
                senses[static_cast<std::size_t>(row)] = core::ConstraintSense::LessEqual;
                ++row;
            }
        }
        for (core::Index i = 0; i < num_vars; ++i) {
            const double lower = effective_bounds[static_cast<std::size_t>(i)].lower;
            if (lower > 0.0 && lower < core::infinity) {
                constraint_matrix(row, i) = -1.0;
                rhs(row) = -lower;
                senses[static_cast<std::size_t>(row)] = core::ConstraintSense::LessEqual;
                ++row;
            }
        }
        assert(row == num_rows);

        core::Vector objective_coeffs = build_objective_coefficients(problem);

        return std::make_unique<SimplexTableau>(std::move(constraint_matrix),
            std::move(rhs),
            std::move(objective_coeffs),
            std::move(senses),
            config_.tolerance);
    }

    bool SimplexSolver::run_phase_one(SimplexTableau& tableau, core::SolverStatus& out_status) const {
        const std::vector<ColumnInfo>& columns = tableau.columns();
        const bool needs_phase_one = std::any_of(columns.begin(), columns.end(), [](const ColumnInfo& info) {
            return info.kind == ColumnKind::Artificial;
        });
        if (!needs_phase_one) {
            return true;
        }

        tableau.load_phase_one_objective();

        int phase_iterations = 0;
        while (!tableau.is_optimal()) {
            if (phase_iterations >= config_.max_iterations) {
                out_status = core::SolverStatus::IterationLimit;
                return false;
            }

            const core::Index entering = tableau.find_entering_column();
            const core::Index leaving = tableau.find_leaving_row(entering);
            if (leaving == -1) {
                out_status = core::SolverStatus::Error;
                return false;
            }

            tableau.pivot(leaving, entering);
            ++phase_iterations;
            ++iteration_count_;
        }

        if (!tableau.has_feasible_basis()) {
            out_status = core::SolverStatus::Infeasible;
            return false;
        }

        tableau.drop_artificial_columns();
        return true;
    }

    bool SimplexSolver::run_phase_two(SimplexTableau& tableau, core::SolverStatus& out_status) const {
        int phase_iterations = 0;
        while (!tableau.is_optimal()) {
            if (phase_iterations >= config_.max_iterations) {
                out_status = core::SolverStatus::IterationLimit;
                return false;
            }

            const core::Index entering = tableau.find_entering_column();
            const core::Index leaving = tableau.find_leaving_row(entering);
            if (leaving == -1) {
                out_status = core::SolverStatus::Unbounded;
                return false;
            }

            tableau.pivot(leaving, entering);
            ++phase_iterations;
            ++iteration_count_;
        }
        return true;
    }

    Solution SimplexSolver::extract_solution(const SimplexTableau& tableau,
        const model::Model& problem) const {
        Solution solution;
        solution.variable_values = core::Vector::Zero(problem.num_variables());

        const core::Vector tableau_values = tableau.current_solution();
        const std::vector<ColumnInfo>& columns = tableau.columns();
        for (core::Index col = 0; col < static_cast<core::Index>(columns.size()); ++col) {
            const ColumnInfo& info = columns[static_cast<std::size_t>(col)];
            if (info.kind != ColumnKind::Structural) {
                continue;
            }

            double value = tableau_values(col);
            if (config_.tolerance.is_zero(value)) {
                value = 0.0;
            }
            solution.variable_values(info.model_variable_index) = value;
        }

        double objective_value = tableau.objective_value();
        if (problem.objective().sense() == core::ObjectiveSense::Maximize) {
            objective_value = -objective_value;
        }
        objective_value += problem.objective().expression().constant();

        solution.objective_value = objective_value;
        solution.status = core::SolverStatus::Optimal;
        return solution;
    }

    Solution SimplexSolver::solve(std::shared_ptr<const model::Model> problem) {
        if (problem == nullptr) {
            return solve_relaxation(std::move(problem), {});
        }
        const std::vector<model::VariableBounds> no_overrides(
            static_cast<std::size_t>(problem->num_variables()), model::VariableBounds::free());
        return solve_relaxation(std::move(problem), no_overrides);
    }

    Solution SimplexSolver::solve_relaxation(std::shared_ptr<const model::Model> problem,
        const std::vector<model::VariableBounds>& bound_overrides) {
        iteration_count_ = 0;

        if (problem == nullptr) {
            Solution result;
            result.status = core::SolverStatus::Error;
            result.message = "SimplexSolver::solve_relaxation called with a null problem.";
            return result;
        }
        assert(static_cast<core::Index>(bound_overrides.size()) == problem->num_variables() &&
            "bound_overrides must have exactly one entry per Model variable");

        std::unique_ptr<SimplexTableau> tableau = build_tableau(*problem, &bound_overrides);

        core::SolverStatus status = core::SolverStatus::NotSolved;
        if (!run_phase_one(*tableau, status)) {
            return make_failure_result(status, problem->num_variables(), iteration_count_);
        }

        tableau->load_phase_two_objective(build_objective_coefficients(*problem));

        if (!run_phase_two(*tableau, status)) {
            return make_failure_result(status, problem->num_variables(), iteration_count_);
        }

        Solution result = extract_solution(*tableau, *problem);
        result.iterations = iteration_count_;
        return result;
    }

}
