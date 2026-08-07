#include <iostream>
#include <memory>

#include "solver/Core/Types.hpp"
#include "solver/Model/Model.hpp"
#include "solver/Model/LinearExpression.hpp"
#include "solver/Model/Variable.hpp"
#include "solver/Solution.hpp"
#include "solver/Simplex/SimplexSolver.hpp"
#include "solver/BranchAndBound/BranchAndBoundSolver.hpp"

using namespace solver;
using namespace solver::core;
using namespace solver::model;
using namespace solver::simplex;
using namespace solver::branchandbound;

int main() {
    std::cout << "Starting LP/ILP optimiation\n\n";

    Model problem("Knapsack");

    Index idx_a = problem.add_variable("ItemA", VariableBounds{0.0, 1.0}, VariableType::Integer);
    Index idx_b = problem.add_variable("ItemB", VariableBounds{0.0, 1.0}, VariableType::Integer);
    Index idx_c = problem.add_variable("ItemC", VariableBounds{0.0, 1.0}, VariableType::Integer);

    const Variable& x_a = problem.variable(idx_a);
    const Variable& x_b = problem.variable(idx_b);
    const Variable& x_c = problem.variable(idx_c);

    LinearExpression profit = 15.0 * x_a + 20.0 * x_b + 30.0 * x_c;
    problem.set_objective(profit, ObjectiveSense::Maximize);

    LinearExpression weight = 1.0 * x_a + 2.0 * x_b + 3.0 * x_c;
    problem.add_constraint("Capacity", weight, ConstraintSense::LessEqual, 3.0);

    SimplexConfig simplex_config;
    BranchAndBoundConfig bnb_config;
    BranchAndBoundSolver solver(std::make_unique<SimplexSolver>(simplex_config), bnb_config);

    auto problem_ptr = std::make_shared<const Model>(std::move(problem));

    std::cout << "Solving\n";
    Solution sol = solver.solve(problem_ptr);

    if (sol.is_optimal()) {
        std::cout << "\nSUCCESS:  optimal solution found\n";
        std::cout << "Max Profit: " << sol.objective_value << "\n\n";

        std::cout << "Selected items:\n";
        std::cout << "- Item A: " << sol.variable_values(idx_a) << "\n";
        std::cout << "- Item B: " << sol.variable_values(idx_b) << "\n";
        std::cout << "- Item C: " << sol.variable_values(idx_c) << "\n";
    }
    else {
        std::cout << "\nFAILED^  solver could not find an optimal solution. Status code: "
            << static_cast<int>(sol.status) << "\n";
    }

    return 0;
}
