#include <gtest/gtest.h>

#include <memory>

#include "Core/NumericTraits.cpp"
#include "Model/LinearExpression.cpp"
#include "Model/Model.cpp"
#include "Simplex/SimplexSolver.cpp"
#include "Simplex/SimplexTableau.cpp"
#include "BranchAndBound/BnBNode.cpp"
#include "BranchAndBound/BranchAndBoundSolver.cpp"

using namespace solver;

using namespace solver::core;

using namespace solver::model;

using namespace solver::simplex;

using namespace solver::branchandbound;



TEST(LinearExpressionTests, BuildEvaluateAndCoefficients) {

    LinearExpression expr;

    expr.add_term(0, 2.0).add_term(1, -1.5).set_constant(3.0);

    core::Vector vals(2);

    vals << 1.0, 2.0;

    EXPECT_NEAR(expr.evaluate(vals), 2.0, 1e-9);

    EXPECT_NEAR(expr.coefficient_of(0), 2.0, 0.0);

    EXPECT_NEAR(expr.coefficient_of(1), -1.5, 0.0);

    EXPECT_NEAR(expr.coefficient_of(2), 0.0, 0.0);

}



TEST(ModelTests, VariableBoundsAndDuplicateName) {

    Model m;

    core::Index i = m.add_variable("a", VariableBounds::binary(), core::VariableType::Integer);

    EXPECT_EQ(m.num_variables(), 1);

    EXPECT_TRUE(m.variable(i).is_integer());

    EXPECT_THROW(m.add_variable("a", VariableBounds::non_negative(), core::VariableType::Continuous), std::invalid_argument);

}



TEST(ModelTests, ConstraintReferenceValidationThrows) {

    Model m;

    m.add_variable("x", VariableBounds::non_negative());

    LinearExpression expr;

    expr.add_term(1, 1.0);

    EXPECT_THROW(m.add_constraint("c", expr, core::ConstraintSense::LessEqual, 1.0), std::out_of_range);

}



TEST(SimplexBranchAndBound, KnapsackOptimal) {

    Model problem("Knapsack");

    Index idx_a = problem.add_variable("ItemA", VariableBounds{ 0.0, 1.0 }, VariableType::Integer);

    Index idx_b = problem.add_variable("ItemB", VariableBounds{ 0.0, 1.0 }, VariableType::Integer);

    Index idx_c = problem.add_variable("ItemC", VariableBounds{ 0.0, 1.0 }, VariableType::Integer);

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

    Solution sol = solver.solve(problem_ptr);

    ASSERT_TRUE(sol.is_optimal());

    EXPECT_NEAR(sol.objective_value, 35.0, 1e-6);

    EXPECT_NEAR(sol.variable_values(idx_a), 1.0, 1e-9);

    EXPECT_NEAR(sol.variable_values(idx_b), 1.0, 1e-9);

    EXPECT_NEAR(sol.variable_values(idx_c), 0.0, 1e-9);

}


TEST(SimplexEdgeCases, InfeasibleProblem) {
    Model m;
    Index ix = m.add_variable("x", VariableBounds::non_negative());
    const Variable& x = m.variable(ix);
    m.set_objective(1.0 * x, ObjectiveSense::Minimize);
    m.add_constraint("c1", 1.0 * x, core::ConstraintSense::LessEqual, 0.0);
    m.add_constraint("c2", 1.0 * x, core::ConstraintSense::GreaterEqual, 1.0);
    SimplexConfig cfg;
    SimplexSolver s(cfg);
    auto ptr = std::make_shared<const Model>(std::move(m));
    Solution sol = s.solve(ptr);
    EXPECT_EQ(sol.status, core::SolverStatus::Infeasible);
}

TEST(SimplexEdgeCases, UnboundedMaximization) {
    Model m;
    Index ix = m.add_variable("x", VariableBounds::non_negative());
    const Variable& x = m.variable(ix);
    m.set_objective(1.0 * x, ObjectiveSense::Maximize);
    SimplexConfig cfg;
    SimplexSolver s(cfg);
    auto ptr = std::make_shared<const Model>(std::move(m));
    Solution sol = s.solve(ptr);
    EXPECT_EQ(sol.status, core::SolverStatus::Unbounded);
}

TEST(BranchAndBoundEdgeCases, RelaxationFeasibleNoIntegerSolution) {
    Model m;
    Index ix = m.add_variable("x", VariableBounds{ 0.0, 1.0 }, core::VariableType::Integer);
    const Variable& x = m.variable(ix);
    m.set_objective(1.0 * x, ObjectiveSense::Maximize);
    LinearExpression half;
    half.add_term(x.index(), 1.0);
    m.add_constraint("frac", half, core::ConstraintSense::Equal, 0.5);
    SimplexConfig scfg;
    BranchAndBoundConfig bcfg;
    BranchAndBoundSolver solver(std::make_unique<SimplexSolver>(scfg), bcfg);
    auto ptr = std::make_shared<const Model>(std::move(m));
    Solution sol = solver.solve(ptr);
    EXPECT_EQ(sol.status, core::SolverStatus::Infeasible);
}

TEST(BranchAndBoundEdgeCases, RequiresBranchingAndPruning) {
    Model m;
    Index ix = m.add_variable("x", VariableBounds{ 0.0, 2.0 }, core::VariableType::Integer);
    Index iy = m.add_variable("y", VariableBounds{ 0.0, 2.0 }, core::VariableType::Integer);
    const Variable& x = m.variable(ix);
    const Variable& y = m.variable(iy);
    LinearExpression obj;
    obj.add_term(x.index(), 10.0);
    obj.add_term(y.index(), 9.0);
    m.set_objective(obj, ObjectiveSense::Maximize);
    LinearExpression cap;
    cap.add_term(x.index(), 1.0);
    cap.add_term(y.index(), 1.0);
    m.add_constraint("cap", cap, core::ConstraintSense::LessEqual, 1.5);
    SimplexConfig scfg;
    BranchAndBoundConfig bcfg;
    BranchAndBoundSolver solver(std::make_unique<SimplexSolver>(scfg), bcfg);
    auto ptr = std::make_shared<const Model>(std::move(m));
    Solution sol = solver.solve(ptr);
    EXPECT_EQ(sol.status, core::SolverStatus::Optimal);
    EXPECT_NEAR(sol.objective_value, 10.0, 1e-9);
    EXPECT_TRUE(std::floor(sol.variable_values(ix) + 0.5) == sol.variable_values(ix));
    EXPECT_TRUE(std::floor(sol.variable_values(iy) + 0.5) == sol.variable_values(iy));
    EXPECT_GT(sol.iterations, 1);
}

TEST(CoreAndObjectiveVariations, MinimizationWorks) {
    Model m;
    Index ix = m.add_variable("x", VariableBounds::non_negative());
    const Variable& x = m.variable(ix);
    m.set_objective(1.0 * x, ObjectiveSense::Minimize);
    m.add_constraint("c", 1.0 * x, core::ConstraintSense::GreaterEqual, 2.0);
    SimplexConfig cfg;
    SimplexSolver s(cfg);
    auto ptr = std::make_shared<const Model>(std::move(m));
    Solution sol = s.solve(ptr);
    EXPECT_EQ(sol.status, core::SolverStatus::Optimal);
    EXPECT_NEAR(sol.objective_value, 2.0, 1e-9);
    EXPECT_NEAR(sol.variable_values(ix), 2.0, 1e-9);
}

