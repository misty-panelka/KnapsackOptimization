#ifndef SOLVER_CORE_TYPES_HPP
#define SOLVER_CORE_TYPES_HPP

#include <cstddef>
#include <limits>

#include <Eigen/Core>

namespace solver::core {

    using Index = Eigen::Index;

    using Vector = Eigen::VectorXd;
    using Matrix = Eigen::MatrixXd;

    inline constexpr double infinity = std::numeric_limits<double>::infinity();

    enum class ObjectiveSense {
        Minimize,
        Maximize
    };

    enum class ConstraintSense {
        LessEqual,
        GreaterEqual,
        Equal
    };

    enum class VariableType {
        Continuous,
        Integer,
        Binary
    };

    enum class SolverStatus {
        NotSolved,
        Optimal,
        Infeasible,
        Unbounded,
        IterationLimit,
        Error
    };

}

#endif
