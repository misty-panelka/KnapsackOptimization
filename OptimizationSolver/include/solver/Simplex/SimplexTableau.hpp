#ifndef SOLVER_SIMPLEX_SIMPLEXTABLEAU_HPP
#define SOLVER_SIMPLEX_SIMPLEXTABLEAU_HPP

#include <vector>

#include "solver/Core/NumericTraits.hpp"
#include "solver/Core/Types.hpp"
#include "solver/Model/Variable.hpp"

namespace solver::simplex {

    enum class ColumnKind {
        Structural,
        Slack,
        Artificial
    };

    struct ColumnInfo {
        ColumnKind kind;
        core::Index model_variable_index = -1;
    };

    class SimplexTableau {
    public:
        SimplexTableau(core::Matrix constraint_matrix,
            core::Vector rhs,
            core::Vector objective_coeffs,
            std::vector<core::ConstraintSense> constraint_senses,
            core::Tolerance tolerance = core::default_tolerance);

        void pivot(core::Index pivot_row, core::Index pivot_col);

        [[nodiscard]] core::Index find_entering_column() const;

        [[nodiscard]] core::Index find_leaving_row(core::Index entering_column) const;

        [[nodiscard]] bool is_optimal() const;

        [[nodiscard]] bool has_feasible_basis() const;

        void load_phase_one_objective();

        void load_phase_two_objective(const core::Vector& objective_coeffs);

        void drop_artificial_columns();

        [[nodiscard]] core::Index num_rows() const noexcept;
        [[nodiscard]] core::Index num_columns() const noexcept;
        [[nodiscard]] const std::vector<core::Index>& basic_variables_by_row() const noexcept {
            return basic_variable_per_row_;
        }
        [[nodiscard]] const std::vector<ColumnInfo>& columns() const noexcept { return columns_; }
        [[nodiscard]] const core::Matrix& data() const noexcept { return tableau_; }
        [[nodiscard]] double objective_value() const noexcept;

        [[nodiscard]] core::Vector current_solution() const;

        [[nodiscard]] const core::Tolerance& tolerance() const noexcept { return tolerance_; }

    private:
        core::Matrix tableau_;
        std::vector<core::Index> basic_variable_per_row_;
        std::vector<ColumnInfo> columns_;
        core::Tolerance tolerance_;
    };

}

#endif
