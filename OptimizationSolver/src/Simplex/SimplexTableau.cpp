#include "solver/Simplex/SimplexTableau.hpp"

#include <cassert>
#include <utility>

namespace solver::simplex {

    namespace {

        void canonicalize_row_against_basis(core::Matrix& tableau,
            const std::vector<core::Index>& basic_variable_per_row,
            core::Index objective_row) {
            for (core::Index row = 0; row < static_cast<core::Index>(basic_variable_per_row.size()); ++row) {
                const core::Index basic_col = basic_variable_per_row[static_cast<std::size_t>(row)];
                const double coeff = tableau(objective_row, basic_col);
                if (coeff != 0.0) {
                    tableau.row(objective_row) -= coeff * tableau.row(row);
                }
            }
        }

    }

    SimplexTableau::SimplexTableau(core::Matrix constraint_matrix,
        core::Vector rhs,
        core::Vector objective_coeffs,
        std::vector<core::ConstraintSense> constraint_senses,
        core::Tolerance tolerance)
        : tolerance_(tolerance) {
        const core::Index num_rows_in = constraint_matrix.rows();
        const core::Index num_structural = constraint_matrix.cols();
        assert(rhs.size() == num_rows_in);
        assert(objective_coeffs.size() == num_structural);
        assert(static_cast<core::Index>(constraint_senses.size()) == num_rows_in);

        for (core::Index i = 0; i < num_rows_in; ++i) {
            if (rhs(i) < 0.0) {
                constraint_matrix.row(i) *= -1.0;
                rhs(i) *= -1.0;
                if (constraint_senses[static_cast<std::size_t>(i)] == core::ConstraintSense::LessEqual) {
                    constraint_senses[static_cast<std::size_t>(i)] = core::ConstraintSense::GreaterEqual;
                }
                else if (constraint_senses[static_cast<std::size_t>(i)] ==
                    core::ConstraintSense::GreaterEqual) {
                    constraint_senses[static_cast<std::size_t>(i)] = core::ConstraintSense::LessEqual;
                }
            }
        }

        core::Index num_slack = 0;
        core::Index num_artificial = 0;
        for (const auto sense : constraint_senses) {
            switch (sense) {
                case core::ConstraintSense::LessEqual:
                    ++num_slack;
                    break;
                case core::ConstraintSense::GreaterEqual:
                    ++num_slack;
                    ++num_artificial;
                    break;
                case core::ConstraintSense::Equal:
                    ++num_artificial;
                    break;
            }
        }

        const core::Index num_total_columns = num_structural + num_slack + num_artificial;
        const core::Index rhs_column = num_total_columns;
        tableau_ = core::Matrix::Zero(num_rows_in + 1, num_total_columns + 1);
        basic_variable_per_row_.assign(static_cast<std::size_t>(num_rows_in), core::Index{-1});
        columns_.reserve(static_cast<std::size_t>(num_total_columns));

        tableau_.block(0, 0, num_rows_in, num_structural) = constraint_matrix;
        for (core::Index j = 0; j < num_structural; ++j) {
            columns_.push_back(ColumnInfo{ColumnKind::Structural, j});
        }

        core::Index next_column = num_structural;
        for (core::Index i = 0; i < num_rows_in; ++i) {
            const auto sense = constraint_senses[static_cast<std::size_t>(i)];
            if (sense == core::ConstraintSense::LessEqual) {
                tableau_(i, next_column) = 1.0;
                columns_.push_back(ColumnInfo{ColumnKind::Slack, core::Index{-1}});
                basic_variable_per_row_[static_cast<std::size_t>(i)] = next_column;
                ++next_column;
            }
            else if (sense == core::ConstraintSense::GreaterEqual) {
                tableau_(i, next_column) = -1.0;
                columns_.push_back(ColumnInfo{ColumnKind::Slack, core::Index{-1}});
                ++next_column;
            }
        }

        for (core::Index i = 0; i < num_rows_in; ++i) {
            const auto sense = constraint_senses[static_cast<std::size_t>(i)];
            if (sense == core::ConstraintSense::GreaterEqual || sense == core::ConstraintSense::Equal) {
                tableau_(i, next_column) = 1.0;
                columns_.push_back(ColumnInfo{ColumnKind::Artificial, core::Index{-1}});
                basic_variable_per_row_[static_cast<std::size_t>(i)] = next_column;
                ++next_column;
            }
        }
        assert(next_column == num_total_columns);

        tableau_.block(0, rhs_column, num_rows_in, 1) = rhs;

        load_phase_two_objective(objective_coeffs);
    }

    void SimplexTableau::pivot(core::Index pivot_row, core::Index pivot_col) {
        const double pivot_element = tableau_(pivot_row, pivot_col);
        assert(!tolerance_.is_zero(pivot_element) && "pivot element must be non-zero");

        tableau_.row(pivot_row) /= pivot_element;
        for (core::Index row = 0; row < tableau_.rows(); ++row) {
            if (row == pivot_row) {
                continue;
            }
            const double factor = tableau_(row, pivot_col);
            if (factor != 0.0) {
                tableau_.row(row) -= factor * tableau_.row(pivot_row);
            }
        }
        basic_variable_per_row_[static_cast<std::size_t>(pivot_row)] = pivot_col;
    }

    core::Index SimplexTableau::find_entering_column() const {
        const core::Index objective_row = num_rows();
        const core::Index rhs_column = num_columns();

        core::Index best = -1;
        double best_value = 0.0;
        for (core::Index col = 0; col < rhs_column; ++col) {
            const double value = tableau_(objective_row, col);
            if (tolerance_.is_greater_than(value, best_value)) {
                best_value = value;
                best = col;
            }
        }
        return best;
    }

    core::Index SimplexTableau::find_leaving_row(core::Index entering_column) const {
        const core::Index rhs_column = num_columns();

        core::Index best = -1;
        double best_ratio = 0.0;
        for (core::Index row = 0; row < num_rows(); ++row) {
            const double coeff = tableau_(row, entering_column);
            if (!tolerance_.is_greater_than(coeff, 0.0)) {
                continue;
            }
            const double ratio = tableau_(row, rhs_column) / coeff;
            const bool strictly_better = best == -1 || tolerance_.is_less_than(ratio, best_ratio);
            const bool tied_but_lower_index =
                best != -1 && tolerance_.is_equal(ratio, best_ratio) &&
                basic_variable_per_row_[static_cast<std::size_t>(row)] <
                basic_variable_per_row_[static_cast<std::size_t>(best)];
            if (strictly_better || tied_but_lower_index) {
                best = row;
                best_ratio = ratio;
            }
        }
        return best;
    }

    bool SimplexTableau::is_optimal() const {
        return find_entering_column() == -1;
    }

    bool SimplexTableau::has_feasible_basis() const {
        const core::Index rhs_column = num_columns();
        for (std::size_t row = 0; row < basic_variable_per_row_.size(); ++row) {
            const core::Index basic_col = basic_variable_per_row_[row];
            if (columns_[static_cast<std::size_t>(basic_col)].kind == ColumnKind::Artificial) {
                const double value = tableau_(static_cast<core::Index>(row), rhs_column);
                if (tolerance_.is_greater_than(value, 0.0)) {
                    return false;
                }
            }
        }
        return true;
    }

    void SimplexTableau::load_phase_one_objective() {
        const core::Index objective_row = num_rows();
        tableau_.row(objective_row).setZero();
        for (core::Index col = 0; col < static_cast<core::Index>(columns_.size()); ++col) {
            if (columns_[static_cast<std::size_t>(col)].kind == ColumnKind::Artificial) {
                tableau_(objective_row, col) = -1.0;
            }
        }
        canonicalize_row_against_basis(tableau_, basic_variable_per_row_, objective_row);
    }

    void SimplexTableau::load_phase_two_objective(const core::Vector& objective_coeffs) {
        const core::Index objective_row = num_rows();
        tableau_.row(objective_row).setZero();
        for (core::Index col = 0; col < static_cast<core::Index>(columns_.size()); ++col) {
            const ColumnInfo& info = columns_[static_cast<std::size_t>(col)];
            if (info.kind == ColumnKind::Structural) {
                tableau_(objective_row, col) = -objective_coeffs(info.model_variable_index);
            }
        }
        canonicalize_row_against_basis(tableau_, basic_variable_per_row_, objective_row);
    }

    void SimplexTableau::drop_artificial_columns() {
        const core::Index rhs_column = num_columns();

        for (core::Index row = 0; row < num_rows(); ++row) {
            const core::Index basic_col = basic_variable_per_row_[static_cast<std::size_t>(row)];
            if (columns_[static_cast<std::size_t>(basic_col)].kind != ColumnKind::Artificial) {
                continue;
            }
            for (core::Index col = 0; col < rhs_column; ++col) {
                if (columns_[static_cast<std::size_t>(col)].kind == ColumnKind::Artificial) {
                    continue;
                }
                if (!tolerance_.is_zero(tableau_(row, col))) {
                    pivot(row, col);
                    break;
                }
            }
        }

        core::Index first_artificial = static_cast<core::Index>(columns_.size());
        for (core::Index col = 0; col < static_cast<core::Index>(columns_.size()); ++col) {
            if (columns_[static_cast<std::size_t>(col)].kind == ColumnKind::Artificial) {
                first_artificial = col;
                break;
            }
        }
        const core::Index num_artificial = static_cast<core::Index>(columns_.size()) - first_artificial;
        if (num_artificial <= 0) {
            return;
        }

        const core::Index old_total_cols = tableau_.cols();
        const core::Index new_total_cols = old_total_cols - num_artificial;
        core::Matrix reduced(tableau_.rows(), new_total_cols);
        reduced.leftCols(first_artificial) = tableau_.leftCols(first_artificial);
        reduced.col(first_artificial) = tableau_.col(old_total_cols - 1);
        tableau_ = std::move(reduced);

        columns_.erase(columns_.begin() + first_artificial, columns_.end());
    }

    core::Index SimplexTableau::num_rows() const noexcept {
        return tableau_.rows() - 1;
    }

    core::Index SimplexTableau::num_columns() const noexcept {
        return tableau_.cols() - 1;
    }

    double SimplexTableau::objective_value() const noexcept {
        return tableau_(num_rows(), num_columns());
    }

    core::Vector SimplexTableau::current_solution() const {
        core::Vector solution = core::Vector::Zero(num_columns());
        const core::Index rhs_column = num_columns();
        for (std::size_t row = 0; row < basic_variable_per_row_.size(); ++row) {
            const core::Index basic_col = basic_variable_per_row_[row];
            solution(basic_col) = tableau_(static_cast<core::Index>(row), rhs_column);
        }
        return solution;
    }

}
