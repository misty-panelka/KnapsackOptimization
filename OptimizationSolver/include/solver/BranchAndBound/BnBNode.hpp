#ifndef SOLVER_BRANCHANDBOUND_BNBNODE_HPP
#define SOLVER_BRANCHANDBOUND_BNBNODE_HPP

#include <memory>
#include <optional>
#include <vector>

#include "solver/Core/Types.hpp"
#include "solver/Model/Variable.hpp"

namespace solver::branchandbound {

    class BnBNode {
    public:
        static std::unique_ptr<BnBNode> make_root(core::Index num_variables);

        BnBNode(std::vector<model::VariableBounds> bound_overrides,
            int depth,
            double parent_relaxation_bound);

        [[nodiscard]] const std::vector<model::VariableBounds>& bound_overrides() const noexcept {
            return bound_overrides_;
        }
        [[nodiscard]] int depth() const noexcept { return depth_; }

        [[nodiscard]] double parent_relaxation_bound() const noexcept { return parent_relaxation_bound_; }

        [[nodiscard]] std::unique_ptr<BnBNode> with_tightened_bound(
            core::Index variable_index,
            model::VariableBounds new_bounds,
            double this_node_relaxation_bound) const;

    private:
        std::vector<model::VariableBounds> bound_overrides_;
        int depth_;
        double parent_relaxation_bound_;
    };

    struct BnBNodeBoundIsWorse {
        [[nodiscard]] bool operator()(const std::unique_ptr<BnBNode>& lhs,
            const std::unique_ptr<BnBNode>& rhs) const noexcept {
            return lhs->parent_relaxation_bound() > rhs->parent_relaxation_bound();
        }
    };

}

#endif
