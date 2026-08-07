#include "solver/BranchAndBound/BnBNode.hpp"

#include <utility>

namespace solver::branchandbound {

    std::unique_ptr<BnBNode> BnBNode::make_root(core::Index num_variables) {
        std::vector<model::VariableBounds> root_overrides(static_cast<std::size_t>(num_variables),
            model::VariableBounds::free());
        return std::make_unique<BnBNode>(std::move(root_overrides), 0, -core::infinity);
    }

    BnBNode::BnBNode(std::vector<model::VariableBounds> bound_overrides,
        int depth,
        double parent_relaxation_bound)
        : bound_overrides_(std::move(bound_overrides)),
        depth_(depth),
        parent_relaxation_bound_(parent_relaxation_bound) {}

    std::unique_ptr<BnBNode> BnBNode::with_tightened_bound(core::Index variable_index,
        model::VariableBounds new_bounds,
        double this_node_relaxation_bound) const {
        std::vector<model::VariableBounds> child_overrides = bound_overrides_;
        child_overrides[static_cast<std::size_t>(variable_index)] = new_bounds;
        return std::make_unique<BnBNode>(std::move(child_overrides), depth_ + 1, this_node_relaxation_bound);
    }

}
