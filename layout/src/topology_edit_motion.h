#pragma once

#include "glayout/topology_constraints.h"

#include <array>

namespace glayout::detail {

// Private cumulative work for explicit bend transitions. The layout/routes
// have passed the complete baseline topology audit; only the bend moves.
struct TopologyMotionWork {
    std::size_t constraints=0, evaluations=0;
};

// Bound both affine segments of a three-point bend against every node,
// including incident nodes. Shares the movement guard's event partition.
// Work is cumulative across the edit batch; safe_fraction commits on success.
TopologyGuardStatus limit_bend_node_motion(
    const std::array<TopologyPointTrack,3>& bend, const Layout& nodes,
    double& safe_fraction, TopologyMotionWork& work,
    const TopologyGuardOptions& options);

// The original segment(s) are still present in routes. Only the middle point
// moves; its two outer points and every other route segment remain fixed.
// Bound finite segment contacts, preserving legal adjacent/shared anchors.
// affected_segments is one for insertion, two for collapse. Collapse allows
// contact at the final seed, which is removed before the full final audit.
// Endpoint orientation signs retain interior roots whose fractions round to
// zero or one; those are not eligible for initial/final seed exemptions.
TopologyGuardStatus limit_bend_route_motion(
    const std::array<TopologyPointTrack,3>& bend, const Graph& graph,
    const Routes& routes, std::size_t edge, std::size_t first_segment,
    std::size_t affected_segments,
    double& safe_fraction, TopologyMotionWork& work,
    const TopologyGuardOptions& options);

} // namespace glayout::detail
