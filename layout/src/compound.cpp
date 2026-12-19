#include "glayout/compound.h"

#include "glayout/vpsc.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <set>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace glayout {
namespace {

constexpr double kMaxDimension = 1.0e7;
constexpr double kNodeWeight = 1.0;
// Cluster boundaries steer the projection without overriding the layered node order.
constexpr double kClusterBoundaryWeight = 0.05;

bool finite_non_negative(double v) {
    return std::isfinite(v) && v >= 0.0 && v <= kMaxDimension;
}

Status failure(Error error, const std::string& message) { return {error, message}; }

// Validates every cluster field and returns cluster indices ordered deepest-first.
Status validate_compound_input(const CompoundGraph& cg,
                               const CompoundOptions& opt,
                               std::vector<std::size_t>& out_bottom_up_order)
{
    if (cg.clusters.size() > opt.max_clusters)
        return failure(Error::CapacityExceeded, "cluster count exceeds CompoundOptions::max_clusters");
    if (!finite_non_negative(opt.cluster_gap))
        return failure(Error::InvalidOptions, "cluster_gap must be finite and non-negative");
    if (!cg.node_cluster.empty() && cg.node_cluster.size() != cg.graph.nodes.size())
        return failure(Error::InvalidNode, "node_cluster size must be 0 or equal to graph.nodes.size()");

    std::unordered_set<std::string> seen_ids;
    if (opt.forbid_node_cluster_id_collision) {
        seen_ids.reserve(cg.graph.nodes.size() + cg.clusters.size());
        for (const Node& n : cg.graph.nodes) {
            if (!n.id.empty()) seen_ids.insert(n.id);
        }
    }

    for (const Cluster& c : cg.clusters) {
        if (c.id.empty())
            return failure(Error::InvalidOptions, "cluster id must not be empty");
        if (!seen_ids.insert(c.id).second)
            return failure(Error::DuplicateNodeId, "duplicate cluster id or collision with a node id: " + c.id);
        if (!finite_non_negative(c.min_width) || !finite_non_negative(c.min_height) ||
            !finite_non_negative(c.padding.top) || !finite_non_negative(c.padding.right) ||
            !finite_non_negative(c.padding.bottom) || !finite_non_negative(c.padding.left))
            return failure(Error::InvalidGeometry, "cluster dimensions and padding must be non-negative");
        if (c.parent != kNoCluster && c.parent >= cg.clusters.size())
            return failure(Error::InvalidOptions, "cluster parent index out of range");
    }
    for (std::size_t cid : cg.node_cluster) {
        if (cid != kNoCluster && cid >= cg.clusters.size())
            return failure(Error::InvalidNode, "node_cluster references an out-of-range cluster index");
    }

    const std::size_t m = cg.clusters.size();
    std::vector<uint8_t> state(m, 0);
    auto visit = [&](auto&& self, std::size_t u) -> bool {
        state[u] = 1;
        const std::size_t p = cg.clusters[u].parent;
        if (p != kNoCluster) {
            if (state[p] == 1) return false;
            if (state[p] == 0 && !self(self, p)) return false;
        }
        state[u] = 2;
        return true;
    };
    for (std::size_t i = 0; i < m; ++i) {
        if (state[i] == 0 && !visit(visit, i))
            return failure(Error::InvalidOptions, "cluster parent hierarchy contains a cycle");
    }

    std::vector<std::size_t> depth(m, 0);
    out_bottom_up_order.clear();
    out_bottom_up_order.reserve(m);
    for (std::size_t i = 0; i < m; ++i) {
        std::size_t d = 0;
        for (std::size_t p = cg.clusters[i].parent; p != kNoCluster; p = cg.clusters[p].parent) ++d;
        depth[i] = d;
        out_bottom_up_order.push_back(i);
    }
    // Deepest first; ties keep input order so the solver stays deterministic.
    std::stable_sort(out_bottom_up_order.begin(), out_bottom_up_order.end(),
                     [&](std::size_t a, std::size_t b) { return depth[a] > depth[b]; });
    return {};
}

} // namespace
Status layout_compound_layered(const CompoundGraph& cg,
                               CompoundLayout& out,
                               const CompoundOptions& options)
{
    out = {};

    std::vector<std::size_t> bottom_up_order;
    if (Status st = validate_compound_input(cg, options, bottom_up_order); !st) return st;

    if (cg.clusters.empty()) {
        return layout_layered(cg.graph, out.layout, options.layered);
    }

    const std::size_t node_count = cg.graph.nodes.size();
    const std::size_t cluster_count = cg.clusters.size();
    const bool horizontal_flow = options.layered.direction == Direction::LeftToRight ||
                                 options.layered.direction == Direction::RightToLeft;

    // Solve in the canonical top-to-bottom frame (y is the rank axis, x the cross axis),
    // then rotate back. This keeps the VPSC projection single-axis.
    Graph normalized = cg.graph;
    if (horizontal_flow) {
        for (Node& n : normalized.nodes) std::swap(n.width, n.height);
    }
    Options base_options = options.layered;
    base_options.direction = Direction::TopToBottom;

    Layout layout;
    if (Status st = layout_layered(normalized, layout, base_options); !st) return st;

    std::vector<std::size_t> node_cluster(node_count, kNoCluster);
    if (!cg.node_cluster.empty()) node_cluster = cg.node_cluster;

    std::vector<std::vector<std::size_t>> cluster_nodes(cluster_count);
    for (std::size_t v = 0; v < node_count; ++v) {
        if (node_cluster[v] != kNoCluster) cluster_nodes[node_cluster[v]].push_back(v);
    }
    std::vector<std::vector<std::size_t>> cluster_children(cluster_count);
    for (std::size_t c = 0; c < cluster_count; ++c) {
        const std::size_t p = cg.clusters[c].parent;
        if (p != kNoCluster) cluster_children[p].push_back(c);
    }

    // Step 2: node ranks come from layout_layered; aggregate every cluster's rank span
    // bottom-up so nested clusters inherit their descendants' span.
    std::size_t max_rank = 0;
    for (const PlacedNode& pn : layout.nodes) max_rank = std::max(max_rank, pn.rank);

    std::vector<std::size_t> cluster_min_rank(cluster_count, node_count);
    std::vector<std::size_t> cluster_max_rank(cluster_count, 0);
    std::vector<uint8_t> cluster_has_nodes(cluster_count, 0);
    for (std::size_t cid : bottom_up_order) {
        bool has = false;
        std::size_t lo = node_count;
        std::size_t hi = 0;
        for (std::size_t v : cluster_nodes[cid]) {
            has = true;
            lo = std::min(lo, layout.nodes[v].rank);
            hi = std::max(hi, layout.nodes[v].rank);
        }
        for (std::size_t child : cluster_children[cid]) {
            if (!cluster_has_nodes[child]) continue;
            has = true;
            lo = std::min(lo, cluster_min_rank[child]);
            hi = std::max(hi, cluster_max_rank[child]);
        }
        cluster_has_nodes[cid] = has ? 1U : 0U;
        if (has) {
            cluster_min_rank[cid] = lo;
            cluster_max_rank[cid] = hi;
        }
    }
    // Step 2b: reserve vertical room for paddings. A cluster closing at rank r needs its
    // bottom padding inside the gap below r; a cluster opening at rank r+1 needs its top
    // padding above r+1. Both accumulate along the ancestor chain ending/opening there.
    std::vector<std::vector<std::size_t>> rank_nodes(max_rank + 1);
    for (std::size_t v = 0; v < node_count; ++v) rank_nodes[layout.nodes[v].rank].push_back(v);

    const auto closing_padding = [&](std::size_t cid, std::size_t rank) {
        double sum = 0.0;
        for (std::size_t c = cid; c != kNoCluster; c = cg.clusters[c].parent) {
            if (cluster_has_nodes[c] && cluster_max_rank[c] == rank) sum += cg.clusters[c].padding.bottom;
        }
        return sum;
    };
    const auto opening_padding = [&](std::size_t cid, std::size_t rank) {
        double sum = 0.0;
        for (std::size_t c = cid; c != kNoCluster; c = cg.clusters[c].parent) {
            if (cluster_has_nodes[c] && cluster_min_rank[c] == rank) sum += cg.clusters[c].padding.top;
        }
        return sum;
    };

    double cumulative_shift = 0.0;
    for (std::size_t r = 0; r < max_rank; ++r) {
        double closing = 0.0;
        double opening = 0.0;
        for (std::size_t c = 0; c < cluster_count; ++c) {
            if (!cluster_has_nodes[c]) continue;
            if (cluster_max_rank[c] == r) closing = std::max(closing, closing_padding(c, r));
            if (cluster_min_rank[c] == r + 1) opening = std::max(opening, opening_padding(c, r + 1));
        }
        const double gap = std::max(base_options.layer_gap, closing + opening);
        cumulative_shift += gap - base_options.layer_gap;
        if (cumulative_shift > 0.0) {
            for (std::size_t v : rank_nodes[r + 1]) layout.nodes[v].y += cumulative_shift;
        }
    }

    // Step 3: initial envelopes from the layered placement, used only as VPSC desires.
    std::vector<double> env_left(cluster_count, 0.0);
    std::vector<double> env_right(cluster_count, 0.0);
    for (std::size_t cid : bottom_up_order) {
        bool has = false;
        double l = std::numeric_limits<double>::infinity();
        double r = -std::numeric_limits<double>::infinity();
        for (std::size_t v : cluster_nodes[cid]) {
            const PlacedNode& pn = layout.nodes[v];
            l = std::min(l, pn.x);
            r = std::max(r, pn.x + pn.width);
            has = true;
        }
        for (std::size_t child : cluster_children[cid]) {
            if (!cluster_has_nodes[child]) continue;
            l = std::min(l, env_left[child]);
            r = std::max(r, env_right[child]);
            has = true;
        }
        if (has) {
            env_left[cid] = l;
            env_right[cid] = r;
        }
    }

    std::vector<double> desired_left(cluster_count, 0.0);
    std::vector<double> desired_right(cluster_count, 0.0);
    // Parents before children so an empty cluster can anchor inside its parent.
    for (auto it = bottom_up_order.rbegin(); it != bottom_up_order.rend(); ++it) {
        const std::size_t cid = *it;
        const Cluster& spec = cg.clusters[cid];
        const double min_width = std::max(spec.min_width, spec.padding.left + spec.padding.right);
        double l = 0.0;
        double r = 0.0;
        if (cluster_has_nodes[cid]) {
            l = env_left[cid] - spec.padding.left;
            r = env_right[cid] + spec.padding.right;
        } else if (spec.parent != kNoCluster) {
            l = desired_left[spec.parent] + cg.clusters[spec.parent].padding.left + spec.padding.left;
            r = l + min_width;
        } else {
            r = min_width;
        }
        if (r - l < min_width) {
            const double center = (l + r) * 0.5;
            l = center - min_width * 0.5;
            r = center + min_width * 0.5;
        }
        desired_left[cid] = l;
        desired_right[cid] = r;
    }
    // Step 4: joint horizontal VPSC projection of node centers and cluster [L_c, R_c].
    VpscProblem problem;
    problem.variables.reserve(node_count + 2 * cluster_count);
    for (std::size_t v = 0; v < node_count; ++v) {
        const PlacedNode& pn = layout.nodes[v];
        VpscVariable var;
        var.id = "node:" + std::to_string(v);
        var.desired = pn.x + pn.width * 0.5;
        var.weight = kNodeWeight;
        problem.variables.push_back(std::move(var));
    }
    const auto left_var = [node_count](std::size_t c) { return node_count + 2 * c; };
    const auto right_var = [node_count](std::size_t c) { return node_count + 2 * c + 1; };
    for (std::size_t c = 0; c < cluster_count; ++c) {
        VpscVariable l;
        l.id = "cluster:" + std::to_string(c) + ":left";
        l.desired = desired_left[c];
        l.weight = kClusterBoundaryWeight;
        problem.variables.push_back(std::move(l));

        VpscVariable r;
        r.id = "cluster:" + std::to_string(c) + ":right";
        r.desired = desired_right[c];
        r.weight = kClusterBoundaryWeight;
        problem.variables.push_back(std::move(r));
    }

    // (b) Direct member containment: L + pad_left + w/2 <= x_v <= R - pad_right - w/2.
    for (std::size_t v = 0; v < node_count; ++v) {
        const std::size_t cid = node_cluster[v];
        if (cid == kNoCluster) continue;
        const Padding& pad = cg.clusters[cid].padding;
        const double half = layout.nodes[v].width * 0.5;
        problem.constraints.push_back({left_var(cid), v, pad.left + half, false});
        problem.constraints.push_back({v, right_var(cid), half + pad.right, false});
    }

    // (c) Nested containment and (d) minimum cluster width.
    for (std::size_t c = 0; c < cluster_count; ++c) {
        const Cluster& spec = cg.clusters[c];
        const double min_width = std::max(spec.min_width, spec.padding.left + spec.padding.right);
        problem.constraints.push_back({left_var(c), right_var(c), min_width, false});
        if (spec.parent == kNoCluster) continue;
        const Padding& parent_pad = cg.clusters[spec.parent].padding;
        problem.constraints.push_back({left_var(spec.parent), left_var(c), parent_pad.left, false});
        problem.constraints.push_back({right_var(c), right_var(spec.parent), parent_pad.right, false});
    }

    // Compute real vertical spans before choosing horizontal neighbours. Empty
    // subtrees contribute their full padded height even when no rank owns them.
    std::vector<PlacedCluster> boxes(cluster_count);
    for (std::size_t c : bottom_up_order) {
        const Cluster& spec = cg.clusters[c];
        PlacedCluster& box = boxes[c];
        double top = std::numeric_limits<double>::infinity();
        double bottom = -top;
        double empty_height = 0;
        for (std::size_t v : cluster_nodes[c]) {
            const auto& node = layout.nodes[v];
            top = std::min(top, node.y);
            bottom = std::max(bottom, node.y + node.height);
        }
        for (std::size_t child : cluster_children[c]) {
            const auto& b = boxes[child];
            if (!cluster_has_nodes[child]) {
                empty_height = std::max(empty_height, b.height);
                continue;
            }
            top = std::min(top, b.y);
            bottom = std::max(bottom, b.y + b.height);
        }
        if (!cluster_has_nodes[c]) top = bottom = 0;
        box.y = top - spec.padding.top;
        box.height = std::max(spec.min_height, spec.padding.top + spec.padding.bottom +
                              std::max(bottom - top, empty_height));
    }
    for (auto it = bottom_up_order.rbegin(); it != bottom_up_order.rend(); ++it) {
        const std::size_t c = *it;
        if (cluster_has_nodes[c]) continue;
        const auto p = cg.clusters[c].parent;
        boxes[c].y = p == kNoCluster ? 0.0 : boxes[p].y + cg.clusters[p].padding.top;
    }

    // Within each parent, order direct nodes and child subtrees together.
    // A subtree is one interval for all its ranks. This prevents A,B,A input
    // order from generating cyclic separations without affecting SCC ranks.
    struct Interval {
        std::size_t left, right;
        double center, half_width, top, bottom;
    };
    std::vector<std::vector<Interval>> groups(cluster_count + 1);
    for (std::size_t v = 0; v < node_count; ++v) {
        const auto& n = layout.nodes[v];
        const auto p = node_cluster[v];
        groups[p == kNoCluster ? cluster_count : p].push_back(
            {v, v, n.x + n.width / 2, n.width / 2, n.y, n.y + n.height});
    }
    for (std::size_t c = 0; c < cluster_count; ++c) {
        const auto p = cg.clusters[c].parent;
        groups[p == kNoCluster ? cluster_count : p].push_back(
            {left_var(c), right_var(c), (desired_left[c] + desired_right[c]) / 2,
             0, boxes[c].y, boxes[c].y + boxes[c].height});
    }
    for (auto& group : groups) {
        if (group.size() < 2) continue;
        std::stable_sort(group.begin(), group.end(), [](const Interval& a, const Interval& b) {
            return a.center < b.center;
        });
        // Sweep interval starts. Once A < B < C has been constrained, A < C
        // remains true after B ends. Only insertions need new constraints.
        std::vector<std::pair<double, std::size_t>> events;
        for (std::size_t j = 0; j < group.size(); ++j) {
            events.emplace_back(group[j].top, 2 * j);
            events.emplace_back(group[j].bottom, 2 * j + 1);
        }
        std::sort(events.begin(), events.end());
        std::set<std::size_t> active;
        const auto separate = [&](std::size_t a, std::size_t b) {
            const auto& l = group[a];
            const auto& r = group[b];
            const double gap = l.left == l.right && r.left == r.right
                ? base_options.node_gap : std::max(options.cluster_gap, base_options.node_gap);
            problem.constraints.push_back({l.right, r.left, l.half_width + gap + r.half_width, false});
        };
        for (const auto& event : events) {
            const auto j = event.second / 2;
            if (event.second % 2) {
                active.erase(j);
                continue;
            }
            auto it = active.insert(j).first;
            if (it != active.begin()) separate(*std::prev(it), j);
            if (std::next(it) != active.end()) separate(j, *std::next(it));
        }
    }
    VpscOptions vpsc_options;
    vpsc_options.max_variables =
        std::max<std::size_t>(vpsc_options.max_variables, problem.variables.size());
    vpsc_options.max_constraints =
        std::max<std::size_t>(vpsc_options.max_constraints, problem.constraints.size());
    vpsc_options.max_feasibility_checks = std::max<std::size_t>(
        vpsc_options.max_feasibility_checks, problem.constraints.size() * 2 + 256);

    VpscResult solved;
    const VpscStatus vst = solve_vpsc(problem, solved, vpsc_options);
    if (!vst) {
        out = {};
        if (vst.error == VpscError::CapacityExceeded)
            return failure(Error::CapacityExceeded,
                           "compound projection exceeded VPSC capacity: " + vst.message);
        if (vst.error == VpscError::InvalidOptions || vst.error == VpscError::InvalidVariable ||
            vst.error == VpscError::InvalidConstraint)
            return failure(Error::InvalidOptions,
                           "compound projection input rejected: " + vst.message);
        return failure(Error::InternalInvariant, "compound projection failed: " + vst.message);
    }

    out.layout = std::move(layout);
    for (std::size_t v = 0; v < node_count; ++v) {
        PlacedNode& pn = out.layout.nodes[v];
        pn.x = solved.positions[v] - pn.width * 0.5;
    }
    out.clusters = std::move(boxes);
    for (std::size_t c = 0; c < cluster_count; ++c) {
        PlacedCluster& pc = out.clusters[c];
        pc.x = solved.positions[left_var(c)];
        pc.width = solved.positions[right_var(c)] - pc.x;
        pc.has_nodes = cluster_has_nodes[c] != 0;
        if (pc.has_nodes) {
            pc.min_rank = cluster_min_rank[c];
            pc.max_rank = cluster_max_rank[c];
        }
    }

    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    double min_x = kInfinity;
    double min_y = kInfinity;
    double max_x = -kInfinity;
    double max_y = -kInfinity;
    const auto include_box = [&](double x, double y, double w, double h) {
        min_x = std::min(min_x, x);
        min_y = std::min(min_y, y);
        max_x = std::max(max_x, x + w);
        max_y = std::max(max_y, y + h);
    };
    for (const PlacedNode& pn : out.layout.nodes) include_box(pn.x, pn.y, pn.width, pn.height);
    for (const PlacedCluster& pc : out.clusters) include_box(pc.x, pc.y, pc.width, pc.height);
    if (!std::isfinite(min_x) || !std::isfinite(min_y) || !std::isfinite(max_x) ||
        !std::isfinite(max_y)) {
        out = {};
        return failure(Error::InvalidGeometry, "compound layout produced non-finite extents");
    }

    const double shift_x = min_x < 0.0 ? -min_x : 0.0;
    const double shift_y = min_y < 0.0 ? -min_y : 0.0;
    if (shift_x > 0.0 || shift_y > 0.0) {
        for (PlacedNode& pn : out.layout.nodes) {
            pn.x += shift_x;
            pn.y += shift_y;
        }
        for (PlacedCluster& pc : out.clusters) {
            pc.x += shift_x;
            pc.y += shift_y;
        }
    }
    out.layout.width = max_x + shift_x;
    out.layout.height = max_y + shift_y;

    // Rotate the canonical top-to-bottom frame into the requested direction.
    if (horizontal_flow) {
        for (PlacedNode& pn : out.layout.nodes) {
            std::swap(pn.x, pn.y);
            std::swap(pn.width, pn.height);
        }
        for (PlacedCluster& pc : out.clusters) {
            std::swap(pc.x, pc.y);
            std::swap(pc.width, pc.height);
        }
        std::swap(out.layout.width, out.layout.height);
    }
    if (options.layered.direction == Direction::BottomToTop) {
        for (PlacedNode& pn : out.layout.nodes) pn.y = out.layout.height - (pn.y + pn.height);
        for (PlacedCluster& pc : out.clusters) pc.y = out.layout.height - (pc.y + pc.height);
    } else if (options.layered.direction == Direction::RightToLeft) {
        for (PlacedNode& pn : out.layout.nodes) pn.x = out.layout.width - (pn.x + pn.width);
        for (PlacedCluster& pc : out.clusters) pc.x = out.layout.width - (pc.x + pc.width);
    }
    return {};
}

} // namespace glayout
