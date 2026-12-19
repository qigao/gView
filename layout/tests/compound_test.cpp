#include "glayout/compound.h"
#include "glayout/layered.h"
#include "tinytest.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

using namespace glayout;

namespace {

constexpr double kEps = 1e-6;

bool nearly(double a, double b, double eps = kEps) { return std::abs(a - b) <= eps; }

Graph two_parallel_chains() {
    // a0 -> a1 and b0 -> b1: two subgraphs sharing rank 0 and rank 1.
    Graph g;
    g.nodes = {{"a0", 80, 40}, {"a1", 80, 40}, {"b0", 120, 40}, {"b1", 120, 40}};
    g.edges = {{0, 1}, {2, 3}};
    return g;
}

CompoundGraph sibling_clusters() {
    CompoundGraph cg;
    cg.graph = two_parallel_chains();
    cg.clusters = {{"A", kNoCluster}, {"B", kNoCluster}};
    cg.node_cluster = {0, 0, 1, 1};
    return cg;
}

struct FinalPads {
    double top = 0.0;
    double right = 0.0;
    double bottom = 0.0;
    double left = 0.0;
};

// Horizontal and reversed directions rotate or mirror the cluster frame, so the padding
// sides swap along the transformed axis.
FinalPads effective_padding(const Padding& p, Direction dir) {
    switch (dir) {
    case Direction::TopToBottom: return {p.top, p.right, p.bottom, p.left};
    case Direction::BottomToTop: return {p.bottom, p.right, p.top, p.left};
    case Direction::LeftToRight: return {p.left, p.bottom, p.right, p.top};
    case Direction::RightToLeft: return {p.left, p.top, p.right, p.bottom};
    }
    return {p.top, p.right, p.bottom, p.left};
}

void check_nodes_inside_cluster(const CompoundGraph& cg, const CompoundLayout& cl,
                                std::size_t node, std::size_t cluster,
                                Direction dir = Direction::TopToBottom) {
    const FinalPads pad = effective_padding(cg.clusters[cluster].padding, dir);
    const PlacedNode& pn = cl.layout.nodes[node];
    const PlacedCluster& pc = cl.clusters[cluster];
    check(pn.x >= pc.x + pad.left - kEps, "node respects cluster left padding");
    check(pn.x + pn.width <= pc.x + pc.width - pad.right + kEps,
          "node respects cluster right padding");
    check(pn.y >= pc.y + pad.top - kEps, "node respects cluster top padding");
    check(pn.y + pn.height <= pc.y + pc.height - pad.bottom + kEps,
          "node respects cluster bottom padding");
}

void check_common_invariants(const CompoundGraph& cg, const CompoundLayout& cl) {
    check(cl.layout.nodes.size() == cg.graph.nodes.size(), "node count is preserved");
    check(cl.clusters.size() == cg.clusters.size(), "cluster count is preserved");
    for (const PlacedNode& pn : cl.layout.nodes) {
        check(std::isfinite(pn.x) && std::isfinite(pn.y), "finite node position");
        check(pn.x >= -kEps && pn.y >= -kEps, "non-negative node position");
        check(pn.x + pn.width <= cl.layout.width + kEps, "node inside layout width");
        check(pn.y + pn.height <= cl.layout.height + kEps, "node inside layout height");
    }
    for (const PlacedCluster& pc : cl.clusters) {
        check(std::isfinite(pc.x) && std::isfinite(pc.y), "finite cluster position");
        check(pc.x >= -kEps && pc.y >= -kEps, "non-negative cluster position");
        check(pc.x + pc.width <= cl.layout.width + kEps, "cluster inside layout width");
        check(pc.y + pc.height <= cl.layout.height + kEps, "cluster inside layout height");
    }
    for (std::size_t u = 0; u < cl.layout.nodes.size(); ++u) {
        for (std::size_t v = u + 1; v < cl.layout.nodes.size(); ++v) {
            const PlacedNode& a = cl.layout.nodes[u];
            const PlacedNode& b = cl.layout.nodes[v];
            const bool separated = a.x + a.width <= b.x + kEps || b.x + b.width <= a.x + kEps ||
                                   a.y + a.height <= b.y + kEps || b.y + b.height <= a.y + kEps;
            check(separated, "node rectangles never overlap");
        }
    }
    for (const Edge& e : cg.graph.edges) {
        const PlacedNode& a = cl.layout.nodes[e.source];
        const PlacedNode& b = cl.layout.nodes[e.target];
        if (a.scc == b.scc) check(a.rank == b.rank, "same SCC shares a rank");
        else check(a.rank < b.rank, "condensed DAG advances rank");
    }
}

} // namespace
suite("glayout compound") {
    it("validates cluster input transactionally") {
        const auto rejects = [](const CompoundGraph& cg, const CompoundOptions& opt, Error expected) {
            CompoundLayout out;
            out.layout.nodes.resize(3); // pre-filled junk must be cleared
            const Status st = layout_compound_layered(cg, out, opt);
            check(!st, "invalid compound input must fail");
            check(st.error == expected, "expected error category");
            check(out.layout.nodes.empty(), "nodes reset on failure");
            check(out.clusters.empty(), "clusters reset on failure");
            check(out.layout.width == 0.0 && out.layout.height == 0.0, "extent reset on failure");
        };
        {
            CompoundGraph cg = sibling_clusters();
            cg.clusters[0].id.clear();
            rejects(cg, {}, Error::InvalidOptions);
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.clusters[1].id = "A";
            rejects(cg, {}, Error::DuplicateNodeId);
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.clusters[1].id = "a0"; // collides with a node id
            rejects(cg, {}, Error::DuplicateNodeId);
            CompoundOptions opt;
            opt.forbid_node_cluster_id_collision = false;
            CompoundLayout out;
            check(static_cast<bool>(layout_compound_layered(cg, out, opt)),
                  "collision allowed when explicitly disabled");
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.clusters[0].parent = 7;
            rejects(cg, {}, Error::InvalidOptions);
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.clusters[0].parent = 1;
            cg.clusters[1].parent = 0;
            rejects(cg, {}, Error::InvalidOptions);
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.clusters[0].parent = 0;
            rejects(cg, {}, Error::InvalidOptions);
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.node_cluster = {0, 1};
            rejects(cg, {}, Error::InvalidNode);
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.node_cluster[2] = 5;
            rejects(cg, {}, Error::InvalidNode);
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.clusters[0].padding.left = -1.0;
            rejects(cg, {}, Error::InvalidGeometry);
        }
        {
            CompoundGraph cg = sibling_clusters();
            cg.clusters[0].min_height = std::numeric_limits<double>::quiet_NaN();
            rejects(cg, {}, Error::InvalidGeometry);
        }
        {
            CompoundGraph cg = sibling_clusters();
            CompoundOptions opt;
            opt.cluster_gap = -4.0;
            rejects(cg, opt, Error::InvalidOptions);
        }
        {
            CompoundGraph cg = sibling_clusters();
            CompoundOptions opt;
            opt.max_clusters = 1;
            rejects(cg, opt, Error::CapacityExceeded);
        }
        {
            // Node validation is delegated to layout_layered.
            CompoundGraph cg = sibling_clusters();
            cg.graph.nodes[1].width = 0.0;
            rejects(cg, {}, Error::InvalidNode);
        }
    }

    it("matches layout_layered when no clusters are declared") {
        const Graph g = two_parallel_chains();
        Layout direct;
        check(static_cast<bool>(layout_layered(g, direct)), "layered baseline");

        CompoundGraph cg;
        cg.graph = g;
        CompoundLayout cl;
        check(static_cast<bool>(layout_compound_layered(cg, cl)), "call without clusters");
        check(cl.clusters.empty(), "no clusters are produced");
        check(cl.layout.nodes.size() == direct.nodes.size(), "node count matches");
        check(nearly(cl.layout.width, direct.width) && nearly(cl.layout.height, direct.height),
              "extents match");
        for (std::size_t i = 0; i < direct.nodes.size(); ++i) {
            check(nearly(cl.layout.nodes[i].x, direct.nodes[i].x), "x matches baseline");
            check(nearly(cl.layout.nodes[i].y, direct.nodes[i].y), "y matches baseline");
            check(cl.layout.nodes[i].rank == direct.nodes[i].rank, "rank matches baseline");
        }
    }
    it("places nodes inside cluster envelopes and separates siblings") {
        CompoundGraph cg = sibling_clusters();
        CompoundOptions opt;
        opt.cluster_gap = 24.0;
        CompoundLayout cl;
        check(static_cast<bool>(layout_compound_layered(cg, cl, opt)), "sibling cluster layout");
        check_common_invariants(cg, cl);

        for (std::size_t v = 0; v < cg.graph.nodes.size(); ++v) {
            check_nodes_inside_cluster(cg, cl, v, cg.node_cluster[v]);
        }
        const PlacedCluster& a = cl.clusters[0];
        const PlacedCluster& b = cl.clusters[1];
        const bool apart = a.x + a.width + opt.cluster_gap <= b.x + kEps ||
                           b.x + b.width + opt.cluster_gap <= a.x + kEps;
        check(apart, "same-rank sibling clusters keep cluster_gap");
        check(!(a.y + a.height <= b.y + kEps || b.y + b.height <= a.y + kEps),
              "overlapping rank spans keep siblings side by side");
        check(cl.clusters[0].has_nodes && cl.clusters[1].has_nodes, "clusters report content");
        check(cl.clusters[0].min_rank == 0 && cl.clusters[0].max_rank == 1, "rank span aggregated");
        check(cl.layout.nodes[1].y > cl.layout.nodes[0].y, "edge advances downward");
    }

    it("enforces nested containment, padding and min width") {
        CompoundGraph cg;
        cg.graph.nodes = {{"outer0", 60, 30}, {"inner0", 90, 30}, {"inner1", 90, 30}};
        cg.graph.edges = {{0, 1}, {1, 2}};
        // 0 = outer, 1 = inner (child of outer)
        Cluster outer;
        outer.id = "outer";
        outer.padding = {28.0, 30.0, 22.0, 26.0};
        Cluster inner;
        inner.id = "inner";
        inner.parent = 0;
        inner.min_width = 240.0;
        inner.min_height = 160.0;
        inner.padding = {18.0, 14.0, 16.0, 12.0};
        cg.clusters = {outer, inner};
        cg.node_cluster = {0, 1, 1};

        CompoundLayout cl;
        check(static_cast<bool>(layout_compound_layered(cg, cl)), "nested cluster layout");
        check_common_invariants(cg, cl);

        const PlacedCluster& o = cl.clusters[0];
        const PlacedCluster& i = cl.clusters[1];
        check(i.x >= o.x + outer.padding.left - kEps, "inner left inside outer padding");
        check(i.x + i.width <= o.x + o.width - outer.padding.right + kEps,
              "inner right inside outer padding");
        check(i.y >= o.y + outer.padding.top - kEps, "inner top inside outer padding");
        check(i.y + i.height <= o.y + o.height - outer.padding.bottom + kEps,
              "inner bottom inside outer padding");
        check(i.width >= inner.min_width - kEps, "inner min_width honoured");
        check(i.height >= inner.min_height - kEps, "inner min_height honoured");
        check_nodes_inside_cluster(cg, cl, 0, 0);
        check_nodes_inside_cluster(cg, cl, 1, 1);
        check_nodes_inside_cluster(cg, cl, 2, 1);
        check(o.min_rank == 0 && o.max_rank == 2, "outer span covers nested content");
        check(i.min_rank == 1 && i.max_rank == 2, "inner span covers its nodes");
    }

    it("supports empty clusters and nodes outside any cluster") {
        CompoundGraph cg;
        cg.graph.nodes = {{"solo", 70, 40}};
        cg.clusters = {{"empty", kNoCluster}};
        cg.clusters[0].min_width = 120.0;
        cg.clusters[0].min_height = 60.0;
        CompoundLayout cl;
        check(static_cast<bool>(layout_compound_layered(cg, cl)), "empty cluster layout");
        check_common_invariants(cg, cl);
        check(!cl.clusters[0].has_nodes, "empty cluster reports no content");
        check(cl.clusters[0].height >= cg.clusters[0].min_height - kEps, "empty cluster min_height");
        check(cl.clusters[0].width >= cg.clusters[0].min_width - kEps, "empty cluster min_width");
    }
    it("honours every layered direction") {
        CompoundGraph cg = sibling_clusters();
        for (Direction dir : {Direction::TopToBottom, Direction::BottomToTop,
                              Direction::LeftToRight, Direction::RightToLeft}) {
            CompoundOptions opt;
            opt.layered.direction = dir;
            CompoundLayout cl;
            check(static_cast<bool>(layout_compound_layered(cg, cl, opt)), "direction layout");
            check_common_invariants(cg, cl);
            for (std::size_t v = 0; v < cg.graph.nodes.size(); ++v) {
                check_nodes_inside_cluster(cg, cl, v, cg.node_cluster[v], dir);
            }
            const PlacedNode& a0 = cl.layout.nodes[0];
            const PlacedNode& a1 = cl.layout.nodes[1];
            if (dir == Direction::TopToBottom) check(a0.y < a1.y, "TB advances downward");
            if (dir == Direction::BottomToTop) check(a0.y > a1.y, "BT advances upward");
            if (dir == Direction::LeftToRight) check(a0.x < a1.x, "LR advances rightwards");
            if (dir == Direction::RightToLeft) check(a0.x > a1.x, "RL advances leftwards");
            const PlacedCluster& a = cl.clusters[0];
            const PlacedCluster& b = cl.clusters[1];
            const bool apart = a.x + a.width + opt.cluster_gap <= b.x + kEps ||
                               b.x + b.width + opt.cluster_gap <= a.x + kEps ||
                               a.y + a.height + opt.cluster_gap <= b.y + kEps ||
                               b.y + b.height + opt.cluster_gap <= a.y + kEps;
            check(apart, "sibling clusters stay separated in every direction");
        }
    }

    it("keeps interleaved clusters contiguous and excludes unrelated nodes") {
        CompoundGraph cg;
        cg.graph.nodes = {{"a", 40, 20}, {"b", 40, 20}, {"c", 40, 20}};
        cg.clusters = {{"A"}, {"B"}};
        for (std::size_t middle : {std::size_t{1}, kNoCluster}) {
            cg.node_cluster = {0, middle, 0};
            CompoundLayout out;
            check(static_cast<bool>(layout_compound_layered(cg, out)), "interleaved order");
            check_common_invariants(cg, out);
            const auto& a = out.clusters[0];
            const auto& b = out.layout.nodes[1];
            check(b.x + b.width <= a.x + kEps || b.x >= a.x + a.width - kEps,
                  "unrelated node stays outside");
        }
    }

    it("contains empty descendants at their minimum height") {
        CompoundGraph cg;
        cg.graph.nodes = {{"a", 40, 20}};
        cg.clusters = {{"A"}, {"B", 0}, {"C", 1, 100, 150}};
        cg.node_cluster = {0};
        CompoundLayout out;
        check(static_cast<bool>(layout_compound_layered(cg, out)), "nested empty");
        for (std::size_t c = 1; c <= 2; ++c) {
            const auto& child = out.clusters[c];
            const auto& parent = out.clusters[c - 1];
            check(child.y >= parent.y + 36 - kEps, "top padding");
            check(child.y + child.height <= parent.y + parent.height - 20 + kEps, "bottom padding");
        }
    }

    it("is deterministic across repeated calls") {
        CompoundGraph cg = sibling_clusters();
        CompoundLayout first;
        CompoundLayout second;
        check(static_cast<bool>(layout_compound_layered(cg, first)), "first run");
        check(static_cast<bool>(layout_compound_layered(cg, second)), "second run");
        check(first.layout.nodes.size() == second.layout.nodes.size(), "node count stable");
        for (std::size_t i = 0; i < first.layout.nodes.size(); ++i) {
            check(first.layout.nodes[i].x == second.layout.nodes[i].x, "node x identical");
            check(first.layout.nodes[i].y == second.layout.nodes[i].y, "node y identical");
        }
        for (std::size_t c = 0; c < first.clusters.size(); ++c) {
            check(first.clusters[c].x == second.clusters[c].x, "cluster x identical");
            check(first.clusters[c].y == second.clusters[c].y, "cluster y identical");
            check(first.clusters[c].width == second.clusters[c].width, "cluster width identical");
            check(first.clusters[c].height == second.clusters[c].height, "cluster height identical");
        }
    }
}
