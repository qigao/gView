#pragma once

#include "glayout/graph.h"
#include "glayout/layered.h"

#include <cstddef>
#include <string>
#include <vector>

namespace glayout {

// Pure placement API for nested subgraphs / clusters. Placement stays orthogonal to
// routing: CompoundLayout::layout is a regular Layout that feeds port_bindings, polyline,
// orthogonal and polyline_nudging without conversion.
inline constexpr std::size_t kNoCluster = static_cast<std::size_t>(-1);

struct Padding {
    double top = 36.0;
    double right = 20.0;
    double bottom = 20.0;
    double left = 20.0;
};

struct Cluster {
    std::string id;
    std::size_t parent = kNoCluster; // Index into CompoundGraph::clusters, or kNoCluster.
    double min_width = 0.0;
    double min_height = 0.0;
    Padding padding{};
};

struct CompoundGraph {
    Graph graph;
    std::vector<Cluster> clusters;
    // Empty means no node belongs to a cluster; otherwise size must equal graph.nodes.size().
    std::vector<std::size_t> node_cluster;
};

struct CompoundOptions {
    Options layered{};
    double cluster_gap = 32.0;
    std::size_t max_clusters = 1024;
    // If true, Cluster::id and Node::id share one uniqueness table (matching Mermaid/DOT rules).
    bool forbid_node_cluster_id_collision = true;
};

struct PlacedCluster {
    double x = 0.0;
    double y = 0.0;
    double width = 0.0;
    double height = 0.0;
    std::size_t min_rank = 0;
    std::size_t max_rank = 0;
    bool has_nodes = false;
};

struct CompoundLayout {
    // Directly compatible with downstream port_bindings / polyline / orthogonal routers.
    Layout layout;
    // Index is the input cluster index. Order is preserved by the solver.
    std::vector<PlacedCluster> clusters;
};

// Transactional contract matching layout_layered: on failure out is reset to empty.
// Cluster placement never condenses clusters into super-nodes, so acyclic edges between
// two subgraphs cannot create a spurious strongly connected component.
Status layout_compound_layered(const CompoundGraph& graph,
                               CompoundLayout& out,
                               const CompoundOptions& options = {});

} // namespace glayout
