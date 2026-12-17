#pragma once

#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace btk::autoplay {

/// Flat CSR directed graph structure (supports parallel edges cleanly).
struct CsrStructure {
    uint32_t num_nodes = 0;
    std::vector<uint32_t> indptr;   // size = num_nodes + 1
    std::vector<uint32_t> indices;  // size = E
};

/// Exact O(E) transpose preserving all parallel edges (returns permutation `edge_order`
/// so transposed weights are simply `fwd_w[e] = bwd_w[edge_order[e]]`).
struct CsrTranspose {
    CsrStructure graph;
    std::vector<uint32_t> edge_order;
};

CsrTranspose transpose_csr_preserving_parallel(const CsrStructure& csr);

/// Reusable stamp-array 4-ary heap Dijkstra workspace (zero heap allocations across settles).
class DijkstraWorkspace {
public:
    void run(
        const CsrStructure& csr,
        std::span<const double> weights,
        std::span<const uint32_t> sources,
        double limit = std::numeric_limits<double>::infinity());

    uint32_t size() const noexcept { return static_cast<uint32_t>(dist_.size()); }

    double dist(uint32_t u) const noexcept {
        return (u < stamp_.size() && stamp_[u] == cur_stamp_)
            ? dist_[u]
            : std::numeric_limits<double>::infinity();
    }

    int32_t pred(uint32_t u) const noexcept {
        return (u < stamp_.size() && stamp_[u] == cur_stamp_) ? pred_[u] : -1;
    }

    std::span<const double> raw_dist() const noexcept { return dist_; }
    std::span<const int32_t> raw_pred() const noexcept { return pred_; }

    /// Materializes full dense dist/pred arrays with inf/-1 for untouched nodes.
    void materialize(std::vector<double>& out_dist, std::vector<int32_t>& out_pred) const;

private:
    struct HeapItem {
        double dist;
        uint32_t node;
    };

    void heap_push(double d, uint32_t u);
    HeapItem heap_pop() noexcept;

    uint32_t cur_stamp_ = 0;
    std::vector<uint32_t> stamp_;
    std::vector<double> dist_;
    std::vector<int32_t> pred_;
    std::vector<HeapItem> heap_;
};

/// Returns all nodes reachable from `sources` via edges with finite weight (or all edges if weights empty).
std::vector<uint32_t> csr_bfs_reachable(
    const CsrStructure& csr,
    std::span<const uint32_t> sources,
    std::span<const double> weights = {});

/// Tarjan's strongly connected components on a directed CSR graph.
/// Returns `{num_components, component_id_per_node}`.
std::pair<uint32_t, std::vector<uint32_t>> csr_tarjan_scc(
    const CsrStructure& csr,
    std::span<const double> weights = {});

} // namespace btk::autoplay
