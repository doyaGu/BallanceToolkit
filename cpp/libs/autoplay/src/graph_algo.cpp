#include "btk/autoplay/graph_algo.hpp"

#include <algorithm>
#include <cmath>

namespace btk::autoplay {

CsrTranspose transpose_csr_preserving_parallel(const CsrStructure& csr) {
    CsrTranspose out;
    const uint32_t n = csr.num_nodes;
    const std::size_t e_count = csr.indices.size();
    out.graph.num_nodes = n;
    out.graph.indptr.assign(static_cast<std::size_t>(n) + 1, 0);
    out.graph.indices.resize(e_count);
    out.edge_order.resize(e_count);
    if (e_count == 0) return out;

    for (uint32_t v : csr.indices) {
        ++out.graph.indptr[static_cast<std::size_t>(v) + 1];
    }
    for (uint32_t i = 0; i < n; ++i) {
        out.graph.indptr[i + 1] += out.graph.indptr[i];
    }
    std::vector<uint32_t> cursor = out.graph.indptr;
    for (uint32_t u = 0; u < n; ++u) {
        const uint32_t p0 = csr.indptr[u];
        const uint32_t p1 = csr.indptr[u + 1];
        for (uint32_t e = p0; e < p1; ++e) {
            const uint32_t v = csr.indices[e];
            const uint32_t dst = cursor[v]++;
            out.graph.indices[dst] = u;
            out.edge_order[dst] = e;
        }
    }
    return out;
}

void DijkstraWorkspace::heap_push(double d, uint32_t u) {
    std::size_t idx = heap_.size();
    heap_.push_back(HeapItem{d, u});
    while (idx > 0) {
        std::size_t parent = (idx - 1) >> 2;
        if (heap_[parent].dist <= d) break;
        heap_[idx] = heap_[parent];
        idx = parent;
    }
    heap_[idx] = HeapItem{d, u};
}

DijkstraWorkspace::HeapItem DijkstraWorkspace::heap_pop() noexcept {
    HeapItem top = heap_[0];
    HeapItem last = heap_.back();
    heap_.pop_back();
    const std::size_t n = heap_.size();
    if (n == 0) return top;

    std::size_t idx = 0;
    while (true) {
        std::size_t first = (idx << 2) + 1;
        if (first >= n) break;
        std::size_t best = first;
        double best_d = heap_[first].dist;
        std::size_t end = std::min(first + 4, n);
        for (std::size_t c = first + 1; c < end; ++c) {
            if (heap_[c].dist < best_d) {
                best_d = heap_[c].dist;
                best = c;
            }
        }
        if (last.dist <= best_d) break;
        heap_[idx] = heap_[best];
        idx = best;
    }
    heap_[idx] = last;
    return top;
}

void DijkstraWorkspace::run(
    const CsrStructure& csr,
    std::span<const double> weights,
    std::span<const uint32_t> sources,
    double limit) {
    const uint32_t n = csr.num_nodes;
    if (stamp_.size() < n) {
        stamp_.assign(n, 0);
        dist_.resize(n);
        pred_.resize(n);
    }
    ++cur_stamp_;
    if (cur_stamp_ == 0) {
        std::fill(stamp_.begin(), stamp_.end(), 0);
        cur_stamp_ = 1;
    }
    const uint32_t st = cur_stamp_;
    heap_.clear();

    for (uint32_t s : sources) {
        if (s >= n) continue;
        stamp_[s] = st;
        dist_[s] = 0.0;
        pred_[s] = -1;
        heap_push(0.0, s);
    }

    const uint32_t* indptr = csr.indptr.data();
    const uint32_t* indices = csr.indices.data();
    const double* w = weights.data();

    while (!heap_.empty()) {
        HeapItem cur = heap_pop();
        const uint32_t u = cur.node;
        if (cur.dist > dist_[u]) continue;
        if (cur.dist > limit) break;

        const uint32_t e0 = indptr[u];
        const uint32_t e1 = indptr[u + 1];
        for (uint32_t e = e0; e < e1; ++e) {
            const double ew = w[e];
            if (!std::isfinite(ew)) continue;
            const double nd = cur.dist + ew;
            if (nd > limit) continue;
            const uint32_t v = indices[e];
            if (stamp_[v] != st || nd < dist_[v]) {
                stamp_[v] = st;
                dist_[v] = nd;
                pred_[v] = static_cast<int32_t>(u);
                heap_push(nd, v);
            }
        }
    }
}

void DijkstraWorkspace::materialize(
    std::vector<double>& out_dist, std::vector<int32_t>& out_pred) const {
    const std::size_t n = stamp_.size();
    out_dist.resize(n);
    out_pred.resize(n);
    constexpr double kInf = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < n; ++i) {
        if (stamp_[i] == cur_stamp_) {
            out_dist[i] = dist_[i];
            out_pred[i] = pred_[i];
        } else {
            out_dist[i] = kInf;
            out_pred[i] = -1;
        }
    }
}

std::vector<uint32_t> csr_bfs_reachable(
    const CsrStructure& csr,
    std::span<const uint32_t> sources,
    std::span<const double> weights) {
    const uint32_t n = csr.num_nodes;
    std::vector<uint8_t> visited(n, 0);
    std::vector<uint32_t> queue;
    queue.reserve(std::min<std::size_t>(n, 1024));
    for (uint32_t s : sources) {
        if (s < n && !visited[s]) {
            visited[s] = 1;
            queue.push_back(s);
        }
    }
    const bool check_w = !weights.empty();
    std::size_t head = 0;
    while (head < queue.size()) {
        const uint32_t u = queue[head++];
        const uint32_t e0 = csr.indptr[u];
        const uint32_t e1 = csr.indptr[u + 1];
        for (uint32_t e = e0; e < e1; ++e) {
            if (check_w && !std::isfinite(weights[e])) continue;
            const uint32_t v = csr.indices[e];
            if (!visited[v]) {
                visited[v] = 1;
                queue.push_back(v);
            }
        }
    }
    return queue;
}

std::pair<uint32_t, std::vector<uint32_t>> csr_tarjan_scc(
    const CsrStructure& csr,
    std::span<const double> weights) {
    const uint32_t n = csr.num_nodes;
    const bool check_w = !weights.empty();
    constexpr uint32_t kUnvisited = std::numeric_limits<uint32_t>::max();

    std::vector<uint32_t> disc(n, kUnvisited);
    std::vector<uint32_t> low(n, 0);
    std::vector<uint8_t> on_stack(n, 0);
    std::vector<uint32_t> tarjan_stack;
    tarjan_stack.reserve(n);
    std::vector<uint32_t> comp(n, 0);

    uint32_t timer = 0;
    uint32_t comp_count = 0;

    struct Frame {
        uint32_t u;
        uint32_t edge;
    };
    std::vector<Frame> call_stack;
    call_stack.reserve(1024);

    for (uint32_t start = 0; start < n; ++start) {
        if (disc[start] != kUnvisited) continue;
        disc[start] = low[start] = timer++;
        on_stack[start] = 1;
        tarjan_stack.push_back(start);
        call_stack.push_back(Frame{start, csr.indptr[start]});

        while (!call_stack.empty()) {
            auto& fr = call_stack.back();
            const uint32_t u = fr.u;
            const uint32_t e1 = csr.indptr[u + 1];
            bool descended = false;
            while (fr.edge < e1) {
                const uint32_t e = fr.edge++;
                if (check_w && !std::isfinite(weights[e])) continue;
                const uint32_t v = csr.indices[e];
                if (disc[v] == kUnvisited) {
                    disc[v] = low[v] = timer++;
                    on_stack[v] = 1;
                    tarjan_stack.push_back(v);
                    call_stack.push_back(Frame{v, csr.indptr[v]});
                    descended = true;
                    break;
                } else if (on_stack[v]) {
                    if (disc[v] < low[u]) low[u] = disc[v];
                }
            }
            if (descended) continue;

            if (low[u] == disc[u]) {
                while (true) {
                    const uint32_t w = tarjan_stack.back();
                    tarjan_stack.pop_back();
                    on_stack[w] = 0;
                    comp[w] = comp_count;
                    if (w == u) break;
                }
                ++comp_count;
            }
            call_stack.pop_back();
            if (!call_stack.empty()) {
                const uint32_t parent = call_stack.back().u;
                if (low[u] < low[parent]) low[parent] = low[u];
            }
        }
    }
    return {comp_count, std::move(comp)};
}

} // namespace btk::autoplay
