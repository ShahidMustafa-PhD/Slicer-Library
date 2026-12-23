#include "ScanGeometryUtils.hpp"
#include "../ClipperUtils.hpp"
#include "../../clipper.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numeric>

namespace Slic3r {
namespace ScanPattern {

ExPolygons ScanGeometryUtils::normalize_expolygons(const ExPolygons& input) {
    ExPolygons out;
    out.reserve(input.size());
    for (const ExPolygon& ex : input) {
        if (ex.contour.points.size() < 3) continue;
        ExPolygon clean;
        clean.contour = ex.contour;
        clean.contour.make_counter_clockwise();
        if (std::fabs(clean.contour.area()) <= 1.0) continue;

        clean.holes.reserve(ex.holes.size());
        for (const Polygon& h : ex.holes) {
            if (h.points.size() < 3) continue;
            Polygon hc = h;
            hc.make_clockwise();
            if (std::fabs(hc.area()) > 1.0) {
                clean.holes.push_back(std::move(hc));
            }
        }
        out.push_back(std::move(clean));
    }
    return out;
}

ExPolygons ScanGeometryUtils::apply_contour_overlap(const ExPolygons& input,
                                                    coord_t overlap_scaled) {
    ExPolygons norm = normalize_expolygons(input);
    if (norm.empty() || overlap_scaled <= 0) {
        return norm;
    }
    ExPolygons expanded = offset_ex(norm, static_cast<float>(overlap_scaled));
    return expanded.empty() ? norm : normalize_expolygons(expanded);
}

Point ScanGeometryUtils::rotate_point_exact(const Point& p,
                                            double cos_a,
                                            double sin_a,
                                            const Point& origin) noexcept {
    const double dx = static_cast<double>(p.x - origin.x);
    const double dy = static_cast<double>(p.y - origin.y);
    const coord_t rx = origin.x + static_cast<coord_t>(std::llround(dx * cos_a - dy * sin_a));
    const coord_t ry = origin.y + static_cast<coord_t>(std::llround(dx * sin_a + dy * cos_a));
    return Point(rx, ry);
}

ExPolygons ScanGeometryUtils::rotate_expolygons_exact(const ExPolygons& exps,
                                                      double angle_rad,
                                                      const Point& origin) {
    if (std::fabs(angle_rad) <= 1e-12) return exps;
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);

    ExPolygons out;
    out.reserve(exps.size());
    for (const ExPolygon& ex : exps) {
        ExPolygon rex;
        rex.contour.points.reserve(ex.contour.points.size());
        for (const Point& pt : ex.contour.points) {
            rex.contour.points.push_back(rotate_point_exact(pt, c, s, origin));
        }
        rex.holes.reserve(ex.holes.size());
        for (const Polygon& h : ex.holes) {
            Polygon rh;
            rh.points.reserve(h.points.size());
            for (const Point& pt : h.points) {
                rh.points.push_back(rotate_point_exact(pt, c, s, origin));
            }
            rex.holes.push_back(std::move(rh));
        }
        out.push_back(std::move(rex));
    }
    return out;
}

void ScanGeometryUtils::rotate_lines_in_place(Lines& lines,
                                              double angle_rad,
                                              const Point& origin) noexcept {
    if (lines.empty() || std::fabs(angle_rad) <= 1e-12) return;
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    for (Line& ln : lines) {
        ln.a = rotate_point_exact(ln.a, c, s, origin);
        ln.b = rotate_point_exact(ln.b, c, s, origin);
    }
}

void ScanGeometryUtils::rotate_polylines_in_place(Polylines& polylines,
                                                  double angle_rad,
                                                  const Point& origin) noexcept {
    if (polylines.empty() || std::fabs(angle_rad) <= 1e-12) return;
    const double c = std::cos(angle_rad);
    const double s = std::sin(angle_rad);
    for (Polyline& pl : polylines) {
        for (Point& pt : pl.points) {
            pt = rotate_point_exact(pt, c, s, origin);
        }
    }
}

Lines ScanGeometryUtils::clip_lines_hole_safe(const Lines& subject,
                                              const ExPolygons& normalized_clip) {
    Lines out;
    if (subject.empty() || normalized_clip.empty()) return out;

    ClipperLib::Paths sub_paths;
    sub_paths.reserve(subject.size());
    for (const Line& ln : subject) {
        if (ln.a == ln.b) continue;
        ClipperLib::Path p;
        p.reserve(2);
        p.emplace_back(ln.a.x, ln.a.y);
        p.emplace_back(ln.b.x, ln.b.y);
        sub_paths.push_back(std::move(p));
    }
    if (sub_paths.empty()) return out;

    ClipperLib::Paths clip_paths;
    for (const ExPolygon& ex : normalized_clip) {
        if (ex.contour.points.size() < 3) continue;
        ClipperLib::Path cp;
        cp.reserve(ex.contour.points.size());
        for (const Point& pt : ex.contour.points) cp.emplace_back(pt.x, pt.y);
        clip_paths.push_back(std::move(cp));

        for (const Polygon& h : ex.holes) {
            if (h.points.size() < 3) continue;
            ClipperLib::Path hp;
            hp.reserve(h.points.size());
            for (const Point& pt : h.points) hp.emplace_back(pt.x, pt.y);
            clip_paths.push_back(std::move(hp));
        }
    }
    if (clip_paths.empty()) return out;

    // pftEvenOdd guarantees internal voids always evaluate to exterior parity (0),
    // preventing laser lines from crossing holes even if polygons touch or overlap.
    ClipperLib::Clipper clipper;
    clipper.AddPaths(sub_paths, ClipperLib::ptSubject, false);
    clipper.AddPaths(clip_paths, ClipperLib::ptClip, true);

    ClipperLib::PolyTree polytree;
    clipper.Execute(ClipperLib::ctIntersection, polytree,
                    ClipperLib::pftEvenOdd, ClipperLib::pftEvenOdd);

    ClipperLib::Paths res_paths;
    ClipperLib::PolyTreeToPaths(polytree, res_paths);
    out.reserve(res_paths.size());
    for (const ClipperLib::Path& path : res_paths) {
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            const Point a(static_cast<coord_t>(path[i].X), static_cast<coord_t>(path[i].Y));
            const Point b(static_cast<coord_t>(path[i + 1].X), static_cast<coord_t>(path[i + 1].Y));
            if (a != b) out.emplace_back(a, b);
        }
    }
    return out;
}

std::vector<ScanRow> ScanGeometryUtils::build_axis_scan_rows(
    const ExPolygons& normalized_regions,
    coord_t spacing,
    bool horizontal,
    coord_t grid_origin_coord) {

    std::vector<ScanRow> rows;
    if (normalized_regions.empty() || spacing <= 0) return rows;

    // Collect all polygon edges (outer contours + holes) and overall coordinate range.
    struct Edge1D {
        coord_t c0, v0; // (y0, x0) if horizontal, else (x0, y0)
        coord_t c1, v1;
    };
    std::vector<Edge1D> edges;
    coord_t min_c = std::numeric_limits<coord_t>::max();
    coord_t max_c = std::numeric_limits<coord_t>::min();

    auto collect_ring = [&](const Polygon& poly) {
        const size_t n = poly.points.size();
        if (n < 3) return;
        for (size_t i = 0; i < n; ++i) {
            const Point& a = poly.points[i];
            const Point& b = poly.points[(i + 1) % n];
            const coord_t ca = horizontal ? a.y : a.x;
            const coord_t cb = horizontal ? b.y : b.x;
            min_c = std::min({min_c, ca, cb});
            max_c = std::max({max_c, ca, cb});
            if (ca == cb) continue; // Parallel to scanline: 0 crossings under half-open rule
            const coord_t va = horizontal ? a.x : a.y;
            const coord_t vb = horizontal ? b.x : b.y;
            if (ca < cb) {
                edges.push_back(Edge1D{ca, va, cb, vb});
            } else {
                edges.push_back(Edge1D{cb, vb, ca, va});
            }
        }
    };

    for (const ExPolygon& ex : normalized_regions) {
        collect_ring(ex.contour);
        for (const Polygon& h : ex.holes) collect_ring(h);
    }

    if (edges.empty() || max_c <= min_c) return rows;

    // Align first scanline to grid_origin_coord + spacing/2 so lines stay phase-coherent
    // across adjacent regions and avoid integer vertex grazing.
    const coord_t half_sp = spacing / 2;
    const double rel = static_cast<double>(min_c - (grid_origin_coord + half_sp)) /
                       static_cast<double>(spacing);
    coord_t first_c = grid_origin_coord + half_sp +
                      static_cast<coord_t>(std::ceil(rel)) * spacing;
    if (first_c < min_c) first_c += spacing;
    if (first_c >= max_c) {
        // Ultra-thin strip narrower than 1 spacing: probe exact midpoint
        first_c = min_c + (max_c - min_c) / 2;
        if (first_c <= min_c || first_c >= max_c) return rows;
    }

    const size_t num_rows = static_cast<size_t>((max_c - 1 - first_c) / spacing) + 1;
    std::vector<std::vector<coord_t>> crossings(num_rows);

    // Scatter each edge across the exact range of scanlines c in [e.c0, e.c1)
    for (const Edge1D& e : edges) {
        if (e.c1 <= first_c || e.c0 >= max_c) continue;
        size_t i_start = 0;
        if (e.c0 > first_c) {
            i_start = static_cast<size_t>((e.c0 - first_c + spacing - 1) / spacing);
        }
        // Strict half-open upper bound: c < e.c1
        if (e.c1 <= first_c) continue;
        const size_t i_end_incl = std::min(
            num_rows - 1,
            static_cast<size_t>((e.c1 - 1 - first_c) / spacing));

        const double dc = static_cast<double>(e.c1 - e.c0);
        const double dv = static_cast<double>(e.v1 - e.v0);
        for (size_t idx = i_start; idx <= i_end_incl; ++idx) {
            const coord_t c = first_c + static_cast<coord_t>(idx) * spacing;
            if (c < e.c0 || c >= e.c1) continue;
            const coord_t v_int = e.v0 + static_cast<coord_t>(
                std::llround((static_cast<double>(c - e.c0) * dv) / dc));
            crossings[idx].push_back(v_int);
        }
    }

    rows.reserve(num_rows);
    for (size_t idx = 0; idx < num_rows; ++idx) {
        std::vector<coord_t>& xs = crossings[idx];
        if (xs.size() < 2) continue;
        std::sort(xs.begin(), xs.end());

        const coord_t c = first_c + static_cast<coord_t>(idx) * spacing;
        ScanRow row;
        row.fixed_coord = c;
        row.segments.reserve(xs.size() / 2);

        // Even-Odd pairing: [xs[0], xs[1]], [xs[2], xs[3]], ...
        for (size_t j = 0; j + 1 < xs.size(); j += 2) {
            if (xs[j + 1] <= xs[j]) continue;
            if (horizontal) {
                row.segments.emplace_back(Point(xs[j], c), Point(xs[j + 1], c));
            } else {
                row.segments.emplace_back(Point(c, xs[j]), Point(c, xs[j + 1]));
            }
        }
        if (!row.segments.empty()) {
            rows.push_back(std::move(row));
        }
    }
    return rows;
}

Lines ScanGeometryUtils::extract_window_vectors(
    const std::vector<ScanRow>& rows,
    bool horizontal,
    const BoundingBox& window,
    coord_t min_len_scaled,
    bool bidirectional,
    size_t& inout_filtered_micro) {

    Lines out;
    if (rows.empty() || !window.defined) return out;

    const coord_t c_min = horizontal ? window.min.y : window.min.x;
    const coord_t c_max = horizontal ? window.max.y : window.max.x;
    const coord_t v_min = horizontal ? window.min.x : window.min.y;
    const coord_t v_max = horizontal ? window.max.x : window.max.y;

    // Binary search for the first row >= c_min
    auto it = std::lower_bound(
        rows.begin(), rows.end(), c_min,
        [](const ScanRow& r, coord_t val) { return r.fixed_coord < val; });

    size_t local_row_parity = 0;
    for (; it != rows.end() && it->fixed_coord <= c_max; ++it) {
        const size_t row_start_idx = out.size();

        for (const Line& seg : it->segments) {
            const coord_t s0 = horizontal ? seg.a.x : seg.a.y;
            const coord_t s1 = horizontal ? seg.b.x : seg.b.y;
            if (s1 <= v_min) continue;
            if (s0 >= v_max) break; // Segments are sorted monotonically!

            const coord_t cv0 = std::max(s0, v_min);
            const coord_t cv1 = std::min(s1, v_max);
            const coord_t seg_len = cv1 - cv0;
            if (seg_len <= 0) continue;
            if (seg_len < min_len_scaled) {
                inout_filtered_micro++;
                continue;
            }

            if (horizontal) {
                out.emplace_back(Point(cv0, it->fixed_coord), Point(cv1, it->fixed_coord));
            } else {
                out.emplace_back(Point(it->fixed_coord, cv0), Point(it->fixed_coord, cv1));
            }
        }

        if (out.size() > row_start_idx) {
            if (bidirectional && (local_row_parity % 2 == 1)) {
                std::reverse(out.begin() + static_cast<std::ptrdiff_t>(row_start_idx), out.end());
                for (size_t k = row_start_idx; k < out.size(); ++k) {
                    std::swap(out[k].a, out[k].b);
                }
            }
            local_row_parity++;
        }
    }
    return out;
}

Lines ScanGeometryUtils::filter_micro_vectors(const Lines& input,
                                              coord_t min_len_scaled,
                                              size_t& inout_filtered_micro) {
    if (min_len_scaled <= 0) return input;
    const double min_d2 = static_cast<double>(min_len_scaled) * static_cast<double>(min_len_scaled);
    Lines out;
    out.reserve(input.size());
    for (const Line& ln : input) {
        const double dx = static_cast<double>(ln.b.x - ln.a.x);
        const double dy = static_cast<double>(ln.b.y - ln.a.y);
        if (dx * dx + dy * dy < min_d2) {
            inout_filtered_micro++;
            continue;
        }
        out.push_back(ln);
    }
    return out;
}

void ScanGeometryUtils::orient_vectors_counter_gas_flow(Lines& lines,
                                                        const Pointf& gas_unit_dir) noexcept {
    for (Line& ln : lines) {
        const double vx = static_cast<double>(ln.b.x - ln.a.x);
        const double vy = static_cast<double>(ln.b.y - ln.a.y);
        // If vector runs WITH gas flow (dot > 0), flip so laser advances INTO clean gas (dot <= 0)
        if (vx * gas_unit_dir.x + vy * gas_unit_dir.y > 0.0) {
            std::swap(ln.a, ln.b);
        }
    }
}

void ScanGeometryUtils::sort_vectors_downstream_to_upstream(Lines& lines,
                                                            const Pointf& gas_unit_dir) {
    std::stable_sort(lines.begin(), lines.end(),
                     [&gas_unit_dir](const Line& l1, const Line& l2) {
                         const double m1x = 0.5 * (static_cast<double>(l1.a.x) + static_cast<double>(l1.b.x));
                         const double m1y = 0.5 * (static_cast<double>(l1.a.y) + static_cast<double>(l1.b.y));
                         const double m2x = 0.5 * (static_cast<double>(l2.a.x) + static_cast<double>(l2.b.x));
                         const double m2y = 0.5 * (static_cast<double>(l2.a.y) + static_cast<double>(l2.b.y));
                         const double p1 = m1x * gas_unit_dir.x + m1y * gas_unit_dir.y;
                         const double p2 = m2x * gas_unit_dir.x + m2y * gas_unit_dir.y;
                         return p1 > p2; // Downstream (larger projection along gas flow) lased FIRST
                     });
}

Point ScanGeometryUtils::compute_group_centroid(const Lines& lines) noexcept {
    if (lines.empty()) return Point(0, 0);
    double sx = 0.0, sy = 0.0;
    for (const Line& ln : lines) {
        sx += static_cast<double>(ln.a.x) + static_cast<double>(ln.b.x);
        sy += static_cast<double>(ln.a.y) + static_cast<double>(ln.b.y);
    }
    const double inv = 1.0 / static_cast<double>(2 * lines.size());
    return Point(static_cast<coord_t>(std::llround(sx * inv)),
                 static_cast<coord_t>(std::llround(sy * inv)));
}

void ScanGeometryUtils::sequence_vector_groups(std::vector<ScanVectorGroup>& groups,
                                               IslandOrderMode mode,
                                               const Pointf& gas_unit_dir,
                                               size_t layer_seed) {
    if (groups.size() <= 1) return;

    if (mode == IslandOrderMode::Raster) {
        return; // Preserve row/column raster order
    }

    if (mode == IslandOrderMode::Checkerboard2Pass) {
        // Scan all even-parity (black) squares first, then all odd-parity (white) squares,
        // preventing simultaneous melting of edge-sharing adjacent cells.
        std::stable_sort(groups.begin(), groups.end(),
                         [](const ScanVectorGroup& a, const ScanVectorGroup& b) {
                             const int pa = ((a.grid_ix + a.grid_iy) & 1);
                             const int pb = ((b.grid_ix + b.grid_iy) & 1);
                             if (pa != pb) return pa < pb;
                             if (a.grid_iy != b.grid_iy) return a.grid_iy < b.grid_iy;
                             return a.grid_ix < b.grid_ix;
                         });
        return;
    }

    if (mode == IslandOrderMode::Randomized) {
        // Deterministic, thread-safe SplitMix64 Fisher-Yates shuffle seeded by layer_index
        uint64_t state = 0x9E3779B97F4A7C15ULL ^ (static_cast<uint64_t>(layer_seed) * 0xBF58476D1CE4E5B9ULL);
        auto next_u64 = [&state]() noexcept -> uint64_t {
            uint64_t z = (state += 0x9E3779B97F4A7C15ULL);
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
            return z ^ (z >> 31);
        };
        for (size_t i = groups.size() - 1; i > 0; --i) {
            const size_t j = static_cast<size_t>(next_u64() % (i + 1));
            std::swap(groups[i], groups[j]);
        }
        return;
    }

    // Default: IslandOrderMode::GasFlow
    // Primary sort: downstream-to-upstream along chamber gas flow (descending centroid . gas_dir).
    // Secondary tie-break: checkerboard parity so side-by-side cells at equal gas depth don't fuse back-to-back.
    const coord_t band_quantum = scale_(1.5); // 1.5 mm downstream depth bands
    std::stable_sort(groups.begin(), groups.end(),
                     [&gas_unit_dir, band_quantum](const ScanVectorGroup& a, const ScanVectorGroup& b) {
                         const double da = static_cast<double>(a.centroid.x) * gas_unit_dir.x +
                                           static_cast<double>(a.centroid.y) * gas_unit_dir.y;
                         const double db = static_cast<double>(b.centroid.x) * gas_unit_dir.x +
                                           static_cast<double>(b.centroid.y) * gas_unit_dir.y;
                         const int64_t ba = static_cast<int64_t>(std::floor(da / static_cast<double>(band_quantum)));
                         const int64_t bb = static_cast<int64_t>(std::floor(db / static_cast<double>(band_quantum)));
                         if (ba != bb) return ba > bb; // Downstream band first
                         const int pa = ((a.grid_ix + a.grid_iy) & 1);
                         const int pb = ((b.grid_ix + b.grid_iy) & 1);
                         if (pa != pb) return pa < pb; // Stagger adjacent cells within band
                         return da > db;
                     });
}

ScanMetrics ScanGeometryUtils::compute_metrics(const std::vector<ScanVectorGroup>& groups,
                                               const Polylines& closed_contours,
                                               size_t filtered_micro) noexcept {
    ScanMetrics m;
    m.filtered_micro_vectors = filtered_micro;
    m.loop_count = closed_contours.size();

    bool has_prev = false;
    Point prev_end(0, 0);

    for (const ScanVectorGroup& g : groups) {
        for (const Line& ln : g.vectors) {
            m.vector_count++;
            const double lx = unscale(ln.b.x - ln.a.x);
            const double ly = unscale(ln.b.y - ln.a.y);
            m.total_laser_length_mm += std::hypot(lx, ly);

            if (has_prev) {
                const double jx = unscale(ln.a.x - prev_end.x);
                const double jy = unscale(ln.a.y - prev_end.y);
                m.total_jump_length_mm += std::hypot(jx, jy);
            }
            prev_end = ln.b;
            has_prev = true;
        }
    }

    for (const Polyline& pl : closed_contours) {
        for (size_t i = 0; i + 1 < pl.points.size(); ++i) {
            const double lx = unscale(pl.points[i + 1].x - pl.points[i].x);
            const double ly = unscale(pl.points[i + 1].y - pl.points[i].y);
            m.total_laser_length_mm += std::hypot(lx, ly);
        }
    }
    return m;
}

} // namespace ScanPattern
} // namespace Slic3r
