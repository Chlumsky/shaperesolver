/* Compares filled regions independently of the library, which only supplies
   the segments. Curves become lines, and winding numbers are exact along a
   set of horizontal lines. A positive contour has a winding number of one. */
#pragma once
#include <shaperesolver.h>
#include <algorithm>
#include <cfloat>
#include <cmath>
#include <vector>

namespace region {
struct Vec {
    double x, y;
};
struct Edge {
    Vec a, b;
    size_t shape;
};

inline double distance(Vec p, const Edge &e) {
    const double dx = e.b.x - e.a.x, dy = e.b.y - e.a.y, length = dx * dx + dy * dy;
    const double dot = (p.x - e.a.x) * dx + (p.y - e.a.y) * dy;
    const double t = length > 0 ? std::min(std::max(dot / length, 0.), 1.) : 0;
    return std::hypot(e.a.x + t * dx - p.x, e.a.y + t * dy - p.y);
}

/* Halve a curve until its control points are next to the chord. Quadratics
   are conics with a weight of one. */
inline void flatten(std::vector<Edge> &edges, const Vec *p, int n, double w, double tolerance,
                    size_t shape, int depth = 24) {
    const Edge chord = {p[0], p[n], shape};
    bool flat = true;
    for (int i = 1; i < n; ++i)
        flat = flat && distance(p[i], chord) <= tolerance;
    if (flat || !depth) {
        edges.push_back(chord);
        return;
    }
    Vec l[4], r[4];
    l[0] = p[0];
    r[n] = p[n];
    if (n == 2) {
        const double k = 1 / (1 + w);
        l[1] = {(p[0].x + w * p[1].x) * k, (p[0].y + w * p[1].y) * k};
        r[1] = {(p[2].x + w * p[1].x) * k, (p[2].y + w * p[1].y) * k};
    } else {
        const Vec mid = {(p[1].x + p[2].x) / 2, (p[1].y + p[2].y) / 2};
        l[1] = {(p[0].x + p[1].x) / 2, (p[0].y + p[1].y) / 2};
        l[2] = {(l[1].x + mid.x) / 2, (l[1].y + mid.y) / 2};
        r[2] = {(p[3].x + p[2].x) / 2, (p[3].y + p[2].y) / 2};
        r[1] = {(r[2].x + mid.x) / 2, (r[2].y + mid.y) / 2};
    }
    l[n] = r[0] = {(l[n - 1].x + r[1].x) / 2, (l[n - 1].y + r[1].y) / 2};
    w = std::sqrt((1 + w) / 2);
    flatten(edges, l, n, w, tolerance, shape, depth - 1);
    flatten(edges, r, n, w, tolerance, shape, depth - 1);
}

/* right(winding) tells whether the winding numbers of all shapes at a point
   are consistent. Returns how far the worst inconsistent point is from the
   closest edge, relative to the size of the shapes, or zero if that is no
   more than rounding. */
template <class F> double error(const std::vector<const shaperesolver_Shape *> &shapes, F right) {
    double left = INFINITY, top = INFINITY, width = -INFINITY, height = -INFINITY, reach = 0;
    for (const shaperesolver_Shape *shape : shapes) {
        const shaperesolver_PathData d = shaperesolver_getPathData(shape);
        for (size_t i = 0; i < d.pointCount; ++i) {
            const double x = d.points[i].x, y = d.points[i].y;
            left = std::min(left, x);
            top = std::min(top, y);
            width = std::max(width, x);
            height = std::max(height, y);
            reach = std::max(reach, std::max(std::abs(x), std::abs(y)));
        }
    }
    width -= left;
    height -= top;
    const double size = std::max(width, height);
    if (!(size > 0))
        return 0;
    const double margin = std::max(size * 2e-5, reach * 128 * FLT_EPSILON);

    // Every contour gets a line of its own, however small it is.
    std::vector<Edge> edges;
    std::vector<double> lines;
    for (int i = 0; i < 48; ++i)
        lines.push_back(top + height * (i + .4137) / 48);
    for (size_t k = 0; k < shapes.size(); ++k) {
        Vec start = {}, last = {};
        size_t first = edges.size();
        const auto finish = [&] {
            if (last.x != start.x || last.y != start.y)
                edges.push_back({last, start, k});
            double low = INFINITY, high = -INFINITY;
            for (; first < edges.size(); ++first) {
                low = std::min(low, edges[first].a.y);
                high = std::max(high, edges[first].a.y);
            }
            if (low < high)
                lines.push_back(low + (high - low) * .4137);
            last = start;
        };
        shaperesolver_Iterator it = shaperesolver_iterate(shapes[k]);
        shaperesolver_Segment e;
        while (shaperesolver_next(&it, &e)) {
            Vec p[4];
            for (int i = 0; i < 4; ++i)
                p[i] = {e.points[i].x, e.points[i].y};
            if (e.verb == SHAPERESOLVER_MOVE) {
                finish();
                start = last = p[0];
            } else if (e.verb == SHAPERESOLVER_CLOSE)
                finish();
            else {
                const int n = e.verb == SHAPERESOLVER_LINE ? 1 : e.verb == SHAPERESOLVER_CUBIC ? 3 : 2;
                flatten(edges, p, n, e.weight, margin / 4, k);
                last = p[n];
            }
        }
        finish();
    }
    std::sort(lines.begin(), lines.end());

    struct Crossing {
        size_t line, shape;
        double x;
        int step;
    };
    std::vector<Crossing> crossings;
    for (const Edge &e : edges) {
        const double low = std::min(e.a.y, e.b.y), high = std::max(e.a.y, e.b.y);
        for (size_t i = std::lower_bound(lines.begin(), lines.end(), low) - lines.begin();
             i < lines.size() && lines[i] < high; ++i)
            crossings.push_back({i, e.shape,
                                 e.a.x + (lines[i] - e.a.y) / (e.b.y - e.a.y) * (e.b.x - e.a.x),
                                 e.b.y < e.a.y ? 1 : -1});
    }
    std::sort(crossings.begin(), crossings.end(), [](const Crossing &a, const Crossing &b) {
        return a.line != b.line ? a.line < b.line : a.x < b.x;
    });
    // Contours are closed, so all winding numbers return to zero after each line.
    std::vector<int> winding(shapes.size());
    double worst = margin;
    for (size_t j = 0; j + 1 < crossings.size(); ++j) {
        const Crossing &c = crossings[j], &next = crossings[j + 1];
        winding[c.shape] += c.step;
        const double gap = next.x - c.x;
        if (c.line != next.line || gap <= 2 * margin || right(winding))
            continue;
        for (int part = 1; part < 8; ++part) {
            const Vec p = {c.x + gap * part / 8, lines[c.line]};
            double closest = INFINITY;
            for (size_t k = 0; k < edges.size() && closest > worst; ++k)
                closest = std::min(closest, distance(p, edges[k]));
            worst = std::max(worst, closest);
        }
    }
    return worst > margin ? worst / size : 0;
}
} // namespace region
