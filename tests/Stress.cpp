/* Checks resolve, orient and the boolean operations on generated shapes, and on
   real outlines if given a file from tools/extract_paths.py. Uses nothing but
   the public API, so that it can judge any implementation. */
#include "Region.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>

typedef shaperesolver_Point Point;
typedef shaperesolver_Segment Segment;
typedef std::vector<Segment> Contour;

struct Random {
    std::mt19937 engine;
    explicit Random(unsigned seed) : engine(seed) {}
    int below(int n) { return int(engine() % unsigned(n)); }
    bool once(int n) { return !below(n); }
    double real(double low, double high) { return low + (high - low) * (engine() / 4294967296.); }
    template <size_t N> float pick(const float (&values)[N]) { return values[below(int(N))]; }
};

static int degree(const Segment &e) {
    return e.verb == SHAPERESOLVER_LINE ? 1 : e.verb == SHAPERESOLVER_CUBIC ? 3 : 2;
}

// Owns a shape and shortens the calls that build it.
struct Path {
    std::unique_ptr<shaperesolver_Shape, void (*)(shaperesolver_Shape *)> shape;
    Path() : shape(shaperesolver_create(SHAPERESOLVER_FILL_NONZERO), shaperesolver_destroy) {}
    Path(const Path &other) : Path() { shaperesolver_copy(*this, other); }
    Path &operator=(const Path &other) {
        shaperesolver_copy(*this, other);
        return *this;
    }
    operator shaperesolver_Shape *() const { return shape.get(); }
    bool evenOdd() const { return shaperesolver_getFillRule(*this) == SHAPERESOLVER_FILL_EVEN_ODD; }
    void setEvenOdd(bool on) {
        shaperesolver_setFillRule(*this, on ? SHAPERESOLVER_FILL_EVEN_ODD : SHAPERESOLVER_FILL_NONZERO);
    }
    shaperesolver_PathData data() const { return shaperesolver_getPathData(*this); }
    void move(Point p) { shaperesolver_moveTo(*this, p.x, p.y); }
    void line(Point p) { shaperesolver_lineTo(*this, p.x, p.y); }
    void quad(Point a, Point p) { shaperesolver_quadTo(*this, a.x, a.y, p.x, p.y); }
    void conic(Point a, Point p, float w) { shaperesolver_conicTo(*this, a.x, a.y, p.x, p.y, w); }
    void cubic(Point a, Point b, Point p) {
        shaperesolver_cubicTo(*this, a.x, a.y, b.x, b.y, p.x, p.y);
    }
    void arc(double r, bool sweep, Point p) {
        shaperesolver_arcTo(*this, float(r), float(r), 0, 0, sweep, p.x, p.y);
    }
    void close() { shaperesolver_close(*this); }
    void segment(const Segment &e) {
        const Point *p = e.points;
        switch (e.verb) {
        case SHAPERESOLVER_MOVE: return move(p[0]);
        case SHAPERESOLVER_LINE: return line(p[1]);
        case SHAPERESOLVER_QUAD: return quad(p[1], p[2]);
        case SHAPERESOLVER_CONIC: return conic(p[1], p[2], e.weight);
        case SHAPERESOLVER_CUBIC: return cubic(p[1], p[2], p[3]);
        default: return close();
        }
    }
    void contour(const Contour &edges) {
        move(edges[0].points[0]);
        for (const Segment &e : edges)
            segment(e);
        close();
    }
    // Each point becomes map(x, y).
    template <class F> void add(const Path &other, F map) {
        const Path source(other);
        shaperesolver_Iterator it = shaperesolver_iterate(source);
        Segment e;
        while (shaperesolver_next(&it, &e)) {
            for (Point &p : e.points)
                p = map(double(p.x), double(p.y));
            segment(e);
        }
    }
};

static Point at(double x, double y) {
    return {float(x), float(y)};
}
static bool same(const Path &a, const Path &b) {
    const shaperesolver_PathData x = a.data(), y = b.data();
    return x.verbCount == y.verbCount && x.pointCount == y.pointCount &&
           (!x.verbCount || !memcmp(x.verbs, y.verbs, x.verbCount)) &&
           (!x.pointCount || !memcmp(x.points, y.points, x.pointCount * sizeof(Point)));
}

// Closed contours without zero-length closing lines or lone points.
static std::vector<Contour> contours(const Path &path) {
    std::vector<Contour> result;
    Contour contour;
    Point start = {};
    const auto finish = [&](Point last) {
        if (contour.empty())
            return;
        if (last.x != start.x || last.y != start.y)
            contour.push_back({SHAPERESOLVER_LINE, {last, start}, 1});
        result.push_back(contour);
        contour.clear();
    };
    shaperesolver_Iterator it = shaperesolver_iterate(path);
    Segment e;
    Point last = {};
    while (shaperesolver_next(&it, &e)) {
        if (e.verb == SHAPERESOLVER_MOVE) {
            finish(last);
            start = last = e.points[0];
        } else if (e.verb == SHAPERESOLVER_CLOSE) {
            finish(last);
            last = start;
        } else {
            contour.push_back(e);
            last = e.points[degree(e)];
        }
    }
    finish(last);
    return result;
}
static void reverse(Contour &contour) {
    std::reverse(contour.begin(), contour.end());
    for (Segment &e : contour)
        std::reverse(e.points, e.points + degree(e) + 1);
}

// The same outline with other starts, directions and order, and repeated points.
static Path rewrite(Random &r, const Path &path) {
    std::vector<Contour> list = contours(path);
    for (size_t i = list.size(); i > 1; --i)
        std::swap(list[i - 1], list[r.below(int(i))]);
    Path result;
    result.setEvenOdd(true);
    for (Contour &contour : list) {
        std::rotate(contour.begin(), contour.begin() + r.below(int(contour.size())), contour.end());
        if (r.once(2))
            reverse(contour);
        Contour repeated;
        for (const Segment &e : contour) {
            const Point p = e.points[0];
            while (r.once(4))
                repeated.push_back({(unsigned char)(r.once(2) ? SHAPERESOLVER_LINE : SHAPERESOLVER_CUBIC),
                                    {p, p, p, p}, 1});
            repeated.push_back(e);
        }
        result.contour(repeated);
    }
    return result;
}

/* Generators. Each one produces a different kind of difficulty. */

static const float kWeights[] = {.70710678f, .5f, .3f, 2};

// A contour of random segments, each of the first few verbs.
static void scribble(Random &r, Path &path, Point center, double size, int segments, int verbs,
                     bool whole) {
    const auto point = [&]() -> Point {
        double x = r.real(-size, size), y = r.real(-size, size);
        if (whole) {
            x = std::floor(x + .5);
            y = std::floor(y + .5);
        }
        return at(center.x + x, center.y + y);
    };
    path.move(point());
    for (int i = 0; i < segments; ++i) {
        const Point a = point(), b = point(), c = point();
        switch (r.below(verbs)) {
        case 0: path.line(a); break;
        case 1: path.quad(a, b); break;
        case 2: path.cubic(a, b, c); break;
        case 3: path.conic(a, b, r.pick(kWeights)); break;
        }
    }
    if (!r.once(4))
        path.close();
}
// Four quarters of an ellipse.
static void disc(Path &path, double x, double y, double rx, double ry, bool cubic) {
    static const int c[] = {1, 0, -1, 0, 1}, s[] = {0, 1, 0, -1, 0};
    const double k = cubic ? .5522847498 : 1;
    const auto point = [&](double u, double v) { return at(x + rx * u, y + ry * v); };
    path.move(point(1, 0));
    for (int i = 0; i < 4; ++i) {
        const Point a = point(c[i] - k * s[i], s[i] + k * c[i]);
        const Point b = point(c[i + 1] + k * s[i + 1], s[i + 1] - k * c[i + 1]);
        const Point end = point(c[i + 1], s[i + 1]);
        cubic ? path.cubic(a, b, end) : path.conic(a, end, .70710678f);
    }
    path.close();
}
static void bar(Path &path, double x0, double y0, double x1, double y1, double radius) {
    const double length = std::hypot(x1 - x0, y1 - y0);
    if (!length)
        return;
    const double dx = (y0 - y1) / length * radius, dy = (x1 - x0) / length * radius;
    path.move(at(x0 + dx, y0 + dy));
    path.line(at(x1 + dx, y1 + dy));
    path.line(at(x1 - dx, y1 - dy));
    path.line(at(x0 - dx, y0 - dy));
    path.close();
}
// Rotated by an angle, then shifted.
static void addRotated(Path &path, const Path &other, double angle, double x, double y) {
    const double c = std::cos(angle), s = std::sin(angle);
    path.add(other, [=](double u, double v) { return at(c * u - s * v + x, s * u + c * v + y); });
}

static void curves(Random &r, Path &path) {
    const int size = r.once(2) ? 2 : 50, verbs = 1 + r.below(4);
    for (int i = 1 + r.below(2); i; --i)
        scribble(r, path, {50, 50}, size, 2 + r.below(7), verbs, true);
}
static void manySegments(Random &r, Path &path) {
    const int segments = 10 + r.below(40), verbs = 1 + r.below(4);
    scribble(r, path, {0, 0}, 100, segments, verbs, r.once(2));
}
// Shared and overlapping sides, redundant points, spikes and lone points.
static void rectangles(Random &r, Path &path) {
    for (int n = 1 + r.below(4); n; --n) {
        const int x = r.below(8), y = r.below(8), w = 1 + r.below(8), h = 1 + r.below(8);
        Point corners[] = {at(x, y), at(x + w, y), at(x + w, y + h), at(x, y + h)};
        if (r.once(2))
            std::swap(corners[1], corners[3]);
        const int first = r.below(4);
        Point last = corners[first];
        path.move(last);
        for (int i = 1, sides = 3 + r.below(3); i <= sides; ++i) {
            const Point next = corners[(first + i) % 4];
            if (r.once(8))
                path.line(at((last.x + next.x) / 2, (last.y + next.y) / 2));
            if (r.once(12))
                path.line(at(next.x + (next.x - last.x) / 2, next.y + (next.y - last.y) / 2));
            if (r.once(12))
                path.line(last);
            path.line(last = next);
        }
        if (!r.once(3))
            path.close();
        if (r.once(6))
            path.move(at(x, y));
    }
}
static void circles(Random &r, Path &path) {
    const bool cubic = r.once(3);
    for (int n = 1 + r.below(4); n; --n) {
        const int x = r.below(8), y = r.below(8), rx = 1 + r.below(4), ry = 1 + r.below(4);
        disc(path, x, y, rx, r.once(2) ? rx : ry, cubic);
    }
    if (r.once(3))
        rectangles(r, path);
}
// Points rounded from a common line.
static void slivers(Random &r, Path &path) {
    const double x = r.real(0, 100), y = r.real(0, 100), dx = r.real(-50, 50), dy = r.real(-50, 50);
    const auto point = [&] {
        const double t = r.real(-1, 3);
        return at(x + t * dx, y + t * dy);
    };
    path.move(at(x, y));
    for (int n = 2 + r.below(3); n; --n) {
        const Point a = point(), b = point();
        r.once(5) ? path.quad(a, b) : path.line(b);
    }
    path.close();
    if (r.once(2))
        scribble(r, path, {50, 50}, 50, 3, 4, false);
}
static void scales(Random &r, Path &path) {
    static const float sizes[] = {1e-30f, 1e-12f, 1e-7f, 1e-4f, 1e-2f, 1e2f, 1e4f, 1e7f, 1e19f, 1e36f};
    const double size = r.pick(sizes);
    for (int i = 1 + r.below(2); i; --i)
        scribble(r, path, {0, 0}, size, 2 + r.below(4), 4, false);
}
// About 10,000 to 500,000 steps between floats across.
static void farAway(Random &r, Path &path) {
    const double size = std::ldexp(1., 10 + r.below(6));
    scribble(r, path, {1048576, -1048576}, size, 3 + r.below(5), 4, false);
}
static void weights(Random &r, Path &path) {
    static const float values[] = {1e-44f, 1e-30f, 1e-10f, 1e-4f, .01f, .999999f,
                                   1.000001f, 100, 1e6f, 1e20f, 1e37f};
    Path plain;
    for (int i = 1 + r.below(2); i; --i)
        scribble(r, plain, {25, 25}, 25, 2 + r.below(4), 4, true);
    shaperesolver_Iterator it = shaperesolver_iterate(plain);
    Segment e;
    while (shaperesolver_next(&it, &e)) {
        if (e.verb == SHAPERESOLVER_QUAD || e.verb == SHAPERESOLVER_CONIC) {
            e.verb = SHAPERESOLVER_CONIC;
            e.weight = r.pick(values);
        }
        path.segment(e);
    }
}
static void mixedSizes(Random &r, Path &path) {
    for (int n = 2 + r.below(4); n; --n) {
        const double x = r.real(0, 100), y = r.real(0, 100), size = std::pow(10., r.real(-3, 2));
        scribble(r, path, at(x, y), size, 2 + r.below(4), 4, false);
    }
}
static void nearCopies(Random &r, Path &path) {
    Path one;
    scribble(r, one, {0, 0}, 50, 2 + r.below(5), 4, false);
    const int n = 2 + r.below(4);
    for (int i = 0; i < n; ++i) {
        const double angle = r.once(2) ? 6.283185307 * i / n : r.real(-1e-3, 1e-3);
        addRotated(path, one, angle, r.once(2) ? r.real(-1e-3, 1e-3) : 0, 0);
    }
}
// Line segments drawn as a bar each, with discs for joints.
static void strokes(Random &r, Path &path) {
    const bool whole = r.once(2), cubic = r.once(2);
    const auto coordinate = [&] { return whole ? r.below(20) : r.real(0, 100); };
    const double radius = whole ? (1 + r.below(4)) * .5 : r.real(.3, 6);
    double x = coordinate(), y = coordinate();
    disc(path, x, y, radius, radius, cubic);
    for (int n = 2 + r.below(8); n; --n) {
        const double u = r.once(4) ? x : coordinate(), v = r.once(4) ? y : coordinate();
        bar(path, x, y, u, v, radius);
        x = u;
        y = v;
        disc(path, x, y, radius, radius, cubic);
    }
}
// Both sides of a curve at a constant distance, which loop where it bends.
static void curveStrokes(Random &r, Path &path) {
    const double radius = r.real(.5, 8);
    double x[4] = {r.real(0, 100)}, y[4] = {r.real(0, 100)};
    for (int n = 1 + r.below(4); n; --n) {
        for (int i = 1; i < 4; ++i) {
            x[i] = r.real(0, 100);
            y[i] = r.real(0, 100);
        }
        const int steps = 6 + r.below(20);
        std::vector<Point> sides[2];
        for (int i = 0; i <= steps; ++i) {
            const double t = double(i) / steps, u = 1 - t;
            const auto value = [&](const double *p) {
                return u * u * u * p[0] + 3 * u * u * t * p[1] + 3 * u * t * t * p[2] + t * t * t * p[3];
            };
            const auto slope = [&](const double *p) {
                return u * u * (p[1] - p[0]) + 2 * u * t * (p[2] - p[1]) + t * t * (p[3] - p[2]);
            };
            const double dx = slope(x), dy = slope(y), k = radius / std::max(std::hypot(dx, dy), 1e-9);
            sides[0].push_back(at(value(x) - dy * k, value(y) + dx * k));
            sides[1].push_back(at(value(x) + dy * k, value(y) - dx * k));
        }
        path.move(sides[0][0]);
        for (int i = 1; i <= steps; ++i)
            path.line(sides[0][i]);
        path.arc(radius, false, sides[1][steps]);
        for (int i = steps; i--;)
            path.line(sides[1][i]);
        path.close();
        x[0] = x[3];
        y[0] = y[3];
    }
}
// Results of earlier operations, which have nearly coincident edges.
static void chained(Random &r, Path &path) {
    scribble(r, path, {50, 50}, 50, 3 + r.below(5), 4, false);
    for (int n = 2 + r.below(4); n; --n) {
        Path other;
        other.setEvenOdd(r.once(2));
        if (r.once(3)) {
            const int x = r.below(7) - 3, y = r.below(5) - 2;
            addRotated(other, path, 0, x, y);
        } else {
            const double x = r.real(20, 80), y = r.real(20, 80), size = r.real(10, 50);
            scribble(r, other, at(x, y), size, 2 + r.below(4), 4, false);
        }
        shaperesolver_op(path, path, other, shaperesolver_Operation(r.below(5)));
        if (r.once(3))
            shaperesolver_resolve(path, path, SHAPERESOLVER_POSITIVE);
    }
}
// Regular arrangements: touching circles, a lattice, a honeycomb and rings.
static void patterns(Random &r, Path &path) {
    const int type = r.below(4), n = 2 + r.below(6);
    const double step = r.once(2) ? 10 : r.real(5, 15);
    const bool cubic = r.once(2);
    for (int i = 0; i < n; ++i) {
        if (type == 0) {
            for (int j = 0; j < n; ++j)
                disc(path, i * step, j * step, step / 2, step / 2, cubic);
        } else if (type == 1) {
            bar(path, 0, i * step, n * step, i * step, step / 4);
            bar(path, i * step, 0, i * step, n * step, step / 4);
        } else if (type == 2) {
            for (int j = 0; j < n; ++j) {
                const double x = (i + j % 2 * .5) * step, y = j * step * std::sqrt(.75);
                for (int k = 0; k < 6; ++k) {
                    const double angle = (k + .5) * 1.0471975512, radius = step / std::sqrt(3.);
                    const Point p = at(x + radius * std::cos(angle), y + radius * std::sin(angle));
                    k ? path.line(p) : path.move(p);
                }
                path.close();
            }
        } else
            disc(path, 0, 0, step * (i + 1), step * (i + 1), cubic);
    }
}
static void gears(Random &r, Path &path) {
    const int n = 3 + r.below(20);
    const double inner = r.real(20, 40), outer = inner + r.real(1, 15);
    path.move(at(50 + inner, 50));
    for (int i = 1; i < 4 * n; ++i) {
        const double angle = i * 1.5707963268 / n, radius = i % 4 == 1 || i % 4 == 2 ? outer : inner;
        const Point p = at(50 + radius * std::cos(angle), 50 + radius * std::sin(angle));
        i % 2 ? path.line(p) : path.arc(radius, true, p);
    }
    path.close();
    const double hole = r.once(2) ? inner : r.real(5, 45);
    disc(path, 50, 50, hole, hole, r.once(2));
    if (r.once(2))
        addRotated(path, path, .05, 3, 0);
}

static void split(const Segment &e, double t, Segment &a, Segment &b) {
    const int n = degree(e);
    double q[4][3], first[4], second[4];
    for (int i = 0; i <= n; ++i) {
        const double w = e.verb == SHAPERESOLVER_CONIC && i == 1 ? e.weight : 1;
        q[i][0] = e.points[i].x * w;
        q[i][1] = e.points[i].y * w;
        q[i][2] = w;
    }
    a = b = e;
    for (int i = 0; i <= n; ++i) {
        const double *end = q[n - i];
        a.points[i] = at(q[0][0] / q[0][2], q[0][1] / q[0][2]);
        b.points[n - i] = at(end[0] / end[2], end[1] / end[2]);
        first[i] = q[0][2];
        second[n - i] = end[2];
        for (int j = 0; j < n - i; ++j)
            for (int k = 0; k < 3; ++k)
                q[j][k] += (q[j + 1][k] - q[j][k]) * t;
    }
    if (e.verb == SHAPERESOLVER_CONIC) {
        a.weight = float(first[1] / std::sqrt(first[0] * first[2]));
        b.weight = float(second[1] / std::sqrt(second[0] * second[2]));
    }
}
// A ring and a copy with other segments, only partly the same, or slightly larger.
static void overlaps(Random &r, Path &path) {
    const int sides = 2 + r.below(4);
    const double turn = 6.283185307 / sides, start = r.real(0, turn);
    const auto point = [&](double i, double low, double high) {
        const double radius = r.real(low, high), angle = start + i * turn;
        return at(50 + radius * std::cos(angle), 50 + radius * std::sin(angle));
    };
    Contour ring;
    const Point first = point(0, 25, 35);
    Point last = first;
    for (int i = 0; i < sides; ++i) {
        const int type = sides == 2 ? 1 + r.below(3) : r.below(4);
        const Point end = i + 1 < sides ? point(i + 1, 25, 35) : first;
        const Point a = point(i + (type == 3 ? .33 : .5), 30, 45), b = point(i + .66, 30, 45);
        if (type == 0)
            ring.push_back({SHAPERESOLVER_LINE, {last, end}, 1});
        else if (type == 3)
            ring.push_back({SHAPERESOLVER_CUBIC, {last, a, b, end}, 1});
        else if (type == 1)
            ring.push_back({SHAPERESOLVER_QUAD, {last, a, end}, 1});
        else
            ring.push_back({SHAPERESOLVER_CONIC, {last, a, end}, float(r.real(.3, 1.3))});
        last = end;
    }
    path.contour(ring);

    const int change = r.below(3);
    const bool jitter = r.once(2);
    Contour copy;
    for (const Segment &e : ring) {
        if (change == 2 || r.once(4)) {
            copy.push_back(e);
            continue;
        }
        Segment a, b;
        split(e, r.real(.1, .9), a, b);
        copy.push_back(a);
        copy.push_back(b);
    }
    if (change == 1) {
        std::rotate(copy.begin(), copy.begin() + r.below(int(copy.size())), copy.end());
        copy.resize(1 + r.below(int(copy.size()) - 1));
        const Point from = copy.back().points[degree(copy.back())];
        const double angle = r.real(0, 6.283185307), radius = r.once(2) ? 5 : 80;
        copy.push_back({SHAPERESOLVER_LINE,
                        {from, at(50 + radius * std::cos(angle), 50 + radius * std::sin(angle))}, 1});
    }
    if (r.once(2))
        reverse(copy);
    static const float factors[] = {1e-6f, 1e-5f, 1e-4f};
    const double scale = change == 2 ? 1 + r.pick(factors) : 1;
    Path second;
    second.contour(copy);
    path.add(second, [&](double x, double y) {
        Point p = at(50 + (x - 50) * scale, 50 + (y - 50) * scale);
        if (jitter && r.once(3))
            p.x = std::nextafter(p.x, r.once(2) ? 0.f : 100.f);
        return p;
    });
}

static const struct {
    const char *name;
    void (*make)(Random &, Path &);
} kGenerators[] = {
    {"curves", curves},
    {"many segments", manySegments},
    {"rectangles", rectangles},
    {"circles", circles},
    {"slivers", slivers},
    {"scales", scales},
    {"far away", farAway},
    {"weights", weights},
    {"mixed sizes", mixedSizes},
    {"near copies", nearCopies},
    {"overlaps", overlaps},
    {"strokes", strokes},
    {"curve strokes", curveStrokes},
    {"chained", chained},
    {"patterns", patterns},
    {"gears", gears}};

/* Outlines from a file, one per line: name, fill rule and SVG path data. */

struct Outline {
    std::string name;
    Path path;
    double x, y, size; // Center and extent
};
static std::vector<Outline> outlines;

static bool readOutlines(const char *file) {
    std::ifstream stream(file);
    std::string line;
    while (std::getline(stream, line)) {
        const size_t rule = line.find('\t'), data = line.find('\t', rule + 1);
        if (data == std::string::npos)
            return false;
        Outline o;
        o.name = line.substr(0, rule);
        if (shaperesolver_parseSVG(o.path, line.c_str() + data + 1) != SHAPERESOLVER_SUCCESS)
            continue; // Some files have broken paths.
        o.path.setEvenOdd(line.compare(rule + 1, data - rule - 1, "evenodd") == 0);
        const shaperesolver_PathData d = o.path.data();
        double left = INFINITY, top = INFINITY, right = -INFINITY, bottom = -INFINITY;
        for (size_t i = 0; i < d.pointCount; ++i) {
            left = std::min(left, double(d.points[i].x));
            top = std::min(top, double(d.points[i].y));
            right = std::max(right, double(d.points[i].x));
            bottom = std::max(bottom, double(d.points[i].y));
        }
        o.x = (left + right) / 2;
        o.y = (top + bottom) / 2;
        o.size = std::max(right - left, bottom - top);
        if (o.size > 0)
            outlines.push_back(o);
    }
    return !outlines.empty();
}

static const char *const kVariants[] = {"original",   "unit size",    "rotated", "far from origin",
                                        "overlapped", "shifted copy", "mirrored"};
static Path vary(size_t variant, size_t index) {
    const Outline &o = outlines[index % outlines.size()], &next = outlines[(index + 1) % outlines.size()];
    // Centered at the given point with the given size.
    const auto place = [](Path &to, const Outline &from, double size, double x, double y) {
        const double k = size / from.size;
        to.add(from.path, [&](double u, double v) { return at((u - from.x) * k + x, (v - from.y) * k + y); });
    };
    Path path(o.path), centered;
    if (variant == 0)
        return path;
    shaperesolver_clear(path);
    switch (variant) {
    case 1: place(path, o, 1, .5, .5); break;
    case 2:
        place(centered, o, 32, 0, 0);
        addRotated(path, centered, .3, 3.7, -1.3);
        break;
    case 3: place(path, o, 32, 9000.5, -6000.25); break;
    case 4:
        place(path, o, 1000, 0, 0);
        place(path, next, 1000, 210, 80);
        break;
    case 5:
        path.add(o.path, at);
        path.add(o.path, [&](double x, double y) { return at(x + o.size * .02, y); });
        break;
    default:
        path.setEvenOdd(true);
        path.add(o.path, at);
        path.add(o.path, [&](double x, double y) { return at(2 * o.x + .1 * o.size - x, y); });
    }
    return path;
}

/* Checks. */

struct Kind {
    std::string name;
    std::function<Path(size_t)> make;
    int listed; // How many types of problems are printed for each shape
};
enum { kError, kRegion, kResult, kOrient, kRewrite, kOpError, kOpRegion, kChecks };
static const char *const kProblems[] = {
    "resolve fails",
    "resolve changes the region",
    "orient refuses or changes a resolved shape",
    "orient changes the region",
    "orient depends on how a shape is written",
    "a boolean operation fails",
    "a boolean operation fills a wrong region"};

struct Statistics {
    size_t shapes = 0, problems[kChecks] = {}, slowest = 0;
    double seconds = 0;
};
typedef std::chrono::steady_clock Clock;

// What a thread is doing, to notice a call that does not return.
struct Worker {
    std::atomic<long long> since{0};
    std::atomic<size_t> kind{0}, index{0};
    std::thread thread;
};
static long long now() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now().time_since_epoch()).count();
}

static bool filled(bool evenOdd, int winding) {
    return evenOdd ? winding % 2 != 0 : winding != 0;
}

static void check(const Kind &kind, size_t index, Statistics &total, std::mutex &mutex, Worker &worker) {
    worker.since = now();
    const Path path = kind.make(index), other = kind.make(index + 1);
    worker.since = 0;
    const bool evenOdd = path.evenOdd(), otherEvenOdd = other.evenOdd();
    double seconds = 0;
    const auto succeeds = [&](const std::function<shaperesolver_Result()> &call) {
        worker.since = now();
        const Clock::time_point start = Clock::now();
        const bool success = call() == SHAPERESOLVER_SUCCESS;
        seconds = std::max(seconds, std::chrono::duration<double>(Clock::now() - start).count());
        worker.since = 0;
        return success;
    };
    const auto report = [&](int problem, double error) {
        const std::lock_guard<std::mutex> lock(mutex);
        if (++total.problems[problem] > 5 || problem >= kind.listed)
            return;
        std::printf("%s %zu: %s", kind.name.c_str(), index, kProblems[problem]);
        if (error > 0)
            std::printf(", off by %.3g%% of its size", error * 100);
        std::printf("\n");
    };
    // Where source is filled, result must have a winding number of exactly sign.
    // That also excludes crossings and wrongly oriented contours.
    const auto difference = [&](const Path &source, const Path &result, int sign) {
        const bool rule = source.evenOdd();
        return region::error({source, result}, [&](const std::vector<int> &w) {
            return w[1] == (filled(rule, w[0]) ? sign : 0);
        });
    };
    const auto checkRewritten = [&](Path source) {
        Random r{unsigned(index)};
        source.setEvenOdd(true);
        Path written = rewrite(r, source);
        double error = 0;
        if (!succeeds([&] { return shaperesolver_orient(written, SHAPERESOLVER_POSITIVE); }) ||
            (error = difference(source, written, 1)) > 0)
            report(kRewrite, error);
    };

    Path result;
    if (!succeeds([&] { return shaperesolver_resolve(result, path, SHAPERESOLVER_POSITIVE); }))
        report(kError, 0);
    else {
        double error = difference(path, result, 1);
        if (error > 0)
            report(kRegion, error);
        Path again = result;
        if (!succeeds([&] { return shaperesolver_orient(again, SHAPERESOLVER_POSITIVE); }) ||
            !same(again, result))
            report(kResult, 0);
        checkRewritten(result);
        if (!succeeds([&] { return shaperesolver_resolve(again, result, SHAPERESOLVER_NEGATIVE); }))
            report(kError, 0);
        else if ((error = difference(result, again, -1)) > 0)
            report(kRegion, error);
    }

    // Refusing is fine since most of the shapes overlap.
    Path oriented = path;
    if (succeeds([&] { return shaperesolver_orient(oriented, SHAPERESOLVER_POSITIVE); })) {
        const double error = region::error({path, oriented}, [&](const std::vector<int> &w) {
            return evenOdd ? w[1] == int(filled(true, w[0])) : filled(false, w[1]) == filled(false, w[0]);
        });
        if (error > 0)
            report(kOrient, error);
        checkRewritten(path);
    }

    for (int op = SHAPERESOLVER_UNION; op <= SHAPERESOLVER_XOR; ++op) {
        if (!succeeds([&] { return shaperesolver_op(result, path, other, shaperesolver_Operation(op)); })) {
            report(kOpError, 0);
            continue;
        }
        const double error = region::error({path, other, result}, [&](const std::vector<int> &w) {
            const bool a = filled(evenOdd, w[0]), b = filled(otherEvenOdd, w[1]);
            const bool expected[] = {a || b, a && b, a && !b, b && !a, a != b};
            return filled(true, w[2]) == expected[op];
        });
        if (error > .001) // Path Ops merges closer features on purpose.
            report(kOpRegion, error);
    }

    const std::lock_guard<std::mutex> lock(mutex);
    ++total.shapes;
    if (seconds > total.seconds) {
        total.seconds = seconds;
        total.slowest = index;
    }
}

// Calls that rebuild the shape, exact to the last bit.
static void print(const Path &path) {
    static const char *const names[] = {"moveTo", "lineTo", "quadTo", "conicTo", "cubicTo", "close"};
    const shaperesolver_PathData d = path.data();
    const Point *p = d.points;
    const float *w = d.weights;
    std::printf("/* %s */\n", path.evenOdd() ? "Even-odd" : "Nonzero");
    for (size_t i = 0; i < d.verbCount; ++i) {
        static const int counts[] = {1, 1, 2, 2, 3, 0};
        const shaperesolver_Verb verb = d.verbs[i];
        std::printf("shaperesolver_%s(shape", names[verb]);
        for (int j = 0; j < counts[verb]; ++j, ++p)
            std::printf(", %.9g, %.9g", p->x, p->y);
        if (verb == SHAPERESOLVER_CONIC)
            std::printf(", %.9g", *w++);
        std::printf(");\n");
    }
}

static int usage() {
    std::printf("sr-stress [options] [outlines.txt]\n"
                "  -n COUNT    shapes of each kind\n"
                "  -s INDEX    first shape\n"
                "  -k KIND     only this kind, and also list wrong boolean operations\n"
                "  -j THREADS  shapes checked at the same time\n"
                "  -p          print the shapes instead of checking them\n");
    return 2;
}

int main(int argc, char **argv) {
    size_t count = 0, first = 0, threads = std::max(1u, std::thread::hardware_concurrency());
    std::string only;
    const char *file = nullptr;
    bool printing = false;
    for (int i = 1; i < argc; ++i) {
        const char *arg = argv[i];
        if (!std::strcmp(arg, "-p"))
            printing = true;
        else if (arg[0] != '-' && !file)
            file = arg;
        else if (arg[0] != '-' || !arg[1] || arg[2] || i + 1 == argc)
            return usage();
        else if (arg[1] == 'k')
            only = argv[++i];
        else {
            const size_t value = size_t(std::strtoull(argv[++i], nullptr, 10));
            if (arg[1] == 'n')
                count = value;
            else if (arg[1] == 's')
                first = value;
            else if (arg[1] == 'j')
                threads = std::max(value, size_t(1));
            else
                return usage();
        }
    }
    std::vector<Kind> kinds;
    const int listed = only.empty() ? kOpError : kChecks;
    if (file) {
        if (!readOutlines(file)) {
            std::printf("Cannot read outlines from %s\n", file);
            return 2;
        }
        for (size_t i = 0; i < sizeof(kVariants) / sizeof(*kVariants); ++i)
            kinds.push_back({kVariants[i], [=](size_t index) { return vary(i, index); }, listed});
        count = std::min(count ? count : outlines.size(), outlines.size());
    } else {
        for (size_t i = 0; i < sizeof(kGenerators) / sizeof(*kGenerators); ++i)
            kinds.push_back({kGenerators[i].name, [=](size_t index) {
                                 Random r{unsigned(index) * 2654435761u + unsigned(i)};
                                 Path path;
                                 path.setEvenOdd(r.once(3));
                                 kGenerators[i].make(r, path);
                                 return path;
                             }, listed});
        count = count ? count : 1000;
    }
    if (!only.empty())
        kinds.erase(std::remove_if(kinds.begin(), kinds.end(), [&](const Kind &k) { return k.name != only; }),
                    kinds.end());
    if (kinds.empty())
        return usage();
    if (printing) {
        for (const Kind &kind : kinds)
            for (size_t i = first; i < first + count; ++i) {
                std::printf("/* %s %zu */\n", kind.name.c_str(), i);
                print(kind.make(i));
            }
        return 0;
    }

    std::vector<Statistics> statistics(kinds.size());
    std::mutex mutex;
    std::atomic<size_t> next{0}, running{threads};
    std::vector<Worker> workers(threads);
    for (Worker &worker : workers)
        worker.thread = std::thread([&] {
            for (size_t i; (i = next++) < count * kinds.size();) {
                worker.kind = i % kinds.size();
                worker.index = first + i / kinds.size();
                check(kinds[worker.kind], worker.index, statistics[worker.kind], mutex, worker);
            }
            --running;
        });
    while (running) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        for (const Worker &worker : workers) {
            const long long since = worker.since;
            if (since && now() - since > 60000) {
                std::printf("%s %zu: a call does not return\n", kinds[worker.kind].name.c_str(),
                            size_t(worker.index));
                std::fflush(stdout);
                std::_Exit(1);
            }
        }
    }
    for (Worker &worker : workers)
        worker.thread.join();

    // Boolean operations are allowed to be wrong, because they match Skia.
    std::printf("\n%-16s%8s |%7s%8s%8s%8s%9s |%9s%9s | %s\n", "", "shapes", "errors", "region",
                "result", "orient", "rewrite", "op error", "region", "slowest call");
    size_t failures = 0;
    for (size_t i = 0; i < kinds.size(); ++i) {
        const Statistics &s = statistics[i];
        const size_t *n = s.problems;
        std::printf("%-16s%8zu |%7zu%8zu%8zu%8zu%9zu |%9zu%9zu | %.0f ms at %zu\n", kinds[i].name.c_str(),
                    s.shapes, n[kError], n[kRegion], n[kResult], n[kOrient], n[kRewrite], n[kOpError],
                    n[kOpRegion], s.seconds * 1000, s.slowest);
        for (int j = 0; j < kOpError; ++j)
            failures += n[j];
    }
    std::printf("%zu failures\n", failures);
    return failures != 0;
}
