#include "../src/Shape.h"
#include "include/core/SkPathBuilder.h"
#include "include/pathops/SkPathOps.h"
#include "include/utils/SkParsePath.h"
#include <random>
#include <cstdio>
#include <chrono>
#include <fstream>
#include <string>

static std::mt19937 rng(1735);
static SkPoint point() {
    return {float(rng() % 101), float(rng() % 101)};
}

static SkPath generate(int seed) {
    SkPathBuilder path;
    path.setFillType(seed & 1 ? SkPathFillType::kEvenOdd : SkPathFillType::kWinding);
    for (int j = 0; j < 1 + seed % 2; ++j) {
        path.moveTo(point());
        for (int i = 0; i < 3 + (seed % 4); ++i) {
            SkPoint a = point(), b = point(), c = point();
            switch (rng() % (1 + seed % 4)) {
            case 0:
                path.lineTo(a);
                break;
            case 1:
                path.quadTo(a, b);
                break;
            case 2:
                path.cubicTo(a, b, c);
                break;
            case 3:
                path.conicTo(a, b, .75f);
                break;
            }
        }
        if (seed % 3)
            path.close();
    }
    return path.detach();
}

static shaperesolver::SkPath convert(const SkPath &path) {
    shaperesolver::SkPath result(shaperesolver::SkPathFillType(path.getFillType()));
    for (SkPathVerb v : path.verbs())
        result.verbs.push_back(static_cast<unsigned char>(v));
    for (SkPoint p : path.points())
        result.pts.push_back({p.fX, p.fY});
    for (float w : path.conicWeights())
        result.weights.push_back(w);
    return result;
}

template <class T> static bool equal(const std::vector<T> &a, const std::vector<T> &b) {
    return a.size() == b.size() && (a.empty() || !memcmp(a.data(), b.data(), a.size() * sizeof(T)));
}

static SkPath rebuild(const shaperesolver::Shape &input) {
    SkPathBuilder path;
    shaperesolver_Iterator it = shaperesolver_iterate(&input);
    shaperesolver::Segment e;
    while (shaperesolver_next(&it, &e)) {
        SkPoint p[4];
        for (int i = 0; i < 4; ++i)
            p[i] = {e.points[i].x, e.points[i].y};
        switch (e.verb) {
        case SHAPERESOLVER_MOVE:
            path.moveTo(p[0]);
            break;
        case SHAPERESOLVER_LINE:
            path.lineTo(p[1]);
            break;
        case SHAPERESOLVER_QUAD:
            path.quadTo(p[1], p[2]);
            break;
        case SHAPERESOLVER_CONIC:
            path.conicTo(p[1], p[2], e.weight);
            break;
        case SHAPERESOLVER_CUBIC:
            path.cubicTo(p[1], p[2], p[3]);
            break;
        case SHAPERESOLVER_CLOSE:
            path.close();
            break;
        }
    }
    return path.detach();
}

// Rectangles take a separate path through intersection. Vary the start, direction,
// closing, redundant points and stray moves, all of which affect their detection.
static SkPath rectangle() {
    const auto coord = [] { return float(rng() % 8); };
    SkPoint a = {coord(), coord()}, b = {a.fX + 1 + coord(), a.fY + 1 + coord()};
    SkPoint corners[] = {a, {b.fX, a.fY}, b, {a.fX, b.fY}};
    if (rng() % 2)
        std::swap(corners[1], corners[3]);
    const int first = rng() % 4;
    SkPoint last = corners[first];
    if (rng() % 4 == 0)
        last = (last + corners[(first + 1) % 4]) * .5f;
    SkPathBuilder path;
    const SkPoint stray = {coord(), coord()};
    if (rng() % 8 == 0)
        path.moveTo(stray).lineTo(stray);
    path.moveTo(last);
    for (int i = 1, n = 3 + rng() % 3; i <= n; ++i) {
        const SkPoint next = corners[(first + i) % 4];
        if (rng() % 8 == 0)
            path.lineTo((last + next) * .5f);
        if (rng() % 16 == 0)
            path.lineTo(next + (next - last) * .5f);
        path.lineTo(last = next);
    }
    if (rng() % 3)
        path.close();
    if (rng() % 4 == 0)
        path.moveTo(stray);
    return path.detach();
}

// Points rounded from a common line, which may or may not count as empty.
static SkPath sliver() {
    const auto coord = [] { return float(rng() % 100000) * .001f; };
    const SkPoint start = {coord(), coord()}, direction = {coord() - 50, coord() - 50};
    SkPathBuilder path;
    path.moveTo(start);
    for (int i = 0, n = 2 + rng() % 3; i < n; ++i)
        path.lineTo(start + direction * (coord() * .04f - 1));
    if (rng() % 2)
        path.close();
    return path.detach();
}

typedef std::chrono::steady_clock Clock;
static int failures, comparisons;
static double ref, port, publicTime, refOps;

// Compare simplification and all boolean operations bit for bit.
static void compare(const char *kind, int i, const SkPath &a, const SkPath &b) {
    shaperesolver::SkPath x = convert(a), y = convert(b);
    shaperesolver::Shape input, other, output;
    shaperesolver::fromPath(input, x);
    shaperesolver::fromPath(other, y);
    for (int op = -1; op <= 4; ++op) {
        ++comparisons;
        Clock::time_point start = Clock::now();
        std::optional<SkPath> expected = op < 0 ? Simplify(a) : Op(a, b, SkPathOp(op));
        Clock::time_point mid = Clock::now();
        shaperesolver::PathResult actual = op < 0 ? shaperesolver::Simplify(x) : shaperesolver::Op(x, y, shaperesolver::SkPathOp(op));
        Clock::time_point end = Clock::now();
        ref += std::chrono::duration<double>(mid - start).count();
        port += std::chrono::duration<double>(end - mid).count();
        if (op >= 0) {
            refOps += std::chrono::duration<double>(mid - start).count();
            const shaperesolver_Operation ops[] = {
                SHAPERESOLVER_DIFFERENCE, SHAPERESOLVER_INTERSECTION, SHAPERESOLVER_UNION,
                SHAPERESOLVER_XOR, SHAPERESOLVER_REVERSE_DIFFERENCE};
            Clock::time_point apiStart = Clock::now();
            shaperesolver::Result success = shaperesolver_op(&output, &input, &other, ops[op]);
            publicTime += std::chrono::duration<double>(Clock::now() - apiStart).count();
            shaperesolver::SkPath out = shaperesolver::toPath(output);
            if ((success == SHAPERESOLVER_SUCCESS) != actual.ok ||
                (actual.ok &&
                 (out.fill != actual.path.fill || !equal(out.verbs, actual.path.verbs) ||
                  !equal(out.pts, actual.path.pts) || !equal(out.weights, actual.path.weights))))
                ++failures;
        }
        shaperesolver::SkPath e = expected ? convert(*expected) : shaperesolver::SkPath();
        if (bool(expected) != actual.ok ||
            (expected &&
             (e.fill != actual.path.fill || !equal(e.verbs, actual.path.verbs) ||
              !equal(e.pts, actual.path.pts) || !equal(e.weights, actual.path.weights)))) {
            if (++failures <= 10)
                std::printf("Mismatch %s %d op %d verbs %zu/%zu\n", kind, i, op, e.verbs.size(),
                            actual.path.verbs.size());
        }
    }
}

// Endpoint arcs, including radii that are too small and identical endpoints.
static void compareArc(int i) {
    const auto coord = [] { return float(rng() % 2001) * .01f - 10; };
    const float x = coord(), y = coord(), rx = coord(), ry = coord();
    const float angle = float(rng() % (i % 2 ? 360 : 4) * (i % 2 ? 1 : 90));
    const bool large = rng() % 2, sweep = rng() % 2, closed = rng() % 32 == 0;
    const SkPoint end = {closed ? x : coord(), closed ? y : coord()};
    SkPathBuilder path;
    path.moveTo(x, y).arcTo({rx, ry}, angle,
                            large ? SkPathBuilder::kLarge_ArcSize : SkPathBuilder::kSmall_ArcSize,
                            sweep ? SkPathDirection::kCW : SkPathDirection::kCCW, end);
    const shaperesolver::SkPath expected = convert(path.detach());
    shaperesolver::Shape shape;
    shaperesolver_moveTo(&shape, x, y);
    shaperesolver_arcTo(&shape, rx, ry, angle, large, sweep, end.fX, end.fY);
    const shaperesolver::SkPath actual = shaperesolver::toPath(shape);
    ++comparisons;
    if (!equal(expected.verbs, actual.verbs) || !equal(expected.pts, actual.pts) ||
        !equal(expected.weights, actual.weights)) {
        if (++failures <= 10)
            std::printf("Mismatch arc %d\n", i);
    }
}

// Outlines collected by tools/extract_paths.py. Also compares the SVG parsers.
static bool compareFile(const char *file) {
    std::ifstream stream(file);
    std::string line;
    SkPath previous;
    int count = 0;
    while (std::getline(stream, line)) {
        const size_t rule = line.find('\t'), data = line.find('\t', rule + 1);
        if (data == std::string::npos)
            return false;
        const char *text = line.c_str() + data + 1;
        const std::optional<SkPath> expected = SkParsePath::FromSVGString(text);
        shaperesolver::Shape shape;
        const bool parsed = shaperesolver_parseSVG(&shape, text) == SHAPERESOLVER_SUCCESS;
        const shaperesolver::SkPath actual = shaperesolver::toPath(shape);
        ++comparisons;
        ++count;
        if (parsed != bool(expected) ||
            (parsed && (!equal(convert(*expected).verbs, actual.verbs) ||
                        !equal(convert(*expected).pts, actual.pts) ||
                        !equal(convert(*expected).weights, actual.weights)))) {
            if (++failures <= 10)
                std::printf("Mismatch parsing %s\n", line.substr(0, rule).c_str());
        }
        if (!expected)
            continue;
        const bool evenOdd = line.compare(rule + 1, data - rule - 1, "evenodd") == 0;
        const SkPath path =
            expected->makeFillType(evenOdd ? SkPathFillType::kEvenOdd : SkPathFillType::kWinding);
        compare("line", count, path, previous);
        previous = path;
    }
    return count > 0;
}

int main(int argc, char **argv) {
    const int n = argc > 1 ? atoi(argv[1]) : 100;
    if (argc > 2 && !compareFile(argv[2])) {
        std::printf("Cannot read outlines from %s\n", argv[2]);
        return 2;
    }
    double resolveTime = 0;
    int unresolved = 0, wrongFill = 0;
    for (int i = 0; i < n; ++i) {
        SkPath a = generate(i), b = generate(i + 1);
        shaperesolver::Shape input, output;
        shaperesolver::fromPath(input, convert(a));
        Clock::time_point before = Clock::now();
        shaperesolver::Result status = shaperesolver_resolve(&output, &input, SHAPERESOLVER_POSITIVE);
        resolveTime += std::chrono::duration<double>(Clock::now() - before).count();
        if (status != SHAPERESOLVER_SUCCESS) {
            if (++unresolved <= 8)
                std::printf("Unresolved %d: %d\n", i, int(status));
        } else {
            SkPath resolved = rebuild(output);
            for (int j = 0; j < 100; ++j) {
                SkPoint p = {float(10 * (j % 10) + 4.321), float(10 * (j / 10) + 6.789)};
                if (a.contains(p) != resolved.contains(p)) {
                    if (++wrongFill <= 8)
                        std::printf("Fill differs %d: %g %g\n", i, p.fX, p.fY);
                    break;
                }
            }
        }
        compare("random", i, a, b);
    }
    for (int i = 0; i < n; ++i) {
        SkPath a = rectangle(), b = rectangle();
        compare("rectangles", i, a, b);
        a = sliver();
        b = sliver();
        compare("slivers", i, a, b);
        for (int j = 0; j < 10; ++j)
            compareArc(10 * i + j);
    }
    // The ambiguous angle order here once depended on operand evaluation order.
    compare("weights", 0,
            SkPathBuilder(SkPathFillType::kEvenOdd)
                .moveTo(30, 11)
                .cubicTo(1, 7, 19, 49, 14, 24)
                .lineTo(29, 47)
                .lineTo(2, 17)
                .detach(),
            SkPathBuilder()
                .moveTo(22, 2)
                .conicTo(15, 15, 12, 34, 1e20f)
                .conicTo(49, 45, 8, 28, 1e-4f)
                .detach());
    std::printf("%d mismatches in %d comparisons. Skia %.3fs, port %.3fs\n", failures, comparisons,
                ref, port);
    std::printf(
        "Public booleans %.3fs vs Skia %.3fs, resolve %.3fs. %d unresolved, %d fill differences\n",
        publicTime, refOps, resolveTime, unresolved, wrongFill);
    return failures != 0 || unresolved || wrongFill;
}
