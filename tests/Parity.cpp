#include "../src/Shape.h"
#undef SkAssertResult
#include "include/core/SkPathBuilder.h"
#include "include/pathops/SkPathOps.h"
#include <random>
#include <cstdio>
#include <chrono>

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

int main(int argc, char **argv) {
    int failures = 0, n = argc > 1 ? atoi(argv[1]) : 100;
    typedef std::chrono::steady_clock Clock;
    double ref = 0, port = 0, resolveTime = 0, publicTime = 0, refOps = 0;
    int unresolved = 0, wrongFill = 0;
    for (int i = 0; i < n; ++i) {
        SkPath a = generate(i), b = generate(i + 1);
        shaperesolver::SkPath x = convert(a), y = convert(b);
        shaperesolver::Shape input, other, output;
        shaperesolver::fromPath(input, x);
        shaperesolver::fromPath(other, y);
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
        for (int op = -1; op <= 4; ++op) {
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
                    std::printf("Mismatch case %d op %d verbs %zu/%zu\n", i, op, e.verbs.size(),
                                actual.path.verbs.size());
            }
        }
    }
    std::printf("%d mismatches in %d comparisons. Skia %.3fs, port %.3fs\n", failures, n * 6, ref,
                port);
    std::printf(
        "Public booleans %.3fs vs Skia %.3fs, resolve %.3fs. %d unresolved, %d fill differences\n",
        publicTime, refOps, resolveTime, unresolved, wrongFill);
    return failures != 0 || unresolved || wrongFill;
}
