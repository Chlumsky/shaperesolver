#include <shaperesolver.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define CHECK(test)                                                                                    \
    do {                                                                                               \
        if (!(test)) {                                                                                 \
            fprintf(stderr, "%s:%d failed: %s\n", __FILE__, __LINE__, #test);                          \
            exit(1);                                                                                   \
        }                                                                                              \
    } while (0)
#define OK(call) CHECK((call) == SHAPERESOLVER_SUCCESS)
typedef shaperesolver_Shape Shape;
static int contours(const Shape *s) {
    shaperesolver_PathData d = shaperesolver_getPathData(s);
    int n = 0;
    for (size_t i = 0; i < d.verbCount; i++)
        n += d.verbs[i] == SHAPERESOLVER_MOVE;
    return n;
}
static double area(const Shape *s) {
    shaperesolver_Iterator it = shaperesolver_iterate(s);
    shaperesolver_Segment e;
    double sum = 0;
    while (shaperesolver_next(&it, &e)) {
        if (e.verb == SHAPERESOLVER_MOVE)
            continue;
        CHECK(e.verb == SHAPERESOLVER_LINE || e.verb == SHAPERESOLVER_CLOSE);
        sum += e.points[0].x * e.points[1].y - e.points[0].y * e.points[1].x;
    }
    return sum / 2;
}
/* Append a scaled and shifted copy. */
static void place(Shape *dst, const Shape *src, float scale, float shift) {
    shaperesolver_Iterator it = shaperesolver_iterate(src);
    shaperesolver_Segment e;
    while (shaperesolver_next(&it, &e)) {
        for (int i = 0; i < 4; i++) {
            e.points[i].x = e.points[i].x * scale + shift;
            e.points[i].y = e.points[i].y * scale + shift;
        }
        const shaperesolver_Point *p = e.points;
        if (e.verb == SHAPERESOLVER_MOVE)
            OK(shaperesolver_moveTo(dst, p[0].x, p[0].y));
        else if (e.verb == SHAPERESOLVER_LINE)
            OK(shaperesolver_lineTo(dst, p[1].x, p[1].y));
        else if (e.verb == SHAPERESOLVER_QUAD)
            OK(shaperesolver_quadTo(dst, p[1].x, p[1].y, p[2].x, p[2].y));
        else if (e.verb == SHAPERESOLVER_CONIC)
            OK(shaperesolver_conicTo(dst, p[1].x, p[1].y, p[2].x, p[2].y, e.weight));
        else if (e.verb == SHAPERESOLVER_CUBIC)
            OK(shaperesolver_cubicTo(dst, p[1].x, p[1].y, p[2].x, p[2].y, p[3].x, p[3].y));
        else
            OK(shaperesolver_close(dst));
    }
}
/* Replace a shape. The verbs are M, L, Q, K for conics, C and Z. A weight follows its points. */
static void build(Shape *s, const char *verbs, const float *v) {
    shaperesolver_clear(s);
    for (; *verbs; verbs++)
        switch (*verbs) {
        case 'M': OK(shaperesolver_moveTo(s, v[0], v[1])); v += 2; break;
        case 'L': OK(shaperesolver_lineTo(s, v[0], v[1])); v += 2; break;
        case 'Q': OK(shaperesolver_quadTo(s, v[0], v[1], v[2], v[3])); v += 4; break;
        case 'K': OK(shaperesolver_conicTo(s, v[0], v[1], v[2], v[3], v[4])); v += 5; break;
        case 'C': OK(shaperesolver_cubicTo(s, v[0], v[1], v[2], v[3], v[4], v[5])); v += 6; break;
        default: OK(shaperesolver_close(s)); break;
        }
}
/* Independent of the library. Curves are approximated with lines. */
static int filled(const Shape *s, double x, double y) {
    shaperesolver_Iterator it = shaperesolver_iterate(s);
    shaperesolver_Segment e;
    int winding = 0;
    while (shaperesolver_next(&it, &e)) {
        const int curve = e.verb != SHAPERESOLVER_LINE && e.verb != SHAPERESOLVER_CLOSE;
        const int n = curve ? 64 : 1;
        double px = e.points[0].x, py = e.points[0].y;
        for (int i = 1; i <= n && e.verb != SHAPERESOLVER_MOVE; i++) {
            const double t = (double)i / n, u = 1 - t;
            double w[4] = {u, t, 0, 0}, qx = 0, qy = 0, sum = 0;
            if (e.verb == SHAPERESOLVER_CUBIC)
                w[0] = u * u * u, w[1] = 3 * u * u * t, w[2] = 3 * u * t * t, w[3] = t * t * t;
            else if (curve)
                w[0] = u * u, w[1] = 2 * u * t * e.weight, w[2] = t * t;
            for (int j = 0; j < 4; j++) {
                qx += w[j] * e.points[j].x;
                qy += w[j] * e.points[j].y;
                sum += w[j];
            }
            qx /= sum;
            qy /= sum;
            if ((py > y) != (qy > y) && px + (y - py) / (qy - py) * (qx - px) < x)
                winding += qy > py ? 1 : -1;
            px = qx;
            py = qy;
        }
    }
    if (shaperesolver_getFillRule(s) == SHAPERESOLVER_FILL_EVEN_ODD)
        winding %= 2;
    return winding != 0;
}
/* The part of a square's area that only one of two shapes fills. */
static double difference(const Shape *a, const Shape *b, double origin, double size) {
    int n = 0;
    for (int i = 0; i < 2500; i++) {
        const double x = origin + size * (i % 50 + .41) / 50, y = origin + size * (i / 50 + .57) / 50;
        n += filled(a, x, y) != filled(b, x, y);
    }
    return n / 2500.;
}
int main(void) {
    Shape *a = shaperesolver_create(SHAPERESOLVER_FILL_NONZERO);
    Shape *b = shaperesolver_create(SHAPERESOLVER_FILL_EVEN_ODD);
    Shape *c = shaperesolver_create(SHAPERESOLVER_FILL_NONZERO);
    const char *nested = "M0 0H10V10H0Z M2 2H8V8H2Z M4 4H6V6H4Z";
    CHECK(a && b && c);
    OK(shaperesolver_resolve(c, a, SHAPERESOLVER_POSITIVE));
    CHECK(!contours(c));
    CHECK(shaperesolver_lineTo(a, 1, 1) == SHAPERESOLVER_INVALID_GEOMETRY);
    OK(shaperesolver_moveTo(a, 0, 0));
    OK(shaperesolver_lineTo(a, 100, 0));
    OK(shaperesolver_quadTo(a, 150, 50, 100, 100));
    OK(shaperesolver_conicTo(a, 50, 150, 0, 100, .75f));
    OK(shaperesolver_close(a));
    {
        shaperesolver_PathData d = shaperesolver_getPathData(a);
        CHECK(d.verbCount == 5 && d.pointCount == 6 && d.weightCount == 1);
        CHECK(d.weights[0] == .75f && d.points[4].x == 50 && d.verbs[4] == SHAPERESOLVER_CLOSE);
        shaperesolver_Iterator it = shaperesolver_iterate(a);
        shaperesolver_Segment e;
        while (shaperesolver_next(&it, &e)) {
            if (e.verb == SHAPERESOLVER_CONIC)
                CHECK(e.weight == .75f && e.points[0].x == 100);
            if (e.verb == SHAPERESOLVER_CLOSE)
                CHECK(e.points[0].y == 100 && e.points[1].y == 0);
        }
    }
    OK(shaperesolver_parseSVG(a, nested));
    OK(shaperesolver_parseSVG(b, nested));
    OK(shaperesolver_orient(a, SHAPERESOLVER_NEGATIVE));
    CHECK(contours(a) == 3 && area(a) == -140);
    OK(shaperesolver_resolve(c, a, SHAPERESOLVER_POSITIVE));
    CHECK(contours(c) == 1 && area(c) == 100);
    OK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE));
    CHECK(contours(b) == 3 && area(b) == 68 &&
          shaperesolver_getFillRule(b) == SHAPERESOLVER_FILL_NONZERO);
    OK(shaperesolver_resolve(b, b, SHAPERESOLVER_NEGATIVE));
    CHECK(area(b) == -68);
    OK(shaperesolver_parseSVG(a, "M0 0L10 10 0 10 10 0Z"));
    CHECK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE) == SHAPERESOLVER_INVALID_GEOMETRY);
    CHECK(contours(a) == 1);
    OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
    CHECK(area(a) == 50 && contours(a) == 2);
    OK(shaperesolver_resolve(a, a, SHAPERESOLVER_NEGATIVE));
    CHECK(area(a) == -50 && contours(a) == 2);
    /* Two retraced lines have a rectangular bounding box but no filled area. */
    OK(shaperesolver_parseSVG(a, "M0 0 H10 H0 V10 Z"));
    OK(shaperesolver_parseSVG(b, "M2 2 H8 V8 H2 Z"));
    OK(shaperesolver_op(c, a, b, SHAPERESOLVER_INTERSECTION));
    CHECK(shaperesolver_getPathData(c).verbCount == 0);
    /* The reversal can also occur across the closing seam. */
    OK(shaperesolver_parseSVG(a, "M10 0 H0 V10 V0 Z"));
    OK(shaperesolver_op(c, b, a, SHAPERESOLVER_INTERSECTION));
    CHECK(shaperesolver_getPathData(c).verbCount == 0);
    /* A real rectangle may start halfway along a subdivided side. */
    OK(shaperesolver_parseSVG(a, "M5 0 H10 V10 H0 V0 H3 Z"));
    OK(shaperesolver_op(c, a, b, SHAPERESOLVER_INTERSECTION));
    CHECK(fabs(area(c)) == 36);
    /* A trailing move, as in "zm0 0", must not disable exact rectangle
       intersection. Nearly coincident edges cancel out otherwise. */
    OK(shaperesolver_parseSVG(a, "M0 0H100V100H0Zm0 0"));
    OK(shaperesolver_parseSVG(b, "M.00001 .00001H100V100H.00001Z"));
    OK(shaperesolver_op(c, a, b, SHAPERESOLVER_INTERSECTION));
    CHECK(contours(c) == 1 && fabs(area(c) - 9999.998) < .001);

    OK(shaperesolver_parseSVG(a, "M0 0H10V10H0"));
    OK(shaperesolver_parseSVG(b, "M5 0h10v10h-10z"));
    shaperesolver_setFillRule(b, SHAPERESOLVER_FILL_EVEN_ODD);
    /* Raw outputs from Skia chrome/m160, including contour starts and closing lines. */
    static const char *const paths[] = {
        "M5 0L0 0L0 10L15 10L15 0L5 0Z",
        "M5 0L10 0L10 10L5 10Z",
        "M5 0L0 0L0 10L5 10L5 0Z",
        "M10 10L15 10L15 0L10 0L10 10Z",
        "M5 0L0 0L0 10L5 10L5 0ZM10 0L10 10L15 10L15 0L10 0Z"
    };
    for (int i = 0; i < 5; ++i) {
        double expected[] = {150, 50, 50, 50, 100};
        OK(shaperesolver_op(c, a, b, (shaperesolver_Operation)i));
        CHECK(shaperesolver_getFillRule(c) == SHAPERESOLVER_FILL_EVEN_ODD);
        char path[128];
        size_t bytes;
        OK(shaperesolver_writeSVG(c, .01f, path, sizeof(path), &bytes));
        CHECK(strcmp(path, paths[i]) == 0);
        OK(shaperesolver_resolve(c, c, SHAPERESOLVER_POSITIVE));
        CHECK(area(c) == expected[i]);
    }
    OK(shaperesolver_op(a, a, b, SHAPERESOLVER_INTERSECTION));
    CHECK(fabs(area(a)) == 50);
    OK(shaperesolver_parseSVG(b, "M0 0A50 50 0 0 1 100 0a50 50 0 011-1Z"));
    CHECK(shaperesolver_getPathData(b).weightCount >= 2);
    OK(shaperesolver_parseSVG(b, "M0 0A50 50 0 0 1 100 0a50 50 0 01-100 0Z"));
    OK(shaperesolver_resolve(c, b, SHAPERESOLVER_NEGATIVE));
    CHECK(shaperesolver_getPathData(c).weightCount == 4);
    OK(shaperesolver_simplifyConics(c, c, .01f));
    CHECK(!shaperesolver_getPathData(c).weightCount);
    /* Approximations use few curves, but stay within the tolerance. */
    for (int i = 0; i < 2; i++) {
        const float tolerance = i ? .1f : 1;
        OK(shaperesolver_parseSVG(a, "M100 0A100 100 0 0 1-100 0A100 100 0 0 1 100 0Z"));
        OK(shaperesolver_simplifyConics(a, a, tolerance));
        shaperesolver_Iterator it = shaperesolver_iterate(a);
        shaperesolver_Segment e;
        int curves = 0;
        while (shaperesolver_next(&it, &e))
            if (e.verb == SHAPERESOLVER_QUAD) {
                const double x = (e.points[0].x + 2 * e.points[1].x + e.points[2].x) / 4;
                const double y = (e.points[0].y + 2 * e.points[1].y + e.points[2].y) / 4;
                CHECK(fabs(x * x + y * y - 10000) <= 200 * tolerance);
                ++curves;
            }
        CHECK(curves == (i ? 16 : 8));
        OK(shaperesolver_parseSVG(a, "M0 0C0 100 100 100 100 0"));
        OK(shaperesolver_simplifyCubics(a, a, i ? .16f : 1.25f));
        CHECK(shaperesolver_getPathData(a).verbCount == (i ? 5 : 3));
    }
    OK(shaperesolver_parseSVG(a, "m1e1,0q2-4 4 0t4 0c1 1 2 2 3 0s1 1 2 0z"));
    OK(shaperesolver_simplifyCubics(c, a, .01f));
    shaperesolver_PathData d = shaperesolver_getPathData(c);
    CHECK(!memchr(d.verbs, SHAPERESOLVER_CUBIC, d.verbCount));
    size_t size = 0;
    OK(shaperesolver_writeSVG(b, .01f, NULL, 0, &size));
    char *svg = (char *)malloc(size);
    CHECK(svg && size > 2);
    svg[0] = '?';
    CHECK(shaperesolver_writeSVG(b, .01f, svg, size - 1, &size) == SHAPERESOLVER_BUFFER_TOO_SMALL);
    CHECK(svg[0] == '?');
    OK(shaperesolver_writeSVG(b, .01f, svg, size, &size));
    CHECK(strlen(svg) + 1 == size);
    OK(shaperesolver_parseSVG(c, svg));
    free(svg);
    CHECK(shaperesolver_parseSVG(c, "M0 0L1,") == SHAPERESOLVER_PARSE_ERROR);
    CHECK(contours(c) == 1);
    OK(shaperesolver_parseSVG(a, "M10 0 C100 100 -100 100 10 0Z"));
    OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
    CHECK(contours(a) == 1);
    OK(shaperesolver_parseSVG(a, "M0 0L1 1L2 2Z"));
    OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
    CHECK(!contours(a));
    /* Two rings meet at a vertex on the scanline used to find nesting. */
    OK(shaperesolver_parseSVG(a, "M0 2L3 0 0 4 0 1 1 3 4 1Z"));
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_EVEN_ODD);
    OK(shaperesolver_resolve(c, a, SHAPERESOLVER_POSITIVE));
    CHECK(contours(c) == 3 && fabs(area(c) - 18431. / 4680) < 1e-5);
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_NONZERO);
    /* The nesting scanline passes through a local extremum of a curved contour.
       With correct orientation, both fill rules describe the same region. */
    OK(shaperesolver_parseSVG(a, "M1 1Q2 0 4 4 3 0 4 3 1 1 0 4L3 0Q3 3 2 2C2 0 4 2 2 2 3 1 1 3 1 3L2 2Z"
                                 "M4 3L0 1C0 1 4 2 0 4 1 0 4 3 2 2"));
    OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
    OK(shaperesolver_copy(b, a));
    shaperesolver_setFillRule(b, SHAPERESOLVER_FILL_EVEN_ODD);
    OK(shaperesolver_op(c, a, b, SHAPERESOLVER_XOR));
    CHECK(shaperesolver_getPathData(c).verbCount == 0);
    /* A circle and an ellipse with the same curvature where they touch, and a
       curve almost on top of its own chord. Neither is a crossing. */
    OK(shaperesolver_parseSVG(a, "M6 7A2 4 0 0 0 8 3 2 4 0 0 0 6-1 2 4 0 0 0 4 3 2 4 0 0 0 6 7Z"
                                 "M5 0A1 1 0 0 1 6-1 1 1 0 0 1 7 0 1 1 0 0 1 6 1 1 1 0 0 1 5 0Z"));
    OK(shaperesolver_resolve(c, a, SHAPERESOLVER_POSITIVE));
    CHECK(contours(c) == 1);
    OK(shaperesolver_parseSVG(a, "M0 0Q3.9403019 5.0159297 44.5659409 56.7315941"
                                 "L7.55831957 9.62159729Z"));
    OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
    /* Resolved shapes meet the requirements of orient, in either direction. */
    OK(shaperesolver_parseSVG(a, "M0 5C0 8 9 8 9 5S0 2 0 5Z M9 5C9 9 4 9 4 5S9 1 9 5Z"
                                 "M4 5C4 6 9 7 9 5S4 4 4 5Z"));
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_EVEN_ODD);
    OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
    OK(shaperesolver_orient(a, SHAPERESOLVER_NEGATIVE));
    OK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE));
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_NONZERO);
    /* Contours can cross where they share a vertex, or where a vertex of one lies
       on the other. Orient has to reject both, but not contact at a corner. */
    {
        static const char *const crossing[] = {"M0 0H2V2H1H0V1Z M-1 1H0H1V2V3H-1Z",
                                               "M0 0H4V4H0Z M-2 1L0 2 2 1V3L0 2.5-2 3Z"};
        static const char *const touching[] = {"M0 0H2V2H0Z M2 2H4V4H2Z",
                                               "M0 0H4V4H0Z M0 0L2 1 1 2Z"};
        for (int i = 0; i < 2; ++i) {
            OK(shaperesolver_parseSVG(b, touching[i]));
            shaperesolver_setFillRule(b, SHAPERESOLVER_FILL_EVEN_ODD);
            OK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE));
            OK(shaperesolver_parseSVG(b, crossing[i]));
            shaperesolver_setFillRule(b, SHAPERESOLVER_FILL_EVEN_ODD);
            CHECK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE) == SHAPERESOLVER_INVALID_GEOMETRY);
            OK(shaperesolver_resolve(a, b, SHAPERESOLVER_POSITIVE));
            OK(shaperesolver_op(c, a, b, SHAPERESOLVER_XOR));
            CHECK(shaperesolver_getPathData(c).verbCount == 0);
        }
    }
    /* Repeated or lone points and the rounding of relative coordinates do not make a
       shape invalid. Orient keeps all points. */
    {
        const char *paths[] = {"M0 0L10 0 10 0 10 10 0 10Z", "M0 0L0 0 10 0 10 10 0 10 0 10Z",
                               "M0 0Q0 0 0 0L10 0C10 0 10 0 10 0L10 10 0 10Z",
                               "m0 0l7.4 0 .4 8.2-7.4 .4-.4-8.6z", "m0 0l2.9 0 .7 7.2-2.9 .9-.7-8.1z",
                               "M9 9ZM0 0H10V10H0ZM5 5Z", "M0 0H10V10H0ZM10 5L10 5Z"};
        for (int i = 0; i < 7; i++) {
            OK(shaperesolver_parseSVG(a, paths[i]));
            OK(shaperesolver_copy(b, a));
            OK(shaperesolver_orient(b, SHAPERESOLVER_NEGATIVE));
            CHECK(shaperesolver_getPathData(b).pointCount == shaperesolver_getPathData(a).pointCount);
            CHECK(difference(a, b, 0, 10) == 0);
            OK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE));
            d = shaperesolver_getPathData(b);
            CHECK(!memcmp(d.points, shaperesolver_getPathData(a).points,
                          d.pointCount * sizeof(*d.points)));
        }
        OK(shaperesolver_parseSVG(a, "M0 0H10V10H0ZM5 5"));
        CHECK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE) == SHAPERESOLVER_INVALID_GEOMETRY);
    }
    /* Contours that share a part of an edge have to be resolved. Their nesting can be
       ambiguous. Orient rejects them, but not contours that are only tangent. */
    {
        const char *shared[] = {"M0 0H4V4H0ZM4 1H8V3H4Z", "M0 0Q2-2 4 0 2 2 0 0ZM0 0Q2-2 4 0 2 2 0 0Z",
                                "M0 0Q2-2 4 0 2 2 0 0ZM0 0Q2 2 4 0 2-2 0 0Z",
                                "M0 0C1-3 3-3 4 0L2 5ZM0 0C1-3 3-3 4 0L2 1Z",
                                "M0 0A2 2 0 0 1 4 0A2 2 0 0 1 0 0ZM4 0A2 2 0 0 1 0 0A2 2 0 0 1 4 0Z"};
        for (int i = 0; i < 10; i++) {
            OK(shaperesolver_parseSVG(a, shared[i / 2]));
            shaperesolver_setFillRule(a, i % 2 ? SHAPERESOLVER_FILL_EVEN_ODD
                                               : SHAPERESOLVER_FILL_NONZERO);
            CHECK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE) == SHAPERESOLVER_INVALID_GEOMETRY);
            OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
            CHECK(difference(a, b, -2, 10) < .002);
            OK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE));
        }
        shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_NONZERO);
        OK(shaperesolver_parseSVG(a, "M0 0A2 2 0 0 1 4 0A2 2 0 0 1 0 0ZM4 0A2 2 0 0 1 8 0A2 2 0 0 1 4 0Z"
                                     "M0 0A1 1 0 0 1 2 0A1 1 0 0 1 0 0Z"));
        OK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE));
    }
    /* Resolve does not depend on the scale or the distance to the origin. Path Ops does. */
    {
        const char *path = "M0 0C300 900 700 -500 600 600Q100 50 50 500L640 20 20 300Z";
        const int exponents[] = {-120, -30, -14, -7, 7, 14, 30, 100};
        OK(shaperesolver_parseSVG(a, path));
        OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
        CHECK(difference(a, b, 0, 640) < .002);
        shaperesolver_PathData expected = shaperesolver_getPathData(b);
        CHECK(expected.verbCount > 10);
        for (size_t i = 0; i < sizeof(exponents) / sizeof(*exponents); i++) {
            const float scale = ldexpf(1, exponents[i]);
            shaperesolver_clear(c);
            shaperesolver_setFillRule(c, SHAPERESOLVER_FILL_NONZERO);
            place(c, a, scale, 0);
            OK(shaperesolver_resolve(c, c, SHAPERESOLVER_POSITIVE));
            d = shaperesolver_getPathData(c);
            CHECK(d.verbCount == expected.verbCount && d.pointCount == expected.pointCount);
            CHECK(!memcmp(d.verbs, expected.verbs, d.verbCount));
            for (size_t j = 0; j < d.pointCount; j++)
                CHECK(d.points[j].x == expected.points[j].x * scale &&
                      d.points[j].y == expected.points[j].y * scale);
        }
        shaperesolver_clear(c);
        shaperesolver_setFillRule(c, SHAPERESOLVER_FILL_NONZERO);
        place(c, a, .125f, 4194304);
        OK(shaperesolver_resolve(b, c, SHAPERESOLVER_POSITIVE));
        CHECK(difference(b, c, 4194304, 80) < .01);
        OK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE));
        /* Only 80 steps between floats wide, but it still crosses itself. */
        shaperesolver_clear(c);
        place(c, a, 1.f / 64, 1048576);
        CHECK(shaperesolver_orient(c, SHAPERESOLVER_POSITIVE) == SHAPERESOLVER_INVALID_GEOMETRY);
        OK(shaperesolver_resolve(b, c, SHAPERESOLVER_POSITIVE));
        OK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE));
    }
    /* Path Ops returns another region for these, or fails. */
    {
        const char *paths[] = {"M4 2 0 2 2 4 2 0Q0 3 2 3ZM4 2 0 2 4 1 3 2Q1 4 1 3L1 0Q0 1 0 4L2 3Z",
                               "M2 3 4 4C0 3 0 4 0 3L3 1Q1 3 1 3ZM0 3C3 2 0 4 3 1 2 2 4 1 1 3Z"};
        for (int i = 0; i < 2; i++) {
            OK(shaperesolver_parseSVG(a, paths[i]));
            shaperesolver_setFillRule(a, i ? SHAPERESOLVER_FILL_NONZERO : SHAPERESOLVER_FILL_EVEN_ODD);
            OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
            CHECK(difference(a, b, 0, 4) < .002);
            OK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE));
        }
    }
    /* Path Ops fills a sliver between the second contour's curve and its closing line. */
    OK(shaperesolver_parseSVG(a, "M74.7681732 71.2734604Q42.1341553 91.7911987 21.2212257 60.1010971"
                                 "L55.4510612 21.0385284Q79.3826599 39.6869469 74.7681732 71.2734604Z"
                                 "M-20.9006691 87.0552979L21.2212238 60.1011009"
                                 "Q36.9812126 83.9827499 59.3977509 78.2149048Z"));
    OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
    CHECK(filled(a, 55, 78.9) == filled(b, 55, 78.9));
    /* It also fills a gap less than .001 high between these. */
    OK(shaperesolver_parseSVG(a, "M4 3Q2 0 3 4C3 1 1 1 0 4ZM0 1C4 2 3 4 0 3 4 0 3 4 4 4"
                                 "C3 0 3 3 1 2L3 3 1 2C3 3 3 0 0 4Q2 2 0 2 4 3 3 0C3 3 3 0 3 4Z"));
    OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
    CHECK(!filled(a, 1.47, 2.17548) && !filled(b, 1.47, 2.17548));
    /* Details that are tiny relative to the shape. Orient does not change resolved shapes. */
    {
        const char *paths[] = {"M24.7856 43.197C24.7863 43.1976 24.7862 43.1961 24.7868 43.196"
                               "Q24.786 43.1974 24.788 43.1964"
                               "C24.7876 43.1962 24.7869 43.1956 24.7857 43.1972"
                               "Q24.7872 43.1959 24.7865 43.1972ZM82.3109 4.01973Z",
                               "M65.8263 79.4559Q59.8252 80.3613 61.493 84.1501Z"
                               "M30.5063 23.0528Q30.5042 23.0489 30.5036 23.0512"
                               "C30.5059 23.0491 30.5088 23.0488 30.5057 23.0516Z"};
        for (int i = 0; i < 2; i++) {
            OK(shaperesolver_parseSVG(a, paths[i]));
            OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
            OK(shaperesolver_copy(b, a));
            OK(shaperesolver_orient(b, SHAPERESOLVER_POSITIVE));
            d = shaperesolver_getPathData(a);
            CHECK(d.pointCount && d.pointCount == shaperesolver_getPathData(b).pointCount);
            CHECK(!memcmp(d.points, shaperesolver_getPathData(b).points,
                          d.pointCount * sizeof(*d.points)));
        }
    }
    /* An arc and its approximation cross at a very small angle, next to a vertex. */
    OK(shaperesolver_parseSVG(a, "M83.644 54.098C82.726 72.437 67.116 86.56 48.777 85.642Z"
                                 "M78.365 70.479"));
    OK(shaperesolver_conicTo(a, 73.531f, 77.961f, 65.603f, 82.025f, .965925813f));
    OK(shaperesolver_lineTo(a, 78.252f, 53.828f));
    OK(shaperesolver_close(a));
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_EVEN_ODD);
    OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
    CHECK(difference(a, b, 45, 45) < .002);
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_NONZERO);
    /* Three curves are tangent to each other at 1 1, and stay close at first. */
    shaperesolver_clear(a);
    OK(shaperesolver_moveTo(a, 4, 4));
    OK(shaperesolver_conicTo(a, 4, 0, 1, 1, 2.76067543f));
    OK(shaperesolver_lineTo(a, 1, 4));
    OK(shaperesolver_close(a));
    OK(shaperesolver_moveTo(a, 1, 2));
    OK(shaperesolver_conicTo(a, 4, 1, 3, 2, .707106769f));
    OK(shaperesolver_cubicTo(a, 4, 3, 4, 0, 1, 1));
    OK(shaperesolver_conicTo(a, 4, 0, 1, 2, .707106769f));
    OK(shaperesolver_cubicTo(a, 1, 2, 0, 4, 0, 4));
    OK(shaperesolver_close(a));
    OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
    CHECK(difference(a, b, 0, 4) < .002);
    /* Skia never returns from this. The port fails, and resolve does not depend on it. */
    OK(shaperesolver_parseSVG(a, "M99.4915771 16.9334908Q99.4924622 16.9348106 99.4912262 16.9342594"
                                 "Q99.4908524 16.9365406 99.4911118 16.9353905"
                                 "Q99.4915924 16.9334297 99.4903488 16.9370403Z"
                                 "M49.7478294 83.972908C49.7414818 83.9704819 49.7434692 83.9761581"
                                 " 49.7491493 83.9741287C49.7411194 83.9724731 49.7391891 83.9711533"
                                 " 49.7435608 83.9726028Q49.7404099 83.9757004 49.7435989 83.9726868Z"));
    shaperesolver_clear(b);
    CHECK(shaperesolver_op(c, a, b, SHAPERESOLVER_UNION) == SHAPERESOLVER_OPERATION_FAILED);
    OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
    CHECK(contours(b) >= 2);
    /* Path Ops fails. A line crosses the same curve twice. */
    OK(shaperesolver_parseSVG(a, "M8 9C4 7.89543056 4.89543056 7 6 7 7.10456944 7 8 7.89543056 8 9Z"
                                 "M8 9C4 7.89543056 4.89543056 7 6 7 7.10456944 7 8 7.89543056 8 9Z"
                                 "M1.58578646 2.41421366 17.5857868 18.4142132 4.41421366-.414213568Z"));
    OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
    CHECK(difference(a, b, 0, 19) < .002);
    /* Two curves cross far from their common vertex, which Skia misses. */
    {
        static const float crossing[] = {1048873.25f, -1046599.12f, 1046235.5f, -1045847.06f,
            1052629, -1044529.62f, 1050542.75f, -1052560.25f, 1050692.88f, -1046313.69f, 1046866,
            -1047986.06f, 0.300000012f, 1050284.25f, -1046531.12f, 1046826.75f, -1051719.75f,
            1045107.31f, -1048032.81f};
        static const float copies[] = {7.88780117f, 23.4792309f, 31.4482994f, -12.7804928f,
            -13.7589207f, 42.9725075f, 16.464941f, -25.2569389f, 36.5036354f, 19.2932205f,
            -9.1775856f, 4.52125502f, 5.97264242f, -23.2782364f, -12.0042009f, -20.7295799f,
            -6.13898039f, -22.0351334f, 7.90545845f, 23.473259f, 31.43853f, -12.8042698f,
            -13.7265158f, 42.9828987f, 16.4457417f, -25.2693825f, 36.5181198f, 19.2656116f,
            -9.17425919f, 4.52819443f, 5.95494175f, -23.2827454f, -12.019969f, -20.7204952f,
            -6.1557374f, -22.0304832f, 7.90587091f, 23.4728756f, 31.4371758f, -12.8058004f,
            -13.7251539f, 42.9835701f, 16.4437809f, -25.2701817f, 36.5183296f, 19.263834f,
            -9.1747694f, 4.52864122f, 5.95307827f, -23.2830353f, -12.0217075f, -20.7199097f,
            -6.15753984f, -22.0301838f, 7.8877492f, 23.4792385f, 31.4482861f, -12.7804594f,
            -13.7589931f, 42.9724922f, 16.464941f, -25.2569218f, 36.5035896f, 19.2932587f,
            -9.17761803f, 4.52124548f, 5.97263956f, -23.2782307f, -12.0042067f, -20.7295933f,
            -6.13898468f, -22.0351391f};
        static const float mismatch[] = {51, 49, 50, 52, 50, 49, 0.707106769f, 51, 48, 50, 51, 51,
            50, 50, 50, 49, 51, 51, 48, 48, 52, 51, 49, 52, 50, 50, 52, 48, 51, 51, 48, 51, 48, 50,
            49, 52, 51, 50, 49, 51, 48, 0.300000012f};
        static const float hole[] = {91.693222f, 34.3104744f, 92.0562668f, 32.3127899f, 91.7504959f,
            32.8035202f, 2, 93.1652603f, 34.381237f, 93.2057037f, 33.3761597f, 92.462059f,
            32.366539f, 92.5290756f, 33.0843735f, 92.0259781f, 32.873085f, 92.7330856f, 34.6570282f,
            93.371376f, 35.0016174f, 0.5f, 91.8618011f, 32.865921f, 91.9468842f, 32.624527f,
            0.300000012f, 41.3619881f, 66.056282f, 41.9080048f, 66.250061f, 41.3721085f,
            66.3975983f, 2, 42.3488541f, 66.2869568f, 41.9531822f, 66.0395279f, 0.300000012f,
            66.9760818f, 17.7032585f, 67.9453506f, 18.5303116f, 69.2113266f, 17.6746902f,
            0.300000012f, 68.3907394f, 18.0490303f, 68.2648621f, 16.9541054f, 0.300000012f};
        build(a, "MCKCZ", crossing);
        shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_EVEN_ODD);
        CHECK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE) == SHAPERESOLVER_INVALID_GEOMETRY);
        /* Vertices that rounding separates by about the tolerance. */
        build(a, "MQLQCZMQLQCZMQLQCZMQLQCZ", copies);
        OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
        CHECK(difference(a, b, -60, 120) < .002);
        shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_NONZERO);
        /* Skia reports an intersection between different points. */
        build(a, "MKCQLZMQCCKZ", mismatch);
        OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
        CHECK(difference(a, b, 48, 4) < .002);
        /* Skia fills a hole that is tiny relative to the shape. */
        build(a, "MKCQKKZMKKZMKKZ", hole);
        OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
        CHECK(!filled(a, 92.131, 32.8643) && !filled(b, 92.131, 32.8643));
    }
    /* Edge ends at the same point with different tolerances. If the larger one comes first,
       they can be separated. This failed with GCC's std::sort. */
    OK(shaperesolver_parseSVG(a, "M999925.7 1000095.8 V999930.4 a1000042.4 1000088.3 999932.8 0 1 "
                                 "1000052.9 1000029.6 M999986.7 1000068.3 v1000002.1 "
                                 "T999901.6 999968.3 61000038.1 999914.8 999968 999951.1 "
                                 "999995.3 1000058.8"));
    for (int i = 0; i < 2; i++) {
        shaperesolver_setFillRule(a, (shaperesolver_FillRule)i);
        OK(shaperesolver_resolve(b, a, SHAPERESOLVER_POSITIVE));
    }
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_NONZERO);
    /* A curve that folds back is refused in both directions. */
    OK(shaperesolver_parseSVG(a, "M50 50Q48 49 49 52L49 50 52 51 51 49Q50 48 51 49Z"));
    CHECK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE) == SHAPERESOLVER_INVALID_GEOMETRY);
    OK(shaperesolver_parseSVG(a, "M50 50L51 49Q50 48 51 49L52 51 49 50 49 52Q48 49 50 50Z"));
    CHECK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE) == SHAPERESOLVER_INVALID_GEOMETRY);
    /* Conics with an extreme weight are lines, along the control polygon or the chord. */
    for (int i = 0; i < 2; i++) {
        OK(shaperesolver_parseSVG(a, "M50 50H150V150H50Z M0 0"));
        OK(shaperesolver_conicTo(a, 100, 0, 100, 100, i ? 1e30f : 1e-30f));
        OK(shaperesolver_lineTo(a, 0, 100));
        OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
        CHECK(fabs(area(a) - (i ? 17500 : 13750)) < .01);
    }
    /* Redundant rings, disjoint roots, and repeated vertices. */
    OK(shaperesolver_parseSVG(a, "M0 0H10V10H0Z M2 2H8V8H2Z M20 0V10H30V0Z"));
    OK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE));
    CHECK(area(a) == 236);
    OK(shaperesolver_parseSVG(a, "M0 0L10 0 0 10 0 0 -10 0 0 -10Z"));
    OK(shaperesolver_resolve(a, a, SHAPERESOLVER_POSITIVE));
    CHECK(contours(a) == 2 && area(a) == 100);
    OK(shaperesolver_parseSVG(a, "M0 0H10V10H0Z M0 0H10V10H0Z"));
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_EVEN_ODD);
    OK(shaperesolver_resolve(c, a, SHAPERESOLVER_POSITIVE));
    CHECK(!contours(c));
    shaperesolver_setFillRule(a, SHAPERESOLVER_FILL_NONZERO);
    OK(shaperesolver_resolve(c, a, SHAPERESOLVER_POSITIVE));
    CHECK(contours(c) == 1 && area(c) == 100);
    OK(shaperesolver_parseSVG(a, "M0 0 Q50 100 100 0 Q50 -100 0 0Z"));
    OK(shaperesolver_orient(a, SHAPERESOLVER_POSITIVE));
    CHECK(shaperesolver_getPathData(a).points[1].y < 0);
    OK(shaperesolver_copy(b, a));
    CHECK(shaperesolver_getPathData(b).points != shaperesolver_getPathData(a).points);
    shaperesolver_clear(a);
    CHECK(!contours(a) && contours(b) == 1);
    CHECK(shaperesolver_parseSVG(a, "M1e309 0") == SHAPERESOLVER_PARSE_ERROR);
    CHECK(shaperesolver_parseSVG(a, "M3.5e38 0") == SHAPERESOLVER_PARSE_ERROR);
    /* Numbers are rounded through double. The first is halfway between floats. */
    OK(shaperesolver_parseSVG(a, "M16777217-1e-50\fL.1 12345678901234567890.5e-19"
                                 "A1 1 0 0 1 .1 1.2345678901234567890"));
    d = shaperesolver_getPathData(a);
    CHECK(d.verbCount == 3 && d.verbs[2] == SHAPERESOLVER_LINE);
    CHECK(d.points[0].x == 16777216.f && d.points[0].y == 0);
    CHECK(d.points[1].x == .1f && d.points[1].y == 1.23456789f);
    OK(shaperesolver_parseSVG(a, "M-0 1L-0 2l0-0"));
    d = shaperesolver_getPathData(a);
    CHECK(signbit(d.points[0].x) && signbit(d.points[1].x) && !signbit(d.points[2].x));
    CHECK(shaperesolver_parseSVG(a, "M0 0 A1 1 0 2 0 3 4") == SHAPERESOLVER_PARSE_ERROR);
    CHECK(shaperesolver_simplifyConics(c, a, 0) == SHAPERESOLVER_INVALID_ARGUMENT);
    shaperesolver_destroy(a);
    shaperesolver_destroy(b);
    shaperesolver_destroy(c);
    return 0;
}
