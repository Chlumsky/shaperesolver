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
    CHECK(shaperesolver_parseSVG(a, "M0 0 A1 1 0 2 0 3 4") == SHAPERESOLVER_PARSE_ERROR);
    CHECK(shaperesolver_simplifyConics(c, a, 0) == SHAPERESOLVER_INVALID_ARGUMENT);
    shaperesolver_destroy(a);
    shaperesolver_destroy(b);
    shaperesolver_destroy(c);
    return 0;
}
