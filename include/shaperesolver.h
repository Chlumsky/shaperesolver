/* ShapeResolver C API. */
#ifndef SHAPERESOLVER_H
#define SHAPERESOLVER_H

#include <stddef.h>

#ifndef SHAPERESOLVER_API
#if defined(_WIN32) && defined(SHAPERESOLVER_EXPORTS)
#define SHAPERESOLVER_API __declspec(dllexport)
#elif defined(_WIN32) && defined(SHAPERESOLVER_IMPORTS)
#define SHAPERESOLVER_API __declspec(dllimport)
#elif defined(__GNUC__) && (defined(SHAPERESOLVER_EXPORTS) || defined(SHAPERESOLVER_IMPORTS))
#define SHAPERESOLVER_API __attribute__((visibility("default")))
#else
#define SHAPERESOLVER_API
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct shaperesolver_Shape shaperesolver_Shape;

typedef struct shaperesolver_Point {
    float x, y;
} shaperesolver_Point;

typedef enum shaperesolver_Result {
    SHAPERESOLVER_SUCCESS = 0,
    SHAPERESOLVER_INVALID_ARGUMENT,
    SHAPERESOLVER_INVALID_GEOMETRY,
    SHAPERESOLVER_PARSE_ERROR,
    SHAPERESOLVER_OPERATION_FAILED,
    SHAPERESOLVER_OUT_OF_MEMORY,
    SHAPERESOLVER_BUFFER_TOO_SMALL
} shaperesolver_Result;

typedef enum shaperesolver_FillRule {
    SHAPERESOLVER_FILL_NONZERO,
    SHAPERESOLVER_FILL_EVEN_ODD
} shaperesolver_FillRule;

/* Sign of the outer contour's signed area, integral(x dy - y dx) / 2.
   Positive is counterclockwise in Y-up and clockwise in Y-down. */
typedef enum shaperesolver_Orientation {
    SHAPERESOLVER_POSITIVE = 1,
    SHAPERESOLVER_NEGATIVE = -1
} shaperesolver_Orientation;

typedef enum shaperesolver_Operation {
    SHAPERESOLVER_UNION,
    SHAPERESOLVER_INTERSECTION,
    SHAPERESOLVER_DIFFERENCE,         /* A minus B */
    SHAPERESOLVER_REVERSE_DIFFERENCE, /* B minus A */
    SHAPERESOLVER_XOR
} shaperesolver_Operation;

/* Create an empty shape with the given fill rule. Returns NULL on failure.
   Clearing removes geometry and retains the fill rule. Copy includes it. */
SHAPERESOLVER_API shaperesolver_Shape *shaperesolver_create(shaperesolver_FillRule fillRule);
SHAPERESOLVER_API void shaperesolver_destroy(shaperesolver_Shape *shape);
SHAPERESOLVER_API void shaperesolver_clear(shaperesolver_Shape *shape);
SHAPERESOLVER_API shaperesolver_Result shaperesolver_copy(shaperesolver_Shape *dst,
                                                          const shaperesolver_Shape *src);
SHAPERESOLVER_API shaperesolver_FillRule shaperesolver_getFillRule(const shaperesolver_Shape *shape);
SHAPERESOLVER_API void shaperesolver_setFillRule(shaperesolver_Shape *shape,
                                                 shaperesolver_FillRule rule);

/* Absolute coordinates. Begin each contour with moveTo. All coordinates
   must be finite. Filled operations implicitly close open contours. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_moveTo(shaperesolver_Shape *shape,
                                                            float x, float y);
SHAPERESOLVER_API shaperesolver_Result shaperesolver_lineTo(shaperesolver_Shape *shape,
                                                            float x, float y);
SHAPERESOLVER_API shaperesolver_Result shaperesolver_quadTo(shaperesolver_Shape *shape,
                                                            float cx, float cy, float x, float y);
/* Rational quadratic with a finite, positive control point weight. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_conicTo(shaperesolver_Shape *shape,
                                                             float cx, float cy, float x, float y,
                                                             float weight);
SHAPERESOLVER_API shaperesolver_Result shaperesolver_cubicTo(shaperesolver_Shape *shape,
                                                             float cx1, float cy1, float cx2, float cy2,
                                                             float x, float y);
/* SVG endpoint arc parameters. Arcs are stored as conics or degenerate lines. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_arcTo(shaperesolver_Shape *shape,
                                                           float rx, float ry, float rotationDegrees,
                                                           int largeArc, int sweep, float x, float y);
SHAPERESOLVER_API shaperesolver_Result shaperesolver_close(shaperesolver_Shape *shape);

/* Walk verbs in order with independent point and weight indices starting
   at zero. MOVE sets both the contour start and current point. Each edge
   starts at the current point, consumes controls followed by its endpoint,
   then makes that endpoint current. Only CONIC consumes a weight. CLOSE
   connects back to the contour start and makes it current. Neither index
   resets between contours. */
typedef unsigned char shaperesolver_Verb;
enum {
    SHAPERESOLVER_MOVE,  /* 1 point */
    SHAPERESOLVER_LINE,  /* 1 point */
    SHAPERESOLVER_QUAD,  /* 2 points */
    SHAPERESOLVER_CONIC, /* 2 points and 1 weight */
    SHAPERESOLVER_CUBIC, /* 3 points */
    SHAPERESOLVER_CLOSE  /* no points */
};

typedef struct shaperesolver_PathData {
    const shaperesolver_Verb *verbs;
    size_t verbCount;
    const shaperesolver_Point *points;
    size_t pointCount;
    const float *weights;
    size_t weightCount;
} shaperesolver_PathData;

/* Borrowed arrays remain valid until the shape is modified or destroyed. */
SHAPERESOLVER_API shaperesolver_PathData shaperesolver_getPathData(const shaperesolver_Shape *shape);

/* Drawing segments include the starting point at points[0]. MOVE has one
   point. CLOSE has the current point and contour start, even if identical.
   Weight is 1 except for conics. The iterator borrows the same arrays. */
typedef struct shaperesolver_Segment {
    shaperesolver_Verb verb;
    shaperesolver_Point points[4];
    float weight;
} shaperesolver_Segment;

typedef struct shaperesolver_Iterator {
    shaperesolver_PathData data;
    size_t verbIndex, pointIndex, weightIndex;
    shaperesolver_Point start, current;
} shaperesolver_Iterator;

SHAPERESOLVER_API shaperesolver_Iterator shaperesolver_iterate(const shaperesolver_Shape *shape);
/* Returns 1 for a segment and 0 at the end. */
SHAPERESOLVER_API int shaperesolver_next(shaperesolver_Iterator *iterator,
                                         shaperesolver_Segment *segment);

/* Destination shapes must already exist and may alias any input.
   On failure, these operations leave the destination unchanged. */

/* Preserve the filled region under src's rule. Produce closed, noncrossing
   boundaries with alternating orientation by nesting depth and nonzero fill. */
SHAPERESOLVER_API shaperesolver_Result
shaperesolver_resolve(shaperesolver_Shape *dst, const shaperesolver_Shape *src,
                      shaperesolver_Orientation outerOrientation);

/* For simple, closed, noncrossing contours. Preserve the filled region and
   all contours, returning nonzero fill. For even-odd input, alternate signs
   by nesting depth. For nonzero input, reverse each outermost contour and
   all its descendants together if the outermost sign needs changing. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_orient(shaperesolver_Shape *shape,
                                                            shaperesolver_Orientation outerOrientation);

/* Evaluate each operand with its own rule. Output uses even-odd fill. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_op(shaperesolver_Shape *dst,
                                                        const shaperesolver_Shape *a,
                                                        const shaperesolver_Shape *b,
                                                        shaperesolver_Operation operation);

/* Approximate conics with ordinary quadratics, preserving other segments
   and the fill rule. Tolerance is the largest distance between the curves,
   finite and positive, in path units. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_simplifyConics(shaperesolver_Shape *dst,
                                                                    const shaperesolver_Shape *src,
                                                                    float tolerance);

/* Approximate cubic segments only, using the same tolerance convention. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_simplifyCubics(shaperesolver_Shape *dst,
                                                                    const shaperesolver_Shape *src,
                                                                    float tolerance);

/* Parse a NUL-terminated SVG d attribute. Retain the destination's fill rule. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_parseSVG(shaperesolver_Shape *dst,
                                                              const char *path);

/* Write SVG path data, approximating conics with the supplied tolerance.
   Pass NULL and zero to query the required byte count, including the NUL.
   On insufficient capacity, report the required size without partial output. */
SHAPERESOLVER_API shaperesolver_Result shaperesolver_writeSVG(const shaperesolver_Shape *shape,
                                                              float conicTolerance, char *buffer,
                                                              size_t capacity, size_t *required);

#ifdef __cplusplus
}
#endif

#endif
