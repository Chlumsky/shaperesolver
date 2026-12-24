# ShapeResolver

ShapeResolver resolves intersections and overlaps in filled 2D paths, orients
boundaries, and performs boolean operations. It is a C++ library
with a [C API](include/shaperesolver.h). It is based on Skia Path Ops.
Made with AI (GPT-6.3 Astra & Claude Opus 5.6).

## Building and using ShapeResolver

ShapeResolver requires a C++11 compiler and has no dependencies apart from the C++ standard library.

### Build the library

The CMake build requires CMake 3.15 or later. Tests are disabled by default.
Run these commands from the repository root.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

The default build produces a static library. Pass `-DBUILD_SHARED_LIBS=ON`
when configuring to build a shared library.

### Use as a CMake subproject

Clone the repository or add it as a Git submodule at `external/shaperesolver`.
Enable C++ in the parent project even if the application is written in C.

```cmake
project(MyApp LANGUAGES C CXX)
add_subdirectory(external/shaperesolver)
add_executable(my_app main.c)
target_link_libraries(my_app PRIVATE ShapeResolver::ShapeResolver)
```

Include `<shaperesolver.h>` in your application. The target supplies the
include directory and follows the parent project's `BUILD_SHARED_LIBS` setting.

### Build without CMake

Run `python tools/amalgamate.py` to generate a single translation unit.
Copy `shaperesolver.cpp`, `shaperesolver.h` and `LICENSE` from `build/single/`
into your project. Compile the implementation as C++ and link the C++ runtime.
If it becomes a shared library of its own, define `SHAPERESOLVER_EXPORTS` when
compiling it. Otherwise, a library that contains it doesn't export its functions.

## Resolve and inspect a path

This C99 program turns a crossed quadrilateral into two triangles. Each triangle
has positive signed area. The shared vertex is allowed.

```c
#include <shaperesolver.h>
#include <stdio.h>

int main(void) {
    shaperesolver_Shape *shape = shaperesolver_create(SHAPERESOLVER_FILL_NONZERO);
    if (!shape)
        return 1;
    shaperesolver_Result status = shaperesolver_parseSVG(shape, "M0 0 L10 10 0 10 10 0 Z");
    if (status == SHAPERESOLVER_SUCCESS)
        status = shaperesolver_resolve(shape, shape, SHAPERESOLVER_POSITIVE);
    if (status == SHAPERESOLVER_SUCCESS) {
        shaperesolver_Iterator it = shaperesolver_iterate(shape);
        shaperesolver_Segment edge;
        while (shaperesolver_next(&it, &edge)) {
            if (edge.verb == SHAPERESOLVER_MOVE)
                printf("Start at %g, %g\n", edge.points[0].x, edge.points[0].y);
            else if (edge.verb == SHAPERESOLVER_LINE || edge.verb == SHAPERESOLVER_CLOSE)
                printf("Line from %g, %g to %g, %g\n", edge.points[0].x, edge.points[0].y,
                       edge.points[1].x, edge.points[1].y);
        }
    }
    shaperesolver_destroy(shape);
    return status == SHAPERESOLVER_SUCCESS ? 0 : 1;
}
```

For drawing segments the iterator puts the start in `points[0]`, followed by
controls and the endpoint. A quadratic or conic ends at `points[2]` and a cubic
at `points[3]`. A close includes the return to the start, which can have zero
length. A move has only one point. Only conics have a weight other than one.

## Build a shape and read the packed arrays

The shape itself is the builder. Start each contour with `moveTo`. Coordinates
are absolute, finite floats. The following functions assume the header above
and a valid, empty shape.

```c
static shaperesolver_Result build(shaperesolver_Shape *shape) {
    shaperesolver_Result r = shaperesolver_moveTo(shape, 0, 0);
    if (!r) r = shaperesolver_lineTo(shape, 100, 0);
    if (!r) r = shaperesolver_quadTo(shape, 150, 50, 100, 100);
    if (!r) r = shaperesolver_conicTo(shape, 50, 150, 0, 100, .75f);
    if (!r) r = shaperesolver_close(shape);
    return r;
}
```

`shaperesolver_getPathData` borrows three contiguous arrays without copying.
Read verbs in order. Keep **independent point and weight indices** across all
contours. Each edge begins at the previous endpoint. A move sets both the
current point and contour start. A close returns to that start.

| Verb | Points consumed in order | Weights | Indices in the example |
| --- | --- | --- | --- |
| MOVE | Start | 0 | points[0] |
| LINE | End | 0 | points[1] |
| QUAD | Control, end | 0 | points[2..3] |
| CONIC | Control, end | 1 | points[4..5], weights[0] |
| CUBIC | Control 1, control 2, end | 0 | Absent |
| CLOSE | None | 0 | None |

The example has five verbs, six points and one weight. Here is a complete
reader for any shape. The output uses `K` as a diagnostic label for conics.

```c
static void print_path(const shaperesolver_Shape *shape) {
    shaperesolver_PathData d = shaperesolver_getPathData(shape);
    size_t p = 0, w = 0;
    for (size_t i = 0; i < d.verbCount; ++i) {
        shaperesolver_Verb v = d.verbs[i];
        size_t n = 0;
        switch (v) {
            case SHAPERESOLVER_MOVE:
            case SHAPERESOLVER_LINE:  n = 1; break;
            case SHAPERESOLVER_QUAD:
            case SHAPERESOLVER_CONIC: n = 2; break;
            case SHAPERESOLVER_CUBIC: n = 3; break;
            case SHAPERESOLVER_CLOSE: break;
        }
        putchar("MLQKCZ"[v]);
        for (size_t j = 0; j < n; ++j) {
            shaperesolver_Point point = d.points[p++];
            printf(" (%g, %g)", point.x, point.y);
        }
        if (v == SHAPERESOLVER_CONIC)
            printf(" weight=%g", d.weights[w++]);
        putchar('\n');
    }
}
```

Both the iterator and the arrays borrow the shape's storage. Obtain a fresh
view after any modification. Destroying the shape invalidates all views.

## Geometry and fill rules

| Function | Input | Result |
| --- | --- | --- |
| `shaperesolver_resolve(dst, src, sign)` | Filled region under the source rule | Closed, oriented boundaries with nonzero fill |
| `shaperesolver_orient(shape, sign)` | Simple, closed, noncrossing contours | Same contours and filled region with nonzero fill |
| `shaperesolver_op(dst, a, b, operation)` | Each operand uses its own rule | Raw Path Ops result with even-odd fill |
| `shaperesolver_simplifyConics(dst, src, tolerance)` | Rational quadratics | Ordinary quadratic approximations, same fill rule |
| `shaperesolver_simplifyCubics(dst, src, tolerance)` | Cubic curves | Ordinary quadratic approximations, same fill rule |

Positive area means counterclockwise in Y-up coordinates and clockwise in
Y-down coordinates. Negative means the reverse. The sign specifies outer
boundaries. Holes have the opposite sign.

For even-odd input, `orient` alternates signs by nesting depth. For nonzero
input it reverses an outer contour together with all its descendants when
needed. Two nested positive contours therefore remain filled through the
center. Use `resolve` to remove redundant internal contours or split crossings.
Resolve and boolean operations treat open contours as implicitly closed.

The operations are union, intersection, difference (A minus B), reverse
difference (B minus A), and XOR. Boolean results receive no extra orientation
or cleanup. For example, to subtract a cutter and then regularize the result:

```c
static shaperesolver_Result cut(shaperesolver_Shape *shape,
                                 const shaperesolver_Shape *cutter) {
    shaperesolver_Result r = shaperesolver_op(shape, shape, cutter, SHAPERESOLVER_DIFFERENCE);
    return r ? r : shaperesolver_resolve(shape, shape, SHAPERESOLVER_POSITIVE);
}
```

Raw operations can fail or return a wrong region, see [below](#numerical-behavior-and-tests).
A union doesn't need them. Resolve each shape with the same orientation, append
the resulting contours to one shape, and resolve that with nonzero fill. With
thousands of overlapping edges, it can be faster to merge shapes of similar size
in several steps.

Destinations must already exist and may alias inputs. Geometry operations,
copy and SVG parsing commit only on success. Clear retains the current fill
rule. Copy includes it. Independent shapes can be processed concurrently.

## SVG and approximations

The parser accepts SVG `d` data, including relative and shorthand commands.
It retains the destination fill rule. SVG stores that rule outside the path
data. Elliptical arcs use SVG endpoint parameters with rotation in degrees.
They are stored as rational quadratic segments. A conic weight must be
finite and positive. Weight one is stored as a quadratic.

The writer emits absolute commands and approximates conics with quadratics.
The positive, finite tolerance is the largest distance between the curves in path
units. It is also used by the explicit approximation functions. These subdivide
adaptively and can fail when float rounding or the recursion limit prevents the
requested accuracy.

```c
#include <stdlib.h>

static char *to_svg(const shaperesolver_Shape *shape) {
    size_t bytes;
    if (shaperesolver_writeSVG(shape, .01f, NULL, 0, &bytes))
        return NULL;
    char *text = (char *)malloc(bytes);
    if (text && shaperesolver_writeSVG(shape, .01f, text, bytes, &bytes)) {
        free(text);
        return NULL;
    }
    return text; /* Caller frees the string. */
}
```

## Numerical behavior and tests

The private Path Ops port uses float geometry, double intersection math,
and Skia's comparison thresholds. Avoid fast-math. Tiny or near-coincident
features can be merged by these thresholds, which are partly absolute. They suit
coordinates between about ten and ten thousand. Raw boolean operations match
Skia and share this limitation: with smaller coordinates, such as normalized
ones between 0 and 1, or with small shapes far from the origin, the result can
fill a different region without an error. Scale and move the operands first.
For a few inputs, Skia never returns. The port reports an error instead.

Resolve and orient work at any scale and position. Details narrower than about
four steps between floats at that position can disappear. Resolve also compares
the filled region of its result with the input. If Path Ops fails or returns a
different region, resolve builds the outline without it. In rare cases, it can
still return an error, or lose or fill a tiny area, less than a hundredth of the
size of the shape across. Check the result before using a destination.

Edges that touch at a point, or that change sides by no more than the rounding of
their coordinates, do not count as crossing. Contours that cross at a common
vertex or share a part of an edge do, and so do curves that fold back onto
themselves. Orient uses the same check so that it accepts resolved shapes. It
also accepts repeated points and contours that are only a point, and keeps them.

Exceptions and RTTI can be disabled. With exceptions enabled, allocation
failures caught at the API boundary report `SHAPERESOLVER_OUT_OF_MEMORY`.
When exceptions are disabled, standard library allocation failure can
terminate the process.

Run the standalone C API tests, including exact expected outputs for
all five boolean operations, and a short run of the stress test described
below, with no external checkout.

```sh
cmake -S . -B build/test -DSHAPERESOLVER_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/test --config Release
ctest --test-dir build/test -C Release -V
```

For live comparisons, enable `SHAPERESOLVER_PARITY` with a C++20 compiler.
The default reference location is a sibling directory named `../skia-simplify`.
To use a different checkout, set `SHAPERESOLVER_SKIA_DIR` to its root
(the directory containing its CMakeLists.txt). The reference used for the
regression tests was extracted from Skia's `chrome/m160` branch.

```sh
cmake -S . -B build/parity -DSHAPERESOLVER_PARITY=ON -DSHAPERESOLVER_SKIA_DIR=/path/to/skia-simplify -DCMAKE_BUILD_TYPE=Release
cmake --build build/parity --config Release
ctest --test-dir build/parity -C Release -V
```

The optional target builds the external reference only for tests.
It compares private simplification and five boolean operations
against Skia, including success, fill, verb order, float bits and weights.
It also checks the public boolean calls and samples filled regions before
and after resolution. Rectangles, near-collinear slivers, extreme conic weights
and endpoint arcs have their own comparisons. The optional argument to
`sr-parity` sets the number of generated input pairs of each kind. Timings are
illustrative and depend on compiler, hardware, and workload. The raw comparison
excludes SVG text and the additional resolver work.

### Stress test

`sr-stress` is built with `SHAPERESOLVER_TESTS`. It generates difficult shapes
of 16 kinds, such as strokes, near copies, partly shared edges and extreme
scales, and compares filled regions with its own calculation. It uses nothing but
the public API and doesn't need Skia, so it can also judge another algorithm.

```sh
sr-stress -n 5000               # 5000 shapes of each kind
sr-stress -n 5000 -s 1000000    # Different shapes
sr-stress -k gears -s 123 -n 1 -p  # Print one shape as API calls
```

It fails if `resolve` returns an error or changes the region, if `orient`
refuses or changes a resolved shape, if `orient` changes the region or depends
on how the same outline is written, or if a call takes over a minute. Results of
raw boolean operations are only counted, because errors shared with Skia
are expected there. Add `-k` with one kind to list them.

Large runs still find a few failures in 100,000 generated shapes, almost all
of them near copies.

Both `sr-stress` and `sr-parity` can also use real outlines from fonts and SVG files.
Collect them with a script, which requires the fontTools Python package for fonts.

```sh
python tools/extract_paths.py build/outlines.txt /path/to/fonts drawing.svg
sr-stress build/outlines.txt      # Original, scaled, rotated, overlapped...
sr-parity 0 build/outlines.txt    # Same output as Skia, including SVG parsing
```

The algorithm sources under `src/pathops` are adapted from Google Skia.
Original notices are retained. See [LICENSE](LICENSE) for Skia's BSD terms.
