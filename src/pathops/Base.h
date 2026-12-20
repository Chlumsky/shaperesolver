#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cfloat>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <vector>
#include <memory>
#include <utility>
#include <type_traits>
#include "Sort.h"

namespace shaperesolver {
struct SkDLine;
struct SkDQuad;
struct SkDConic;
struct SkDCubic;
inline void sk_bzero(void *ptr, size_t n) {
    memset(ptr, 0, n);
}
inline double sk_ieee_double_divide(double x, double y) {
    return x / y;
}
#define FAIL_IF(cond)                                                                                  \
    do {                                                                                               \
        if (cond)                                                                                      \
            return false;                                                                              \
    } while (false)
#define FAIL_WITH_NULL_IF(cond)                                                                        \
    do {                                                                                               \
        if (cond)                                                                                      \
            return nullptr;                                                                            \
    } while (false)
#define SkAssertResult(expr) ((void)(expr))
#define SK_INIT_TO_AVOID_WARNING = 0

typedef float SkScalar;
const int SK_MaxS32 = INT_MAX, SK_MinS32 = -INT_MAX, SK_NaN32 = INT_MIN;
const float SK_ScalarInfinity = INFINITY, SK_ScalarMax = FLT_MAX, SK_ScalarNaN = NAN;
const double SK_DoublePI = 3.14159265358979323846;
inline float SkDoubleToScalar(double x) {
    return static_cast<float>(x);
}
inline float SkScalarAbs(float x) {
    return std::abs(x);
}
template <class T> inline bool SkToBool(T v) {
    return !!v;
}
template <class T> inline T SkTAbs(T v) {
    return std::abs(v);
}
template <class T> inline T SkTPin(T x, T a, T b) {
    return std::max(a, std::min(b, x));
}
template <class T> inline bool SkIsNaN(T v) {
    return std::isnan(v);
}
template <class T> inline bool SkIsFinite(T a, T b) {
    return std::isfinite(a) && std::isfinite(b);
}
template <class T> inline bool SkIsFinite(const T *p, size_t n) {
    for (size_t i = 0; i < n; ++i)
        if (!std::isfinite(p[i]))
            return false;
    return true;
}
inline int SkFloatAs2sCompliment(float f) {
    int bits;
    memcpy(&bits, &f, 4);
    return bits < 0 ? INT_MIN - bits : bits;
}
template <class T, size_t N> constexpr size_t arrayCount(const T (&)[N]) {
    return N;
}
template <class T, size_t N> constexpr size_t arrayCount(const std::array<T, N> &) {
    return N;
}

struct SkPoint {
    float fX, fY;
    float x() const { return fX; }
    float y() const { return fY; }
    void set(float x, float y) {
        fX = x;
        fY = y;
    }
    bool operator==(SkPoint b) const { return fX == b.fX && fY == b.fY; }
    bool operator!=(SkPoint b) const { return !(*this == b); }
    SkPoint operator-(SkPoint b) const { return {fX - b.fX, fY - b.fY}; }
    SkPoint operator+(SkPoint b) const { return {fX + b.fX, fY + b.fY}; }
    SkPoint operator*(float s) const { return {fX * s, fY * s}; }
    float dot(SkPoint b) const { return fX * b.fX + fY * b.fY; }
    float lengthSquared() const { return fX * fX + fY * fY; }
    static float CrossProduct(SkPoint a, SkPoint b) { return a.fX * b.fY - a.fY * b.fX; }
};
typedef SkPoint SkVector;
namespace SkPointPriv {
inline float DistanceToSqd(SkPoint a, SkPoint b) {
    return (a - b).lengthSquared();
}
} // namespace SkPointPriv
struct SkRect {
    float fLeft, fTop, fRight, fBottom;
    float left() const { return fLeft; }
    float top() const { return fTop; }
    float right() const { return fRight; }
    float bottom() const { return fBottom; }
    float width() const { return fRight - fLeft; }
    float height() const { return fBottom - fTop; }
    void setLTRB(float a, float b, float c, float d) {
        fLeft = a;
        fTop = b;
        fRight = c;
        fBottom = d;
    }
    void setBounds(const SkPoint *p) {
        setLTRB(std::min(p[0].fX, p[1].fX), std::min(p[0].fY, p[1].fY), std::max(p[0].fX, p[1].fX),
                std::max(p[0].fY, p[1].fY));
    }
    bool intersect(const SkRect &b) {
        setLTRB(std::max(left(), b.left()), std::max(top(), b.top()), std::min(right(), b.right()),
                std::min(bottom(), b.bottom()));
        return width() > 0 && height() > 0;
    }
};
struct SkConic {
    SkPoint fPts[3];
    float fW;
    SkConic() = default;
    SkConic(const SkPoint *p, float w) : fW(w) { std::copy(p, p + 3, fPts); }
    bool chopAt(float t, SkConic dst[2]) const;
};
enum class SkCubicType { kLoop, kSerpentine, kLocalCusp, kCuspAtInfinity, kQuadratic, kLineOrPoint };
SkCubicType SkClassifyCubic(const SkPoint *, double *, double *, double * = nullptr);
float SkFindQuadMaxCurvature(const SkPoint *);
int SkChopQuadAtMaxCurvature(const SkPoint *, SkPoint *);

// Graph nodes live for one operation. Only trivially destructible nodes are allocated.
class SkArenaAlloc {
    struct alignas(8) Block {
        Block *prev;
    };
    Block *last;
    char *next;
    size_t left;

  public:
    SkArenaAlloc(char *p = nullptr, size_t n = 0) : last(nullptr), next(p), left(n) {}
    SkArenaAlloc(const SkArenaAlloc &) = delete;
    SkArenaAlloc &operator=(const SkArenaAlloc &) = delete;
    ~SkArenaAlloc() {
        while (last) {
            Block *b = last;
            last = b->prev;
            ::operator delete(b);
        }
    }
    template <class T, size_t N> T *makeArrayDefault() {
        struct Points {
            T pts[N];
        };
        return make<Points>()->pts;
    }
    template <class T, class... Args> T *make(Args &&...args) {
        static_assert(std::is_trivially_destructible<T>::value, "arena node requires destructor");
        const size_t size = (sizeof(T) + 7) & ~size_t(7);
        static_assert(alignof(T) <= 8, "unsupported node alignment");
        if (left < size) {
            left = std::max(size, size_t(16384));
            Block *b = new (::operator new(sizeof(Block) + left)) Block{last};
            last = b;
            next = reinterpret_cast<char *>(b + 1);
        }
        char *p = next;
        next += size;
        left -= size;
        return new (p) T(std::forward<Args>(args)...);
    }
};
template <int N> class SkSTArenaAlloc : public SkArenaAlloc {
    alignas(8) char storage[N];

  public:
    SkSTArenaAlloc() : SkArenaAlloc(storage, N) {}
};
template <class T> class SkTDArray {
    std::vector<T> v;

  public:
    explicit SkTDArray(int n = 0) {
        if (n)
            v.reserve(n);
    }
    int size() const { return int(v.size()); }
    bool empty() const { return v.empty(); }
    T *begin() { return v.data(); }
    T *end() { return v.empty() ? v.data() : v.data() + v.size(); }
    const T *begin() const { return v.data(); }
    const T *end() const { return v.empty() ? v.data() : v.data() + v.size(); }
    T *data() { return v.data(); }
    const T *data() const { return v.data(); }
    T &operator[](int i) { return v[i]; }
    const T &operator[](int i) const { return v[i]; }
    T &back() { return v.back(); }
    const T &back() const { return v.back(); }
    T &push_back() { return *append(); }
    void push_back(const T &t) { v.push_back(t); }
    void pop_back() { v.pop_back(); }
    T *append() {
        v.emplace_back();
        return &v.back();
    }
    void append(int n, const T *p) { v.insert(v.end(), p, p + n); }
    void reserve_exact(int n) { v.reserve(n); }
    void reset() { v.clear(); }
};
template <int N, class T, bool B = false> using STArray = SkTDArray<T>;
template <class T> using TArray = SkTDArray<T>;

enum SkPathOp {
    kDifference_SkPathOp,
    kIntersect_SkPathOp,
    kUnion_SkPathOp,
    kXOR_SkPathOp,
    kReverseDifference_SkPathOp
};
enum class SkPathFillType { kWinding, kEvenOdd };
class SkPath {
  public:
    enum Verb { kMove_Verb, kLine_Verb, kQuad_Verb, kConic_Verb, kCubic_Verb, kClose_Verb, kDone_Verb };
    enum AddPathMode { kAppend_AddPathMode, kExtend_AddPathMode };
    std::vector<unsigned char> verbs;
    std::vector<SkPoint> pts;
    std::vector<float> weights;
    SkPathFillType fill;
    SkPath(SkPathFillType f = SkPathFillType::kWinding) : fill(f) {}
    bool isEmpty() const { return verbs.empty(); }
    bool isFinite() const;
    bool isRect(SkRect *) const;
    bool isConvex() const;
    SkPathFillType getFillType() const { return fill; }
    SkPath makeFillType(SkPathFillType f) {
        fill = f;
        return std::move(*this);
    }
    void moveTo(SkPoint a) {
        verbs.push_back(kMove_Verb);
        pts.push_back(a);
    }
    void lineTo(SkPoint a) {
        verbs.push_back(kLine_Verb);
        pts.push_back(a);
    }
    void quadTo(SkPoint a, SkPoint b) {
        verbs.push_back(kQuad_Verb);
        pts.push_back(a);
        pts.push_back(b);
    }
    void conicTo(SkPoint a, SkPoint b, float w) {
        if (w == 1)
            return quadTo(a, b);
        verbs.push_back(kConic_Verb);
        pts.push_back(a);
        pts.push_back(b);
        weights.push_back(w);
    }
    void cubicTo(SkPoint a, SkPoint b, SkPoint c) {
        verbs.push_back(kCubic_Verb);
        pts.push_back(a);
        pts.push_back(b);
        pts.push_back(c);
    }
    void close() { verbs.push_back(kClose_Verb); }
    void reset() {
        verbs.clear();
        pts.clear();
        weights.clear();
    }
    const SkPoint *getLastPt() const { return pts.empty() ? nullptr : &pts.back(); }
    const SkPath &snapshot() const { return *this; }
    SkPath detach() {
        SkPath p(fill);
        std::swap(*this, p);
        return p;
    }
    void addPath(const SkPath &, AddPathMode = kAppend_AddPathMode);
    static SkPath Rect(const SkRect &);
    struct Iter {
        const SkPath &path;
        size_t i, p, w;
        Verb fVerb;
        const SkPoint *fPoints;
        const float *weight;
        Iter(const SkPath &path, bool = false) : path(path), i(0), p(0), w(0) {}
        Iter *next() {
            if (i == path.verbs.size())
                return nullptr;
            fVerb = Verb(path.verbs[i++]);
            fPoints = &path.pts[fVerb == kMove_Verb ? p : p - 1];
            weight = fVerb == kConic_Verb ? &path.weights[w++] : nullptr;
            static const unsigned counts[] = {1, 1, 2, 2, 3, 0};
            p += counts[fVerb];
            return this;
        }
    };
};
typedef SkPath SkPathBuilder;
namespace SkPathPriv {
void ReverseAddPath(SkPath *, const SkPath &);
void ReversePathTo(SkPath *, const SkPath &);
} // namespace SkPathPriv
struct PathResult {
    bool ok;
    SkPath path;
    PathResult() : ok(false) {}
    PathResult(SkPath p) : ok(true), path(std::move(p)) {}
    explicit operator bool() const { return ok; }
    SkPath &operator*() { return path; }
};
PathResult Simplify(const SkPath &);
PathResult Op(const SkPath &, const SkPath &, SkPathOp);
} // namespace shaperesolver
