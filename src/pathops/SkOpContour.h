/*
 * Copyright 2013 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#pragma once
#include "Base.h"
#include "SkOpSegment.h"
#include "SkOpSpan.h"
#include "SkPathOpsBounds.h"
#include "SkPathOpsTypes.h"

namespace shaperesolver {
class SkOpAngle;
class SkOpCoincidence;
class SkPathWriter;
enum class SkOpRayDir;
struct SkOpRayHit;

class SkOpContour {
  public:
    SkOpContour() { reset(); }

    bool operator<(const SkOpContour &rh) const {
        return fBounds.fTop == rh.fBounds.fTop ? fBounds.fLeft < rh.fBounds.fLeft
                                               : fBounds.fTop < rh.fBounds.fTop;
    }

    void addConic(SkPoint pts[3], SkScalar weight) { appendSegment().addConic(pts, weight, this); }

    void addCubic(SkPoint pts[4]) { appendSegment().addCubic(pts, this); }

    SkOpSegment *addLine(SkPoint pts[2]) { return appendSegment().addLine(pts, this); }

    void addQuad(SkPoint pts[3]) { appendSegment().addQuad(pts, this); }

    SkOpSegment &appendSegment() {
        SkOpSegment *result = fCount++ ? this->globalState()->allocator()->make<SkOpSegment>() : &fHead;
        result->setPrev(fTail);
        if (fTail) {
            fTail->setNext(result);
        }
        fTail = result;
        return *result;
    }

    const SkPathOpsBounds &bounds() const { return fBounds; }

    void calcAngles() {
        SkOpSegment *segment = &fHead;
        do {
            segment->calcAngles();
        } while ((segment = segment->next()));
    }

    void complete() { setBounds(); }

    int count() const { return fCount; }

    SkOpGlobalState *globalState() const { return fState; }

    bool done() const { return fDone; }

    const SkPoint &end() const { return fTail->pts()[SkPathOpsVerbToPoints(fTail->verb())]; }

    SkOpSpan *findSortableTop(SkOpContour *);

    SkOpSegment *first() { return &fHead; }

    const SkOpSegment *first() const { return &fHead; }

    void indentDump() const {}

    void init(SkOpGlobalState *globalState, bool operand, bool isXor) {
        fState = globalState;
        fOperand = operand;
        fXor = isXor;
    }

    int isCcw() const { return fCcw; }

    bool isXor() const { return fXor; }

    void joinSegments() {
        SkOpSegment *segment = &fHead;
        SkOpSegment *next;
        do {
            next = segment->next();
            segment->joinEnds(next ? next : &fHead);
        } while ((segment = next));
    }

    void markAllDone() {
        SkOpSegment *segment = &fHead;
        do {
            segment->markAllDone();
        } while ((segment = segment->next()));
    }

    bool missingCoincidence() {
        SkOpSegment *segment = &fHead;
        bool result = false;
        do {
            if (segment->missingCoincidence()) {
                result = true;
            }
            segment = segment->next();
        } while (segment);
        return result;
    }

    bool moveMultiples() {
        SkOpSegment *segment = &fHead;
        do {
            if (!segment->moveMultiples()) {
                return false;
            }
        } while ((segment = segment->next()));
        return true;
    }

    bool moveNearby() {
        SkOpSegment *segment = &fHead;
        do {
            if (!segment->moveNearby()) {
                return false;
            }
        } while ((segment = segment->next()));
        return true;
    }

    SkOpContour *next() { return fNext; }

    const SkOpContour *next() const { return fNext; }

    bool operand() const { return fOperand; }

    bool oppXor() const { return fOppXor; }

    void outdentDump() const {}

    void rayCheck(const SkOpRayHit &base, SkOpRayDir dir, SkOpRayHit **hits, SkArenaAlloc *);

    void reset() {
        fTail = nullptr;
        fNext = nullptr;
        fCount = 0;
        fDone = false;
        fCcw = -1;
        fReverse = false;
    }

    void resetReverse() {
        SkOpContour *next = this;
        do {
            if (!next->count()) {
                continue;
            }
            next->fCcw = -1;
            next->fReverse = false;
        } while ((next = next->next()));
    }

    bool reversed() const { return fReverse; }

    void setBounds() {
        const SkOpSegment *segment = &fHead;
        fBounds = segment->bounds();
        while ((segment = segment->next())) {
            fBounds.add(segment->bounds());
        }
    }

    void setCcw(int ccw) { fCcw = ccw; }

    void setGlobalState(SkOpGlobalState *state) { fState = state; }

    void setNext(SkOpContour *contour) {
        //
        fNext = contour;
    }

    void setOperand(bool isOp) { fOperand = isOp; }

    void setOppXor(bool isOppXor) { fOppXor = isOppXor; }

    void setReverse() { fReverse = true; }

    void setXor(bool isXor) { fXor = isXor; }

    bool sortAngles() {
        SkOpSegment *segment = &fHead;
        do {
            FAIL_IF(!segment->sortAngles());
        } while ((segment = segment->next()));
        return true;
    }

    const SkPoint &start() const { return fHead.pts()[0]; }

    void toPartialBackward(SkPathWriter *path) const {
        const SkOpSegment *segment = fTail;
        do {
            SkAssertResult(segment->addCurveTo(segment->tail(), segment->head(), path));
        } while ((segment = segment->prev()));
    }

    void toPartialForward(SkPathWriter *path) const {
        const SkOpSegment *segment = &fHead;
        do {
            SkAssertResult(segment->addCurveTo(segment->head(), segment->tail(), path));
        } while ((segment = segment->next()));
    }

    void toReversePath(SkPathWriter *path) const;
    void toPath(SkPathWriter *path) const;
    SkOpSpan *undoneSpan();

  protected:
    SkOpGlobalState *fState;
    SkOpSegment fHead;
    SkOpSegment *fTail;
    SkOpContour *fNext;
    SkPathOpsBounds fBounds;
    int fCcw;
    int fCount;
    int fFirstSorted;
    bool fDone;    // set by find top segment
    bool fOperand; // true for the second argument to a binary operator
    bool fReverse; // true if contour should be reverse written to path (used only by fix winding)
    bool fXor;     // set if original path had even-odd fill
    bool fOppXor;  // set if opposite path had even-odd fill
};

class SkOpContourHead : public SkOpContour {
  public:
    SkOpContour *appendContour() {
        SkOpContour *contour = this->globalState()->allocator()->make<SkOpContourHead>();
        contour->setNext(nullptr);
        SkOpContour *prev = this;
        SkOpContour *next;
        while ((next = prev->next())) {
            prev = next;
        }
        prev->setNext(contour);
        return contour;
    }

    void joinAllSegments() {
        SkOpContour *next = this;
        do {
            if (!next->count()) {
                continue;
            }
            next->joinSegments();
        } while ((next = next->next()));
    }

    void remove(SkOpContour *contour) {
        if (contour == this) {
            return;
        }

        SkOpContour *prev = this;
        SkOpContour *next;
        while ((next = prev->next()) != contour) {
            prev = next;
        }

        prev->setNext(nullptr);
    }
};

class SkOpContourBuilder {
  public:
    SkOpContourBuilder(SkOpContour *contour) : fContour(contour), fLastIsLine(false) {}

    void addConic(SkPoint pts[3], SkScalar weight);
    void addCubic(SkPoint pts[4]);
    void addCurve(SkPath::Verb verb, const SkPoint pts[4], SkScalar weight = 1);
    void addLine(const SkPoint pts[2]);
    void addQuad(SkPoint pts[3]);
    void flush();
    SkOpContour *contour() { return fContour; }
    void setContour(SkOpContour *contour) {
        flush();
        fContour = contour;
    }

  protected:
    SkOpContour *fContour;
    SkPoint fLastLine[2];
    bool fLastIsLine;
};
} // namespace shaperesolver
