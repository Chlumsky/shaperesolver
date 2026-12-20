/*
 * Copyright 2013 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#pragma once
#include "Base.h"
#include "SkOpSpan.h"
#include "SkPathOpsTypes.h"

namespace shaperesolver {
class SkOpAngle;
class SkOpContour;
class SkOpSegment;

template <typename T> class SkTDArray;

class SkCoincidentSpans {
  public:
    const SkOpPtT *coinPtTEnd() const;
    const SkOpPtT *coinPtTStart() const;

    // These return non-const pointers so that, as copies, they can be added
    // to a new span pair
    SkOpPtT *coinPtTEndWritable() const { return const_cast<SkOpPtT *>(fCoinPtTEnd); }
    SkOpPtT *coinPtTStartWritable() const { return const_cast<SkOpPtT *>(fCoinPtTStart); }

    bool collapsed(const SkOpPtT *) const;
    bool contains(const SkOpPtT *s, const SkOpPtT *e) const;
    void correctEnds();
    void correctOneEnd(const SkOpPtT *(SkCoincidentSpans::*getEnd)() const,
                       void (SkCoincidentSpans::*setEnd)(const SkOpPtT *ptT));

    bool expand();
    bool extend(const SkOpPtT *coinPtTStart, const SkOpPtT *coinPtTEnd, const SkOpPtT *oppPtTStart,
                const SkOpPtT *oppPtTEnd);
    bool flipped() const { return fOppPtTStart->fT > fOppPtTEnd->fT; }

    void init() { sk_bzero(this, sizeof(*this)); }

    SkCoincidentSpans *next() { return fNext; }
    const SkCoincidentSpans *next() const { return fNext; }
    SkCoincidentSpans **nextPtr() { return &fNext; }
    const SkOpPtT *oppPtTStart() const;
    const SkOpPtT *oppPtTEnd() const;
    // These return non-const pointers so that, as copies, they can be added
    // to a new span pair
    SkOpPtT *oppPtTStartWritable() const { return const_cast<SkOpPtT *>(fOppPtTStart); }
    SkOpPtT *oppPtTEndWritable() const { return const_cast<SkOpPtT *>(fOppPtTEnd); }
    bool ordered(bool *result) const;

    void set(SkCoincidentSpans *next, const SkOpPtT *coinPtTStart, const SkOpPtT *coinPtTEnd,
             const SkOpPtT *oppPtTStart, const SkOpPtT *oppPtTEnd);

    void setCoinPtTEnd(const SkOpPtT *ptT) {
        fCoinPtTEnd = ptT;
        ptT->setCoincident();
    }

    void setCoinPtTStart(const SkOpPtT *ptT) {
        fCoinPtTStart = ptT;
        ptT->setCoincident();
    }

    void setEnds(const SkOpPtT *coinPtTEnd, const SkOpPtT *oppPtTEnd) {
        this->setCoinPtTEnd(coinPtTEnd);
        this->setOppPtTEnd(oppPtTEnd);
    }

    void setOppPtTEnd(const SkOpPtT *ptT) {
        fOppPtTEnd = ptT;
        ptT->setCoincident();
    }

    void setOppPtTStart(const SkOpPtT *ptT) {
        fOppPtTStart = ptT;
        ptT->setCoincident();
    }

    void setStarts(const SkOpPtT *coinPtTStart, const SkOpPtT *oppPtTStart) {
        this->setCoinPtTStart(coinPtTStart);
        this->setOppPtTStart(oppPtTStart);
    }

    void setNext(SkCoincidentSpans *next) { fNext = next; }

  private:
    SkCoincidentSpans *fNext;
    const SkOpPtT *fCoinPtTStart;
    const SkOpPtT *fCoinPtTEnd;
    const SkOpPtT *fOppPtTStart;
    const SkOpPtT *fOppPtTEnd;
};

class SkOpCoincidence {
  public:
    SkOpCoincidence(SkOpGlobalState *globalState)
        : fHead(nullptr), fTop(nullptr), fGlobalState(globalState), fContinue(false),
          fSpanDeleted(false), fPtAllocated(false), fCoinExtended(false), fSpanMerged(false) {
        globalState->setCoincidence(this);
    }

    void add(SkOpPtT *coinPtTStart, SkOpPtT *coinPtTEnd, SkOpPtT *oppPtTStart, SkOpPtT *oppPtTEnd);
    bool addEndMovedSpans();
    bool addExpanded();
    bool addMissing(bool *added);
    bool apply();
    bool contains(const SkOpPtT *coinPtTStart, const SkOpPtT *coinPtTEnd, const SkOpPtT *oppPtTStart,
                  const SkOpPtT *oppPtTEnd) const;
    void correctEnds();

    bool expand();
    bool extend(const SkOpPtT *coinPtTStart, const SkOpPtT *coinPtTEnd, const SkOpPtT *oppPtTStart,
                const SkOpPtT *oppPtTEnd);
    bool findOverlaps(SkOpCoincidence *) const;
    void fixUp(SkOpPtT *deleted, const SkOpPtT *kept);

    SkOpGlobalState *globalState() { return fGlobalState; }

    const SkOpGlobalState *globalState() const { return fGlobalState; }

    bool isEmpty() const { return !fHead && !fTop; }

    bool mark();
    void markCollapsed(SkOpPtT *);

    static bool Ordered(const SkOpPtT *coinPtTStart, const SkOpPtT *oppPtTStart) {
        return Ordered(coinPtTStart->segment(), oppPtTStart->segment());
    }

    static bool Ordered(const SkOpSegment *coin, const SkOpSegment *opp);
    void release(const SkOpSegment *);
    void releaseDeleted();

  private:
    void add(const SkOpPtT *coinPtTStart, const SkOpPtT *coinPtTEnd, const SkOpPtT *oppPtTStart,
             const SkOpPtT *oppPtTEnd) {
        this->add(const_cast<SkOpPtT *>(coinPtTStart), const_cast<SkOpPtT *>(coinPtTEnd),
                  const_cast<SkOpPtT *>(oppPtTStart), const_cast<SkOpPtT *>(oppPtTEnd));
    }

    bool addEndMovedSpans(const SkOpSpan *base, const SkOpSpanBase *testSpan);
    bool addEndMovedSpans(const SkOpPtT *ptT);

    bool addIfMissing(const SkOpPtT *over1s, const SkOpPtT *over2s, double tStart, double tEnd,
                      SkOpSegment *coinSeg, SkOpSegment *oppSeg, bool *added);
    bool addOrOverlap(SkOpSegment *coinSeg, SkOpSegment *oppSeg, double coinTs, double coinTe,
                      double oppTs, double oppTe, bool *added);
    bool addOverlap(const SkOpSegment *seg1, const SkOpSegment *seg1o, const SkOpSegment *seg2,
                    const SkOpSegment *seg2o, const SkOpPtT *overS, const SkOpPtT *overE);
    bool checkOverlap(SkCoincidentSpans *check, const SkOpSegment *coinSeg, const SkOpSegment *oppSeg,
                      double coinTs, double coinTe, double oppTs, double oppTe,
                      SkTDArray<SkCoincidentSpans *> *overlaps) const;
    bool contains(const SkOpSegment *seg, const SkOpSegment *opp, double oppT) const;
    bool contains(const SkCoincidentSpans *coin, const SkOpSegment *seg, const SkOpSegment *opp,
                  double oppT) const;
    void fixUp(SkCoincidentSpans **headPtr, SkOpPtT *deleted, const SkOpPtT *kept);
    void markCollapsed(SkCoincidentSpans **headPtr, SkOpPtT *test);
    bool overlap(const SkOpPtT *coinStart1, const SkOpPtT *coinEnd1, const SkOpPtT *coinStart2,
                 const SkOpPtT *coinEnd2, double *overS, double *overE) const;
    bool release(SkCoincidentSpans **headPtr, SkCoincidentSpans *);
    void release(SkCoincidentSpans **headPtr, const SkOpSegment *);
    void releaseDeleted(SkCoincidentSpans **headPtr);
    void restoreHead();
    // return coinPtT->segment()->t mapped from overS->fT <= t <= overE->fT
    static double TRange(const SkOpPtT *overS, double t, const SkOpSegment *coinPtT);

    SkCoincidentSpans *fHead;
    SkCoincidentSpans *fTop;
    SkOpGlobalState *fGlobalState;
    bool fContinue;
    bool fSpanDeleted;
    bool fPtAllocated;
    bool fCoinExtended;
    bool fSpanMerged;
};
} // namespace shaperesolver
