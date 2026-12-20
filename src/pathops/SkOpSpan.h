/*
 * Copyright 2012 Google Inc.
 *
 * Use of this source code is governed by a BSD-style license that can be
 * found in the LICENSE file.
 */
#pragma once
#include "Base.h"
#include "SkPathOpsTypes.h"

namespace shaperesolver {
class SkOpAngle;
class SkOpCoincidence;
class SkOpContour;
class SkOpSegment;
class SkOpSpan;
class SkOpSpanBase;

// subset of op span used by terminal span (when t is equal to one)
class SkOpPtT {
  public:
    enum { kIsAlias = 1, kIsDuplicate = 1 };

    const SkOpPtT *active() const;

    void addOpp(SkOpPtT *opp, SkOpPtT *oppPrev) {
        SkOpPtT *oldNext = this->fNext;

        this->fNext = opp;

        oppPrev->fNext = oldNext;
    }

    bool alias() const;
    bool coincident() const { return fCoincident; }
    bool contains(const SkOpPtT *) const;
    bool contains(const SkOpSegment *, const SkPoint &) const;
    bool contains(const SkOpSegment *, double t) const;
    const SkOpPtT *contains(const SkOpSegment *) const;
    SkOpContour *contour() const;

    bool deleted() const { return fDeleted; }

    bool duplicate() const { return fDuplicatePt; }

    const SkOpPtT *find(const SkOpSegment *) const;
    SkOpGlobalState *globalState() const;
    void init(SkOpSpanBase *, double t, const SkPoint &, bool dup);

    void insert(SkOpPtT *span) {
        span->fNext = fNext;
        fNext = span;
    }

    const SkOpPtT *next() const { return fNext; }

    SkOpPtT *next() { return fNext; }

    bool onEnd() const;

    // returns nullptr if this is already in the opp ptT loop
    SkOpPtT *oppPrev(const SkOpPtT *opp) const {
        // find the fOpp ptr to opp
        SkOpPtT *oppPrev = opp->fNext;
        if (oppPrev == this) {
            return nullptr;
        }
        while (oppPrev->fNext != opp) {
            oppPrev = oppPrev->fNext;
            if (oppPrev == this) {
                return nullptr;
            }
        }
        return oppPrev;
    }

    static bool Overlaps(const SkOpPtT *s1, const SkOpPtT *e1, const SkOpPtT *s2, const SkOpPtT *e2,
                         const SkOpPtT **sOut, const SkOpPtT **eOut) {
        const SkOpPtT *start1 = s1->fT < e1->fT ? s1 : e1;
        const SkOpPtT *start2 = s2->fT < e2->fT ? s2 : e2;
        *sOut = between(s1->fT, start2->fT, e1->fT)   ? start2
                : between(s2->fT, start1->fT, e2->fT) ? start1
                                                      : nullptr;
        const SkOpPtT *end1 = s1->fT < e1->fT ? e1 : s1;
        const SkOpPtT *end2 = s2->fT < e2->fT ? e2 : s2;
        *eOut = between(s1->fT, end2->fT, e1->fT)   ? end2
                : between(s2->fT, end1->fT, e2->fT) ? end1
                                                    : nullptr;
        if (*sOut == *eOut) {
            return false;
        }

        return *sOut && *eOut;
    }

    bool ptAlreadySeen(const SkOpPtT *head) const;
    SkOpPtT *prev();

    const SkOpSegment *segment() const;
    SkOpSegment *segment();

    void setCoincident() const { fCoincident = true; }

    void setDeleted();

    void setSpan(const SkOpSpanBase *span) { fSpan = const_cast<SkOpSpanBase *>(span); }

    const SkOpSpanBase *span() const { return fSpan; }

    SkOpSpanBase *span() { return fSpan; }

    const SkOpPtT *starter(const SkOpPtT *end) const { return fT < end->fT ? this : end; }

    double fT;
    SkPoint fPt; // cache of point value at this t
  protected:
    // : Performance: +8.3%, +10.9% on pathops_simplify_rects respectively.
    SkOpSpanBase *fSpan; // contains winding data
    SkOpPtT *fNext;      // intersection on opposite curve or alias on this curve
    bool fDeleted;       // set if removed from span list
    bool fDuplicatePt;   // set if identical pt is somewhere in the next loop
    // below mutable since referrer is otherwise always const
    mutable bool fCoincident; // set if at some point a coincident span pointed here
};

class SkOpSpanBase {
  public:
    enum class Collapsed {
        kNo,
        kYes,
        kError,
    };

    bool addOpp(SkOpSpanBase *opp);

    void bumpSpanAdds() { ++fSpanAdds; }

    bool chased() const { return fChased; }

    void checkForCollapsedCoincidence();

    const SkOpSpanBase *coinEnd() const { return fCoinEnd; }

    Collapsed collapsed(double s, double e) const;
    bool contains(const SkOpSpanBase *) const;
    const SkOpPtT *contains(const SkOpSegment *) const;

    bool containsCoinEnd(const SkOpSpanBase *coin) const {
        const SkOpSpanBase *next = this;
        while ((next = next->fCoinEnd) != this) {
            if (next == coin) {
                return true;
            }
        }
        return false;
    }

    bool containsCoinEnd(const SkOpSegment *) const;
    SkOpContour *contour() const;

    SkOpGlobalState *globalState() const;

    bool deleted() const { return fPtT.deleted(); }

    bool final() const { return fPtT.fT == 1; }

    SkOpAngle *fromAngle() const { return fFromAngle; }

    void initBase(SkOpSegment *parent, SkOpSpan *prev, double t, const SkPoint &pt);

    void insertCoinEnd(SkOpSpanBase *coin) {
        if (containsCoinEnd(coin)) {
            return;
        }

        SkOpSpanBase *coinNext = coin->fCoinEnd;
        coin->fCoinEnd = this->fCoinEnd;
        this->fCoinEnd = coinNext;
    }

    void merge(SkOpSpan *span);
    bool mergeMatches(SkOpSpanBase *opp);

    const SkOpSpan *prev() const { return fPrev; }

    SkOpSpan *prev() { return fPrev; }

    const SkPoint &pt() const { return fPtT.fPt; }

    const SkOpPtT *ptT() const { return &fPtT; }

    SkOpPtT *ptT() { return &fPtT; }

    SkOpSegment *segment() const { return fSegment; }

    void setAligned() { fAligned = true; }

    void setChased(bool chased) { fChased = chased; }

    void setFromAngle(SkOpAngle *angle) { fFromAngle = angle; }

    void setPrev(SkOpSpan *prev) { fPrev = prev; }

    bool simple() const { return fPtT.next()->next() == &fPtT; }

    int spanAddsCount() const { return fSpanAdds; }

    const SkOpSpan *starter(const SkOpSpanBase *end) const {
        const SkOpSpanBase *result = t() < end->t() ? this : end;
        return result->upCast();
    }

    SkOpSpan *starter(SkOpSpanBase *end) {
        SkOpSpanBase *result = t() < end->t() ? this : end;
        return result->upCast();
    }

    SkOpSpan *starter(SkOpSpanBase **endPtr) {
        SkOpSpanBase *end = *endPtr;

        SkOpSpanBase *result;
        if (t() < end->t()) {
            result = this;
        } else {
            result = end;
            *endPtr = this;
        }
        return result->upCast();
    }

    int step(const SkOpSpanBase *end) const { return t() < end->t() ? 1 : -1; }

    double t() const { return fPtT.fT; }

    void unaligned() { fAligned = false; }

    SkOpSpan *upCast() { return (SkOpSpan *)this; }

    const SkOpSpan *upCast() const { return (const SkOpSpan *)this; }

    SkOpSpan *upCastable() { return final() ? nullptr : upCast(); }

    const SkOpSpan *upCastable() const { return final() ? nullptr : upCast(); }

  private:
    void alignInner();

  protected:                // no direct access to internals to avoid treating a span base as a span
    SkOpPtT fPtT;           // list of points and t values associated with the start of this span
                            // : Performance: +7.4%, +10.9%, +7.2%, +14.4% on pathops_simplify_rects
                            // respectively.
    SkOpSegment *fSegment;  // segment that contains this span
    SkOpSpanBase *fCoinEnd; // linked list of coincident spans that end here
                            // (may point to itself)
    SkOpAngle *fFromAngle;  // points to next angle from span start to end
    SkOpSpan *fPrev;        // previous intersection point
    int fSpanAdds;          // number of times intersections have been added to span
    bool fAligned;
    bool fChased; // set after span has been added to chase array
                  // number of pt/t pairs added

    // set when span was merged with another span
};

class SkOpSpan : public SkOpSpanBase {
  public:
    bool alreadyAdded() const {
        if (fAlreadyAdded) {
            return true;
        }
        return false;
    }

    bool clearCoincident() {
        if (fCoincident == this) {
            return false;
        }
        fCoincident = this;
        return true;
    }

    int computeWindSum();
    bool containsCoincidence(const SkOpSegment *) const;

    bool containsCoincidence(const SkOpSpan *coin) const {
        const SkOpSpan *next = this;
        while ((next = next->fCoincident) != this) {
            if (next == coin) {
                return true;
            }
        }
        return false;
    }

    bool done() const { return fDone; }

    void init(SkOpSegment *parent, SkOpSpan *prev, double t, const SkPoint &pt);
    bool insertCoincidence(const SkOpSegment *, bool flipped, bool ordered);

    void insertCoincidence(SkOpSpan *coin) {
        if (containsCoincidence(coin)) {
            return;
        }

        SkOpSpan *coinNext = coin->fCoincident;
        coin->fCoincident = this->fCoincident;
        this->fCoincident = coinNext;
    }

    bool isCanceled() const { return fWindValue == 0 && fOppValue == 0; }

    bool isCoincident() const { return fCoincident != this; }

    void markAdded() { fAlreadyAdded = true; }

    SkOpSpanBase *next() const { return fNext; }

    int oppSum() const { return fOppSum; }

    int oppValue() const { return fOppValue; }

    void release(const SkOpPtT *);

    SkOpPtT *setCoinStart(SkOpSpan *oldCoinStart, SkOpSegment *oppSegment);

    void setDone(bool done) { fDone = done; }

    void setNext(SkOpSpanBase *nextT) { fNext = nextT; }

    void setOppSum(int oppSum);

    void setOppValue(int oppValue) { fOppValue = oppValue; }

    void setToAngle(SkOpAngle *angle) { fToAngle = angle; }

    void setWindSum(int windSum);

    void setWindValue(int windValue) { fWindValue = windValue; }

    bool sortableTop(SkOpContour *);

    SkOpAngle *toAngle() const { return fToAngle; }

    int windSum() const { return fWindSum; }

    int windValue() const { return fWindValue; }

  private: // no direct access to internals to avoid treating a span base as a span
           // : Performance: +7.4%, +5.9%, +13.5% on pathops_simplify_rects respectively.
    SkOpSpan *fCoincident; // linked list of spans coincident with this one
                           // (may point to itself)
    SkOpAngle *fToAngle;   // points to next angle from span start to end
    SkOpSpanBase *fNext;   // next intersection point
    int fWindSum;          // accumulated from contours surrounding this one.
    int fOppSum;           // for binary operators: the opposite winding sum
    int fWindValue;        // 0 == canceled; 1 == normal; >1 == coincident
    int fOppValue;         // normally 0 -- when binary coincident edges combine, opp value goes here
    int fTopTTry;          // specifies direction and t value to try next
    bool fDone;            // if set, this span to next higher T has been processed
    bool fAlreadyAdded;
};
} // namespace shaperesolver
