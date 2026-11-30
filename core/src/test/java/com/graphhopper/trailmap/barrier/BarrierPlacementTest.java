package com.graphhopper.trailmap.barrier;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;

/**
 * W37: W1 / W2 share 25 m along the barrier's own roads (BarrierRouter.place, outerLimit, share). Leg metres, one
 * barrier at 100 unless said otherwise.
 */
class BarrierPlacementTest {
    static final double E = 1e-9;

    static double[] crossing(double barrier, double back, boolean backJ, double fwd, boolean fwdJ, double prev, double next) {
        double w1 = BarrierRouter.place(barrier, back, backJ, -1), w2 = BarrierRouter.place(barrier, fwd, fwdJ, +1);
        return BarrierRouter.share(w1, w2, BarrierRouter.outerLimit(w1, back, backJ, (prev + barrier) / 2, -1),
                BarrierRouter.outerLimit(w2, fwd, fwdJ, (barrier + next) / 2, +1));
    }

    static final double NO = Double.NEGATIVE_INFINITY, NONE = Double.POSITIVE_INFINITY;

    @Test
    void bothSidesFree() {
        assertArrayEquals(new double[]{87.5, 112.5}, crossing(100, 0, false, 300, false, NO, NONE), E);
    }

    @Test
    void driveway_streetJunctionClose_otherSideTakesTheRest() {
        // junction 3 m before the gate: W1 stops 2 m before it (1 m from the gate), W2 goes 24 m in
        assertArrayEquals(new double[]{99, 124}, crossing(100, 97, true, 300, false, NO, NONE), E);
        // the same behind the gate: W1 takes the rest
        assertArrayEquals(new double[]{76, 101}, crossing(100, 0, false, 103, true, NO, NONE), E);
    }

    @Test
    void bothSidesJunctions_nothingPastAJunction() {
        // junctions 3 m before and 8 m after: W1 at 99, W2 2 m before its junction at 106; never past either
        assertArrayEquals(new double[]{99, 106}, crossing(100, 97, true, 108, true, NO, NONE), E);
        // the other side has some room only: W2 moves out to 2 m before its junction
        assertArrayEquals(new double[]{99, 113}, crossing(100, 97, true, 115, true, NO, NONE), E);
    }

    @Test
    void junctionCloserThan2m_halfWay_noRoom() {
        // junction 1.2 m before: W1 half way (0.6 m), W2 takes the rest
        assertArrayEquals(new double[]{99.4, 124.4}, crossing(100, 98.8, true, 300, false, NO, NONE), E);
    }

    @Test
    void routePointCloser_isTheLimit() {
        // junction 3 m before; the leg ends 20 m after the gate: W2 is the route point
        assertArrayEquals(new double[]{99, 120}, crossing(100, 97, true, 120, false, NO, NONE), E);
    }

    @Test
    void neighbouringCrossing_halfWayCap() {
        // junction 3 m before; the next barrier 30 m after (no junction between): W2 stops half way, at 115
        assertArrayEquals(new double[]{99, 115}, crossing(100, 97, true, 300, false, NO, 130), E);
        // a junction beyond half way to the neighbour does not count; half way does
        assertArrayEquals(new double[]{99, 115}, crossing(100, 97, true, 120, true, NO, 130), E);
        // previous barrier 30 m before, junction 3 m after: W1 stops half way, at 85
        assertArrayEquals(new double[]{85, 101}, crossing(100, 0, false, 103, true, 70, NONE), E);
    }

    @Test
    void evenPoint_outOfTheJunctionBand() {
        java.util.List<Double> j = java.util.Arrays.asList(88.0);
        // W1 even at 87.5, a junction at 88 nearer the barrier (100): 2 m past it, at 86
        org.junit.jupiter.api.Assertions.assertEquals(86, BarrierRouter.outOfJunctionBand(87.5, 100, -1, j), E);
        // a junction at 87 beyond the even point 87.5: 2 m before it, at 89 (stays on the barrier's own road)
        org.junit.jupiter.api.Assertions.assertEquals(89, BarrierRouter.outOfJunctionBand(87.5, 100, -1, java.util.Arrays.asList(87.0)), E);
        // W2 side, junction at 111 nearer the barrier: 2 m past it, at 113
        org.junit.jupiter.api.Assertions.assertEquals(113, BarrierRouter.outOfJunctionBand(112.5, 100, +1, java.util.Arrays.asList(111.0)), E);
        // no junction near: unchanged
        org.junit.jupiter.api.Assertions.assertEquals(112.5, BarrierRouter.outOfJunctionBand(112.5, 100, +1, java.util.Arrays.asList(105.0)), E);
        org.junit.jupiter.api.Assertions.assertTrue(BarrierRouter.junctionBetween(java.util.Arrays.asList(97.0), 87.5, 100));
        org.junit.jupiter.api.Assertions.assertFalse(BarrierRouter.junctionBetween(java.util.Arrays.asList(85.0), 87.5, 100));
    }

    @Test
    void groupAlready25m_unchanged() {
        double w1 = BarrierRouter.place(100, 97, true, -1), w2 = BarrierRouter.place(125, 300, false, +1);
        assertArrayEquals(new double[]{99, 137.5}, BarrierRouter.share(w1, w2, 97, 300), E);
    }
}
