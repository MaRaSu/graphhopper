package com.graphhopper.trailmap.analysis.gravel.prune;

import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The V2 anchoring fix (docs/gravel_segments_anchoring_logic_fix_fable.md §9.1).
 *
 * <p>Every fixture uses a "main grid": a road block far above the floor, standing in for the national
 * road network. Everything else hangs off it. The floor is 10 km, τ = 2 km and the access threshold
 * 3 km unless a test says otherwise.</p>
 *
 * <p>NOTE: verdict arrays are indexed by the analysis edge id, which equals the insertion order.
 * {@link Fx} hands that id back from every add, so tests never count edges by hand.</p>
 */
class GravelNetworkFilterV2Test {

    private static final double FLOOR = 10_000;
    private static final double TAU = 2_000;
    private static final double ACCESS = 3_000;
    private static final double TRUNK = 15_000;
    private static final double RATIO = 2.5;

    // ------------------------------------------------------------------ fixture helpers

    /** Builder wrapper that keeps analysis-edge id == insertion index and hands the id back. */
    private static final class Fx {
        private final AnalysisGraph.Builder b = new AnalysisGraph.Builder();
        private int next = 0;

        int road(int from, int to, double len) {
            return road(from, to, len, next);
        }

        int road(int from, int to, double len, int wayId) {
            b.addEdge(next, from, to, EdgeRole.ANCHOR, len, wayId, null, null, 0, true);
            return next++;
        }

        int gravel(int from, int to, double len) {
            return gravel(from, to, len, next);
        }

        int gravel(int from, int to, double len, int wayId) {
            b.addEdge(next, from, to, EdgeRole.TARGET, len, wayId, null, null, 0, false);
            return next++;
        }

        AnalysisGraph build() {
            return b.build();
        }
    }

    /**
     * The national road network: a 15 km road triangle on nodes 10/11/12 — one biconnected block,
     * far above any floor used here, so its vertices are always grid junctions.
     */
    private static void mainGrid(Fx f) {
        f.road(10, 11, 5000);
        f.road(11, 12, 5000);
        f.road(12, 10, 5000);
    }

    private static GravelNetworkFilter.Verdict v2(AnalysisGraph g, double tau, double floor) {
        return v2(g, tau, floor, ACCESS);
    }

    private static GravelNetworkFilter.Verdict v2(AnalysisGraph g, double tau, double floor, double access) {
        return new GravelNetworkFilterV2(g, tau, floor, access, TRUNK, RATIO).analyze();
    }

    private static GravelNetworkFilter.Verdict legacy(AnalysisGraph g, double tau, double gridFloor) {
        return new GravelNetworkFilter(g, tau, gridFloor).analyze();
    }

    private static boolean kept(GravelNetworkFilter.Verdict v, int e) {
        return v.keptA[e] || v.keptB[e];
    }

    // ------------------------------------------------------------------ 1-3: the grid floor

    /**
     * 1. The case, variant A, below τ: the 1.8 km ring at the end of the 2 km access road is not a real
     * network, so it anchors nothing and the 400 m chord W across it is dropped. Legacy keeps W —
     * that is the defect this fix exists for, and it is pinned here.
     */
    @Test
    void pendantRoadRingDoesNotAnchor() {
        Fx f = new Fx();
        mainGrid(f);
        f.road(10, 20, 2000);            // A: access road J(=10) → P(=20)
        f.road(20, 21, 350);             // R1: P → X
        f.road(21, 22, 350);             // R1: X → Q
        f.road(20, 23, 350);             // R2: P → Y
        f.road(23, 22, 350);             // R2: Y → Q
        int w = f.gravel(21, 23, 400);   // W: the chord X → Y
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR);
        assertFalse(v.keptA[w], "the 1400 m ring is below the floor: it is not grid, so W is not through");
        assertFalse(kept(v, w), "400 m of gravel on loops is below τ: W is not an island either");

        assertTrue(legacy(g, TAU, 3000).keptA[w],
                "pins the legacy defect: the ring's component is the whole country, so W was 'through'");
    }

    /** 2. The same ring attached directly at a grid junction, with no access road between. */
    @Test
    void ringAtSingleJunctionDoesNotAnchor() {
        Fx f = new Fx();
        mainGrid(f);
        f.road(10, 21, 350);             // ring hangs straight off the grid junction 10
        f.road(21, 22, 350);
        f.road(10, 23, 350);
        f.road(23, 22, 350);
        int w = f.gravel(21, 23, 400);
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR);
        assertFalse(kept(v, w), "a sub-floor ring sharing one vertex with the grid is its own block");
    }

    /** 3. The same shape once the ring is itself a real network: it anchors, and W is a through-route. */
    @Test
    void ringClearingFloorAnchors() {
        Fx f = new Fx();
        mainGrid(f);
        f.road(10, 20, 2000);
        f.road(20, 21, 3000);
        f.road(21, 22, 3000);
        f.road(20, 23, 3000);
        f.road(23, 22, 3000);            // ring = 12 km ≥ floor
        int w = f.gravel(21, 23, 400);
        AnalysisGraph g = f.build();

        assertTrue(v2(g, TAU, FLOOR).keptA[w], "12 km ring ≥ 10 km floor: it is a real network, W is through");
        assertFalse(kept(v2(g, TAU, 20_000), w), "floor above the ring: it stops anchoring again");
    }

    // ------------------------------------------------------------------ 4-5: what stays grid

    /** 4. A roundabout on the road between two qualifying blocks is grid, though it is tiny itself. */
    @Test
    void subFloorBlockBetweenTwoQualifyingBlocksIsGrid() {
        Fx f = new Fx();
        mainGrid(f);                                  // block 1, at 10/11/12
        f.road(11, 30, 800);                          // road out to a roundabout
        int rb1 = f.road(30, 31, 30);                 // roundabout 30-31-32 (90 m, far below the floor)
        f.road(31, 32, 30);
        f.road(32, 30, 30);
        f.road(31, 40, 800);                          // on to the second qualifying block
        f.road(40, 41, 5000);
        f.road(41, 42, 5000);
        f.road(42, 40, 5000);
        int through = f.gravel(30, 31, 500);          // gravel between two roundabout vertices
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR);
        assertTrue(v.gridEdge[rb1], "a sub-floor block BETWEEN two qualifying blocks is grid");
        assertTrue(v.keptA[through], "so gravel across it is a through-route");
    }

    /**
     * 5. A stub leading to a sub-floor ring is no road grid of its own; the roads still CARRY: gravel that leaves the
     * grid, crosses the ring and returns to the grid elsewhere is a through-route. b5 (rule (c), A86 "roads do count"):
     * the stub, the ring and the two gravel edges lie in one road+gravel biconnected block with the 15 km grid
     * triangle, which is ≥ the floor, so the stub and the ring are grid by (c). Without the gravel (a plain stub and
     * ring) they are not grid.
     */
    @Test
    void stubToSubFloorRingIsNotGrid() {
        Fx f = new Fx();
        mainGrid(f);
        int stub = f.road(11, 30, 500);
        int ring = f.road(30, 31, 300);
        f.road(31, 32, 300);
        f.road(32, 30, 300);
        int in = f.gravel(11, 31, 400);               // grid → ring
        int out = f.gravel(32, 12, 400);              // ring → grid, elsewhere
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR);
        assertEquals("c", v.v2.gridWhy[stub], "the stub is grid only by rule (c)");
        assertEquals("c", v.v2.gridWhy[ring], "the 900 m ring is grid only by rule (c)");
        assertTrue(v.keptA[in] && v.keptA[out], "roads carry: the gravel still runs grid → grid");

        Fx p = new Fx();
        mainGrid(p);
        int pStub = p.road(11, 30, 500);
        int pRing = p.road(30, 31, 300);
        p.road(31, 32, 300);
        p.road(32, 30, 300);
        GravelNetworkFilter.Verdict pv = v2(p.build(), TAU, FLOOR);
        assertFalse(pv.gridEdge[pStub], "a plain stub is not grid");
        assertFalse(pv.gridEdge[pRing], "a plain 900 m ring is not grid");
    }

    // ------------------------------------------------------------------ 6: Step 1, road carriers

    /** 6. A standalone gravel loop may close through non-grid roads; only the gravel counts toward τ. */
    @Test
    void islandLoopMayCloseThroughNonGridRoad() {
        AnalysisGraph big = ringWithGravelArc(2500);
        assertTrue(v2(big, TAU, FLOOR).keptB[LAST], "2500 m of gravel on a loop closed by roads ≥ τ");

        AnalysisGraph small = ringWithGravelArc(1500);
        assertFalse(kept(v2(small, TAU, FLOOR), LAST), "1500 m < τ: dropped");

        // The same arc between two vertices of the real grid is case A, exactly as before.
        Fx f = new Fx();
        mainGrid(f);
        int arc = f.gravel(10, 11, 1500);
        AnalysisGraph onGrid = f.build();
        assertTrue(v2(onGrid, TAU, FLOOR).keptA[arc], "between two grid junctions: through, unchanged");
    }

    /** Index of the gravel arc built by {@link #ringWithGravelArc}. */
    private static final int LAST = 8;

    private static AnalysisGraph ringWithGravelArc(double arcLen) {
        Fx f = new Fx();
        mainGrid(f);                       // 0,1,2
        f.road(11, 30, 500);               // 3: stub to the pendant ring
        f.road(30, 31, 300);               // 4..7: the 1200 m ring 30-31-32-33
        f.road(31, 32, 300);
        f.road(32, 33, 300);
        f.road(33, 30, 300);
        f.gravel(31, 33, arcLen);          // 8: gravel arc across the ring
        return f.build();
    }

    // ------------------------------------------------------------------ 7: the case, all four cells

    /**
     * 7. The four combinations of the case at floor 10 km (spec §1): variant A below and above →
     * nothing; variant B below → nothing; variant B above → A, R1, R2, W as island.
     */
    @Test
    void fourCaseAcceptance() {
        assertCase(false, 700, 400.0, false);    // variant A, below τ
        assertCase(false, 1500, 400.0, false);   // variant A, above τ  (only W is gravel: still 400 m)
        assertCase(true, 700, 1800.0, false);    // variant B, below τ
        assertCase(true, 1500, 3400.0, true);    // variant B, above τ  → the whole cluster is an island
    }

    /**
     * @param tagged   variant B: A/R1/R2 are gravel too (variant A: they are plain roads)
     * @param arcLen   length of each of the two ring arcs R1, R2
     * @param expCore  the cluster's gravel (b5 has no "standalone core": unused since the port, kept for the table)
     * @param expKept  whether the cluster is emitted at all
     */
    private static void assertCase(boolean tagged, double arcLen, double expCore, boolean expKept) {
        Fx f = new Fx();
        mainGrid(f);
        int a = tagged ? f.gravel(10, 20, 2000) : f.road(10, 20, 2000);
        int r1a = tagged ? f.gravel(20, 21, arcLen / 2) : f.road(20, 21, arcLen / 2);
        int r1b = tagged ? f.gravel(21, 22, arcLen / 2) : f.road(21, 22, arcLen / 2);
        int r2a = tagged ? f.gravel(20, 23, arcLen / 2) : f.road(20, 23, arcLen / 2);
        int r2b = tagged ? f.gravel(23, 22, arcLen / 2) : f.road(23, 22, arcLen / 2);
        int w = f.gravel(21, 23, 400);
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR);
        String tag = (tagged ? "B" : "A") + "/" + (int) (2 * arcLen + 400);

        // Nothing in the cluster is ever a through-route: the ring is one sub-floor block.
        for (int e : new int[]{a, r1a, r1b, r2a, r2b, w})
            assertFalse(v.keptA[e], tag + ": no cluster edge is 'through'");

        assertEquals(expKept, kept(v, w), tag + ": W emitted?");
        if (tagged)
            for (int e : new int[]{a, r1a, r1b, r2a, r2b})
                assertEquals(expKept, kept(v, e), tag + ": the rest of the cluster follows W");
        if (expKept)
            for (int e : new int[]{a, r1a, r1b, r2a, r2b, w})
                assertTrue(v.keptB[e], tag + ": emitted as island, never as through");
    }

    /**
     * 7b. Variant A's output is contained in variant B's, in both sizes (spec §9.1 no. 7). The two
     * variants are the same topology added in the same order, so edge ids line up one to one.
     */
    @Test
    void variantAOutputIsSubsetOfVariantB() {
        for (double arc : new double[]{700, 1500}) {
            AnalysisGraph ga = caseGraph(false, arc);
            AnalysisGraph gb = caseGraph(true, arc);
            GravelNetworkFilter.Verdict va = v2(ga, TAU, FLOOR);
            GravelNetworkFilter.Verdict vb = v2(gb, TAU, FLOOR);
            for (int e = 0; e < ga.edgeCount(); e++)
                if (kept(va, e))
                    assertTrue(kept(vb, e), "edge " + e + " kept in variant A but not in B (arc " + arc + ")");
        }
    }

    private static AnalysisGraph caseGraph(boolean tagged, double arcLen) {
        Fx f = new Fx();
        mainGrid(f);
        if (tagged) {
            f.gravel(10, 20, 2000);
            f.gravel(20, 21, arcLen / 2);
            f.gravel(21, 22, arcLen / 2);
            f.gravel(20, 23, arcLen / 2);
            f.gravel(23, 22, arcLen / 2);
        } else {
            f.road(10, 20, 2000);
            f.road(20, 21, arcLen / 2);
            f.road(21, 22, arcLen / 2);
            f.road(20, 23, arcLen / 2);
            f.road(23, 22, arcLen / 2);
        }
        f.gravel(21, 23, 400);
        return f.build();
    }

    // 8 (W54 refactor guard "floor 0 + toggles off = legacy") removed with the port to b5: b5 has no toggles and its
    // destinations replace legacy case B, so it does not reduce to legacy at floor 0 (owner 2026-11-30, b5 replaces V2).

    /** Loops, stubs, a single-junction ring, through gravel, an island and a dead-end spur. */
    private static AnalysisGraph mixedGraph() {
        Fx f = new Fx();
        mainGrid(f);
        f.road(11, 30, 500);                 // stub
        f.road(30, 31, 300);                 // pendant ring
        f.road(31, 32, 300);
        f.road(32, 30, 300);
        f.road(12, 40, 400);                 // second stub, dead
        f.gravel(10, 50, 600);               // through gravel 10 → 50 → 11
        f.gravel(50, 11, 600);
        f.gravel(11, 60, 300);               // dead-end gravel spur
        f.gravel(31, 70, 1200);              // island: lollipop off the pendant ring
        f.gravel(70, 71, 1200);
        f.gravel(71, 31, 1200);
        f.gravel(40, 80, 900);               // gravel loop off the dead stub
        f.gravel(80, 81, 900);
        f.gravel(81, 40, 900);
        return f.build();
    }

    // ------------------------------------------------------------------ 9: metamorphic properties

    /** 9a. Subdividing an edge changes no verdict (verdicts compared per OSM way). */
    @Test
    void subdividingAnEdgeChangesNoVerdict() {
        Fx plain = new Fx();
        mainGrid(plain);
        plain.road(11, 30, 500, 500);
        plain.road(30, 31, 300, 501);
        plain.road(31, 32, 300, 501);
        plain.road(32, 30, 300, 501);
        plain.gravel(31, 32, 2500, 600);      // an island closing through the non-grid ring
        AnalysisGraph a = plain.build();

        Fx split = new Fx();
        mainGrid(split);
        split.road(11, 30, 500, 500);
        split.road(30, 31, 300, 501);
        split.road(31, 32, 300, 501);
        split.road(32, 30, 300, 501);
        split.gravel(31, 90, 1250, 600);      // the same way, cut in two at a new node
        split.gravel(90, 32, 1250, 600);
        AnalysisGraph b = split.build();

        assertEquals(keptWays(a, v2(a, TAU, FLOOR)), keptWays(b, v2(b, TAU, FLOOR)),
                "subdividing a way must not change any verdict");
    }

    /** 9b. Raising τ never adds an edge. */
    @Test
    void raisingTauNeverAdds() {
        AnalysisGraph g = mixedGraph();
        GravelNetworkFilter.Verdict low = v2(g, 1000, FLOOR);
        GravelNetworkFilter.Verdict high = v2(g, 5000, FLOOR);
        for (int e = 0; e < g.edgeCount(); e++)
            if (kept(high, e)) assertTrue(kept(low, e), "edge " + e + " appeared when τ rose");
    }

    /** 9c. Adding a dead-end tail changes no other edge. */
    @Test
    void addingDeadEndTailChangesNothingElse() {
        AnalysisGraph plain = mixedGraph();
        GravelNetworkFilter.Verdict before = v2(plain, TAU, FLOOR);

        Fx f = new Fx();
        mainGrid(f);
        f.road(11, 30, 500);
        f.road(30, 31, 300);
        f.road(31, 32, 300);
        f.road(32, 30, 300);
        f.road(12, 40, 400);
        f.gravel(10, 50, 600);
        f.gravel(50, 11, 600);
        f.gravel(11, 60, 300);
        f.gravel(31, 70, 1200);
        f.gravel(70, 71, 1200);
        f.gravel(71, 31, 1200);
        f.gravel(40, 80, 900);
        f.gravel(80, 81, 900);
        f.gravel(81, 40, 900);
        f.gravel(71, 99, 700);              // the new tail, appended last
        AnalysisGraph tailed = f.build();
        GravelNetworkFilter.Verdict after = v2(tailed, TAU, FLOOR);

        for (int e = 0; e < plain.edgeCount(); e++)
            assertEquals(kept(before, e), kept(after, e), "edge " + e + " changed when a tail was added");
    }

    /** 9d. Retagging one non-critical road edge of a large block to gravel changes nothing else. */
    @Test
    void retaggingNonCriticalRoadEdgeChangesNothingElse() {
        Fx plain = new Fx();
        bigBlockWithChord(plain, false);
        AnalysisGraph a = plain.build();
        GravelNetworkFilter.Verdict before = v2(a, TAU, FLOOR);

        Fx retagged = new Fx();
        int changed = bigBlockWithChord(retagged, true);
        AnalysisGraph b = retagged.build();
        GravelNetworkFilter.Verdict after = v2(b, TAU, FLOOR);

        for (int e = 0; e < a.edgeCount(); e++) {
            if (e == changed) continue;
            assertEquals(kept(before, e), kept(after, e), "edge " + e + " changed with the retag");
        }
    }

    /**
     * The main grid with a second carriageway on one leg (so that leg is NOT critical to the block),
     * a through gravel chord, and a pendant sub-floor ring carrying an island. Optionally the second
     * carriageway is tagged gravel instead of road — the retag under test.
     */
    private static int bigBlockWithChord(Fx f, boolean retagOne) {
        mainGrid(f);                                                            // 0..2, 15 km block
        int target = retagOne ? f.gravel(10, 11, 5000) : f.road(10, 11, 5000);  // 3: second carriageway
        f.gravel(10, 12, 500);                                                  // 4: through chord
        f.road(11, 30, 500);                                                    // 5: stub
        f.road(30, 31, 300);                                                    // 6..8: pendant ring
        f.road(31, 32, 300);
        f.road(32, 30, 300);
        f.gravel(31, 40, 1200);                                                 // 9..11: island lollipop
        f.gravel(40, 41, 1200);
        f.gravel(41, 31, 1200);
        return target;
    }

    private static java.util.Set<Integer> keptWays(AnalysisGraph g, GravelNetworkFilter.Verdict v) {
        java.util.Set<Integer> out = new java.util.TreeSet<>();
        for (int e = 0; e < g.edgeCount(); e++) if (kept(v, e)) out.add(g.osmWayId(e));
        return out;
    }

    // ------------------------------------------------------------------ 10-12: Step 3, access

    /** 10. An access stick to a road stub that leads to the grid is kept; to a road fragment it is not. */
    @Test
    void accessStickViaRoadStubKept() {
        AnalysisGraph attached = islandWithStick(true);
        GravelNetworkFilter.Verdict v = v2(attached, TAU, FLOOR);
        assertTrue(v.keptB[STICK], "the stub's component holds 15 km of road on loops: a real place");

        AnalysisGraph isolated = islandWithStick(false);
        assertFalse(kept(v2(isolated, TAU, FLOOR), STICK), "an isolated road fragment is no exit");
    }

    private static final int STICK = 8;

    /** Gravel loop (3 × 1000 m) + a 100 m stick to a road stub, itself attached to the grid or not. */
    private static AnalysisGraph islandWithStick(boolean attachedToGrid) {
        Fx f = new Fx();
        mainGrid(f);                                   // 0,1,2
        f.road(attachedToGrid ? 11 : 90, 30, 500);     // 3: the stub (90 is a node of nothing else)
        f.gravel(40, 41, 1000);                        // 4,5,6: the island loop
        f.gravel(41, 42, 1000);
        f.gravel(42, 40, 1000);
        f.gravel(40, 43, 200);                         // 7: an inner dead-end tail, must stay dropped
        f.gravel(41, 30, 100);                         // 8: STICK — island → road stub end
        return f.build();
    }

    /** 11. Step 3 cannot let a chord anchor itself past τ (astra counterexample 3). */
    @Test
    void accessCannotBypassTau() {
        Fx f = new Fx();
        mainGrid(f);
        f.road(10, 20, 2000);
        f.road(20, 21, 350);
        f.road(21, 22, 350);
        f.road(20, 23, 350);
        f.road(23, 22, 350);
        int w = f.gravel(21, 23, 400);
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR, ACCESS);
        assertTrue(v.v2.exitVertex[21] && v.v2.exitVertex[23],
                "both ends of W are road-reachable exits — the leak this test guards against");
        assertFalse(kept(v, w), "but W's own cluster has no qualifying core, so no exit anchors it");
    }

    /**
     * 12. Two gravel stretches on the same pendant ring: L (2500 m) and W (400 m). W54 judged them as separate gravel
     * clusters and dropped W. b5 (A74): the ring roads, L, its stick and W are one 2-edge-connected piece of the
     * carrier, and its longest closed gravel trail (L, ring road, W, ring road: 2900 m) is ≥ τ, so the whole piece is
     * one destination and W is kept with it.
     */
    @Test
    void siblingClusterDoesNotLendAnchors() {
        Fx f = new Fx();
        mainGrid(f);
        f.road(11, 30, 500);                 // 3: stub to a pendant, sub-floor ring 30..34
        f.road(30, 31, 400);                 // 4..8: the 2000 m ring
        f.road(31, 32, 400);
        f.road(32, 33, 400);
        f.road(33, 34, 400);
        f.road(34, 30, 400);
        int l1 = f.gravel(30, 35, 1250);     // 9,10: L — 2500 m of gravel across the ring, via node 35
        int l2 = f.gravel(35, 32, 1250);
        int lStick = f.gravel(35, 33, 150);  // 11: L's access stick, landing on the ring at 33
        // W — a 400 m chord on the far side of the ring. It must touch NO vertex of L's gravel, or it
        // would join L's cluster and be kept as a gravel bridge between two exits inside it (§4.4).
        int w = f.gravel(31, 34, 400);       // 12: W — a SEPARATE gravel cluster
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR);
        assertTrue(v.keptB[l1] && v.keptB[l2], "L's own gravel on loops is 2500 m ≥ τ");
        assertTrue(v.keptB[lStick], "the stick lies in the destination piece");
        assertEquals(v.v2.pieceOfEdge[l1], v.v2.pieceOfEdge[w], "W is in L's piece");
        assertEquals("DEST", v.v2.mech[w], "so W is kept as part of the destination");
        assertTrue(v.keptB[w]);
    }

    /** 12b. Inside a qualifying cluster, a pendant that reaches neither core nor exit is still dropped. */
    @Test
    void pendantOffTheCoreIsStillDropped() {
        Fx f = new Fx();
        mainGrid(f);
        f.road(11, 30, 500);
        f.road(30, 31, 400);
        f.road(31, 32, 400);
        f.road(32, 33, 400);
        f.road(33, 30, 400);
        int l = f.gravel(30, 32, 2500);      // the qualifying core, closing through the ring roads
        int pendant = f.gravel(32, 45, 150); // hangs off the core and ends nowhere
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR);
        assertTrue(v.keptB[l], "core kept");
        assertFalse(kept(v, pendant), "a tail is a tail: dropped");
    }

    // 13 (W54 "toggles off reproduce legacy case B") removed with the port: b5 has no toggles (see 8).

    // ------------------------------------------------------------------ 14, 17, 18: what is an exit

    /**
     * 14. An isolated 6 km road ring is not grid at a 10 km floor. W54 kept the gravel loop hanging off it and its
     * access stick. b5 rule 5 (A86 item 2, judge v5.2 C1): a unit with no grid (no road block ≥ floor, no trunk ≥ 15
     * km, no road+gravel block ≥ floor) keeps nothing, so loop and stick are dropped as GRIDLESS, at 6 km and 2 km
     * alike. The ring's vertices are still exit vertices at 6 km (≥ 3 km of road on loops) and not at 2 km.
     */
    @Test
    void isolatedRoadRingAccessKept() {
        AnalysisGraph big = isolatedRing(6000, 0);
        GravelNetworkFilter.Verdict v = v2(big, TAU, FLOOR);
        assertFalse(v.gridEdge[3], "the 6 km ring is below the 10 km floor: not grid");
        assertFalse(v.v2.unitHasGrid[v.v2.unitOf[30]], "nothing on this unit is grid");
        assertFalse(kept(v, ISLAND_LOOP) || kept(v, ISLAND_STICK), "a gridless unit keeps nothing");
        // the loop's piece has a closed trail ≥ τ but is no destination: rule 5 at the piece (GravelNetworkFilterV2
        // candidate(): a destination needs grid on every unit of its vertices)
        assertEquals("NO_TRAIL_OR_SIDE", v.v2.mech[ISLAND_LOOP]);
        double[] row = v.v2.pieces.stream().filter(r -> (int) r[0] == v.v2.pieceOfEdge[ISLAND_LOOP]).findFirst()
                .orElseThrow();
        assertTrue(row[3] >= TAU && row[5] == 0, "trail ≥ τ, not a destination");
        assertTrue(v.v2.exitVertex[31], "6 km of road on loops ≥ 3 km: an exit vertex");

        AnalysisGraph small = isolatedRing(2000, 0);
        GravelNetworkFilter.Verdict w = v2(small, TAU, FLOOR);
        assertFalse(kept(w, ISLAND_LOOP) || kept(w, ISLAND_STICK), "a gridless unit keeps nothing");
        assertFalse(w.v2.exitVertex[31], "2 km of road on loops < 3 km: no exit");
    }

    /**
     * 17. Only road ON LOOPS counts toward an exit. A dead-end spur cannot turn a fragment into an exit; a second
     * ring sharing a vertex can. (W54 asserted it through the stick's verdict; on these gridless units b5 keeps
     * nothing (rule 5), so the exit definition is asserted on the exit vertices directly.)
     */
    @Test
    void roadSpurDoesNotCreateExit() {
        GravelNetworkFilter.Verdict spurred = v2(isolatedRing(2000, 1001), TAU, FLOOR);
        assertFalse(spurred.v2.exitVertex[31], "2000 m ring + 1001 m dead-end spur is still 2000 m of road on loops");

        GravelNetworkFilter.Verdict twoRings = v2(isolatedRingPlusSecondRing(2000, 1500), TAU, FLOOR);
        assertTrue(twoRings.v2.exitVertex[31], "2000 + 1500 m of road on loops ≥ 3000: an exit");
    }

    /**
     * 18. A long acyclic road is a fragment however long; connect it to the network and it is not. b5: the isolated
     * unit has no grid, so nothing is kept on it (rule 5; W54 kept the loop as an island).
     */
    @Test
    void acyclicLongRoadIsFragment() {
        Fx f = new Fx();
        f.road(30, 31, 5000);               // 0: an isolated 5 km dead-end road
        int loopA = f.gravel(40, 41, 1250); // 1,2: the 2500 m gravel loop at its end
        int loopB = f.gravel(41, 40, 1250);
        int stick = f.gravel(40, 31, 100);  // 3: the access stick
        AnalysisGraph isolated = f.build();
        GravelNetworkFilter.Verdict v = v2(isolated, TAU, FLOOR);
        assertFalse(kept(v, loopA) || kept(v, loopB), "a gridless unit keeps nothing");
        assertFalse(kept(v, stick), "0 m of road on loops: a fragment, not an exit");
        assertFalse(v.v2.exitVertex[31]);

        Fx c = new Fx();
        mainGrid(c);                        // 0,1,2
        c.road(11, 30, 5000);               // 3: the same road, now hanging off the national network
        int cLoopA = c.gravel(40, 41, 1250);
        int cLoopB = c.gravel(41, 40, 1250);
        int cStick = c.gravel(40, 30, 100);
        AnalysisGraph connected = c.build();
        assertTrue(v2(connected, TAU, FLOOR).keptB[cStick],
                "the component now holds the national road loops: the stick is access to a real place");
        assertTrue(v2(connected, TAU, FLOOR).keptB[cLoopA] && v2(connected, TAU, FLOOR).keptB[cLoopB]);
    }

    private static final int ISLAND_LOOP = 4;   // first edge of the gravel loop in isolatedRing()
    private static final int ISLAND_STICK = 6;

    /** An isolated road ring (4 edges, total {@code ringLen}) + a 2500 m gravel loop on a 100 m stick. */
    private static AnalysisGraph isolatedRing(double ringLen, double spurLen) {
        Fx f = new Fx();
        double q = ringLen / 4;
        f.road(30, 31, q);                  // 0..3: the ring
        f.road(31, 32, q);
        f.road(32, 33, q);
        f.road(33, 30, q);
        f.gravel(40, 41, 1250);             // 4,5: the gravel loop
        f.gravel(41, 40, 1250);
        f.gravel(40, 31, 100);              // 6: the stick, landing on the ring
        if (spurLen > 0) f.road(32, 34, spurLen);   // 7: a dead-end road spur
        return f.build();
    }

    private static AnalysisGraph isolatedRingPlusSecondRing(double ringLen, double secondLen) {
        Fx f = new Fx();
        double q = ringLen / 4;
        f.road(30, 31, q);
        f.road(31, 32, q);
        f.road(32, 33, q);
        f.road(33, 30, q);
        f.gravel(40, 41, 1250);
        f.gravel(41, 40, 1250);
        f.gravel(40, 31, 100);
        f.road(32, 34, secondLen / 2);      // a second ring, sharing vertex 32
        f.road(34, 32, secondLen / 2);
        return f.build();
    }

    // ------------------------------------------------------------------ 15-16: reclass and retag

    /**
     * 15. De-gridding a road structure can MERGE a former through-loop with a formerly sub-τ neighbour
     * into one qualifying island (astra finding 2). Legacy keeps the big loop as through and drops the
     * small one; V2 keeps both as one 2800 m island.
     */
    @Test
    void gridReclassMergesClusters() {
        Fx f = new Fx();
        f.road(10, 11, 7000);              // 0..2: a 20 km main block at P(=10)
        f.road(11, 12, 7000);
        f.road(12, 10, 6000);
        f.road(20, 21, 2000);              // 3..5: a separate 6 km road ring at Q(=20)
        f.road(21, 22, 2000);
        f.road(22, 20, 2000);
        int big1 = f.gravel(10, 30, 600);  // 6..9: a 2400 m gravel loop P → 30 → Q → 31 → P
        int big2 = f.gravel(30, 20, 600);
        f.gravel(20, 31, 600);
        f.gravel(31, 10, 600);
        int small1 = f.gravel(30, 32, 200);// 10,11: a 400 m gravel loop at the interior vertex 30
        int small2 = f.gravel(32, 30, 200);
        AnalysisGraph g = f.build();

        GravelNetworkFilter.Verdict l = legacy(g, TAU, 3000);
        assertTrue(l.keptA[big1] && l.keptA[big2], "legacy: the 6 km ring is grid, so this is a through-route");
        assertFalse(l.keptA[small1] || l.keptB[small1], "legacy: the 400 m loop is its own sub-τ cluster");

        GravelNetworkFilter.Verdict v = v2(g, TAU, FLOOR, ACCESS);
        assertFalse(v.keptA[big1], "V2: the 6 km ring is below the floor, so nothing here is through");
        assertTrue(v.keptB[big1] && v.keptB[big2], "V2: 2400 + 400 = 2800 m of gravel on loops ≥ τ");
        assertTrue(v.keptB[small1] && v.keptB[small2], "the small loop is part of the same island now");
        assertEquals(v.v2.pieceOfEdge[big1], v.v2.pieceOfEdge[small1], "one piece, one destination (b5)");
    }

    /**
     * 16. Tag fragility, pinned in both directions (astra risk 3b / spec R4). Splitting a block far
     * above the floor changes nothing; splitting one near the floor into two sub-floor halves is the
     * accepted residual of measuring roads only.
     */
    @Test
    void criticalEdgeRetagSplitsBlock() {
        // (a) 30 km block = two 15 km halves joined by two road edges; retag ONE joiner as gravel.
        GravelNetworkFilter.Verdict whole = v2(twoHalves(5_000, 0), TAU, FLOOR);
        GravelNetworkFilter.Verdict oneCut = v2(twoHalves(5_000, 1), TAU, FLOOR);
        assertTrue(whole.keptA[CHORD] && oneCut.keptA[CHORD],
                "both halves stay ≥ 10 km, so the chord stays a through-route");

        // (b) retag BOTH joiners: the halves are separate blocks, both still above the floor, and the
        // gravel between them runs from a grid vertex of one to a grid vertex of the other → keptA.
        GravelNetworkFilter.Verdict twoCut = v2(twoHalves(5_000, 2), TAU, FLOOR);
        assertTrue(twoCut.keptA[CHORD], "a path between two qualifying blocks is still through");
        assertTrue(twoCut.keptA[JOINER_1] && twoCut.keptA[JOINER_2],
                "the retagged joiners themselves are now through gravel");

        // (c) a 12.2 km block split by a critical retag into two 6 km road halves: both fall below the floor as road
        // blocks (W54 pinned the chord losing 'through' as an accepted residual). b5 rule (c) (A86 "roads do count"):
        // the halves and the two gravel joiners are one road+gravel block of 12.2 km ≥ the floor, so it is grid and
        // the chord stays through: the residual is closed.
        assertTrue(v2(twoHalves(2_000, 0), TAU, FLOOR).keptA[CHORD], "12.2 km block: through");
        GravelNetworkFilter.Verdict split = v2(twoHalves(2_000, 2), TAU, FLOOR);
        assertEquals("c", split.v2.gridWhy[0], "half 1 is grid by rule (c)");
        assertTrue(split.keptA[CHORD], "split into 6 + 6 km road: grid by (c), the chord is still through");
    }

    private static final int CHORD = 8;
    private static final int JOINER_1 = 6;
    private static final int JOINER_2 = 7;

    /**
     * Two road triangles of 3 × {@code edgeLen} metres joined by two edges (so the whole is one block),
     * with a gravel chord across the first half. {@code cuts} joiners are gravel instead of road.
     */
    private static AnalysisGraph twoHalves(double edgeLen, int cuts) {
        Fx f = new Fx();
        f.road(10, 11, edgeLen);       // 0..2: half 1
        f.road(11, 12, edgeLen);
        f.road(12, 10, edgeLen);
        f.road(20, 21, edgeLen);       // 3..5: half 2
        f.road(21, 22, edgeLen);
        f.road(22, 20, edgeLen);
        if (cuts >= 1) f.gravel(10, 20, 100); else f.road(10, 20, 100);   // 6: joiner 1
        if (cuts >= 2) f.gravel(11, 21, 100); else f.road(11, 21, 100);   // 7: joiner 2
        f.gravel(10, 12, 300);         // 8: CHORD, across half 1
        return f.build();
    }

    // ------------------------------------------------------------------ config guards

    /** The V2 levers reject NaN and infinity: there is no "disable the grid" value. */
    @Test
    void rejectsNonFiniteLevers() {
        AnalysisGraph g = mixedGraph();
        org.junit.jupiter.api.Assertions.assertThrows(IllegalArgumentException.class,
                () -> new GravelNetworkFilterV2(g, TAU, Double.NaN, ACCESS, TRUNK, RATIO));
        org.junit.jupiter.api.Assertions.assertThrows(IllegalArgumentException.class,
                () -> new GravelNetworkFilterV2(g, TAU, Double.POSITIVE_INFINITY, ACCESS, TRUNK, RATIO));
        org.junit.jupiter.api.Assertions.assertThrows(IllegalArgumentException.class,
                () -> new GravelNetworkFilterV2(g, TAU, FLOOR, Double.NaN, TRUNK, RATIO));
        org.junit.jupiter.api.Assertions.assertThrows(IllegalArgumentException.class,
                () -> new GravelNetworkFilterV2(g, TAU, FLOOR, -1, TRUNK, RATIO));
        org.junit.jupiter.api.Assertions.assertThrows(IllegalArgumentException.class,
                () -> new GravelNetworkFilterV2(g, TAU, FLOOR, ACCESS, Double.NaN, RATIO));
        org.junit.jupiter.api.Assertions.assertThrows(IllegalArgumentException.class,
                () -> new GravelNetworkFilterV2(g, TAU, FLOOR, ACCESS, TRUNK, Double.POSITIVE_INFINITY));
    }
}
