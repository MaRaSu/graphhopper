package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.ConnectorResolver;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilterV2;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.function.DoubleConsumer;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * The counts and reasons of the why-way diagnostic ({@link WhyWayReasons}) on hand-built graphs, and against both
 * filters on random ones. Edge ids are insertion order (also as base-graph edge ids); way id = 1000 + edge id.
 */
class WhyWayReasonsTest {

    private static final double TAU = 2000, FLOOR = 10_000, ACCESS = 3000, TRUNK = 15_000, RATIO = 2.5, BUDGET = 450;

    /** A small graph: analysis edges plus edges only the bike graph has (IGNORED at classification). */
    private static final class Fx {
        final List<int[]> real = new ArrayList<>();      // {from, to}
        final List<Double> lens = new ArrayList<>();
        final AnalysisGraph.Builder b = new AnalysisGraph.Builder();
        final List<Integer> agEdge = new ArrayList<>();  // base-graph edge -> analysis edge, -1 = ignored
        final List<Double> weights = new ArrayList<>();
        AnalysisGraph g;
        GravelNetworkFilter.Verdict vd;
        WhyWayReasons w;

        private int add(int from, int to, double len, EdgeRole role, boolean backbone, double weight) {
            int gh = real.size();
            real.add(new int[]{from, to});
            lens.add(len);
            b.addEdge(gh, from, to, role, len, 1000 + gh, null, null, 0, backbone);
            agEdge.add(weights.size());
            weights.add(weight);
            return agEdge.get(gh);
        }

        int road(int from, int to, double len) {
            return add(from, to, len, EdgeRole.ANCHOR, true, 0);
        }

        int track(int from, int to, double len) {        // an ANCHOR that is no backbone road
            return add(from, to, len, EdgeRole.ANCHOR, false, 0);
        }

        int gravel(int from, int to, double len) {
            return add(from, to, len, EdgeRole.TARGET, false, 0);
        }

        int connector(int from, int to, double len) {    // cost = len * 2
            return add(from, to, len, EdgeRole.CONNECTOR, false, 2);
        }

        void ignored(int from, int to, double len) {
            real.add(new int[]{from, to});
            lens.add(len);
            agEdge.add(-1);
        }

        /** 15 km road triangle 10-11-12: grid under V2 with the 10 km floor. */
        Fx grid() {
            road(10, 11, 5000);
            road(11, 12, 5000);
            road(12, 10, 5000);
            return this;
        }

        /** The V2 filter (gravel_v2 b5) at the production values. */
        Fx run() {
            build();
            vd = new GravelNetworkFilterV2(g, TAU, FLOOR, ACCESS, TRUNK, RATIO).analyze();
            w = new WhyWayReasons(g, vd, TAU, new boolean[g.edgeCount()], BUDGET);
            return this;
        }

        /** The legacy filter: Test 2 (the standalone looped core) explains legacy verdicts only. */
        Fx runLegacy() {
            build();
            vd = new GravelNetworkFilter(g, TAU, 3000).analyze();
            w = new WhyWayReasons(g, vd, TAU, new boolean[g.edgeCount()], BUDGET);
            return this;
        }

        private void build() {
            g = b.build();
            for (int e = 0; e < g.edgeCount(); e++) g.setConnectorWeight(e, weights.get(e));
            new ConnectorResolver(g, BUDGET).resolve();
        }

        int routes(int e) {
            DisjointRoutes r = w.test1(e);
            assertTrue(w.test1Agrees(e, r), "Test 1 count " + r.count + " disagrees with keptA of edge " + e);
            return r.count;
        }

        DisjointRoutes one(int e) {
            assertEquals(1, routes(e));
            return w.test1(e);
        }

        WhyWayReasons.Test2 reason(int e) {
            DisjointRoutes r = w.test2(e);
            assertTrue(w.test2Agrees(e, r), "Test 2 count " + r.count + " disagrees with keptB of edge " + e);
            return w.test2Reason(e, r);
        }

        final WhyWayReasons.Reality reality = new WhyWayReasons.Reality() {
            @Override
            public void edges(int node, WhyWayReasons.EdgeSink sink) {
                for (int i = 0; i < real.size(); i++) {
                    if (real.get(i)[0] == node) sink.edge(i, real.get(i)[1], lens.get(i));
                    else if (real.get(i)[1] == node) sink.edge(i, real.get(i)[0], lens.get(i));
                }
            }

            @Override
            public long wayId(int ghEdge) {
                return 1000 + ghEdge;
            }
        };

        List<String> outside(int e) {
            return w.outsideAnalysis(w.real(e, reality), reality);
        }
    }

    // ------------------------------------------------------------------ Test 1

    /** The Kirjoniementie / w1331959764 shape: a dead-end stub on a through road has one route, not two. */
    @Test
    void deadEndStubHasOneRoute() {
        Fx f = new Fx().grid();
        int a = f.gravel(10, 20, 500), c = f.gravel(20, 11, 500), stub = f.gravel(20, 21, 900);
        f.run();
        assertEquals(2, f.routes(a));
        assertEquals(2, f.routes(c));
        DisjointRoutes r = f.one(stub);
        assertEquals(DisjointRoutes.Cut.DEAD_END, r.cut);
        assertEquals(20, r.cutNode, "the stub is left through its junction");
        assertEquals(-1, f.w.cutEdge(stub, r), "no other single edge severs it: the junction has two ways out");
        assertEquals(1, f.w.real(stub, f.reality).count);
        assertTrue(f.vd.keptA[a] && !f.vd.keptA[stub]);
    }

    @Test
    void endOnAGridJunction() {
        Fx f = new Fx().grid();
        int chord = f.gravel(10, 11, 300);              // both ends on grid junctions: two zero-length routes
        int stub = f.gravel(12, 20, 300);               // one end on one, the other dead
        int half = f.gravel(10, 21, 300), rest = f.gravel(21, 12, 300);   // one end on one, the other leads to another
        f.run();
        assertEquals(2, f.routes(chord));
        assertEquals(12, f.one(stub).cutNode);
        assertEquals(2, f.routes(half));
        assertEquals(2, f.routes(rest));
    }

    /** A road leaves grid junction 10 through node 20 only: both ends of the loop meet at one junction. */
    @Test
    void lollipopAtOneGridJunction() {
        Fx f = new Fx().grid();
        int l1 = f.gravel(10, 20, 100), l2 = f.gravel(20, 21, 100), l3 = f.gravel(21, 10, 100);
        f.run();
        for (int e : new int[]{l1, l2, l3}) assertEquals(1, f.routes(e));
        DisjointRoutes r = f.one(l2);
        assertEquals(DisjointRoutes.Cut.ONE_TARGET, r.cut);
        assertEquals(10, r.cutNode);
        assertEquals(-1, f.w.cutEdge(l2, r), "two edge-disjoint routes: no cut edge");
    }

    @Test
    void lollipopOnAStem() {
        Fx f = new Fx().grid();
        int stem = f.gravel(10, 20, 100), l1 = f.gravel(20, 21, 100), l2 = f.gravel(21, 22, 100), l3 = f.gravel(22, 20, 100);
        f.run();
        DisjointRoutes r = f.one(l2);
        assertEquals(DisjointRoutes.Cut.JUNCTION, r.cut);
        assertEquals(20, r.cutNode);
        assertEquals(stem, f.w.cutEdge(l2, r), "the stem is the cut edge");
        assertEquals(1, f.routes(stem));
        assertEquals(1, f.routes(l1));
        assertEquals(1, f.routes(l3));
    }

    /** Two loops that share one junction: edge-disjoint routes exist past it, but not through distinct junctions. */
    @Test
    void figureEightMeetsAtOneJunction() {
        Fx f = new Fx().grid();
        int a = f.gravel(10, 20, 100), b = f.gravel(20, 11, 100);
        int l1 = f.gravel(20, 21, 100), l2 = f.gravel(21, 22, 100);
        f.gravel(22, 20, 100);
        f.runLegacy();
        assertEquals(2, f.routes(a));
        assertEquals(2, f.routes(b));
        assertEquals(1, f.routes(l1));
        DisjointRoutes r = f.one(l2);
        assertEquals(DisjointRoutes.Cut.JUNCTION, r.cut);
        assertEquals(20, r.cutNode);
        assertEquals(-1, f.w.cutEdge(l2, r));
        // V2 (b5): grid triangle + a + b is one road+gravel block >= the floor, so 20 is a rule (c) grid vertex and
        // the loop's routes all end at that one grid junction
        f.run();
        assertTrue(f.vd.v2.cGridVertex[20]);
        assertEquals(1, f.routes(l1));
        r = f.one(l2);
        assertEquals(DisjointRoutes.Cut.ONE_TARGET, r.cut);
        assertEquals(20, r.cutNode);
    }

    /** The other end must not borrow a grid junction the first route already ends at by riding through it. */
    @Test
    void noRouteThroughAGridJunction() {
        Fx f = new Fx().grid();
        int e = f.gravel(20, 21, 100);
        f.gravel(20, 10, 100);
        f.gravel(21, 10, 100);
        f.run();
        DisjointRoutes r = f.one(e);
        assertEquals(DisjointRoutes.Cut.ONE_TARGET, r.cut);
        assertEquals(10, r.cutNode);
    }

    @Test
    void parallelEdges() {
        Fx f = new Fx().grid();
        int p1 = f.gravel(10, 20, 100), p2 = f.gravel(10, 20, 120), t = f.gravel(20, 21, 100);
        f.run();
        assertEquals(1, f.routes(p1));
        assertEquals(1, f.routes(p2));
        assertEquals(1, f.routes(t));
    }

    /** The second route needs the first one to be rerouted. */
    @Test
    void secondRouteReroutesTheFirst() {
        Fx f = new Fx().grid();
        int e = f.gravel(20, 21, 100);
        f.gravel(20, 22, 10);
        f.gravel(21, 22, 10);                           // both ends like the short way over 22
        f.gravel(22, 10, 10);
        f.gravel(20, 23, 10);
        f.gravel(23, 24, 10);
        f.gravel(24, 11, 10);
        f.run();
        assertEquals(2, f.routes(e));
    }

    @Test
    void trackAndConnectorCarriers() {
        Fx f = new Fx().grid();
        int viaTrack = f.gravel(10, 20, 100);
        f.track(20, 11, 50);                            // ANCHOR, no backbone: carries nothing
        int viaConn = f.gravel(10, 30, 100);
        f.connector(30, 11, 100);                       // cost 200 ≤ 450: admitted, carries
        int viaFar = f.gravel(10, 40, 100);
        f.connector(40, 11, 300);                       // cost 600 > 450: not admitted
        f.run();
        assertEquals(1, f.routes(viaTrack));
        assertEquals(2, f.routes(viaConn));
        assertEquals(1, f.routes(viaFar));
        assertEquals(0, f.w.real(viaConn, f.reality).cost);
    }

    @Test
    void islandHasNoRoute() {
        Fx f = new Fx().grid();
        int e = f.gravel(20, 21, 100);
        f.run();
        assertEquals(0, f.routes(e));
        assertEquals(0, f.w.real(e, f.reality).count);
        assertTrue(f.outside(e).isEmpty());
    }

    /** A way of two edges where one is through and the other is its dead end: per edge, never per way. */
    @Test
    void edgesOfOneWayDiffer() {
        Fx f = new Fx().grid();
        int a = f.gravel(10, 20, 100);
        f.gravel(20, 11, 100);
        int tail = f.gravel(20, 21, 100);
        f.run();
        assertEquals(2, f.routes(a));
        assertEquals(1, f.routes(tail));
    }

    // ------------------------------------------------------------------ severance

    @Test
    void severedByConnectorThatIsNotAdmitted() {
        Fx f = new Fx().grid();
        int e = f.gravel(10, 20, 100);
        f.connector(20, 21, 200);
        f.connector(21, 11, 100);                       // the corridor costs (200 + 100) * 2 = 600 > 450
        f.run();
        assertEquals(1, f.routes(e));
        DisjointRoutes real = f.w.real(e, f.reality);
        assertEquals(2, real.count);
        assertEquals(300, real.cost, 1e-9);
        assertEquals(List.of("connector that isn't admitted: way 1004 (200m), way 1005 (100m) = 300m; "
                + "this stretch costs 600, the budget for a corridor is 450"), f.outside(e));
    }

    @Test
    void severedByTwoClassesNamesBoth() {
        Fx f = new Fx().grid();
        int e = f.gravel(10, 20, 100);
        f.ignored(20, 21, 30);
        f.track(21, 11, 40);
        f.run();
        assertEquals(List.of("IGNORED at classification: way 1004 (30m) = 30m",
                "ANCHOR that is no backbone road (it never carries a route): way 1005 (40m) = 40m"), f.outside(e));
    }

    /** The corridor is split at the gravel it touches, as the resolver's corridors are. */
    @Test
    void connectorStretchesEndAtTheNetwork() {
        Fx f = new Fx().grid();
        int e = f.gravel(10, 20, 100);
        f.connector(20, 21, 300);
        f.gravel(21, 22, 10);
        f.connector(21, 11, 400);
        f.run();
        assertEquals(List.of("connector that isn't admitted: way 1004 (300m) = 300m; this stretch costs 600, the budget "
                        + "for a corridor is 450",
                "connector that isn't admitted: way 1006 (400m) = 400m; this stretch costs 800, the budget for a corridor is 450"),
                f.outside(e));
    }

    /** 20-21-22 is admitted (cost 200); 21-11 alone costs 400 ≤ 450, but every corridor over it costs 500. */
    @Test
    void stretchWithinTheBudgetIsOnlyPartOfACorridor() {
        Fx f = new Fx().grid();
        int e = f.gravel(10, 20, 100);
        f.connector(20, 21, 50);
        f.gravel(22, 23, 10);
        f.connector(21, 22, 50);
        f.connector(21, 11, 200);
        f.run();
        assertEquals(1, f.routes(e));
        assertEquals(List.of("connector that isn't admitted: way 1007 (200m) = 200m; this stretch costs 400 (budget for a "
                + "corridor 450) but is no corridor of its own: it joins admitted connectors or another stretch"), f.outside(e));
    }

    /** Least metres outside the analysis wins over the shorter total; equal detours: always the same one. */
    @Test
    void leastMetresOutsideAndDeterministic() {
        Fx f = new Fx().grid();
        int e = f.gravel(10, 20, 100);
        f.ignored(20, 11, 60);                          // direct, 60 m outside
        f.gravel(20, 21, 5000);
        f.ignored(21, 12, 50);                          // 5 km of gravel and 50 m outside
        f.run();
        assertEquals(List.of("IGNORED at classification: way 1006 (50m) = 50m"), f.outside(e));

        Fx g = new Fx().grid();
        int e2 = g.gravel(10, 20, 100);
        g.ignored(20, 11, 60);
        g.ignored(20, 12, 60);
        g.run();
        List<String> first = g.outside(e2);
        assertEquals(1, first.size());
        for (int i = 0; i < 20; i++) assertEquals(first, g.outside(e2));
    }

    /** Both routes may need a detour, and the first route must be rerouted to save metres. */
    @Test
    void isolatedInAnalysisTwoRoutesInReality() {
        Fx f = new Fx().grid();
        int e = f.gravel(20, 21, 100);
        f.ignored(20, 10, 30);
        f.ignored(21, 11, 40);
        f.ignored(21, 10, 1);
        f.run();
        assertEquals(0, f.routes(e));
        DisjointRoutes real = f.w.real(e, f.reality);
        assertEquals(2, real.count);
        assertEquals(70, real.cost, 1e-9);
        assertEquals(2, f.outside(e).size());
    }

    // ------------------------------------------------------------------ Test 2 (legacy)

    /** τ+ gravel ring on a stem; a tail on the ring is a dead end although the cluster's core is ≥ τ (the 43 ways). */
    @Test
    void tailOfAQualifyingCluster() {
        Fx f = new Fx().grid();
        int stem = f.gravel(10, 20, 400);
        int r1 = f.gravel(20, 21, 1000);
        f.gravel(21, 22, 1000);
        f.gravel(22, 20, 1000);
        int tail = f.gravel(21, 23, 700);
        f.runLegacy();
        assertEquals(WhyWayReasons.Test2.KEPT, f.reason(stem));
        assertEquals(WhyWayReasons.Test2.KEPT, f.reason(r1));
        assertEquals(3000, f.w.coreLen(23), 1e-9);
        assertEquals(WhyWayReasons.Test2.DEAD_END, f.reason(tail));
    }

    @Test
    void coreBelowTau() {
        Fx f = new Fx().grid();
        f.gravel(10, 20, 400);
        int r1 = f.gravel(20, 21, 500);
        f.gravel(21, 22, 500);
        f.gravel(22, 20, 500);
        f.runLegacy();
        assertEquals(WhyWayReasons.Test2.CORE_BELOW_TAU, f.reason(r1));
    }

    // ------------------------------------------------------------------ V2 (b5): the facts why_way prints

    /** The same ring under V2: a destination (closed gravel trail 3000 m ≥ τ) with its stem as access to the grid. */
    @Test
    void v2DestinationAndAccess() {
        Fx f = new Fx().grid();
        int stem = f.gravel(10, 20, 400);
        int r1 = f.gravel(20, 21, 1000);
        f.gravel(21, 22, 1000);
        f.gravel(22, 20, 1000);
        int tail = f.gravel(21, 23, 700);
        f.run();
        assertEquals("ACCESS", f.vd.v2.mech[stem]);
        assertEquals("DEST", f.vd.v2.mech[r1]);
        assertEquals("NO_TRAIL_OR_SIDE", f.vd.v2.mech[tail]);
        assertTrue(f.vd.keptB[stem] && f.vd.keptB[r1] && !f.vd.keptB[tail]);
    }

    /** A ring of 1500 m closed gravel trail is below τ: no destination, nothing kept. */
    @Test
    void v2TrailBelowTau() {
        Fx f = new Fx().grid();
        f.gravel(10, 20, 400);
        int r1 = f.gravel(20, 21, 500);
        f.gravel(21, 22, 500);
        f.gravel(22, 20, 500);
        f.run();
        assertEquals("NO_TRAIL_OR_SIDE", f.vd.v2.mech[r1]);
        assertFalse(f.vd.keptB[r1]);
    }

    /** Rule 4: a 3000 m ring at the end of an 8000 m stick (ratio 2.67 > 2.5) is out-and-back: dropped. */
    @Test
    void v2OutAndBack() {
        Fx f = new Fx().grid();
        int stick = f.gravel(10, 20, 8000);
        int r1 = f.gravel(20, 21, 1000);
        f.gravel(21, 22, 1000);
        f.gravel(22, 20, 1000);
        f.run();
        assertFalse(f.vd.keptB[stick] || f.vd.keptB[r1]);
        assertTrue(f.vd.v2.suppressed.contains(f.vd.v2.pieceOfEdge[r1]));
    }

    // ------------------------------------------------------------------ against both filters, random graphs

    /** The counts equal the filter's verdict on every gravel edge, whatever the graph. */
    @Test
    void countsEqualTheVerdictOnRandomGraphs() {
        int through = 0, island = 0, pruned = 0, dead = 0, noAnchor = 0;
        for (int seed = 0; seed < 8000; seed++) {
            Random rnd = new Random(seed);
            Fx f = new Fx();
            if (rnd.nextBoolean()) f.grid();
            int n = 6 + rnd.nextInt(14), m = n + rnd.nextInt(n);
            for (int i = 0; i < m; i++) {
                int a = rnd.nextInt(n) + (rnd.nextInt(4) == 0 ? 8 : 0), b = rnd.nextInt(n);
                if (a == b) continue;
                double len = 20 + rnd.nextInt(1200);
                int kind = rnd.nextInt(20);
                if (kind < 11) f.gravel(a, b, len);
                else if (kind < 15) f.road(a, b, len * 2);
                else if (kind < 18) f.connector(a, b, len / 6);
                else if (kind < 19) f.track(a, b, len);
                else f.ignored(a, b, len);
            }
            if (f.weights.isEmpty()) continue;
            f.run();
            check(f, seed);
            for (int e = 0; e < f.g.edgeCount(); e++) {
                if (!f.vd.gravel[e]) continue;
                if (f.vd.keptA[e]) through++;
                else if (f.vd.keptB[e]) island++;
            }
            // the legacy filter
            f.vd = new GravelNetworkFilter(f.g, TAU, rnd.nextBoolean() ? 3000 : 0).analyze();
            f.w = new WhyWayReasons(f.g, f.vd, TAU, new boolean[f.g.edgeCount()], BUDGET);
            check(f, seed);
            for (int e = 0; e < f.g.edgeCount(); e++) {
                if (!f.vd.gravel[e] || f.vd.keptA[e]) continue;
                switch (f.w.test2Reason(e, f.w.test2(e))) {
                    case TAIL_PRUNED: pruned++; break;
                    case DEAD_END: dead++; break;
                    case NO_ANCHOR: noAnchor++; break;
                    default:
                }
            }
        }
        System.out.printf("[whyway random] through %d, island %d, tail-pruned %d, dead end %d, no anchor %d%n",
                through, island, pruned, dead, noAnchor);
        assertTrue(through > 100 && island > 100 && dead > 100, "every reason is exercised");
    }

    /** "Fewest metres outside the analysis" against a search of every pair of junction-disjoint routes. */
    @Test
    void leastMetresOutsideAgainstBruteForce() {
        int severed = 0;
        for (int seed = 0; seed < 4000; seed++) {
            Random rnd = new Random(seed);
            Fx f = new Fx().grid();
            for (int i = 0, m = 5 + rnd.nextInt(8); i < m; i++) {
                int a = 8 + rnd.nextInt(8), b = 8 + rnd.nextInt(8);
                if (a == b) continue;
                double len = 10 + rnd.nextInt(90);
                if (rnd.nextBoolean()) f.gravel(a, b, len);
                else if (rnd.nextBoolean()) f.ignored(a, b, len);
                else f.track(a, b, len);
            }
            f.run();
            for (int e = 0; e < f.g.edgeCount(); e++) {
                if (!f.vd.gravel[e]) continue;
                DisjointRoutes r = f.w.real(e, f.reality);
                double[] best = {Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY, Double.POSITIVE_INFINITY};
                boolean[] used = new boolean[f.g.nodeCount() + 20];
                final int u = f.g.nodeA(e), v = f.g.nodeB(e), gh = f.g.ghEdgeId(e);
                used[u] = true;
                routes(f, u, used, 0, gh, c1 -> {
                    best[1] = Math.min(best[1], c1);
                    if (used[v]) return;
                    used[v] = true;
                    routes(f, v, used, c1, gh, c2 -> best[2] = Math.min(best[2], c2));
                    used[v] = false;
                });
                boolean[] usedV = new boolean[used.length];
                usedV[v] = true;
                routes(f, v, usedV, 0, gh, c -> best[1] = Math.min(best[1], c));
                int count = best[2] < Double.POSITIVE_INFINITY ? 2 : best[1] < Double.POSITIVE_INFINITY ? 1 : 0;
                assertEquals(count, r.count, "seed " + seed + " edge " + e);
                if (count > 0) assertEquals(best[count], r.cost, 1e-6, "seed " + seed + " edge " + e);
                if (count == 2 && best[2] > 0) severed++;
            }
        }
        assertTrue(severed > 100, "detours outside the analysis are exercised: " + severed);
    }

    /** The cost of every simple route from {@code at} to a grid junction over nodes not in {@code used}. */
    private static void routes(Fx f, int at, boolean[] used, double cost, int blocked, DoubleConsumer sink) {
        if (at < f.w.gridNode.length && f.w.gridNode[at]) {
            sink.accept(cost);
            return;                                     // riding on through a grid junction never helps
        }
        for (int i = 0; i < f.real.size(); i++) {
            int a = f.real.get(i)[0], b = f.real.get(i)[1];
            if (i == blocked || (a != at && b != at)) continue;
            int to = a == at ? b : a;
            if (used[to]) continue;
            used[to] = true;
            int ag = f.agEdge.get(i);
            routes(f, to, used, cost + (ag >= 0 && f.w.active[ag] ? 0 : f.lens.get(i)), blocked, sink);
            used[to] = false;
        }
    }

    private static void check(Fx f, int seed) {
        for (int e = 0; e < f.g.edgeCount(); e++) {
            if (!f.vd.gravel[e]) continue;
            DisjointRoutes r = f.w.test1(e);
            assertTrue(f.w.test1Agrees(e, r), "seed " + seed + " edge " + e + ": Test 1 count " + r.count + ", keptA " + f.vd.keptA[e]);
            DisjointRoutes real = f.w.real(e, f.reality);
            assertTrue(real.count >= r.count, "seed " + seed + " edge " + e + ": the bike graph holds the analysis graph");
            if (r.count == 2) assertEquals(0, real.cost, 1e-9, "seed " + seed + " edge " + e + ": two routes need nothing outside");
            assertEquals(real.count > r.count, real.cost > 0, "seed " + seed + " edge " + e + ": metres outside iff more routes");
            assertEquals(real.count > r.count, !f.w.outsideAnalysis(real, f.reality).isEmpty(), "seed " + seed + " edge " + e);
            if (r.count == 1) checkCut(f, e, r, seed);
            if (f.vd.keptA[e]) continue;
            if (f.vd.v2 != null) {
                // V2: why_way names the mechanism; it must agree with keptB
                String mech = f.vd.v2.mech[e];
                boolean keptByMech = "DEST".equals(mech) || "ACCESS".equals(mech) || "THROUGH".equals(mech);
                assertEquals(f.vd.keptB[e], keptByMech, "seed " + seed + " edge " + e + ": mech " + mech);
                continue;
            }
            DisjointRoutes t2 = f.w.test2(e);
            assertTrue(f.w.test2Agrees(e, t2), "seed " + seed + " edge " + e + ": Test 2 count " + t2.count + ", keptB " + f.vd.keptB[e]);
            assertTrue(f.w.test2Reason(e, t2) != WhyWayReasons.Test2.UNEXPLAINED, "seed " + seed + " edge " + e);
        }
    }

    /** The cut named is a cut: without that junction or edge, no route is left (a dead end: none from the other end). */
    private static void checkCut(Fx f, int e, DisjointRoutes r, int seed) {
        String where = "seed " + seed + " edge " + e + " cut " + r.cut + " " + r.cutNode + "/" + r.cutEdge;
        AnalysisGraph g = f.g;
        int a = g.nodeA(e), b = g.nodeB(e);
        if (r.cut == DisjointRoutes.Cut.DEAD_END) {
            assertTrue(r.cutNode == a || r.cutNode == b, where);
            int other = r.cutNode == a ? b : a;
            assertFalse(reach(f, other, -1, e, -1), where + ": the other end reaches the grid");
        } else if (r.cut == DisjointRoutes.Cut.EDGE) {
            assertFalse(reach(f, a, -1, e, r.cutEdge) || reach(f, b, -1, e, r.cutEdge), where);
        } else if (r.cut == DisjointRoutes.Cut.JUNCTION) {
            assertFalse((a != r.cutNode && reach(f, a, r.cutNode, e, -1)) || (b != r.cutNode && reach(f, b, r.cutNode, e, -1)), where);
        } else {
            assertEquals(DisjointRoutes.Cut.ONE_TARGET, r.cut, where);
            assertTrue(f.w.gridNode[r.cutNode], where);
            assertFalse((a != r.cutNode && reach(f, a, r.cutNode, e, -1)) || (b != r.cutNode && reach(f, b, r.cutNode, e, -1)), where);
        }
        int ce = f.w.cutEdge(e, r);
        if (ce >= 0) assertFalse(reach(f, a, -1, e, ce) || reach(f, b, -1, e, ce), where + " cut edge " + ce);
    }

    /** Plain search over the active edges: is a grid junction reachable without the node and the two edges? */
    private static boolean reach(Fx f, int from, int withoutNode, int withoutA, int withoutB) {
        List<Integer> stack = new ArrayList<>(List.of(from));
        boolean[] seen = new boolean[f.g.nodeCount()];
        seen[from] = true;
        while (!stack.isEmpty()) {
            int u = stack.remove(stack.size() - 1);
            if (f.w.gridNode[u]) return true;
            for (int e = 0; e < f.g.edgeCount(); e++) {
                if (!f.w.active[e] || e == withoutA || e == withoutB) continue;
                if (f.g.nodeA(e) != u && f.g.nodeB(e) != u) continue;
                int w = f.g.other(e, u);
                if (w == withoutNode || seen[w]) continue;
                seen[w] = true;
                stack.add(w);
            }
        }
        return false;
    }
}
