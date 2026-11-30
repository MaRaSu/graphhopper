package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;

import java.util.Arrays;

/**
 * The ONE definition of the legacy → V2 per-edge delta categories (spec §8.3), shared by the
 * comparison harness and the floor report so the two can never drift apart.
 *
 * <p>The categories partition every edge whose {@code (keptA, keptB)} pair differs between the legacy
 * verdict and the V2 candidate; {@link #UNEXPLAINED} is the complement and must always be empty.</p>
 *
 * <p>port5 (b5 replaces V2): the W54 step variants (Vg grid-only, Vc + road carriers) no longer exist, so the
 * three step-attributed gains (GAINED_ISLAND_GRID_RECLASS, GAINED_ISLAND_ROAD_CARRIER, GAINED_ACCESS) are one
 * category, {@link #GAINED_ISLAND}.</p>
 */
final class AlgoDelta {

    static final String LOST_THROUGH_DEBLOCKED = "LOST_THROUGH_DEBLOCKED";
    static final String THROUGH_TO_ISLAND = "THROUGH_TO_ISLAND";
    static final String GAINED_ISLAND = "GAINED_ISLAND";
    /** port5: b5 makes more road grid (rules (a), (c)), so an edge legacy dropped or kept as island can become through. */
    static final String GAINED_THROUGH = "GAINED_THROUGH";
    static final String LOST_ISLAND_CORE = "LOST_ISLAND_CORE";
    static final String LOST_ISLAND_ACCESS = "LOST_ISLAND_ACCESS";
    static final String UNEXPLAINED = "UNEXPLAINED";

    static final String[] CATEGORIES = {
            LOST_THROUGH_DEBLOCKED, THROUGH_TO_ISLAND, GAINED_ISLAND, GAINED_THROUGH, LOST_ISLAND_CORE,
            LOST_ISLAND_ACCESS,
            UNEXPLAINED};

    private AlgoDelta() {
    }

    static boolean kept(GravelNetworkFilter.Verdict v, int e) {
        return v.keptA[e] || v.keptB[e];
    }

    /** A legacy case-B edge that is CORE: on a gravel loop, in a cluster whose core cleared τ. */
    static boolean legacyCoreEdge(AnalysisGraph ag, GravelNetworkFilter.Verdict l, double tau, int e) {
        return l.keptB[e] && l.standaloneCore != null && l.standaloneCore[e]
                && l.standaloneCoreLenByNode != null
                && l.standaloneCoreLenByNode[ag.nodeA(e)] >= tau;
    }

    /**
     * The category of edge {@code e}, or {@code null} when its verdict did not change.
     *
     * @param l the legacy verdict
     * @param v the V2 candidate
     */
    static String categorise(AnalysisGraph ag, GravelNetworkFilter.Verdict l, GravelNetworkFilter.Verdict v,
                             double tau, int e) {
        if (!l.gravel[e] && !v.gravel[e]) return null;
        boolean la = l.keptA[e], lb = l.keptB[e], va = v.keptA[e], vb = v.keptB[e];
        if (la == va && lb == vb) return null;

        if (la && !va && !vb) return LOST_THROUGH_DEBLOCKED;
        if (la && vb) return THROUGH_TO_ISLAND;
        if (!la && !lb && vb) return GAINED_ISLAND;
        if (!la && va) return GAINED_THROUGH;
        if (lb && !va && !vb) return legacyCoreEdge(ag, l, tau, e) ? LOST_ISLAND_CORE : LOST_ISLAND_ACCESS;
        return UNEXPLAINED;
    }

    /**
     * Per-edge road facts the W54/W55 V2Info carried and the b5 V2Info no longer does (roadBlockCyclic, roadCompId,
     * roadCompCyclicLenM, roadCompTotalLenM), recomputed here with the old definitions from the verdict's road set
     * and its road block decomposition ({@code v2.roadBlockId}): a road edge is on a loop iff its block has ≥ 2
     * edges; a road component is a connected component of the road edges, identified by its union-find root node.
     */
    static final class RoadFacts {
        final boolean[] blockCyclic;
        final int[] compId;
        final double[] compCyclicLenM, compTotalLenM;

        private RoadFacts(boolean[] blockCyclic, int[] compId, double[] compCyclicLenM, double[] compTotalLenM) {
            this.blockCyclic = blockCyclic;
            this.compId = compId;
            this.compCyclicLenM = compCyclicLenM;
            this.compTotalLenM = compTotalLenM;
        }
    }

    static RoadFacts roadFacts(AnalysisGraph ag, GravelNetworkFilter.Verdict v) {
        int n = ag.nodeCount(), m = ag.edgeCount();
        int[] blockOf = v.v2.roadBlockId;
        int maxBlock = -1;
        for (int e = 0; e < m; e++) if (blockOf[e] > maxBlock) maxBlock = blockOf[e];
        int[] blockEdges = new int[maxBlock + 1];
        for (int e = 0; e < m; e++) if (blockOf[e] >= 0) blockEdges[blockOf[e]]++;
        boolean[] blockCyclic = new boolean[m];
        for (int e = 0; e < m; e++) blockCyclic[e] = blockOf[e] >= 0 && blockEdges[blockOf[e]] >= 2;

        int[] parent = new int[n];
        for (int i = 0; i < n; i++) parent[i] = i;
        for (int e = 0; e < m; e++) {
            if (!v.road[e]) continue;
            int a = find(parent, ag.nodeA(e)), b = find(parent, ag.nodeB(e));
            if (a != b) parent[a] = b;
        }
        double[] cyc = new double[n], tot = new double[n];
        for (int e = 0; e < m; e++) {
            if (!v.road[e]) continue;
            int c = find(parent, ag.nodeA(e));
            tot[c] += ag.lengthM(e);
            if (blockCyclic[e]) cyc[c] += ag.lengthM(e);
        }
        int[] compId = new int[m];
        double[] compCyc = new double[m], compTot = new double[m];
        Arrays.fill(compId, -1);
        for (int e = 0; e < m; e++) {
            if (!v.road[e]) continue;
            int c = find(parent, ag.nodeA(e));
            compId[e] = c;
            compCyc[e] = cyc[c];
            compTot[e] = tot[c];
        }
        return new RoadFacts(blockCyclic, compId, compCyc, compTot);
    }

    private static int find(int[] parent, int x) {
        while (parent[x] != x) {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        return x;
    }
}
