/*
 * Trailmap - Gravel Segment Analysis
 *
 * V2 filter diagnostics, carried on GravelNetworkFilter.Verdict (null for the legacy filter). V2 = gravel_v2 round 5's
 * b5 (algo/gravel_v2/rounds/5/b5/report.md); see GravelNetworkFilterV2.
 */
package com.graphhopper.trailmap.analysis.gravel.prune;

import java.util.List;
import java.util.Set;

/**
 * Everything {@code why_way.sh} and the comparison harness need to explain a V2 verdict. Per-edge arrays are indexed by
 * analysis-edge id, per-vertex arrays by node id.
 */
public final class V2Info {

    /** Why a road edge is grid: "w55" (a road block ≥ floor, or biconnected to one), "a" (the trunk: the longest
     *  shortest road path ≥ the trunk length on a unit with no W55 grid), "c" (a road+gravel block ≥ floor); null =
     *  not grid. */
    public final String[] gridWhy;
    /** Vertices of a qualifying road+gravel (c) block: grid vertices, also where no grid road touches them. */
    public final boolean[] cGridVertex;
    /** The unit (component of TARGET + backbone roads + admitted connectors after closures) of each vertex. */
    public final int[] unitOf;
    /** Per unit root: whether it has grid after W55, (a) and (c). Nothing is kept on a unit without grid. */
    public final boolean[] unitHasGrid;
    /** Road biconnected block of each road edge (-1 otherwise), its edge count and road length (the W55 grid test). */
    public final int[] roadBlockId;
    public final double[] roadBlockLenM;
    public final boolean[] roadBlockQualifies;
    /** Carrier piece (2-edge-connected piece of non-grid roads, non-case-A gravel and connectors) of each edge; -1 = a
     *  bridge or not a carrier edge. */
    public final int[] pieceOfEdge;
    /** One row per carrier piece holding ≥ τ of gravel: {id, edges, gravel m, closed trail m (≥ τ test), exact (1/0),
     *  destination (1/0), longest closed trail m (rule 4's loop), its exactness (1/0)}. */
    public final List<double[]> pieces;
    /** Pieces that stopped being destinations under the out-and-back rule (pendant / loop > ratio). */
    public final Set<Integer> suppressed;
    /** Out-and-back rows: {piece, round, loop m, pendant m, pendant gravel m, pendant road m, pendant connector m,
     *  ratio, joins (0 grid, 1 destination, 2 branch), first edge, inner m, loop exact}. Only suppressed pieces. */
    public final List<double[]> outAndBack;
    /** Per carrier edge: DEST, ACCESS, THROUGH (kept), NO_TRAIL_OR_SIDE, GRIDLESS (not kept); null elsewhere. */
    public final String[] mech;
    /** Exit vertices: both ends of a non-grid road edge whose road component holds ≥ access m of road on loops. */
    public final boolean[] exitVertex;
    /** Carrier edges kept only as a destination's access to an exit (after the behind-the-cluster test). */
    public final boolean[] exitKept;
    /** Carrier edges the exit pass would keep but the behind-the-cluster test dropped. */
    public final boolean[] exitBehindDropped;
    /** Admitted connectors that stay in the output. */
    public final boolean[] connOut;
    public final double tauM, floorM, accessM, trunkM, ratio;
    /** Out-and-back fixpoint rounds run. */
    public final int rounds;

    V2Info(String[] gridWhy, boolean[] cGridVertex, int[] unitOf, boolean[] unitHasGrid, int[] roadBlockId,
           double[] roadBlockLenM, boolean[] roadBlockQualifies, int[] pieceOfEdge, List<double[]> pieces,
           Set<Integer> suppressed, List<double[]> outAndBack, String[] mech, boolean[] exitVertex, boolean[] exitKept,
           boolean[] exitBehindDropped, boolean[] connOut, double tauM, double floorM, double accessM, double trunkM,
           double ratio, int rounds) {
        this.gridWhy = gridWhy;
        this.cGridVertex = cGridVertex;
        this.unitOf = unitOf;
        this.unitHasGrid = unitHasGrid;
        this.roadBlockId = roadBlockId;
        this.roadBlockLenM = roadBlockLenM;
        this.roadBlockQualifies = roadBlockQualifies;
        this.pieceOfEdge = pieceOfEdge;
        this.pieces = pieces;
        this.suppressed = suppressed;
        this.outAndBack = outAndBack;
        this.mech = mech;
        this.exitVertex = exitVertex;
        this.exitKept = exitKept;
        this.exitBehindDropped = exitBehindDropped;
        this.connOut = connOut;
        this.tauM = tauM;
        this.floorM = floorM;
        this.accessM = accessM;
        this.trunkM = trunkM;
        this.ratio = ratio;
        this.rounds = rounds;
    }
}
