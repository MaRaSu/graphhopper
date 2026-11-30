/*
 * Trailmap - Gravel Segment Analysis
 *
 * Graph primitives shared by the V2 network filter. Every method here except roadBlocks() is a
 * VERBATIM copy of the identically named private method of GravelNetworkFilter, with the graph
 * passed as a parameter instead of read from a field.
 *
 * The duplication is deliberate (spec §2.2): the legacy class must stay byte-for-byte unchanged
 * so it can serve as the rollback, so V2 copies rather than shares. Both copies are deleted
 * together with the legacy class after the V2 rollout. The `V0 ≡ legacy(0)` assertion of
 * GravelAlgoCompareTest is what catches any drift between them (spec R11).
 */
package com.graphhopper.trailmap.analysis.gravel.prune;

import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;

/** Package-private static copies of the legacy filter's primitives, plus the V2 block pass. */
final class FilterPrimitives {

    private FilterPrimitives() {
    }

    /** Road biconnected blocks: per-edge block id, and per-block edge count and road length. */
    static final class Blocks {
        /** Block id per analysis edge of the source graph; -1 for edges outside the subgraph. */
        final int[] blockOf;
        /** Number of subgraph edges in each block. */
        final int[] blkEdges;
        /** Total length (m) of the subgraph edges in each block. */
        final double[] blkLen;

        Blocks(int[] blockOf, int[] blkEdges, double[] blkLen) {
            this.blockOf = blockOf;
            this.blkEdges = blkEdges;
            this.blkLen = blkLen;
        }
    }

    /**
     * Decompose the subgraph induced by {@code active} into biconnected blocks and measure each
     * block's edge count and total length. A bridge is a one-edge block whose length is its own;
     * a loop structure is one block of ≥ 2 edges. This is the V2 grid pass (spec §4.2).
     */
    static Blocks roadBlocks(AnalysisGraph g, boolean[] active) {
        AnalysisGraph sub = buildSub(g, active, null);
        BiconnectedDecomposition d = BiconnectedDecomposition.decompose(sub);
        int nb = Math.max(1, d.blockCount());
        int[] blkEdges = new int[nb];
        double[] blkLen = new double[nb];
        int[] blockOf = new int[g.edgeCount()];
        java.util.Arrays.fill(blockOf, -1);
        for (int i = 0; i < sub.edgeCount(); i++) {
            int orig = sub.ghEdgeId(i);
            int bl = d.blockOf(i);
            if (orig < 0 || bl < 0) continue;
            blockOf[orig] = bl;
            blkEdges[bl]++;
            blkLen[bl] += g.lengthM(orig);
        }
        return new Blocks(blockOf, blkEdges, blkLen);
    }

    /** Edges of the active subgraph that lie on a cycle (non-bridges), by analysis-edge id. */
    static boolean[] cyclicEdges(AnalysisGraph g, boolean[] active) {
        AnalysisGraph sub = buildSub(g, active, null);
        boolean[] bridge = bridgesOf(sub);
        boolean[] cyclic = new boolean[g.edgeCount()];
        for (int i = 0; i < sub.edgeCount(); i++) {
            int orig = sub.ghEdgeId(i);
            if (orig < 0 || bridge[i]) continue;
            cyclic[orig] = true;
        }
        return cyclic;
    }

    /** Vertices incident to a non-bridge edge of the active subgraph (i.e. lying on a cycle). */
    static boolean[] onCycleVertices(AnalysisGraph g, boolean[] active) {
        AnalysisGraph sub = buildSub(g, active, null);
        boolean[] bridge = bridgesOf(sub);
        boolean[] onCycle = new boolean[g.nodeCount()];
        for (int i = 0; i < sub.edgeCount(); i++) {
            int orig = sub.ghEdgeId(i);
            if (orig < 0 || bridge[i]) continue;
            onCycle[g.nodeA(orig)] = true;
            onCycle[g.nodeB(orig)] = true;
        }
        return onCycle;
    }

    /**
     * Active edges <b>2-vertex-connected (biconnected)</b> to {@code anchorVertex}, via a virtual
     * super-node S joined to each anchor vertex. An active edge is kept iff its biconnected block
     * contains a virtual S-edge — equivalently, it lies on a cycle through S that uses two distinct
     * anchor vertices. A structure attached to the anchors at a single cut-vertex is a separate
     * block and is NOT kept.
     */
    static boolean[] keepBiconnectedToAnchor(AnalysisGraph g, boolean[] active, boolean[] anchorVertex) {
        AnalysisGraph sub = buildSub(g, active, anchorVertex);
        BiconnectedDecomposition d = BiconnectedDecomposition.decompose(sub);
        boolean[] blockHasSuper = new boolean[Math.max(1, d.blockCount())];
        for (int i = 0; i < sub.edgeCount(); i++) {
            if (sub.ghEdgeId(i) != -1) continue;             // only virtual S-edges
            int bl = d.blockOf(i);
            if (bl >= 0) blockHasSuper[bl] = true;
        }
        boolean[] kept = new boolean[g.edgeCount()];
        for (int i = 0; i < sub.edgeCount(); i++) {
            int orig = sub.ghEdgeId(i);
            if (orig < 0) continue;
            int bl = d.blockOf(i);
            if (bl >= 0 && blockHasSuper[bl]) kept[orig] = true;
        }
        return kept;
    }

    /**
     * Active edges 2-edge-connected to {@code anchorVertex}, via a virtual super-node S joined to
     * each anchor vertex. Returns kept[origEdge] for active edges (indexed by analysis-edge id).
     */
    static boolean[] keep2ecToAnchor(AnalysisGraph g, boolean[] active, boolean[] anchorVertex) {
        final int superNode = g.nodeCount();
        AnalysisGraph sub = buildSub(g, active, anchorVertex);
        boolean[] bridge = bridgesOf(sub);

        DisjointSet ds = new DisjointSet(superNode + 1);
        for (int i = 0; i < sub.edgeCount(); i++)
            if (!bridge[i]) ds.union(sub.nodeA(i), sub.nodeB(i));
        int sRoot = ds.find(superNode);

        boolean[] kept = new boolean[g.edgeCount()];
        for (int i = 0; i < sub.edgeCount(); i++) {
            int orig = sub.ghEdgeId(i);
            if (orig < 0 || bridge[i]) continue;                 // virtual, or a bridge → never core
            if (ds.find(sub.nodeA(i)) == sRoot) kept[orig] = true;
        }
        return kept;
    }

    /**
     * Build the subgraph induced by {@code active} edges (analysis-edge id stored in ghEdgeId), plus
     * — if {@code anchorVertex != null} — a virtual super-node {@code g.nodeCount()} joined to each
     * anchor vertex by a single edge (stored with ghEdgeId -1).
     */
    static AnalysisGraph buildSub(AnalysisGraph g, boolean[] active, boolean[] anchorVertex) {
        AnalysisGraph.Builder b = new AnalysisGraph.Builder();
        for (int e = 0; e < g.edgeCount(); e++)
            if (active[e])
                b.addEdge(e, g.nodeA(e), g.nodeB(e), EdgeRole.TARGET, g.lengthM(e), e, null, null, 0, false);
        int superNode = g.nodeCount();
        if (anchorVertex != null)
            for (int v = 0; v < anchorVertex.length; v++)
                if (anchorVertex[v])
                    b.addEdge(-1, superNode, v, EdgeRole.TARGET, 0, -1, null, null, 0, false);
        return b.build(superNode + 1);
    }

    /** bridge[i] for every edge i of {@code sub}: true iff it lies on no cycle (a bridge). */
    static boolean[] bridgesOf(AnalysisGraph sub) {
        BiconnectedDecomposition d = BiconnectedDecomposition.decompose(sub);
        int[] blockSize = new int[Math.max(1, d.blockCount())];
        for (int i = 0; i < sub.edgeCount(); i++) {
            int bl = d.blockOf(i);
            if (bl >= 0) blockSize[bl]++;
        }
        boolean[] bridge = new boolean[sub.edgeCount()];
        for (int i = 0; i < sub.edgeCount(); i++) {
            int bl = d.blockOf(i);
            bridge[i] = bl < 0 || blockSize[bl] < 2;
        }
        return bridge;
    }
}
