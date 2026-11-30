package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.routing.ev.BooleanEncodedValue;
import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.storage.NodeAccess;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.role.EdgeRole;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Per-edge dump of the production V2 filter, in the format of gravel_v2 round 5's prototype output (b5 edges.tsv and
 * connectors.tsv), so the port can be compared with the prototype edge for edge and checked with the judge's known
 * answers (algo/gravel_v2/rounds/5/b5/ka53_check.py). Runs the production path {@code filteredBaselineGraph} on the
 * stored values (ROUTING_INPUTS). Skips unless -Dgravel.dump.out is set.
 *
 * <p>-Dgravel.dump.pbf, -Dgravel.dump.graph (an own graph dir; imported if absent), -Dgravel.dump.mtk (the MTK sidecar
 * for a fresh import; "" = none), -Dgravel.dump.out.</p>
 *
 * <p>edges.tsv: every TARGET edge of the analysis graph except those removed before the filter for another reason than
 * the permit closure (the gates the import closes), as {@code edge way m lat lon verdict mech}: T = through (keptA),
 * I = kept by case B (keptB), - = dropped or permit-closed; mech is empty. connectors.tsv: the admitted connectors that
 * survive the filter and the orphan prune (the production output). graph.tsv: every analysis edge (edge, ghEdge, way,
 * role, m, removed-before-filter, permit) for comparing two imports.</p>
 */
class GravelV2EdgesDumpTest {

    @Test
    void dump() throws Exception {
        String out = System.getProperty("gravel.dump.out", "");
        assumeTrue(!out.isEmpty(), "no gravel.dump.out");
        String pbf = System.getProperty("gravel.dump.pbf");
        String graphDir = System.getProperty("gravel.dump.graph");
        String mtk = System.getProperty("gravel.dump.mtk", "");
        new File(out).mkdirs();

        GravelAnalysisConfig cfg = new GravelAnalysisConfig();
        cfg.gravelSizeThresholdM = 2000;
        cfg.filterAlgorithm = GravelAnalysisConfig.FilterAlgorithm.V2;
        cfg.validate();

        long t0 = System.currentTimeMillis();
        TrailmapGraphHopper hopper = GravelSegmentTool.buildAndImport(pbf, graphDir, 0,
                cfg.urbanDensityResidentialSensitivity, mtk);
        long tImport = System.currentTimeMillis() - t0;
        BaseGraph graph = hopper.getBaseGraph();
        EncodingManager em = hopper.getEncodingManager();
        NodeAccess na = graph.getNodeAccess();
        BooleanEncodedValue permitEnc = em.getBooleanEncodedValue(GravelPermitParser.KEY);

        // the analysis graph before the filter: which edges the import's gate closures already removed
        AnalysisGraph before = GravelSegmentTool.buildAnalysisGraph(graph, em, cfg, new GravelSegmentTool.Stats(),
                GravelSegmentTool.ROUTING_INPUTS);

        t0 = System.currentTimeMillis();
        GravelSegmentTool.FilteredGraph fg = GravelSegmentTool.filteredBaselineGraph(graph, em, cfg,
                new GravelSegmentTool.Stats(), GravelSegmentTool.ROUTING_INPUTS);
        long tFilter = System.currentTimeMillis() - t0;
        AnalysisGraph ag = fg.ag;
        GravelNetworkFilter.Verdict v = fg.verdict;
        int m = ag.edgeCount();
        if (m != before.edgeCount()) throw new IllegalStateException("analysis graphs differ in size");

        int permitEdges = 0, permitTarget = 0, inconsistent = 0;
        double permitKm = 0;
        try (PrintWriter pw = new PrintWriter(new File(out, "edges.tsv"), StandardCharsets.UTF_8);
             PrintWriter gw = new PrintWriter(new File(out, "graph.tsv"), StandardCharsets.UTF_8)) {
            pw.println("edge\tway\tm\tlat\tlon\tverdict\tmech");
            gw.println("edge\tghEdge\tway\trole\tm\tremoved0\tpermit");
            for (int e = 0; e < m; e++) {
                if (before.ghEdgeId(e) != ag.ghEdgeId(e)) throw new IllegalStateException("edge ids differ at " + e);
                boolean permit = graph.getEdgeIteratorState(ag.ghEdgeId(e), Integer.MIN_VALUE).get(permitEnc);
                boolean removed0 = before.isRemoved(e);
                gw.printf(Locale.ROOT, "%d\t%d\t%d\t%s\t%.1f\t%d\t%d%n", e, ag.ghEdgeId(e), ag.osmWayId(e), ag.role(e),
                        ag.lengthM(e), removed0 ? 1 : 0, permit ? 1 : 0);
                if (permit && !removed0) {
                    permitEdges++;
                    if (ag.role(e) == EdgeRole.TARGET) {
                        permitTarget++;
                        permitKm += ag.lengthM(e);
                    }
                }
                if (ag.role(e) != EdgeRole.TARGET || removed0) continue;
                char c = permit ? '-' : v.keptA[e] ? 'T' : v.keptB[e] ? 'I' : '-';
                // the verdict and the filtered graph must agree
                if ((c != '-') == ag.isRemoved(e)) inconsistent++;
                int a = ag.nodeA(e), b = ag.nodeB(e);
                pw.printf(Locale.ROOT, "%d\t%d\t%.1f\t%.6f\t%.6f\t%c\t%n", e, ag.osmWayId(e), ag.lengthM(e),
                        (na.getLat(a) + na.getLat(b)) / 2, (na.getLon(a) + na.getLon(b)) / 2, c);
            }
        }
        int conn = 0, connNotOut = 0;
        try (PrintWriter pw = new PrintWriter(new File(out, "connectors.tsv"), StandardCharsets.UTF_8)) {
            pw.println("edge\tway\tm\tlat\tlon");
            for (int e = 0; e < m; e++) {
                if (ag.isRemoved(e) || ag.role(e) != EdgeRole.CONNECTOR) continue;
                conn++;
                if (v.v2 == null || !v.v2.connOut[e]) connNotOut++;
                int a = ag.nodeA(e), b = ag.nodeB(e);
                pw.printf(Locale.ROOT, "%d\t%d\t%.1f\t%.6f\t%.6f%n", e, ag.osmWayId(e), ag.lengthM(e),
                        (na.getLat(a) + na.getLat(b)) / 2, (na.getLon(a) + na.getLon(b)) / 2);
            }
        }
        try (PrintWriter pw = new PrintWriter(new File(out, "log.txt"), StandardCharsets.UTF_8)) {
            pw.printf(Locale.ROOT, "pbf %s graph %s mtk '%s'%n", pbf, graphDir, mtk);
            pw.printf(Locale.ROOT, "analysis edges %d nodes %d%n", m, ag.nodeCount());
            pw.printf(Locale.ROOT, "permit closed (not removed before): %d edges, of them TARGET %d (%.1f km)%n",
                    permitEdges, permitTarget, permitKm / 1000);
            pw.printf(Locale.ROOT, "verdict vs filtered graph, TARGET rows that disagree: %d (must be 0)%n", inconsistent);
            pw.printf(Locale.ROOT, "connectors in output %d, of them not in connOut %d (must be 0)%n", conn, connNotOut);
            pw.printf(Locale.ROOT, "runtime_ms import/load %d filter path %d%n", tImport, tFilter);
        }
        hopper.close();
    }
}
