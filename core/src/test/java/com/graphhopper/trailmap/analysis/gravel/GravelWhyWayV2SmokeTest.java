package com.graphhopper.trailmap.analysis.gravel;

import com.graphhopper.routing.util.EncodingManager;
import com.graphhopper.storage.BaseGraph;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;
import com.graphhopper.trailmap.analysis.gravel.prune.ConnectorResolver;
import com.graphhopper.trailmap.analysis.gravel.prune.GravelNetworkFilter;
import com.graphhopper.trailmap.analysis.gravel.prune.NetworkFilters;
import com.graphhopper.trailmap.analysis.gravel.prune.V2Info;
import org.junit.jupiter.api.Test;

import java.io.File;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Integration smoke test for the V2 wiring (spec §6): asking for {@code V2} must actually RUN V2 —
 * a factory swap alone would leave the diagnostic tools on LEGACY forever, which is the exact trap
 * this test exists to catch. Also checks that the block facts {@code why_way.sh} prints under V2
 * (§8.5) are present and self-consistent on a real extract.
 *
 * <p>Skips where the Tampere PBF is absent (CI).</p>
 */
class GravelWhyWayV2SmokeTest {

    private static final String DATA = "/Users/suomimar/Dropbox/dev/map-server/routing_v2/data";
    private static final String PBF = DATA + "/tampere.osm.pbf";
    private static final String GRAPH = DATA + "/tampere-analysis-gh";

    @Test
    void requestingV2ActuallyRunsV2() {
        // Say it out loud: mvn -q never prints the assumption message, so a silent skip would look
        // exactly like a passing smoke test.
        if (!new File(PBF).exists()) System.out.println("[SKIPPED] PBF not found: " + PBF);
        assumeTrue(new File(PBF).exists(), "tampere.osm.pbf not present — skipping");

        GravelAnalysisConfig cfg = new GravelAnalysisConfig();
        cfg.gravelSizeThresholdM = 2000;
        cfg.enableConnectors = false;
        cfg.filterAlgorithm = GravelAnalysisConfig.FilterAlgorithm.V2;
        cfg.gridMinBlockLenM = 10_000;
        cfg.accessMinComponentCyclicRoadM = 3_000;
        cfg.validate();

        TrailmapGraphHopper hopper = GravelSegmentTool.buildAndImport(PBF, GRAPH);
        try {
            BaseGraph graph = hopper.getBaseGraph();
            EncodingManager em = hopper.getEncodingManager();
            AnalysisGraph ag = GravelSegmentTool.buildAnalysisGraph(graph, em, cfg,
                    new GravelSegmentTool.Stats());
            if (cfg.enableConnectors) new ConnectorResolver(ag, cfg.connectorCostBudget).resolve();

            GravelNetworkFilter.Verdict v2 = NetworkFilters.create(cfg, ag, 2000).analyze();
            assertNotNull(v2.v2, "filter_algorithm=V2 must produce V2 diagnostics — the tool is on V2");

            V2Info info = v2.v2;
            assertEquals(10_000, info.floorM, 1e-9, "the configured floor reached the filter");
            assertEquals(3_000, info.accessM, 1e-9, "the configured access threshold reached the filter");

            int roadEdges = 0, qualifying = 0, grid = 0, exits = 0;
            for (int e = 0; e < ag.edgeCount(); e++) {
                if (!v2.road[e]) {
                    assertEquals(-1, info.roadBlockId[e], "non-road edges carry no block id");
                    continue;
                }
                roadEdges++;
                assertTrue(info.roadBlockId[e] >= 0, "every road edge belongs to a block");
                assertTrue(info.roadBlockLenM[e] > 0, "every block has a length");
                if (info.roadBlockQualifies[e]) qualifying++;
                if (v2.gridEdge[e]) grid++;
                // The block facts must agree with the rule they encode.
                if (info.roadBlockQualifies[e])
                    assertTrue(info.roadBlockLenM[e] >= info.floorM, "a qualifying block is >= the floor");
                assertEquals(v2.gridEdge[e], info.gridWhy[e] != null, "a grid edge has a grid reason");
            }
            for (int v = 0; v < ag.nodeCount(); v++) if (info.exitVertex[v]) exits++;

            System.out.printf("[v2 smoke] road edges %d, qualifying %d, grid %d, island exits %d nodes%n",
                    roadEdges, qualifying, grid, exits);
            assertTrue(qualifying > 0, "Tampere contains at least one road block above 10 km");
            assertTrue(grid >= qualifying, "the grid contains at least the qualifying blocks");
            assertTrue(exits > 0, "Tampere has road-reachable island exits");

            // …and the legacy filter must keep producing null V2 diagnostics.
            cfg.filterAlgorithm = GravelAnalysisConfig.FilterAlgorithm.LEGACY;
            assertNull(NetworkFilters.create(cfg, ag, 2000).analyze().v2,
                    "the legacy filter carries no V2 diagnostics");
        } finally {
            hopper.close();
        }
    }
}
