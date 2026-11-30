package com.graphhopper.trailmap.analysis.gravel;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Real-extract run on the Tampere PBF (a Finnish area with genuine gravel networks,
 * forestry dead-ends, and asphalt roads). Skips automatically where the extract is absent
 * (e.g. CI). Outputs are written to data/gravel-out for inspection and way-ID verification.
 */
class GravelSegmentToolTampereTest {

    private static final String DATA = "/Users/suomimar/Dropbox/dev/map-server/routing_v2/data";
    private static final String PBF = DATA + "/tampere.osm.pbf";

    @Test
    void extractTampereGravelNetwork() throws Exception {
        File pbf = new File(PBF);
        assumeTrue(pbf.exists(), "tampere.osm.pbf not present — skipping real-extract run");

        GravelAnalysisConfig cfg = new GravelAnalysisConfig();
        // DEBUG config: Step 1 (case A) + Step 2 (standalone τ = 2 km); Step 3 (connectors) OFF.
        cfg.gravelSizeThresholdM = 2000;
        cfg.enableStandaloneRescue = true;
        cfg.enableConnectors = false;
        cfg.validate();

        File graphDir = new File(DATA, "tampere-analysis-gh");
        File outDir = new File(DATA, "gravel-out");

        GravelSegmentTool.Stats st = GravelSegmentTool.run(cfg, PBF, graphDir.getAbsolutePath(), outDir);

        System.out.println("=== Tampere gravel extraction ===");
        System.out.println("nodes=" + st.nodes + " workingEdges=" + st.workingEdges);
        System.out.println("roles: TARGET=" + st.targetEdges + " ANCHOR=" + st.anchorEdges
                + " IGNORED=" + st.ignoredEdges);
        System.out.println("prunedNotNetwork=" + st.prunedNotNetwork
                + " (dead-ends / isolated stubs)");
        System.out.println("logicalRoads=" + st.logicalRoads + " qualifyingWays=" + st.qualifyingWays);
        System.out.println("output: " + st.waysFile.getAbsolutePath());

        assertTrue(st.targetEdges > 0, "Tampere should contain qualifying gravel edges");
        assertTrue(st.qualifyingWays > 0, "expected a non-empty qualifying way set");
        assertTrue(st.waysFile.exists() && st.roadsFile.exists());

        // --- Step 1 oracles (goal §6 case A): gravel must be 2-edge-connected to the road grid. ---
        Set<Long> qualifying = readWayIds(st.waysFile);
        // Every reported dead-end drops: it reaches the grid only one way (often via a road stub,
        // which is not part of the grid).
        assertFalse(qualifying.contains(41428429L), "Hirviniemenranta dead-end -> dropped");
        assertFalse(qualifying.contains(79735420L), "Kivivuorentie dead-end -> dropped");
        assertFalse(qualifying.contains(986643062L), "Haulaniementie dead-end -> dropped");
        assertFalse(qualifying.contains(211468847L), "Kirjoniementie dead-end -> dropped");
        assertFalse(qualifying.contains(41035427L), "Junkkarintie dead-end -> dropped");
        // Dead-end whose only "loop" is a ~10 m turnaround: cyclic core (~278 m) < τ -> dropped.
        assertFalse(qualifying.contains(145212615L), "dead-end with tiny turnaround -> dropped");
        // Dead-end ending at an isolated ~63 m service loop (parking/turning yard). That stray road
        // loop is 2-edge-connected in isolation but its component core < gridMinComponentCoreLenM, so
        // it is NOT grid and cannot anchor the dead-end as a false second junction (Option B).
        assertFalse(qualifying.contains(329963439L), "dead-end via isolated tiny road loop -> dropped");
        // access=private gravel service network: bike_access is false both ways (BikeAccessParser),
        // so the access pre-gate makes it IGNORED — excluded from output AND connectivity.
        assertFalse(qualifying.contains(670296455L), "access=private way -> not bike-traversable -> dropped");
        // With the surface gate relaxed to "non-asphalt", the Salmuksentie loop's GROUND-surface
        // tracks are now TARGET, so it's a native gravel loop (> τ) kept by Step 2 — no connectors.
        assertTrue(qualifying.contains(743395639L), "Salmuksentie kept as native gravel (Step 2)");

        // --- connectivity prop (through-route vs standalone island) ---
        Map<Long, String> conn = readConnectivity(st.attrsFile);
        long through = conn.values().stream().filter("through"::equals).count();
        long island = conn.values().stream().filter("island"::equals).count();
        System.out.println("connectivity: through=" + through + " island=" + island
                + " mixed=" + st.mixedConnectivityWays);
        assertTrue(through > 0 && island > 0, "both connectivity classes present");
        // Salmuksentie is a standalone gravel loop rescued by Step 2 (case B) -> island.
        assertEquals("island", conn.get(743395639L), "Salmuksentie standalone loop -> island");
    }

    /**
     * The same extract under the V2 filter (spec §9.2). The predictions were written down BEFORE the
     * run: every dead-end oracle stays dropped, the parking-loop case 329963439 stays dropped (its
     * road loop is 63 m — far below both the legacy component floor and the V2 block floor), and
     * Salmuksentie 743395639 stays an island. A flip here is investigated with why_way.sh, never
     * re-blessed (spec §2.6).
     */
    @Test
    void extractTampereUnderV2() throws Exception {
        File pbf = new File(PBF);
        assumeTrue(pbf.exists(), "tampere.osm.pbf not present — skipping real-extract run");

        GravelAnalysisConfig cfg = new GravelAnalysisConfig();
        cfg.gravelSizeThresholdM = 2000;
        cfg.enableStandaloneRescue = true;
        cfg.enableConnectors = false;               // same debug config as the legacy run above
        cfg.filterAlgorithm = GravelAnalysisConfig.FilterAlgorithm.V2;
        cfg.gridMinBlockLenM = 10_000;
        cfg.accessMinComponentCyclicRoadM = 3_000;
        cfg.validate();

        // V2 closes permit edges from the gravel_permit encoded value (2026-11-30), which the shared
        // data/tampere-analysis-gh cache predates: the V2 run imports its own graph under target/ (≈ 15 s, once)
        // and writes its output there too, never into data/.
        File graphDir = new File("target/tampere-analysis-permit-gh");
        File outDir = new File("target/gravel-out-v2");
        GravelSegmentTool.Stats st = GravelSegmentTool.run(cfg, PBF, graphDir.getAbsolutePath(), outDir);

        Set<Long> qualifying = readWayIds(st.waysFile);
        System.out.println("=== Tampere under V2 === qualifyingWays=" + st.qualifyingWays
                + " logicalRoads=" + st.logicalRoads + " prunedNotNetwork=" + st.prunedNotNetwork);

        assertFalse(qualifying.contains(41428429L), "Hirviniemenranta dead-end -> still dropped");
        assertFalse(qualifying.contains(79735420L), "Kivivuorentie dead-end -> still dropped");
        assertFalse(qualifying.contains(986643062L), "Haulaniementie dead-end -> still dropped");
        assertFalse(qualifying.contains(41035427L), "Junkkarintie dead-end -> still dropped");
        assertFalse(qualifying.contains(145212615L), "dead-end with tiny turnaround -> still dropped");
        assertFalse(qualifying.contains(329963439L), "dead-end via the 63 m service loop -> still dropped");
        assertFalse(qualifying.contains(670296455L), "access=private -> still not bike-traversable");
        assertTrue(qualifying.contains(743395639L), "Salmuksentie still kept");

        Map<Long, String> conn = readConnectivity(st.attrsFile);
        assertEquals("island", conn.get(743395639L), "Salmuksentie still an island under V2");

        // --- THE ONE ORACLE THAT FLIPS. Investigated with why_way.sh before being written down
        //     (spec §2.6: a flip is investigated, never re-blessed):
        //
        //       legacy               keptA=0 keptB=0  standalone core    0 m  -> DROPPED
        //       V2, carriers OFF     keptA=0 keptB=0  standalone core   61 m  -> DROPPED
        //       V2, carriers ON      keptA=0 keptB=1  standalone core 5221 m  -> KEPT as island
        //
        //     Cause: Step 1 alone (gravel.v2_road_carriers). This cluster holds 5221 m of GRAVEL on
        //     loops that close through non-grid roads; legacy counted none of it because it looked
        //     for cycles in gravel only. It is not a through-route under V2 either (keptA stays 0) —
        //     it is emitted as an island, which is what Step 1 was specified to do. Whether a 5.2 km
        //     gravel island at the end of Kirjoniementie SHOULD be emitted is the owner's call; this
        //     test pins the fact and its cause so neither can drift silently.
        //
        //       V2, carriers ON, tail prune ON (W54, 2026-11-20): w211468847 DROPPED (keptB 0/1) — a 115 m spur
        //       from the island to a loop of 88 m gravel (w211468849) closing via a 158 m non-grid road
        //       (w211468852); judged as an island its loops are < τ (goal §8). The island 211468837/27060485
        //       stays kept, core 5221 m. Investigated with why_way.sh before and after (W54 runs), never
        //       re-blessed. So the island is now pinned on Hirviniementie 211468837, the island's own loop way.
        //       b5 V2 (port5, 2026-11-30; why_way on the permit-aware graph, connectors off): w211468837 KEPT, now
        //       THROUGH (keptA 9/9): its gravel lies in a road+gravel biconnected block ≥ the 10 km floor, so its
        //       vertices are grid by rule (c) (gravel_v2 A86 "roads do count", b5 reviewed by the owner on page v14).
        //       Kept as before; the class changes from island to through.
        assertTrue(qualifying.contains(211468837L),
                "Kirjoniementie (Hirviniementie 211468837): kept under V2. Owner decision, see §11.");
        assertEquals("through", conn.get(211468837L), "b5: through, its loops form a road+gravel block ≥ floor (c)");
        assertFalse(qualifying.contains(211468847L),
                "Kirjoniementie spur 211468847: a 115 m spur to an 88 m loop is a dead end (goal §8), V2 tail prune");
        // Removed with the b5 V2 (port5, 2026-11-30): the W54/W55 cause pins that re-ran V2 with v2RoadCarriers,
        // v2PruneTails and v2MinLoopGravelM toggled. Those levers no longer exist, so the causes they isolated cannot
        // be switched off; the two oracles above (211468837 kept as an island, 211468847 dropped) stay.
    }

    private static Map<Long, String> readConnectivity(File attrsFile) throws Exception {
        JsonNode ways = new ObjectMapper().readTree(attrsFile).get("ways");
        Map<Long, String> out = new HashMap<>();
        for (java.util.Iterator<String> it = ways.fieldNames(); it.hasNext(); ) {
            String k = it.next();
            JsonNode c = ways.get(k).get("connectivity");
            if (c != null) out.put(Long.parseLong(k), c.asText());
        }
        return out;
    }

    private static Set<Long> readWayIds(File waysFile) throws Exception {
        JsonNode root = new ObjectMapper().readTree(waysFile);
        Set<Long> ids = new HashSet<>();
        for (JsonNode n : root.get("way_ids")) ids.add(n.asLong());
        return ids;
    }
}
