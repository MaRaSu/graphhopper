package com.graphhopper.trailmap.analysis.gravel;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/**
 * Regression guard for the load-bearing near-miss claim: <b>turning the near-miss passes on must not
 * change the baseline gravel-segments output.</b> BikeComplete adds the two extra tilesets beside the
 * existing one, so the original {@code gravel} layer has to stay exactly as it was.
 *
 * <p>This is not obvious from the code: {@code gravel.emit_near_miss=true} enables the
 * {@code urban_density} calculation, which adds an encoded value and a post-import pass over the whole
 * graph. The claim is that this never feeds back into the baseline classification. This test runs the
 * same fixture twice — once baseline-only, once with the near-miss passes — into separate graph caches
 * and output directories, and compares the four baseline artifacts byte for byte. All four writers emit
 * sorted collections ({@code TreeSet}/{@code TreeMap}), so byte equality is a legitimate assertion and
 * not an accident of iteration order.</p>
 *
 * <p>The test is <b>differential</b>: it compares two runs of whatever the code currently does, so it
 * stays valid across changes to the network filter (grid/anchoring/τ) — those move both runs together.
 * It does not assert any particular way is kept.</p>
 *
 * <p>Fixture note: Monaco is small and urban, so the near-miss <i>candidate</i> set it produces may
 * well be empty (the default candidate gate is {@code urban_density=RURAL}). That does not weaken the
 * guard — the point is that the baseline is untouched and the extra passes ran — but the qualifying-way
 * count is printed so a vacuous run is visible rather than silent.</p>
 */
class GravelNearMissBaselineUnchangedTest {

    private static final String MONACO = "../core/files/monaco.osm.gz";

    /** The four artifacts that make up the baseline (unchanged) output contract. */
    private static final String[] BASELINE_ARTIFACTS = {
            "qualifying_ways.json",
            "logical_roads.json",
            "way_attributes.json",
            "retained_segments.json"};

    /** Artifacts that must appear only when the near-miss passes are enabled. */
    private static final String[] NEAR_MISS_ARTIFACTS = {
            "near_miss_ways.json",
            "near_miss_logical_roads.json",
            "near_miss_way_attributes.json",
            "near_miss_retained_segments.json",
            "near_miss_connector_ways.json",
            "near_miss_connector_logical_roads.json",
            "near_miss_connector_way_attributes.json",
            "near_miss_connector_retained_segments.json"};

    @Test
    void enablingNearMissLeavesTheBaselineOutputIdentical(@TempDir Path tmp) throws Exception {
        File baselineOut = run(tmp, "baseline", false);
        File nearMissOut = run(tmp, "nearmiss", true);

        System.out.println("=== near-miss baseline-unchanged guard ===");
        System.out.println("baseline qualifying ways: " + countWayIds(baselineOut));

        for (String name : BASELINE_ARTIFACTS) {
            File fromBaselineRun = new File(baselineOut, name);
            File fromNearMissRun = new File(nearMissOut, name);
            assertTrue(fromBaselineRun.exists(), name + " written by the baseline-only run");
            assertTrue(fromNearMissRun.exists(), name + " written by the near-miss run");
            assertArrayEquals(
                    Files.readAllBytes(fromBaselineRun.toPath()),
                    Files.readAllBytes(fromNearMissRun.toPath()),
                    name + " must be byte-identical with and without gravel.emit_near_miss "
                            + "(the near-miss passes are additive; enabling urban_density must not "
                            + "feed back into the baseline classification)");
        }

        // Proof the extra passes actually ran — otherwise the comparison above is trivially true.
        for (String name : NEAR_MISS_ARTIFACTS)
            assertTrue(new File(nearMissOut, name).exists(),
                    name + " written by the near-miss run (so the pass really executed)");

        // ...and that a baseline-only run emits none of them.
        for (String name : NEAR_MISS_ARTIFACTS)
            assertFalse(new File(baselineOut, name).exists(),
                    name + " must not be written when gravel.emit_near_miss is off");
    }

    /** Run the tool into its own graph cache + output dir. Returns the output dir. */
    private File run(Path tmp, String tag, boolean nearMiss) throws Exception {
        File graphDir = tmp.resolve(tag + "-gh").toFile();
        File outDir = tmp.resolve(tag + "-out").toFile();

        List<String> args = new ArrayList<>();
        args.add("datareader.file=" + MONACO);
        args.add("graph.location=" + graphDir.getAbsolutePath());
        args.add("out.dir=" + outDir.getAbsolutePath());
        args.add("gravel.size_threshold_m=50");
        if (nearMiss) {
            args.add("gravel.emit_near_miss=true");
            // Pin the thread count: the default is cores-1, which makes the run machine-dependent.
            args.add("gravel.urban_density_threads=1");
        }
        // Separate graph caches are required, not just tidy: the near-miss run imports an extra
        // encoded value (urban_density), so the two graphs are not interchangeable.
        GravelSegmentTool.main(args.toArray(new String[0]));
        return outDir;
    }

    private int countWayIds(File outDir) throws Exception {
        JsonNode ways = new ObjectMapper().readTree(new File(outDir, "qualifying_ways.json"));
        return ways.has("way_ids") ? ways.get("way_ids").size() : 0;
    }
}
