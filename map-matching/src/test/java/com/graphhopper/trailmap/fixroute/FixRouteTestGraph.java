package com.graphhopper.trailmap.fixroute;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.PropertyNamingStrategies;
import com.fasterxml.jackson.dataformat.yaml.YAMLFactory;
import com.graphhopper.GraphHopper;
import com.graphhopper.GraphHopperConfig;
import com.graphhopper.jackson.GraphHopperModule;
import com.graphhopper.jackson.Jackson;
import com.graphhopper.trailmap.TrailmapGraphHopper;
import com.graphhopper.trailmap.shared.TrailmapImportRegistry;
import com.graphhopper.trailmap.testdata.TestDatasets;
import com.graphhopper.util.CustomModel;

import java.io.File;
import java.io.FileInputStream;

/**
 * Opens a graph READ-ONLY for {@code /fix_route} tests (never imports, never writes). Same setup as the
 * {@code /convert_track} validation tests.
 *
 * <p>Runs on the Finland fixture dataset fi-2026-09-27 (docs/testing/DATASETS.md), resolved by TestDatasets.
 * {@code -Dfix.graph=<dir>} overrides it (e.g. the barrier S1 graph); then the dataset's data-date check is skipped.
 */
final class FixRouteTestGraph {

    static final String DATASET = "fi-2026-09-27";
    // barrier/impl experiment: -Dfix.graph / -Dfix.config point the tests at the S1 graph (read-only)
    static final String GRAPH_OVERRIDE = System.getProperty("fix.graph");
    static final String CONFIG_FILE = System.getProperty("fix.config", "../trailmap-config.yml");

    private static final ObjectMapper GH_JSON = Jackson.newObjectMapper();

    private FixRouteTestGraph() {
    }

    /** The override, else the dataset's graph (TestDatasets skips, or fails in strict mode, if it is missing). */
    static String graphLocation() {
        return GRAPH_OVERRIDE != null ? GRAPH_OVERRIDE : TestDatasets.graph(DATASET).location;
    }

    static boolean available() {
        return new File(graphLocation(), "properties").isFile();
    }

    static GraphHopper open() throws Exception {
        ObjectMapper yaml = new ObjectMapper(new YAMLFactory());
        yaml.setPropertyNamingStrategy(PropertyNamingStrategies.SNAKE_CASE);
        yaml.registerModule(new GraphHopperModule());
        JsonNode gh = yaml.readTree(new FileInputStream(CONFIG_FILE)).get("graphhopper");
        GraphHopperConfig config = yaml.treeToValue(gh, GraphHopperConfig.class);
        config.putObject("graph.location", graphLocation());
        GraphHopper hopper = new TrailmapGraphHopper();
        hopper.setImportRegistry(new TrailmapImportRegistry());
        hopper.setAllowWrites(false);
        hopper.init(config);
        if (!hopper.load()) throw new IllegalStateException("graph could not be loaded (never imported by tests)");
        if (GRAPH_OVERRIDE == null) TestDatasets.assertDataDate(hopper, DATASET);
        return hopper;
    }

    /** Client custom model JSON → GH {@link CustomModel}, via GH's own Jackson setup. */
    static CustomModel customModel(JsonNode json) {
        if (json == null || json.isNull()) return null;
        try {
            return GH_JSON.treeToValue(json, CustomModel.class);
        } catch (Exception e) {
            throw new IllegalArgumentException("bad custom_model: " + e.getMessage(), e);
        }
    }
}
