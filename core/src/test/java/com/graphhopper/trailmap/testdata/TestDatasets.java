package com.graphhopper.trailmap.testdata;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.graphhopper.GraphHopper;
import org.junit.jupiter.api.Assertions;
import org.junit.jupiter.api.Assumptions;

import java.io.File;
import java.io.IOException;

/**
 * Resolves a named test dataset (routing_v2 docs/testing/TEST_DATA.md, DATASETS.md) to its graph dir,
 * so tests stop reading the owner's working graph data/graph-cache.
 * <p>
 * Registry: {@code R/data/testdata/datasets.json} (pinned pbfs, written by hq-ghloop dataset-add).
 * Graphs: {@code R/data/testdata/graphs/<dataset>-<fp12>/} with a {@code fingerprint.json}
 * (written by hq-ghloop dataset-import). This picks the dataset's graph whose {@code config} is "dev";
 * if there are several, the newest {@code importedAt}. The {@code current} flag that
 * {@code hq-ghloop datasets} prints is not used: it may be stale. The graph's {@code pbfSha} must equal
 * the registry row's {@code sha256}, else the test fails in any mode.
 * <p>
 * Missing registry, dataset or graph: the test is skipped ({@code Assumptions.abort}), or fails when
 * {@code -Dtestdata.strict=true} (gate runs). A data-date mismatch always fails.
 * <p>
 * Paths are relative to the module dir (core/), which surefire sets, like the tests' other
 * {@code ../../data} paths.
 */
public final class TestDatasets {

    /** routing_v2/data/testdata, relative to graphhopper/core. */
    public static final String DEFAULT_TESTDATA_DIR = "../../data/testdata";
    public static final String STRICT_PROPERTY = "testdata.strict";
    public static final String CONFIG_DEV = "dev";
    static final String DATA_DATE_KEY = "datareader.data.date";

    private static final ObjectMapper JSON = new ObjectMapper();

    private TestDatasets() {
    }

    /** A resolved dataset graph. */
    public static final class Graph {
        public final String dataset;
        /** The graph dir, as a path relative to the module dir when the default testdata dir is used. */
        public final String location;
        /** Expected {@code datareader.data.date} of the graph (from its fingerprint.json). */
        public final String dataDate;
        public final String importedAt;

        Graph(String dataset, String location, String dataDate, String importedAt) {
            this.dataset = dataset;
            this.location = location;
            this.dataDate = dataDate;
            this.importedAt = importedAt;
        }

        @Override
        public String toString() {
            return dataset + " @ " + location + " (data date " + dataDate + ", imported " + importedAt + ")";
        }
    }

    /** The dataset's dev-config graph, from the default registry. Skips (or fails in strict mode) if missing. */
    public static Graph graph(String dataset) {
        return graph(new File(DEFAULT_TESTDATA_DIR), dataset, strict());
    }

    /** Asserts that the loaded graph carries the data date the registry expects for the dataset. */
    public static void assertDataDate(GraphHopper hopper, String dataset) {
        Graph g = graph(dataset);
        assertDataDate(hopper.getProperties().get(DATA_DATE_KEY), g);
    }

    static boolean strict() {
        return Boolean.parseBoolean(System.getProperty(STRICT_PROPERTY, "false"));
    }

    static Graph graph(File testdataDir, String dataset, boolean strict) {
        File registry = new File(testdataDir, "datasets.json");
        if (!registry.isFile())
            return missing(strict, "test-data registry not found at " + registry.getAbsolutePath());
        JsonNode root = readJson(registry);
        JsonNode row = root.path("datasets").path(dataset);
        if (row.isMissingNode() || row.isNull())
            return missing(strict, "dataset '" + dataset + "' is not in " + registry.getAbsolutePath());

        File graphsDir = new File(testdataDir, "graphs");
        File[] dirs = graphsDir.listFiles(File::isDirectory);
        File best = null;
        JsonNode bestFp = null;
        if (dirs != null) {
            for (File d : dirs) {
                String n = d.getName();
                if (!n.startsWith(dataset + "-") || !n.substring(dataset.length() + 1).matches("[0-9a-f]{12}"))
                    continue;
                File fpFile = new File(d, "fingerprint.json");
                if (!fpFile.isFile())
                    continue; // unfinished import
                JsonNode fp = readJson(fpFile);
                if (!dataset.equals(fp.path("dataset").asText()) || !CONFIG_DEV.equals(fp.path("config").asText()))
                    continue;
                if (bestFp == null || fp.path("importedAt").asText().compareTo(bestFp.path("importedAt").asText()) > 0) {
                    best = d;
                    bestFp = fp;
                }
            }
        }
        if (best == null)
            return missing(strict, "no '" + CONFIG_DEV + "' graph for dataset '" + dataset + "' under "
                    + graphsDir.getAbsolutePath() + " (hq-ghloop dataset-import " + dataset + ")");
        // The graph must be built from the pbf the registry pins (any mode, not only strict).
        String pinnedSha = row.path("sha256").asText("");
        String graphSha = bestFp.path("pbfSha").asText("");
        if (pinnedSha.isEmpty() || !pinnedSha.equals(graphSha))
            Assertions.fail("graph " + best + " was built from pbf sha256 '" + graphSha + "', but the registry pins '"
                    + pinnedSha + "' for dataset '" + dataset + "' in " + registry.getAbsolutePath());
        String dataDate = bestFp.path("dataDate").asText("");
        if (dataDate.isEmpty())
            Assertions.fail("graph " + best + " has no dataDate in its fingerprint.json");
        return new Graph(dataset, best.getPath(), dataDate, bestFp.path("importedAt").asText());
    }

    static void assertDataDate(String actualDataDate, Graph expected) {
        Assertions.assertEquals(expected.dataDate, actualDataDate,
                "graph data date (" + DATA_DATE_KEY + ") differs from the registry for " + expected);
    }

    private static Graph missing(boolean strict, String msg) {
        if (strict)
            Assertions.fail(msg + " [-D" + STRICT_PROPERTY + "=true]");
        Assumptions.abort(msg + " — skipping (set -D" + STRICT_PROPERTY + "=true to fail instead)");
        return null; // unreachable
    }

    private static JsonNode readJson(File f) {
        try {
            return JSON.readTree(f);
        } catch (IOException e) {
            throw new IllegalStateException("cannot read " + f.getAbsolutePath(), e);
        }
    }
}
