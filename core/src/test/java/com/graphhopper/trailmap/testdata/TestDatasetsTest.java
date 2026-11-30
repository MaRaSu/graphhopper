package com.graphhopper.trailmap.testdata;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.opentest4j.AssertionFailedError;
import org.opentest4j.TestAbortedException;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import static org.junit.jupiter.api.Assertions.*;

/** Pure unit test for the {@link TestDatasets} resolver on a temp-dir registry. */
public class TestDatasetsTest {

    private static final String DS = "fi-2026-09-27";
    private static final String SHA = "c1a057ab365c90846b66cda75012be7041fe305e1f0e38167d2ea4352522e662";

    @TempDir
    Path tmp;

    private void registry(String... names) throws IOException {
        StringBuilder sb = new StringBuilder("{\"datasets\":{");
        for (int i = 0; i < names.length; i++) {
            if (i > 0) sb.append(',');
            sb.append('"').append(names[i]).append("\":{\"pbf\":\"pbfs/").append(names[i])
                    .append(".osm.pbf\",\"sha256\":\"").append(SHA).append("\"}");
        }
        Files.writeString(tmp.resolve("datasets.json"), sb.append("}}").toString());
    }

    private File graphDir(String dirName, String dataset, String config, String dataDate, String importedAt) throws IOException {
        return graphDir(dirName, dataset, config, dataDate, importedAt, SHA);
    }

    private File graphDir(String dirName, String dataset, String config, String dataDate, String importedAt,
                          String pbfSha) throws IOException {
        Path d = Files.createDirectories(tmp.resolve("graphs").resolve(dirName));
        Files.writeString(d.resolve("fingerprint.json"), "{\"dataset\":\"" + dataset + "\",\"pbfSha\":\"" + pbfSha
                + "\",\"config\":\"" + config
                + "\",\"dataDate\":\"" + dataDate + "\",\"importedAt\":\"" + importedAt + "\"}");
        return d.toFile();
    }

    @Test
    void found_picksNewestDevGraph() throws IOException {
        registry(DS, "tampere-2026-06");
        graphDir(DS + "-aaaaaaaaaaaa", DS, "dev", "2026-09-27T20:23:36Z", "2026-10-31T19:51:41.242Z");
        File newest = graphDir(DS + "-bbbbbbbbbbbb", DS, "dev", "2026-09-27T20:23:36Z", "2026-11-02T08:00:00.000Z");
        graphDir(DS + "-cccccccccccc", DS, "prod", "2026-09-27T20:23:36Z", "2026-11-05T08:00:00.000Z");
        Files.createDirectories(tmp.resolve("graphs").resolve(".incoming-" + DS + "-dddddddddddd"));
        Files.createDirectories(tmp.resolve("graphs").resolve(DS + "-eeeeeeeeeeee")); // no fingerprint: unfinished

        TestDatasets.Graph g = TestDatasets.graph(tmp.toFile(), DS, false);
        assertEquals(newest.getPath(), g.location);
        assertEquals("2026-09-27T20:23:36Z", g.dataDate);
        TestDatasets.assertDataDate("2026-09-27T20:23:36Z", g);
    }

    @Test
    void missingRegistry_skips_orFailsWhenStrict() {
        assertThrows(TestAbortedException.class, () -> TestDatasets.graph(tmp.toFile(), DS, false));
        assertThrows(AssertionFailedError.class, () -> TestDatasets.graph(tmp.toFile(), DS, true));
    }

    @Test
    void missingDataset_skips_orFailsWhenStrict() throws IOException {
        registry("tampere-2026-06");
        graphDir(DS + "-aaaaaaaaaaaa", DS, "dev", "2026-09-27T20:23:36Z", "2026-10-31T19:51:41.242Z");
        assertThrows(TestAbortedException.class, () -> TestDatasets.graph(tmp.toFile(), DS, false));
        assertThrows(AssertionFailedError.class, () -> TestDatasets.graph(tmp.toFile(), DS, true));
    }

    @Test
    void missingDevGraph_skips_orFailsWhenStrict() throws IOException {
        registry(DS);
        graphDir(DS + "-cccccccccccc", DS, "prod", "2026-09-27T20:23:36Z", "2026-11-05T08:00:00.000Z");
        assertThrows(TestAbortedException.class, () -> TestDatasets.graph(tmp.toFile(), DS, false));
        assertThrows(AssertionFailedError.class, () -> TestDatasets.graph(tmp.toFile(), DS, true));
    }

    @Test
    void pbfShaMismatch_failsInAnyMode() throws IOException {
        registry(DS);
        graphDir(DS + "-aaaaaaaaaaaa", DS, "dev", "2026-09-27T20:23:36Z", "2026-10-31T19:51:41.242Z",
                "0000000000000000000000000000000000000000000000000000000000000000");
        assertThrows(AssertionFailedError.class, () -> TestDatasets.graph(tmp.toFile(), DS, false));
        assertThrows(AssertionFailedError.class, () -> TestDatasets.graph(tmp.toFile(), DS, true));
    }

    @Test
    void dataDateMismatch_fails() throws IOException {
        registry(DS);
        graphDir(DS + "-aaaaaaaaaaaa", DS, "dev", "2026-09-27T20:23:36Z", "2026-10-31T19:51:41.242Z");
        TestDatasets.Graph g = TestDatasets.graph(tmp.toFile(), DS, false);
        assertThrows(AssertionFailedError.class, () -> TestDatasets.assertDataDate("2026-10-25T20:00:00Z", g));
        assertThrows(AssertionFailedError.class, () -> TestDatasets.assertDataDate("", g));
    }
}
