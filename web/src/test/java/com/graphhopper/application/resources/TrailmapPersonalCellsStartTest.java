package com.graphhopper.application.resources;

import com.graphhopper.application.GraphHopperApplication;
import com.graphhopper.application.GraphHopperServerConfiguration;
import com.graphhopper.application.util.GraphHopperServerTestConfiguration;
import com.graphhopper.routing.TestProfiles;
import com.graphhopper.util.Helper;
import io.dropwizard.testing.DropwizardTestSupport;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.attribute.FileTime;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * Critical (b) of W65 (algo/personal_routing/cells_retention_proposal.md): the real server application, started on a
 * cells disk directory holding files older than 7 days, with zero personal requests, deletes those files and their
 * emptied uid folders at start; fresh files stay. Three ways: (i) normal, (ii) an empty cells secret, (iii) no
 * {@code cells_source} at all. Only the start hook (Jersey ForcedAutoDiscoverable) can do it here: no request is made.
 * Dummy uids and files only.
 */
public class TrailmapPersonalCellsStartTest {

    private static final String GH = "./target/personal-cells-start-gh/";
    private static final long DAY = 86_400_000L;

    @BeforeAll
    @AfterAll
    static void cleanUp() {
        Helper.removeDir(new File(GH));
    }

    private static GraphHopperServerConfiguration config(Path disk, String variant) {
        GraphHopperServerConfiguration config = new GraphHopperServerTestConfiguration();
        config.getGraphHopperConfiguration().
                putObject("datareader.file", "../core/files/andorra.osm.pbf").
                putObject("graph.location", GH).
                putObject("import.osm.ignored_highways", "").
                putObject("personal_routing.cells_disk_dir", disk.toString()).
                setProfiles(List.of(TestProfiles.constantSpeed("car")));
        switch (variant) {
            case "normal":
                // nothing answers on port 1: no request is made anyway
                config.getGraphHopperConfiguration().putObject("personal_routing.cells_source", "http://127.0.0.1:1/internal/cells")
                        .putObject("personal_routing.cells_secret_env", "PATH");
                break;
            case "empty secret":
                config.getGraphHopperConfiguration().putObject("personal_routing.cells_source", "http://127.0.0.1:1/internal/cells")
                        .putObject("personal_routing.cells_secret_env", "GH_CELLS_SECRET_NOT_SET_IN_TESTS");
                break;
            case "no cells_source":
                break;
            default:
                throw new IllegalArgumentException(variant);
        }
        return config;
    }

    private static void plant(Path f, long ageMillis) throws Exception {
        Files.createDirectories(f.getParent());
        Files.writeString(f, "dummy");
        Files.setLastModifiedTime(f, FileTime.fromMillis(System.currentTimeMillis() - ageMillis));
    }

    @Test
    void expiredFilesGoAtStartWithoutAnyRequest() throws Exception {
        for (String variant : new String[]{"normal", "empty secret", "no cells_source"}) {
            Path disk = Files.createTempDirectory("personal-cells-start");
            try {
                plant(disk.resolve("dummyOld").resolve("a.csv.gz"), 8 * DAY);
                plant(disk.resolve("dummyOld").resolve("a.meta"), 8 * DAY);
                plant(disk.resolve("dummyOld").resolve("a.meta777.tmp"), 8 * DAY);
                plant(disk.resolve("dummyMixed").resolve("old.csv.gz"), 30 * DAY);
                plant(disk.resolve("dummyMixed").resolve("old.meta"), 30 * DAY);
                plant(disk.resolve("dummyMixed").resolve("new.csv.gz"), DAY);
                plant(disk.resolve("dummyMixed").resolve("new.meta"), DAY);
                Files.createDirectories(disk.resolve("dummyEmpty"));

                DropwizardTestSupport<GraphHopperServerConfiguration> app =
                        new DropwizardTestSupport<>(GraphHopperApplication.class, config(disk, variant));
                app.before();
                try {
                    long deadline = System.currentTimeMillis() + 10_000;
                    while (Files.exists(disk.resolve("dummyOld")) && System.currentTimeMillis() < deadline)
                        Thread.sleep(20);
                    assertFalse(Files.exists(disk.resolve("dummyOld")), variant + ": expired files and their folder");
                    assertFalse(Files.exists(disk.resolve("dummyEmpty")), variant + ": an empty uid folder");
                    assertFalse(Files.exists(disk.resolve("dummyMixed").resolve("old.csv.gz")), variant);
                    assertFalse(Files.exists(disk.resolve("dummyMixed").resolve("old.meta")), variant);
                    assertTrue(Files.exists(disk.resolve("dummyMixed").resolve("new.csv.gz")), variant + ": fresh files stay");
                    assertTrue(Files.exists(disk.resolve("dummyMixed").resolve("new.meta")), variant);
                } finally {
                    app.after();
                }
            } finally {
                Helper.removeDir(disk.toFile());
            }
        }
    }
}
