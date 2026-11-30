package com.graphhopper.resources;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.dataformat.yaml.YAMLFactory;
import com.graphhopper.GHResponse;
import com.graphhopper.GraphHopperConfig;
import com.graphhopper.jackson.Jackson;
import com.graphhopper.jackson.ResponsePathSerializer;
import org.junit.jupiter.api.Test;

import java.io.File;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/**
 * Route-type answers (/route, /match, /isochrone, autoroute, personal route) carry config.getCopyrights() in
 * info.copyrights. Trailmap's graph also uses National Land Survey of Finland MTK data (CC BY 4.0), so both
 * Trailmap configs replace GraphHopper's default list with one that adds the NLS line, and nothing else.
 */
public class TrailmapCopyrightsConfigTest {
    static final String ROOT = System.getProperty("bon.root", "");
    static final List<String> EXPECTED = List.of("GraphHopper", "OpenStreetMap contributors",
            "National Land Survey of Finland, Topographic Database");

    private static GraphHopperConfig load(File cfg) throws Exception {
        ObjectMapper yaml = Jackson.initObjectMapper(new ObjectMapper(new YAMLFactory()));
        return yaml.treeToValue(yaml.readTree(cfg).get("graphhopper"), GraphHopperConfig.class);
    }

    private static void assertRouteInfoCopyrights(GraphHopperConfig config) {
        assertEquals(EXPECTED, config.getCopyrights());
        // what a route answer serialises, from the same list RouteResource passes
        JsonNode json = Jackson.newObjectMapper().valueToTree(ResponsePathSerializer.jsonObject(new GHResponse(),
                new ResponsePathSerializer.Info(config.getCopyrights(), 0, null), false, false, false, true, 1e5));
        assertEquals(Jackson.newObjectMapper().valueToTree(EXPECTED), json.get("info").get("copyrights"));
    }

    @Test
    void stockDefaultIsUnchanged() {
        assertEquals(List.of("GraphHopper", "OpenStreetMap contributors"), new GraphHopperConfig().getCopyrights());
    }

    @Test
    void devConfigAddsNls() throws Exception {
        File cfg = new File("../trailmap-config.yml");
        if (!cfg.exists())
            cfg = new File(new File(getClass().getProtectionDomain().getCodeSource().getLocation().toURI()), "../../../trailmap-config.yml");
        assumeTrue(cfg.exists(), "trailmap-config.yml not here");
        GraphHopperConfig dev = load(cfg);
        assertRouteInfoCopyrights(dev);
        // gh-test serves this config on a public port: no personal cells there (hq-ghloop passes cells_dir for 8999)
        assertEquals("", dev.getString("personal_routing.cells_dir", ""), "dev config must leave cells_dir unset");
    }

    @Test
    void productionConfigAddsNls() throws Exception {
        File prod = new File(System.getProperty("bon.prod_config", ROOT + "/gh-src/trailmap_prod_config.yml"));
        assumeTrue(prod.exists(), "production config not here");
        assertRouteInfoCopyrights(load(prod));
    }
}
