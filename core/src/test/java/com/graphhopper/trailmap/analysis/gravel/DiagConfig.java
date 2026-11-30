package com.graphhopper.trailmap.analysis.gravel;

import java.io.File;

/**
 * The one place the gravel DIAGNOSTIC tools read their settings from, so a {@code why_way.sh} run
 * uses exactly the settings of the extraction run it is explaining (spec §6). Every value is a
 * system property, so the shell wrappers pass them through as plain {@code -D} flags.
 *
 * <table>
 *   <tr><td>{@code gravel.diag.pbf}</td><td>PBF to analyse</td></tr>
 *   <tr><td>{@code gravel.diag.graph}</td><td>graph-cache directory (importOrLoad)</td></tr>
 *   <tr><td>{@code gravel.size_threshold_m}</td><td>τ, default 2000</td></tr>
 *   <tr><td>{@code gravel.enable_connectors}</td><td>default true</td></tr>
 *   <tr><td>{@code gravel.filter_algorithm}</td><td>LEGACY (default) or V2</td></tr>
 *   <tr><td>{@code gravel.grid_min_block_len_m}</td><td>V2 block floor, default 10000</td></tr>
 *   <tr><td>{@code gravel.access_min_component_cyclic_road_m}</td><td>V2 access threshold, default 3000</td></tr>
 *   <tr><td>{@code gravel.v2_road_carriers} / {@code gravel.v2_access_via_roads}</td><td>V2 steps, default true</td></tr>
 *   <tr><td>{@code gravel.v2_prune_tails}</td><td>V2 tail pruning, default true</td></tr>
 *   <tr><td>{@code gravel.v2_min_loop_gravel_m}</td><td>V2 rule (c) L, default 200 (0 = off)</td></tr>
 *   <tr><td>{@code gravel.v2_connector_loops} / {@code gravel.v2_exit_needs_own_core}</td><td>V2 KC and exit guard, default true</td></tr>
 *   <tr><td>{@code gravel.emit_near_miss}</td><td>needed by the near-miss diagnostic, default false</td></tr>
 * </table>
 */
final class DiagConfig {

    private static final String DATA = "/Users/suomimar/Dropbox/dev/map-server/routing_v2/data";

    final String pbf;
    final String graph;
    final GravelAnalysisConfig cfg;

    private DiagConfig(String pbf, String graph, GravelAnalysisConfig cfg) {
        this.pbf = pbf;
        this.graph = graph;
        this.cfg = cfg;
    }

    static DiagConfig fromSystemProperties() {
        return fromSystemProperties(DATA + "/finland_3.osm.pbf", DATA + "/finland3-analysis-gh");
    }

    /** Same, but for a tool that has its own default extract / graph cache (e.g. the near-miss one). */
    static DiagConfig fromSystemProperties(String defaultPbf, String defaultGraph) {
        GravelAnalysisConfig cfg = new GravelAnalysisConfig();
        cfg.gravelSizeThresholdM = dbl("gravel.size_threshold_m", 2000);
        cfg.enableConnectors = bool("gravel.enable_connectors", true);
        cfg.connectorCostBudget = dbl("gravel.connector_cost_budget", cfg.connectorCostBudget);
        cfg.emitNearMiss = bool("gravel.emit_near_miss", false);
        cfg.urbanDensityResidentialSensitivity =
                dbl("gravel.urban_density_residential_sensitivity", cfg.urbanDensityResidentialSensitivity);
        cfg.filterAlgorithm = GravelSegmentTool.parseFilterAlgorithm(
                System.getProperty("gravel.filter_algorithm", cfg.filterAlgorithm.name()));
        cfg.gridMinBlockLenM = dbl("gravel.grid_min_block_len_m", cfg.gridMinBlockLenM);
        cfg.accessMinComponentCyclicRoadM =
                dbl("gravel.access_min_component_cyclic_road_m", cfg.accessMinComponentCyclicRoadM);
        cfg.v2TrunkM = dbl("gravel.v2_trunk_m", cfg.v2TrunkM);
        cfg.v2OutAndBackRatio = dbl("gravel.v2_out_and_back_ratio", cfg.v2OutAndBackRatio);
        // only a fresh import reads it; a loaded cache keeps the values it was imported with
        cfg.mtkFile = str("gravel.mtk_file", "");
        cfg.validate();
        return new DiagConfig(str("gravel.diag.pbf", defaultPbf), str("gravel.diag.graph", defaultGraph), cfg);
    }

    /** τ, resolved the same way {@code GravelSegmentTool.runBaseline} resolves it. */
    double tau() {
        return cfg.enableStandaloneRescue ? cfg.effectiveIslandThresholdM() : Double.POSITIVE_INFINITY;
    }

    /**
     * Whether the extract is there — and, when it is not, SAY SO on stdout. JUnit's
     * {@code assumeTrue} message goes to the surefire report, which {@code mvn -q} never prints, so a
     * missing PBF would otherwise look exactly like a successful run to anyone reading a wrapper's
     * output. The shell wrappers check the path too; this is the backstop for a direct mvn invocation.
     */
    boolean pbfExists() {
        boolean ok = new File(pbf).exists();
        if (!ok)
            System.out.println("[SKIPPED] PBF not found: " + pbf
                    + " — nothing was analysed. Pass -Dgravel.diag.pbf=<absolute path>.");
        return ok;
    }

    /** The first line of every diagnostic run: what it actually ran with. */
    String effectiveSettings() {
        return "[settings] algorithm=" + cfg.filterAlgorithm
                + " tau=" + cfg.gravelSizeThresholdM
                + " connectors=" + cfg.enableConnectors + " budget=" + cfg.connectorCostBudget
                + " grid_min_block_len_m=" + cfg.gridMinBlockLenM
                + " access_min_component_cyclic_road_m=" + cfg.accessMinComponentCyclicRoadM
                + " v2_trunk_m=" + cfg.v2TrunkM
                + " v2_out_and_back_ratio=" + cfg.v2OutAndBackRatio
                + " legacy_grid_min_component_core_len_m=" + cfg.gridMinComponentCoreLenM
                + " near_miss=" + cfg.emitNearMiss
                + " mtk_file=" + (cfg.mtkFile.isEmpty() ? "off" : cfg.mtkFile)
                + "\n[settings] pbf=" + pbf + " graph=" + graph;
    }

    static double dbl(String key, double def) {
        String v = System.getProperty(key);
        return v == null || v.isEmpty() ? def : Double.parseDouble(v.trim());
    }

    static boolean bool(String key, boolean def) {
        String v = System.getProperty(key);
        return v == null || v.isEmpty() ? def : Boolean.parseBoolean(v.trim());
    }

    static int integer(String key, int def) {
        String v = System.getProperty(key);
        return v == null || v.isEmpty() ? def : Integer.parseInt(v.trim());
    }

    static String str(String key, String def) {
        String v = System.getProperty(key);
        return v == null || v.isEmpty() ? def : v.trim();
    }
}
