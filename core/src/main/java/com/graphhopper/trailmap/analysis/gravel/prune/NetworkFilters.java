/*
 * Trailmap - Gravel Segment Analysis
 *
 * The one place that decides which network filter runs. See
 * docs/gravel_segments_anchoring_logic_fix_fable.md §3 / §5.
 */
package com.graphhopper.trailmap.analysis.gravel.prune;

import com.graphhopper.trailmap.analysis.gravel.GravelAnalysisConfig;
import com.graphhopper.trailmap.analysis.gravel.graph.AnalysisGraph;

/**
 * Factory selecting {@link GravelNetworkFilter} (legacy — the default) or
 * {@link GravelNetworkFilterV2} by {@link GravelAnalysisConfig#filterAlgorithm}.
 *
 * <p>The legacy branch passes the legacy lever {@code gridMinComponentCoreLenM}; the V2 branch
 * passes the V2 levers only. The two floors are different measurements and are never mixed.</p>
 */
public final class NetworkFilters {

    private NetworkFilters() {
    }

    /**
     * @param tau the standalone-rescue threshold already resolved by the caller
     *            ({@code Double.POSITIVE_INFINITY} disables case B)
     */
    public static NetworkFilter create(GravelAnalysisConfig cfg, AnalysisGraph ag, double tau) {
        switch (cfg.filterAlgorithm) {
            case V2:
                return new GravelNetworkFilterV2(ag, tau, cfg.gridMinBlockLenM,
                        cfg.accessMinComponentCyclicRoadM, cfg.v2TrunkM, cfg.v2OutAndBackRatio);
            case LEGACY:
            default:
                return new GravelNetworkFilter(ag, tau, cfg.gridMinComponentCoreLenM);
        }
    }
}
