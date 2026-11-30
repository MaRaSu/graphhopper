/*
 * Trailmap - Gravel Segment Analysis
 *
 * The network-filter contract shared by the legacy filter and the V2 (block-floor) filter.
 * See docs/gravel_segments_anchoring_logic_fix_fable.md §3.
 */
package com.graphhopper.trailmap.analysis.gravel.prune;

/**
 * A gravel network filter: decides, per analysis edge, whether qualifying gravel is kept as a
 * through-route (case A) or as a rescued standalone cluster (case B), then removes the rest.
 *
 * <p>Two implementations exist during the V2 rollout: {@link GravelNetworkFilter} (legacy, the
 * default) and {@link GravelNetworkFilterV2}. Both produce the same {@link
 * GravelNetworkFilter.Verdict} type; V2 additionally fills its {@link
 * GravelNetworkFilter.Verdict#v2} diagnostics. Pick one with {@link NetworkFilters#create}.</p>
 */
public interface NetworkFilter {

    /** Compute the grid and the keep verdicts without mutating the graph. */
    GravelNetworkFilter.Verdict analyze();

    /** Apply a verdict: remove every GRAVEL edge kept by neither case. Returns the removal count. */
    int filter(GravelNetworkFilter.Verdict v);
}
