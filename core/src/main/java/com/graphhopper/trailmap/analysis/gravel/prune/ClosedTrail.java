/*
 * Trailmap - Gravel Segment Analysis
 *
 * Ported unchanged from the gravel_v2 prototype (round 2 candidate b2, used by round 5's b5; hq-exp gravel_v2/b4
 * prototype/gravel_v2/b2/ClosedTrail.java). The owner's island size rule (A74, 2026-11-22): "a single loop meeting the
 * size criteria", "Not same edge twice: Yes, same junction twice is ok".
 */
package com.graphhopper.trailmap.analysis.gravel.prune;

import java.util.*;

/**
 * Most gravel metres on one closed trail of a small multigraph (no edge twice, junctions may repeat).
 * A closed trail is a connected subgraph with even degrees. Exact frontier dynamic program over the edges, state =
 * component label and parity per open vertex. A beam makes the result a lower bound ({@code exact=false}).
 */
final class ClosedTrail {

    static final class Res {
        double m;          // best closed trail found
        boolean exact;     // m is the maximum
    }

    /** best over growing beams; stops at once when a trail ≥ tau is found (the status is all that matters there). */
    static Res solve(int[] a, int[] b, double[] w, double tau) {
        Res r = new Res();
        r.m = cycleBound(a, b, w);
        if (r.m >= tau) return r;
        for (int beam : new int[]{50, 1000, 30000, 500000}) {
            Res x = dp(a, b, w, beam, tau);
            if (x == null) return r;         // too large for the program: status stays "undecided" (exact=false)
            if (x.m > r.m) r.m = x.m;
            if (r.m >= tau || x.exact) {
                r.exact = x.exact;
                return r;
            }
        }
        return r;
    }

    /** gravel on the best fundamental cycle of a BFS forest, a valid closed trail (a quick lower bound). */
    static double cycleBound(int[] a, int[] b, double[] w) {
        Map<Integer, Integer> id = new HashMap<>();
        int ne = a.length;
        int[] x = new int[ne], y = new int[ne];
        for (int i = 0; i < ne; i++) {
            x[i] = id.computeIfAbsent(a[i], k -> id.size());
            y[i] = id.computeIfAbsent(b[i], k -> id.size());
        }
        int n = id.size();
        List<List<int[]>> adj = new ArrayList<>();
        for (int v = 0; v < n; v++) adj.add(new ArrayList<>());
        for (int i = 0; i < ne; i++) {
            adj.get(x[i]).add(new int[]{y[i], i});
            if (x[i] != y[i]) adj.get(y[i]).add(new int[]{x[i], i});
        }
        double[] d = new double[n];
        int[] dep = new int[n], par = new int[n];
        double[] parW = new double[n];
        int[] parE = new int[n];
        Arrays.fill(dep, -1);
        double best = 0;
        for (int s = 0; s < n; s++) {
            if (dep[s] >= 0) continue;
            ArrayDeque<Integer> q = new ArrayDeque<>();
            dep[s] = 0;
            par[s] = -1;
            parE[s] = -1;
            q.add(s);
            while (!q.isEmpty()) {
                int v = q.poll();
                for (int[] t : adj.get(v)) {
                    if (dep[t[0]] >= 0) continue;
                    dep[t[0]] = dep[v] + 1;
                    par[t[0]] = v;
                    parE[t[0]] = t[1];
                    parW[t[0]] = w[t[1]];
                    q.add(t[0]);
                }
            }
        }
        for (int i = 0; i < ne; i++) {
            if (parE[x[i]] == i || parE[y[i]] == i) continue;
            double s = w[i];
            int p = x[i], q = y[i];
            while (p != q) {
                if (dep[p] >= dep[q]) {
                    s += parW[p];
                    p = par[p];
                } else {
                    s += parW[q];
                    q = par[q];
                }
            }
            best = Math.max(best, s);
        }
        return best;
    }

    private static Res dp(int[] a0, int[] b0, double[] w0, int beam, double tau) {
        List<int[]> ends = new ArrayList<>();
        List<Double> ws = new ArrayList<>();
        reduce(a0, b0, w0, ends, ws);
        Res r = new Res();
        r.exact = true;
        int ne = ends.size();
        if (ne == 0) return r;
        if (ne > 6000) return null;
        int[] seq = order(ends);
        Map<Integer, Integer> last = new HashMap<>();
        for (int k = 0; k < ne; k++) for (int u : ends.get(seq[k])) last.put(u, k);
        List<Integer> front = new ArrayList<>();
        Map<Key, Double> states = new HashMap<>();
        states.put(new Key(new byte[0]), 0.0);
        for (int k = 0; k < ne; k++) {
            int a = ends.get(seq[k])[0], b = ends.get(seq[k])[1];
            double w = ws.get(seq[k]);
            for (int u : new int[]{a, b})
                if (!front.contains(u)) {
                    front.add(u);
                    Map<Key, Double> ext = new HashMap<>(states.size() * 2);
                    for (Map.Entry<Key, Double> en : states.entrySet())
                        ext.put(new Key(Arrays.copyOf(en.getKey().s, en.getKey().s.length + 1)), en.getValue());
                    states = ext;
                }
            int ia = front.indexOf(a), ib = front.indexOf(b);
            Map<Key, Double> nx = new HashMap<>(states);
            for (Map.Entry<Key, Double> en : states.entrySet()) {
                byte[] t = en.getKey().s.clone();
                int la = t[ia] >> 1, lb = t[ib] >> 1;
                int lab;
                if (la == 0 && lb == 0) {
                    lab = 1;
                    for (byte q : t) lab = Math.max(lab, (q >> 1) + 1);
                } else {
                    lab = la != 0 ? la : lb;
                }
                // a label is stored as (byte)(lab << 1): 64 open trail pieces would overflow it (review 2026-11-30).
                // Same answer as a piece over 6000 edges: too large for the program, status "undecided".
                if (lab > 63) return null;
                if (la != 0 && lb != 0 && la != lb)
                    for (int j = 0; j < t.length; j++) if (t[j] >> 1 == lb) t[j] = (byte) ((la << 1) | (t[j] & 1));
                t[ia] = (byte) ((lab << 1) | (t[ia] & 1));
                t[ib] = (byte) ((lab << 1) | (t[ib] & 1));
                t[ia] ^= 1;
                t[ib] ^= 1;
                put(nx, canon(t), en.getValue() + w);
            }
            states = nx;
            for (int u : a == b ? new int[]{a} : new int[]{a, b}) {
                if (last.get(u) != k) continue;
                int j = front.indexOf(u);
                Map<Key, Double> out = new HashMap<>(states.size() * 2);
                for (Map.Entry<Key, Double> en : states.entrySet()) {
                    byte[] s = en.getKey().s;
                    if ((s[j] & 1) != 0) continue;
                    int g = s[j] >> 1;
                    byte[] rest = new byte[s.length - 1];
                    boolean sameLab = false, anyLab = false;
                    for (int q = 0, z = 0; q < s.length; q++) {
                        if (q == j) continue;
                        rest[z++] = s[q];
                        if (s[q] >> 1 != 0) anyLab = true;
                        if (g != 0 && s[q] >> 1 == g) sameLab = true;
                    }
                    if (g != 0 && !sameLab) {
                        if (!anyLab) r.m = Math.max(r.m, en.getValue());   // the trail closes; nothing else is open
                        continue;
                    }
                    put(out, canon(rest), en.getValue());
                }
                states = out;
                front.remove(j);
            }
            if (r.m >= tau) return r;
            if (states.size() > beam) {
                r.exact = false;
                List<Map.Entry<Key, Double>> l = new ArrayList<>(states.entrySet());
                l.sort((p, q) -> {
                    int c = Double.compare(q.getValue(), p.getValue());
                    return c != 0 ? c : Arrays.compare(p.getKey().s, q.getKey().s);
                });
                Map<Key, Double> cut = new HashMap<>(beam * 2);
                for (int i = 0; i < beam; i++) cut.put(l.get(i).getKey(), l.get(i).getValue());
                states = cut;
            }
        }
        return r;
    }

    private static void put(Map<Key, Double> m, byte[] s, double v) {
        m.merge(new Key(s), v, Math::max);
    }

    /** labels renumbered in order of first use, so equal situations have one state */
    private static byte[] canon(byte[] t) {
        byte[] c = new byte[t.length];
        int[] mp = new int[128];
        int next = 0;
        for (int i = 0; i < t.length; i++) {
            int g = t[i] >> 1;
            if (g == 0) continue;
            if (mp[g] == 0) mp[g] = ++next;
            c[i] = (byte) ((mp[g] << 1) | (t[i] & 1));
        }
        return c;
    }

    private static void reduce(int[] a, int[] b, double[] w, List<int[]> ends, List<Double> ws) {
        Map<Integer, int[]> es = new HashMap<>();
        Map<Integer, Double> len = new HashMap<>();
        Map<Integer, TreeSet<Integer>> inc = new TreeMap<>();
        for (int i = 0; i < a.length; i++) {
            es.put(i, new int[]{a[i], b[i]});
            len.put(i, w[i]);
            inc.computeIfAbsent(a[i], k -> new TreeSet<>()).add(i);
            inc.computeIfAbsent(b[i], k -> new TreeSet<>()).add(i);
        }
        int nxt = a.length;
        ArrayDeque<Integer> todo = new ArrayDeque<>(inc.keySet());
        while (!todo.isEmpty()) {
            int v = todo.poll();
            TreeSet<Integer> ii = inc.get(v);
            if (ii.size() != 2) continue;
            int e1 = ii.first(), e2 = ii.last();
            int[] p = es.get(e1), q = es.get(e2);
            if (p[0] == p[1] || q[0] == q[1]) continue;
            int x = p[0] == v ? p[1] : p[0], y = q[0] == v ? q[1] : q[0];
            double s = len.get(e1) + len.get(e2);
            for (int e : new int[]{e1, e2}) {
                for (int u : es.get(e)) inc.get(u).remove(e);
                es.remove(e);
                len.remove(e);
            }
            es.put(nxt, new int[]{x, y});
            len.put(nxt, s);
            inc.get(x).add(nxt);
            inc.get(y).add(nxt);
            nxt++;
            todo.add(x);
            todo.add(y);
        }
        for (int e : new TreeSet<>(es.keySet())) {
            ends.add(es.get(e));
            ws.add(len.get(e));
        }
    }

    /** edge order that keeps the open vertices few (greedy, several starts) */
    private static int[] order(List<int[]> ends) {
        Map<Integer, List<Integer>> inc = new TreeMap<>();
        for (int i = 0; i < ends.size(); i++) {
            inc.computeIfAbsent(ends.get(i)[0], k -> new ArrayList<>()).add(i);
            if (ends.get(i)[1] != ends.get(i)[0])
                inc.computeIfAbsent(ends.get(i)[1], k -> new ArrayList<>()).add(i);
        }
        List<Integer> vs = new ArrayList<>(inc.keySet());
        vs.sort(Comparator.comparingInt(v -> inc.get(v).size()));
        int starts = ends.size() > 400 ? 1 : Math.min(8, vs.size());
        int[] best = null;
        int bestWidth = Integer.MAX_VALUE;
        for (int s = 0; s < starts; s++) {
            Set<Integer> done = new HashSet<>(), opened = new TreeSet<>();
            opened.add(vs.get(s));
            int[] seq = new int[ends.size()];
            int k = 0, width = 0;
            Map<Integer, Integer> left = new HashMap<>();
            for (int v : vs) left.put(v, inc.get(v).size());
            while (k < seq.length) {
                int bv = -1, bn = 0, bl = 0;
                for (int v : opened) {
                    if (left.get(v) == 0) continue;
                    int nw = 0;
                    for (int e : inc.get(v)) {
                        if (done.contains(e)) continue;
                        int o = ends.get(e)[0] == v ? ends.get(e)[1] : ends.get(e)[0];
                        if (!opened.contains(o)) nw++;
                    }
                    if (bv < 0 || nw < bn || (nw == bn && left.get(v) < bl)) {
                        bv = v;
                        bn = nw;
                        bl = left.get(v);
                    }
                }
                if (bv < 0) {           // another component: cannot happen inside one piece
                    for (int v : vs)
                        if (left.get(v) > 0) {
                            bv = v;
                            opened.add(v);
                            break;
                        }
                }
                for (int e : inc.get(bv)) {
                    if (!done.add(e)) continue;
                    seq[k++] = e;
                    int[] q = ends.get(e);
                    opened.add(q[0]);
                    opened.add(q[1]);
                    left.merge(q[0], -1, Integer::sum);
                    if (q[1] != q[0]) left.merge(q[1], -1, Integer::sum);
                }
                int open = 0;
                for (int v : opened) if (left.get(v) > 0) open++;
                width = Math.max(width, open);
                if (width > bestWidth) break;
            }
            if (k == seq.length && width < bestWidth) {
                bestWidth = width;
                best = seq;
            }
        }
        return best;
    }

    static final class Key {
        final byte[] s;
        final int h;

        Key(byte[] s) {
            this.s = s;
            this.h = Arrays.hashCode(s);
        }

        @Override
        public boolean equals(Object o) {
            return o instanceof Key && Arrays.equals(s, ((Key) o).s);
        }

        @Override
        public int hashCode() {
            return h;
        }
    }

    private ClosedTrail() {
    }
}
