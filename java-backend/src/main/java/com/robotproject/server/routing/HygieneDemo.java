package com.robotproject.server.routing;

import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.Set;

/**
 * World-model hygiene, proved before reports from the network reach Java:
 *   H1  AStarRouter returns a cheapest path (checked against plain Dijkstra on the same costs).
 *   H2  reportWorldObstruction models the free width beside an obstacle as the WIDER of the two gaps between the obstacle
 *       and the corridor walls, never more than the geometry allows.
 *   H3  the passage width Java's capacity model asks for (0.6 m robot + 0.3 m margin = 0.9 m) is pinned; the C++ agent
 *       keeps the same 0.9 m (cpp-agent/tests: 2 * (robot_half_width_m + clearance_margin_m)). Change both or neither.
 */
public class HygieneDemo {

    private static int passCount = 0;
    private static int failCount = 0;

    public static void main(String[] args) throws IOException {
        h1_aStarIsOptimal();
        h2_freeWidthBesideAnObstacle();
        h3_passageWidthIsPinned();

        System.out.println();
        System.out.println("=== FINAL SUMMARY ===");
        System.out.println(passCount + " passed, " + failCount + " failed");
        if (failCount > 0) {
            System.exit(1);
        }
    }

    // ------------------------------------------------------------------
    // H1 - A*
    // ------------------------------------------------------------------
    private static void h1_aStarIsOptimal() {
        header("H1: AStarRouter returns a cheapest path");

        // A graph on which the previous queue (ordered by a value that changed after insertion) returned 23.124 instead of 22.902.
        RouteGraph g = new RouteGraph();
        double[][] xy = {{7, 3}, {7, 2}, {4, 0}, {3, 1}, {3, 2}, {3, 10}, {9, 7}};
        List<String> ids = new ArrayList<>();
        for (int i = 0; i < xy.length; i++) {
            ids.add("N" + i);
            g.addNode(new GraphNode("N" + i, xy[i][0], xy[i][1]));
        }
        String[][] edges = {{"N0", "N4"}, {"N0", "N6"}, {"N1", "N2"}, {"N1", "N3"}, {"N1", "N6"}, {"N2", "N5"}, {"N2", "N6"},
                {"N3", "N4"}, {"N3", "N6"}, {"N4", "N6"}};
        for (String[] e : edges) {
            g.addEdge(e[0], e[1], true, 1.8);
        }
        double optimal = dijkstra(g, ids, "N0", "N5");
        double found = costOf(g, new AStarRouter().findPath(g, "N0", "N5"));
        check("the 7-node graph: A* cost " + String.format("%.3f", found) + " equals the optimum " + String.format("%.3f", optimal),
                Math.abs(found - optimal) < 1e-9);

        for (boolean obstruct : new boolean[] {false, true}) {
            int[] result = randomComparison(1L, 600, obstruct);
            check("600 random graphs, obstructions " + (obstruct ? "on" : "off") + ": " + result[1] + " node pairs, "
                    + result[0] + " mismatches against Dijkstra (expected 0)", result[0] == 0);
        }
    }

    /** {mismatches, pairs} over seeded random graphs, so a run is repeatable: every start/goal pair, A* against Dijkstra. */
    private static int[] randomComparison(long seed, int trials, boolean obstruct) {
        Random r = new Random(seed);
        int bad = 0;
        int pairs = 0;
        AStarRouter router = new AStarRouter();
        for (int trial = 0; trial < trials; trial++) {
            int n = 8 + r.nextInt(60);
            RouteGraph g = new RouteGraph();
            List<String> ids = new ArrayList<>();
            double[][] xy = new double[n][2];
            for (int i = 0; i < n; i++) {
                xy[i][0] = r.nextDouble() * 100;
                xy[i][1] = r.nextDouble() * 100;
                ids.add("N" + i);
                g.addNode(new GraphNode("N" + i, xy[i][0], xy[i][1]));
            }
            Set<String> have = new HashSet<>();
            for (int i = 0; i < n; i++) {
                Integer[] order = new Integer[n];
                for (int k = 0; k < n; k++) {
                    order[k] = k;
                }
                final int ii = i;
                Arrays.sort(order, Comparator.comparingDouble(k -> Math.hypot(xy[k][0] - xy[ii][0], xy[k][1] - xy[ii][1])));
                int links = 2 + r.nextInt(3);
                for (int k = 1; k <= links && k < n; k++) {
                    int j = order[k];
                    if (have.add(Math.min(i, j) + "-" + Math.max(i, j))) {
                        g.addEdge("N" + i, "N" + j, true, 1.8);
                    }
                }
            }
            for (int k = 0; k < n / 3; k++) {
                int i = r.nextInt(n);
                int j = r.nextInt(n);
                if (i != j && have.add(Math.min(i, j) + "-" + Math.max(i, j))) {
                    g.addEdge("N" + i, "N" + j, r.nextBoolean(), 1.8);
                }
            }
            if (obstruct) {
                for (GraphEdge e : g.allEdges()) {
                    double p = r.nextDouble();
                    if (p < 0.35) {
                        e.reportObstructionEvent("o" + e.getFromId() + e.getToId(), 0.62 + r.nextDouble() * 0.26, 0.5, ObstructionKind.PERMANENT, null);
                    } else if (p < 0.42) {
                        e.reportObstructionEvent("b" + e.getFromId() + e.getToId(), 0.3, 0.5, ObstructionKind.PERMANENT, null);
                    }
                }
            }
            for (int q = 0; q < 6; q++) {
                String s = ids.get(r.nextInt(n));
                String t = ids.get(r.nextInt(n));
                if (s.equals(t)) {
                    continue;
                }
                pairs++;
                double opt = dijkstra(g, ids, s, t);
                List<GraphNode> path = router.findPath(g, s, t);
                if (Double.isInfinite(opt)) {
                    if (!path.isEmpty()) {
                        bad++;
                    }
                } else if (path.isEmpty() || costOf(g, path) > opt + 1e-7) {
                    bad++;
                }
            }
        }
        return new int[] {bad, pairs};
    }

    private static double costOf(RouteGraph g, List<GraphNode> path) {
        double c = 0;
        for (int i = 0; i + 1 < path.size(); i++) {
            c += g.getEdge(path.get(i).getId(), path.get(i + 1).getId()).effectiveCost();
        }
        return c;
    }

    private static double dijkstra(RouteGraph g, List<String> ids, String s, String t) {
        Map<String, Double> d = new HashMap<>();
        for (String id : ids) {
            d.put(id, Double.POSITIVE_INFINITY);
        }
        d.put(s, 0.0);
        Set<String> done = new HashSet<>();
        while (true) {
            String u = null;
            double best = Double.POSITIVE_INFINITY;
            for (String id : ids) {
                if (!done.contains(id) && d.get(id) < best) {
                    best = d.get(id);
                    u = id;
                }
            }
            if (u == null) {
                break;
            }
            done.add(u);
            for (GraphEdge e : g.edgesFrom(u)) {
                double nd = d.get(u) + e.effectiveCost();
                if (nd < d.get(e.getToId())) {
                    d.put(e.getToId(), nd);
                }
            }
        }
        return d.get(t);
    }

    // ------------------------------------------------------------------
    // H2 - the free width beside an obstacle
    // ------------------------------------------------------------------
    private static void h2_freeWidthBesideAnObstacle() throws IOException {
        header("H2: the free width beside an obstacle is the wider gap, so a centred obstacle halves what is left");
        final double corridor = 1.8;   // B-D in mission_map.json: B (10,0) -> D (10,9)
        double[] obstacleWidths = {0.4, 0.8, 1.0, 1.2};
        double[] offsets = {0.0, 0.2, 0.4};
        int optimistic = 0;
        int combos = 0;
        for (double w : obstacleWidths) {
            for (double offset : offsets) {
                if (offset + w / 2 > corridor / 2 + 1e-9) {
                    continue;   // it would stick out of the corridor
                }
                RouteGraph g = MapLoader.loadFromClasspath("maps/mission_map.json");
                MissionManager mm = new MissionManager(g, new AStarRouter());
                mm.reportWorldObstruction("o", 10.0 + offset, 4.5, w);
                GraphEdge e = g.getEdge("B", "D");
                double trueGap = (corridor - w) / 2 + Math.abs(offset);
                double trueCapacity = GraphEdge.computeCapacityFromWidth(trueGap, GraphEdge.DEFAULT_ROBOT_WIDTH_METERS);
                combos++;
                if (e.getCapacityFactor() > trueCapacity + 1e-9) {
                    optimistic++;
                }
            }
        }
        check(combos + " obstacle width / offset combinations on B-D: " + optimistic + " more optimistic than the geometry (expected 0)",
                optimistic == 0);

        RouteGraph g = MapLoader.loadFromClasspath("maps/mission_map.json");
        MissionManager mm = new MissionManager(g, new AStarRouter());
        mm.reportWorldObstruction("centred", 10.0, 4.5, 0.8);
        GraphEdge bd = g.getEdge("B", "D");
        check("a 0.8 m obstacle on the axis of the 1.8 m corridor leaves 0.50 m (got " + String.format("%.2f", bd.getCurrentEffectiveWidthMeters()) + ")",
                Math.abs(bd.getCurrentEffectiveWidthMeters() - 0.5) < 1e-6);
        check("... which is below the 0.6 m robot: capacity 0 (got " + bd.getCapacityFactor() + ")", bd.getCapacityFactor() == 0.0);

        g = MapLoader.loadFromClasspath("maps/mission_map.json");
        mm = new MissionManager(g, new AStarRouter());
        mm.reportWorldObstruction("at-the-wall", 10.5, 4.5, 0.8);   // its edge touches the wall: offset (1.8 - 0.8) / 2
        check("pushed against a wall (offset 0.5) the same obstacle leaves the old answer, 1.00 m (got "
                + String.format("%.2f", g.getEdge("B", "D").getCurrentEffectiveWidthMeters()) + ")",
                Math.abs(g.getEdge("B", "D").getCurrentEffectiveWidthMeters() - 1.0) < 1e-6);
    }

    // ------------------------------------------------------------------
    // H3 - the passage width
    // ------------------------------------------------------------------
    private static void h3_passageWidthIsPinned() {
        header("H3: Java's capacity model needs a 0.9 m passage (0.6 m robot + 0.3 m margin); the C++ agent keeps the same");
        double robot = GraphEdge.DEFAULT_ROBOT_WIDTH_METERS;
        check("robot width " + robot + " m: a 0.9 m gap is full capacity", GraphEdge.computeCapacityFromWidth(0.9, robot) == 1.0);
        check("a 0.899 m gap is not", GraphEdge.computeCapacityFromWidth(0.899, robot) < 1.0);
        check("a gap equal to the robot width is capacity 0", GraphEdge.computeCapacityFromWidth(robot, robot) == 0.0);
    }

    private static void check(String description, boolean condition) {
        if (condition) {
            passCount++;
            System.out.println("  PASS: " + description);
        } else {
            failCount++;
            System.out.println("  FAIL: " + description);
        }
    }

    private static void header(String title) {
        System.out.println();
        System.out.println("=== " + title + " ===");
    }
}
