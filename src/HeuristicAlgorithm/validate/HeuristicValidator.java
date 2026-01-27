package HeuristicAlgorithm.validate;

import Parameters.ExtendGraph;
import Problem.Route;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * 用已知结果（instances_result）对启发式输出做校验与对比。\n
 *
 * 目前工程仓库里未提交 instances/instances_result（被 .gitignore 忽略），该类提供：\n
 * - 若目录存在：读取并对比\n
 * - 若目录不存在：仍可对启发式解做可行性检查\n
 */
public class HeuristicValidator {
    public static class ValidationSummary {
        public boolean feasible;
        public String message;
        public double totalDistance;
        public int coveredOrders;
    }

    public static ValidationSummary validateSolution(ExtendGraph g, List<Route> routes) {
        ValidationSummary summary = new ValidationSummary();
        summary.feasible = true;

        boolean[] served = new boolean[g.orderNum];
        double dist = 0.0;

        for (Route r : routes) {
            RouteFeasibilityChecker.CheckResult cr = RouteFeasibilityChecker.check(g, r);
            if (!cr.feasible) {
                summary.feasible = false;
                summary.message = "Route infeasible: " + cr.message;
                return summary;
            }
            dist += computeRouteDistance(g, r);
            if (r.throughOrder != null) {
                for (int oid : r.throughOrder) {
                    if (1 <= oid && oid <= g.orderNum) {
                        if (served[oid - 1]) {
                            summary.feasible = false;
                            summary.message = "Order served twice: " + oid;
                            return summary;
                        }
                        served[oid - 1] = true;
                    }
                }
            }
        }

        int cnt = 0;
        for (boolean b : served) {
            if (b) {
                cnt++;
            }
        }

        summary.totalDistance = dist;
        summary.coveredOrders = cnt;
        summary.message = "OK";
        return summary;
    }

    public static ValidationSummary validateBaselineResult(ExtendGraph g, Path resultFile) throws Exception {
        List<Route> routes = InstanceResultParser.parseRoutes(resultFile);
        for (Route r : routes) {
            r.throughOrder = inferServedOrdersFromPath(g, r.path);
            r.distance = computeRouteDistance(g, r);
        }
        return validateSolution(g, routes);
    }

    private static ArrayList<Integer> inferServedOrdersFromPath(ExtendGraph g, List<Integer> path) {
        boolean[] open = new boolean[g.orderNum];
        boolean[] served = new boolean[g.orderNum];
        int isLoad = 0;
        double duration = g.R;
        double serviceTime = 0.0;

        for (int i = 1; i < path.size(); i++) {
            int u = path.get(i - 1);
            int v = path.get(i);

            if (g.c2[u][v] == 1 && isBusVertex(g, v) && (u == 0 || isBusVertex(g, u))) {
                duration = g.R;
                serviceTime = Math.max(g.timeWindowExtend.get(v)[0], g.timeWindowExtend.get(v)[0]);
            } else {
                double dist = g.distanceMatExtend[u][v];
                duration -= dist;
                double extra = isCustomerVertex(g, u) ? g.serviceTime : 0.0;
                double arrival = serviceTime + dist / g.velD + extra;
                serviceTime = Math.max(arrival, g.timeWindowExtend.get(v)[0]);
            }

            if (isPickupVertex(g, v)) {
                int idx = v - 1;
                open[idx] = true;
                isLoad += 1;
            } else if (isDeliveryVertex(g, v)) {
                int idx = v - g.orderNum - 1;
                open[idx] = false;
                served[idx] = true;
                isLoad -= 1;
            }
        }

        ArrayList<Integer> through = new ArrayList<>();
        for (int i = 0; i < served.length; i++) {
            if (served[i]) {
                through.add(i + 1);
            }
        }
        return through;
    }

    private static double computeRouteDistance(ExtendGraph g, Route r) {
        if (r.path == null || r.path.size() <= 1) {
            return 0.0;
        }
        double dist = 0.0;
        for (int i = 1; i < r.path.size(); i++) {
            dist += g.distanceMatExtend[r.path.get(i - 1)][r.path.get(i)];
        }
        return dist;
    }

    private static boolean isCustomerVertex(ExtendGraph g, int v) {
        return 1 <= v && v <= g.orderNum * 2;
    }

    private static boolean isPickupVertex(ExtendGraph g, int v) {
        return 1 <= v && v <= g.orderNum;
    }

    private static boolean isDeliveryVertex(ExtendGraph g, int v) {
        return (1 + g.orderNum) <= v && v <= (2 * g.orderNum);
    }

    private static boolean isBusVertex(ExtendGraph g, int v) {
        return (1 + g.orderNum * 2) <= v && v <= (g.nodeNumExtend - 2);
    }
}

