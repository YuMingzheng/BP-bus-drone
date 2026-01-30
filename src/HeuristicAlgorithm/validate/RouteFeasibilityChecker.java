package HeuristicAlgorithm.validate;

import Parameters.Parameters;
import Parameters.ExtendGraph;
import Problem.Route;

/**
 * 路线可行性检查器：用于调试/验证启发式输出。\n
 *
 * 校验逻辑严格对齐原 SPPRC 的状态转移：\n
 * - 飞行：消耗续航 duration -= distance；时间推进 arrival = serviceTime + dist/velD (+sTime 若从客户点离开)\n
 * - 公交：要求 c2[u][v]==1；到达时间直接取 v.timeWindow[0]；并把 duration 重置为 R（上车即补满）\n
 * - 取送配对与容量=1：用 openReq/isLoad 检查\n
 * - 等待：serviceTime = max(arrival, twStart)（等待不耗能）\n
 */
public class RouteFeasibilityChecker {
    public static class CheckResult {
        public final boolean feasible;
        public final String message;

        public CheckResult(boolean feasible, String message) {
            this.feasible = feasible;
            this.message = message;
        }
    }

    public static CheckResult check(ExtendGraph g, Route r) {
        if (r == null || r.path == null || r.path.size() < 2) {
            return new CheckResult(false, "Route path is empty");
        }

        int depot = 0;
        int depot2 = g.nodeNumExtend - 1;
        if (r.path.get(0) != depot) {
            return new CheckResult(false, "Route does not start at depot(0)");
        }
        if (r.path.get(r.path.size() - 1) != depot2) {
            return new CheckResult(false, "Route does not end at depot2(nodeNumExtend-1)");
        }

        boolean[] open = new boolean[g.orderNum];
        boolean[] served = new boolean[g.orderNum];
        int isLoad = 0;
        double duration = g.R;
        double arrivalTime = 0.0;
        double serviceTime = 0.0;

        for (int step = 1; step < r.path.size(); step++) {
            int u = r.path.get(step - 1);
            int v = r.path.get(step);

            if (g.distanceMatExtendChange[u][v] > Parameters.bigM - Parameters.EPS) {
                return new CheckResult(false, "Infeasible edge by distanceMatExtendChange: " + u + "->" + v);
            }

            boolean vIsBus = isBusVertex(g, v);
            boolean uIsBusOrDepot = (u == 0) || isBusVertex(g, u);

            if (vIsBus && uIsBusOrDepot && g.c2[u][v] == 1) {
                duration = g.R;
                arrivalTime = g.timeWindowExtend.get(v)[0];
                if (arrivalTime > g.timeWindowExtend.get(v)[1] + Parameters.EPS) {
                    return new CheckResult(false, "Bus arrival violates time window at vertex " + v);
                }
                serviceTime = Math.max(arrivalTime, g.timeWindowExtend.get(v)[0]);
            } else {
                double dist = g.distanceMatExtend[u][v];
                duration -= dist;
                if (duration < -Parameters.EPS) {
                    return new CheckResult(false, "Energy(duration) infeasible on edge " + u + "->" + v);
                }
                double extra = isCustomerVertex(g, u) ? g.serviceTime : 0.0;
                arrivalTime = serviceTime + dist / g.velD + extra;
                if (arrivalTime > g.timeWindowExtend.get(v)[1] + Parameters.EPS) {
                    return new CheckResult(false, "Time window infeasible at vertex " + v);
                }
                serviceTime = Math.max(arrivalTime, g.timeWindowExtend.get(v)[0]);
            }

            if (isPickupVertex(g, v)) {
                int idx = v - 1;
                isLoad += 1;
                if (isLoad > 1) {
                    return new CheckResult(false, "Capacity infeasible at pickup vertex " + v);
                }
                open[idx] = true;
            } else if (isDeliveryVertex(g, v)) {
                int idx = v - g.orderNum - 1;
                if (!open[idx]) {
                    return new CheckResult(false, "Delivery without open request at vertex " + v);
                }
                isLoad -= 1;
                if (isLoad < 0) {
                    return new CheckResult(false, "Negative load at delivery vertex " + v);
                }
                open[idx] = false;
                served[idx] = true;
            } else if (v == depot2) {
                if (isLoad != 0) {
                    return new CheckResult(false, "End at depot2 with nonzero load");
                }
                for (boolean b : open) {
                    if (b) {
                        return new CheckResult(false, "End at depot2 with open requests");
                    }
                }
                boolean anyServed = false;
                for (boolean b : served) {
                    if (b) {
                        anyServed = true;
                        break;
                    }
                }
                if (!anyServed) {
                    return new CheckResult(false, "End at depot2 but no served orders");
                }
            }
        }

        if (r.throughOrder != null) {
            for (int oid : r.throughOrder) {
                if (oid < 1 || oid > g.orderNum) {
                    return new CheckResult(false, "throughOrder has invalid order id: " + oid);
                }
                if (!served[oid - 1]) {
                    return new CheckResult(false, "throughOrder contains non-served order id: " + oid);
                }
            }
        }

        return new CheckResult(true, "OK");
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

