package HeuristicAlgorithm.model;

import Parameters.ExtendGraph;
import Problem.Route;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/**
 * ALNS 解表示：由若干条无人机路线组成（路线数<=droneNum），每个订单最多被覆盖一次。
 */
public class ALNSSolution implements Cloneable {
    public final int orderNum;
    public final int droneNum;

    private final List<Route> routes;
    private final boolean[] covered;
    private double objectiveDistance;

    public ALNSSolution(int orderNum, int droneNum) {
        this.orderNum = orderNum;
        this.droneNum = droneNum;
        this.routes = new ArrayList<>();
        this.covered = new boolean[orderNum];
        this.objectiveDistance = 0.0;
    }

    public List<Route> routes() {
        return routes;
    }

    public boolean[] covered() {
        return covered;
    }

    public double objectiveDistance() {
        return objectiveDistance;
    }

    public int uncoveredCount() {
        int cnt = 0;
        for (boolean b : covered) {
            if (!b) {
                cnt++;
            }
        }
        return cnt;
    }

    public boolean isFullyCovered() {
        return uncoveredCount() == 0;
    }

    public void clear() {
        routes.clear();
        for (int i = 0; i < covered.length; i++) {
            covered[i] = false;
        }
        objectiveDistance = 0.0;
    }

    public void addRoute(Route route) {
        routes.add(route);
        for (int orderId : route.throughOrder) {
            int idx = orderId - 1;
            if (0 <= idx && idx < orderNum) {
                covered[idx] = true;
            }
        }
        objectiveDistance += route.distance;
    }

    public void removeRouteAt(int routeIndex) {
        Route removed = routes.remove(routeIndex);
        objectiveDistance -= removed.distance;
        recomputeCoverage();
    }

    public void removeAllRoutesContainingOrders(Set<Integer> orderIds) {
        if (orderIds == null || orderIds.isEmpty()) {
            return;
        }
        for (int i = routes.size() - 1; i >= 0; i--) {
            Route r = routes.get(i);
            boolean hit = false;
            for (int oid : r.throughOrder) {
                if (orderIds.contains(oid)) {
                    hit = true;
                    break;
                }
            }
            if (hit) {
                objectiveDistance -= r.distance;
                routes.remove(i);
            }
        }
        recomputeCoverage();
    }

    public List<Integer> getUncoveredOrders() {
        ArrayList<Integer> res = new ArrayList<>();
        for (int i = 0; i < covered.length; i++) {
            if (!covered[i]) {
                res.add(i + 1);
            }
        }
        return res;
    }

    public Set<Integer> getCoveredOrderSet() {
        HashSet<Integer> set = new HashSet<>();
        for (Route r : routes) {
            set.addAll(r.throughOrder);
        }
        return set;
    }

    public boolean isRouteLimitRespected() {
        return routes.size() <= droneNum;
    }

    public void recomputeObjectiveAndCoverage(ExtendGraph extendGraph) {
        objectiveDistance = 0.0;
        for (int i = 0; i < covered.length; i++) {
            covered[i] = false;
        }
        for (Route r : routes) {
            r.distance = computeRouteDistance(extendGraph, r);
            objectiveDistance += r.distance;
            for (int oid : r.throughOrder) {
                int idx = oid - 1;
                if (0 <= idx && idx < orderNum) {
                    covered[idx] = true;
                }
            }
        }
    }

    private void recomputeCoverage() {
        for (int i = 0; i < covered.length; i++) {
            covered[i] = false;
        }
        for (Route r : routes) {
            for (int oid : r.throughOrder) {
                int idx = oid - 1;
                if (0 <= idx && idx < orderNum) {
                    covered[idx] = true;
                }
            }
        }
    }

    private double computeRouteDistance(ExtendGraph extendGraph, Route r) {
        if (r.path == null || r.path.size() <= 1) {
            return 0.0;
        }
        double dist = 0.0;
        for (int i = 1; i < r.path.size(); i++) {
            int u = r.path.get(i - 1);
            int v = r.path.get(i);
            dist += extendGraph.distanceMatExtend[u][v];
        }
        return dist;
    }

    @Override
    public ALNSSolution clone() {
        ALNSSolution copy = new ALNSSolution(orderNum, droneNum);
        copy.objectiveDistance = this.objectiveDistance;
        for (int i = 0; i < this.covered.length; i++) {
            copy.covered[i] = this.covered[i];
        }
        for (Route r : this.routes) {
            Route nr = new Route();
            nr.distance = r.distance;
            nr.path = (ArrayList<Integer>) r.path.clone();
            nr.throughOrder = (ArrayList<Integer>) r.throughOrder.clone();
            copy.routes.add(nr);
        }
        return copy;
    }
}

