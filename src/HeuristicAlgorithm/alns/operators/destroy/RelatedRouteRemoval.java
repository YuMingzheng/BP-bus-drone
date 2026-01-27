package HeuristicAlgorithm.alns.operators.destroy;

import HeuristicAlgorithm.alns.DestroyOperator;
import HeuristicAlgorithm.model.ALNSSolution;
import HeuristicAlgorithm.model.OrderInfo;
import Problem.Route;

import java.util.*;

/**
 * Relatedness-based removal（结合本问题：空间距离 + 时间窗接近）。\n
 *
 * 做法：
 * - 随机选一个 seed 订单；
 * - 计算其与其它订单的 relatedness；
 * - 移除 relatedness 最强的一批订单对应的路线。\n
 */
public class RelatedRouteRemoval implements DestroyOperator {
    private final OrderInfo[] orderInfos;

    public RelatedRouteRemoval(OrderInfo[] orderInfos) {
        this.orderInfos = orderInfos;
    }

    @Override
    public String name() {
        return "RelatedRouteRemoval";
    }

    @Override
    public void destroy(ALNSSolution solution, double removeFraction, Random random) {
        Set<Integer> coveredOrders = solution.getCoveredOrderSet();
        if (coveredOrders.isEmpty()) {
            return;
        }

        ArrayList<Integer> coveredList = new ArrayList<>(coveredOrders);
        int seedOrderId = coveredList.get(random.nextInt(coveredList.size()));

        int removeOrders = Math.max(1, (int) Math.round(coveredOrders.size() * removeFraction));
        removeOrders = Math.min(removeOrders, coveredOrders.size());

        ArrayList<Integer> candidates = new ArrayList<>(coveredOrders);
        candidates.sort((a, b) -> Double.compare(relatedness(seedOrderId, b), relatedness(seedOrderId, a)));
        candidates = new ArrayList<>(candidates.subList(0, removeOrders));

        HashSet<Integer> toRemove = new HashSet<>(candidates);
        solution.removeAllRoutesContainingOrders(toRemove);
    }

    private double relatedness(int orderIdA, int orderIdB) {
        OrderInfo A = orderInfos[orderIdA - 1];
        OrderInfo B = orderInfos[orderIdB - 1];

        double distP = euclidean(A.pickupLoc, B.pickupLoc);
        double distD = euclidean(A.deliveryLoc, B.deliveryLoc);
        double timeP = Math.abs(A.pickupTw[0] - B.pickupTw[0]) + Math.abs(A.pickupTw[1] - B.pickupTw[1]);
        double timeD = Math.abs(A.deliveryTw[0] - B.deliveryTw[0]) + Math.abs(A.deliveryTw[1] - B.deliveryTw[1]);

        double spatial = distP + distD;
        double temporal = timeP + timeD;

        return 1.0 / (1e-6 + spatial + temporal);
    }

    private double euclidean(double[] a, double[] b) {
        double dx = a[0] - b[0];
        double dy = a[1] - b[1];
        return Math.sqrt(dx * dx + dy * dy);
    }
}

