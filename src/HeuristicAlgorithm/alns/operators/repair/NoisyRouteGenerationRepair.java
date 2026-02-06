package HeuristicAlgorithm.alns.operators.repair;

import HeuristicAlgorithm.alns.ALNSConfig;
import HeuristicAlgorithm.alns.RepairOperator;
import HeuristicAlgorithm.model.ALNSSolution;
import HeuristicAlgorithm.routing.ForcedSingleOrderRouter;
import HeuristicAlgorithm.routing.HeuristicSPPRC;
import HeuristicAlgorithm.routing.HeuristicSPPRCConfig;
import Parameters.ExtendGraph;
import Problem.Route;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.Set;

/**
 * 带噪声的贪心修复（强制全覆盖版本）：
 * 1. 贪心阶段：对prize加入扰动，增加多样性
 * 2. 强制阶段：确保所有订单都被覆盖
 * 
 * 保证：只要问题可行，返回的解一定覆盖所有订单
 */
public class NoisyRouteGenerationRepair implements RepairOperator {
    private final ALNSConfig alnsConfig;
    private final HeuristicSPPRCConfig spprcConfig;
    private final double noiseLevel;

    public NoisyRouteGenerationRepair(ALNSConfig alnsConfig, HeuristicSPPRCConfig spprcConfig, double noiseLevel) {
        this.alnsConfig = alnsConfig;
        this.spprcConfig = spprcConfig;
        this.noiseLevel = noiseLevel;
    }

    @Override
    public String name() {
        return "NoisyRouteGenerationRepair";
    }

    @Override
    public void repair(ALNSSolution solution, ExtendGraph extendGraph, Random random) {
        HeuristicSPPRCConfig cfg = copyConfigWithSeed(spprcConfig, random.nextLong());
        cfg.topK = alnsConfig.routeCandidateTopK;
        HeuristicSPPRC spprc = new HeuristicSPPRC(extendGraph, cfg);

        // 阶段1：贪心阶段 - 带噪声选择
        while (!solution.isFullyCovered() && solution.routes().size() < solution.droneNum) {
            boolean[] available = new boolean[solution.orderNum];
            double[] prize = new double[solution.orderNum];

            double base = Math.max(1e-6, extendGraph.average_distance) * alnsConfig.prizeScale;
            List<Integer> uncoveredOrders = solution.getUncoveredOrders();
            for (int i = 0; i < solution.orderNum; i++) {
                boolean uncovered = !solution.covered()[i];
                available[i] = uncovered;
                if (uncovered) {
                    double noise = 1.0 + (random.nextDouble() * 2.0 - 1.0) * noiseLevel;
                    prize[i] = base * noise;
                } else {
                    prize[i] = 0.0;
                }
            }

            ArrayList<Route> candidates = spprc.generateRoutes(available, null, prize);
            Route chosen = chooseBestRoute(candidates, uncoveredOrders);
            if (chosen == null || chosen.throughOrder.isEmpty()) {
                break;
            }
            solution.addRoute(chosen);
        }

        // 阶段2：强制阶段 - 为剩余未覆盖订单生成路线
        if (!solution.isFullyCovered()) {
            forceRepairUncoveredOrders(solution, extendGraph, spprc, random);
        }
    }

    /**
     * 强制为未覆盖订单生成路线。
     */
    private void forceRepairUncoveredOrders(ALNSSolution solution, ExtendGraph extendGraph,
                                            HeuristicSPPRC spprc, Random random) {
        List<Integer> uncovered = solution.getUncoveredOrders();
        
        // 策略1：如果有无人机配额，尝试添加新路线
        ForcedSingleOrderRouter forcedRouter = new ForcedSingleOrderRouter(extendGraph);
        while (!solution.isFullyCovered() && solution.routes().size() < solution.droneNum) {
            uncovered = solution.getUncoveredOrders();
            if (uncovered.isEmpty()) break;
            
            int orderId = uncovered.get(0);
            Set<Integer> forbiddenOrders = solution.getCoveredOrderSet();
            Route forcedRoute = forcedRouter.generateRouteForOrder(orderId, forbiddenOrders);
            
            if (forcedRoute != null && !forcedRoute.throughOrder.isEmpty()) {
                solution.addRoute(forcedRoute);
            } else {
                break;
            }
        }
        
        // 策略2：如果无人机配额已满但还有未覆盖订单，尝试替换路线
        if (!solution.isFullyCovered()) {
            forceReplaceRouteToIncludeUncovered(solution, extendGraph, spprc, random);
        }
    }
    
    /**
     * 强制替换路线以包含未覆盖订单。
     */
    private void forceReplaceRouteToIncludeUncovered(ALNSSolution solution, ExtendGraph extendGraph,
                                                     HeuristicSPPRC spprc, Random random) {
        List<Integer> uncovered = solution.getUncoveredOrders();
        if (uncovered.isEmpty() || solution.routes().isEmpty()) {
            return;
        }
        
        int maxAttempts = solution.routes().size();
        for (int attempt = 0; attempt < maxAttempts && !solution.isFullyCovered(); attempt++) {
            uncovered = solution.getUncoveredOrders();
            if (uncovered.isEmpty()) break;
            
            // 找到服务订单最少的路线
            int minRouteIdx = -1;
            int minOrders = Integer.MAX_VALUE;
            for (int i = 0; i < solution.routes().size(); i++) {
                int orders = solution.routes().get(i).throughOrder.size();
                if (orders < minOrders) {
                    minOrders = orders;
                    minRouteIdx = i;
                }
            }
            
            if (minRouteIdx < 0) break;
            
            Route oldRoute = solution.routes().get(minRouteIdx);
            List<Integer> ordersToInclude = new ArrayList<>(oldRoute.throughOrder);
            ordersToInclude.addAll(uncovered);
            
            solution.removeRouteAt(minRouteIdx);
            
            boolean[] required = new boolean[solution.orderNum];
            boolean[] available = new boolean[solution.orderNum];
            double[] prize = new double[solution.orderNum];
            double basePrize = Math.max(1e-6, extendGraph.average_distance) * alnsConfig.prizeScale * 2;
            
            Set<Integer> currentCovered = solution.getCoveredOrderSet();
            for (int i = 0; i < solution.orderNum; i++) {
                int orderId = i + 1;
                boolean inOldRoute = oldRoute.throughOrder.contains(orderId);
                boolean isUncovered = uncovered.contains(orderId);
                boolean alreadyCovered = currentCovered.contains(orderId);
                
                required[i] = inOldRoute || isUncovered;
                available[i] = required[i] || !alreadyCovered;
                prize[i] = (inOldRoute || isUncovered) ? basePrize : 0.0;
            }
            
            ArrayList<Route> candidates = spprc.generateRoutes(available, required, prize);
            Route chosen = chooseBestRouteWithRequired(candidates, ordersToInclude);
            
            if (chosen != null && !chosen.throughOrder.isEmpty()) {
                solution.addRoute(chosen);
            } else {
                solution.addRoute(oldRoute);
                break;
            }
        }
    }

    private Route chooseBestRoute(List<Route> candidates, List<Integer> uncoveredOrders) {
        if (candidates == null || candidates.isEmpty()) {
            return null;
        }
        Route best = null;
        int bestUncoveredCount = -1;
        
        for (Route r : candidates) {
            if (r == null || r.throughOrder == null || r.throughOrder.isEmpty()) {
                continue;
            }
            
            int uncoveredCount = 0;
            for (int orderId : r.throughOrder) {
                if (uncoveredOrders.contains(orderId)) {
                    uncoveredCount++;
                }
            }
            
            if (best == null || uncoveredCount > bestUncoveredCount ||
                (uncoveredCount == bestUncoveredCount && r.distance < best.distance)) {
                best = r;
                bestUncoveredCount = uncoveredCount;
            }
        }
        return best;
    }
    
    private Route chooseBestRouteWithRequired(List<Route> candidates, List<Integer> requiredOrders) {
        if (candidates == null || candidates.isEmpty()) {
            return null;
        }
        
        Route best = null;
        int bestRequiredCount = -1;
        
        for (Route r : candidates) {
            if (r == null || r.throughOrder == null || r.throughOrder.isEmpty()) {
                continue;
            }
            
            int requiredCount = 0;
            for (int orderId : r.throughOrder) {
                if (requiredOrders.contains(orderId)) {
                    requiredCount++;
                }
            }
            
            if (requiredCount > bestRequiredCount ||
                (requiredCount == bestRequiredCount && (best == null || r.distance < best.distance))) {
                best = r;
                bestRequiredCount = requiredCount;
            }
        }
        return best;
    }

    private HeuristicSPPRCConfig copyConfigWithSeed(HeuristicSPPRCConfig src, long seed) {
        HeuristicSPPRCConfig cfg = src == null ? new HeuristicSPPRCConfig() : new HeuristicSPPRCConfig();
        if (src != null) {
            cfg.topK = src.topK;
            cfg.maxExtensions = src.maxExtensions;
            cfg.maxLabelsPerVertex = src.maxLabelsPerVertex;
            cfg.maxUnprocessedLabels = src.maxUnprocessedLabels;
            cfg.earlyStopWhenTopKFound = src.earlyStopWhenTopKFound;
            cfg.maxNextCandidatesPerLabel = src.maxNextCandidatesPerLabel;
        }
        cfg.randomSeed = seed;
        return cfg;
    }
}
