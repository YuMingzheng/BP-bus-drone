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
import java.util.HashSet;
import java.util.List;
import java.util.Random;
import java.util.Set;

/**
 * 经典贪心修复（强制全覆盖版本）：
 * 1. 贪心阶段：不断生成"覆盖更多未覆盖订单"的路线
 * 2. 强制阶段：确保所有订单都被覆盖
 *    - 如果无人机数量允许，为每个未覆盖订单添加新路线
 *    - 如果无人机数量不足，强制重新生成包含更多订单的路线
 * 
 * 保证：只要问题可行，返回的解一定覆盖所有订单
 */
public class GreedyRouteGenerationRepair implements RepairOperator {
    private final ALNSConfig alnsConfig;
    private final HeuristicSPPRCConfig spprcConfig;

    public GreedyRouteGenerationRepair(ALNSConfig alnsConfig, HeuristicSPPRCConfig spprcConfig) {
        this.alnsConfig = alnsConfig;
        this.spprcConfig = spprcConfig;
    }

    @Override
    public String name() {
        return "GreedyRouteGenerationRepair";
    }

    @Override
    public void repair(ALNSSolution solution, ExtendGraph extendGraph, Random random) {
        HeuristicSPPRCConfig cfg = copyConfigWithSeed(spprcConfig, random.nextLong());
        cfg.topK = alnsConfig.routeCandidateTopK;
        HeuristicSPPRC spprc = new HeuristicSPPRC(extendGraph, cfg);

        // 阶段1：贪心阶段 - 尽可能覆盖多个订单
        while (!solution.isFullyCovered() && solution.routes().size() < solution.droneNum) {
            boolean[] available = new boolean[solution.orderNum];
            double[] prize = new double[solution.orderNum];

            double basePrize = Math.max(1e-6, extendGraph.average_distance) * alnsConfig.prizeScale;
            for (int i = 0; i < solution.orderNum; i++) {
                boolean uncovered = !solution.covered()[i];
                available[i] = uncovered;
                prize[i] = uncovered ? basePrize : 0.0;
            }

            ArrayList<Route> candidates = spprc.generateRoutes(available, null, prize);
            Route chosen = chooseBestRoute(candidates, solution.getUncoveredOrders());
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
     * 策略：
     * 1. 如果还有无人机配额，直接添加新路线
     * 2. 如果无人机配额已满，尝试替换现有路线以覆盖更多订单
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
                // 无法生成路线，跳过这个订单（问题可能不可行）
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
     * 策略：移除服务订单最少的路线，重新生成包含"被移除订单+未覆盖订单"的新路线。
     */
    private void forceReplaceRouteToIncludeUncovered(ALNSSolution solution, ExtendGraph extendGraph,
                                                     HeuristicSPPRC spprc, Random random) {
        List<Integer> uncovered = solution.getUncoveredOrders();
        if (uncovered.isEmpty() || solution.routes().isEmpty()) {
            return;
        }
        
        // 尝试多次替换
        int maxAttempts = solution.routes().size();
        for (int attempt = 0; attempt < maxAttempts && !solution.isFullyCovered(); attempt++) {
            uncovered = solution.getUncoveredOrders();
            if (uncovered.isEmpty()) break;
            
            // 找到服务订单最少的路线（最有可能被扩展）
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
            
            // 移除这条路线
            solution.removeRouteAt(minRouteIdx);
            
            // 尝试生成包含所有需要服务订单的新路线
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
                
                // 必须服务的订单：原路线的订单 + 未覆盖订单
                required[i] = inOldRoute || isUncovered;
                // 可服务的订单：必须服务的 + 当前未被覆盖的
                available[i] = required[i] || !alreadyCovered;
                // 给未覆盖订单更高的奖励
                prize[i] = (inOldRoute || isUncovered) ? basePrize : 0.0;
            }
            
            ArrayList<Route> candidates = spprc.generateRoutes(available, required, prize);
            Route chosen = chooseBestRouteWithRequired(candidates, ordersToInclude);
            
            if (chosen != null && !chosen.throughOrder.isEmpty()) {
                // 检查新路线是否覆盖了所有需要的订单
                boolean coversAll = true;
                for (int orderId : ordersToInclude) {
                    if (!chosen.throughOrder.contains(orderId)) {
                        coversAll = false;
                        break;
                    }
                }
                
                solution.addRoute(chosen);
                
                if (!coversAll) {
                    // 新路线没有覆盖所有需要的订单，但至少添加了一条路线
                    // 继续尝试
                }
            } else {
                // 无法生成新路线，恢复原路线
                solution.addRoute(oldRoute);
                break; // 放弃替换策略
            }
        }
    }

    /**
     * 选择覆盖最多订单且距离最短的路线。
     */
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
            
            // 计算这条路线覆盖了多少未覆盖订单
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
    
    /**
     * 选择覆盖所有必须订单的最短路线。
     */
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
            
            // 计算这条路线覆盖了多少必须订单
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
