package HeuristicAlgorithm.alns.operators.repair;

import HeuristicAlgorithm.alns.ALNSConfig;
import HeuristicAlgorithm.alns.RepairOperator;
import HeuristicAlgorithm.model.ALNSSolution;
import HeuristicAlgorithm.routing.HeuristicSPPRC;
import HeuristicAlgorithm.routing.HeuristicSPPRCConfig;
import Parameters.ExtendGraph;
import Problem.Route;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;
import java.util.Random;

/**
 * 简化版 regret-2 修复：\n
 * - 先生成一批候选路线（Top-K）；\n
 * - 使用“单位覆盖成本” distance/covered 的指标进行排序；\n
 * - 若最优与次优差距很大（regret 大），优先选择该最优路线。\n
 *
 * 备注：这里的 regret 不是经典 VRP 插入型 regret-k，而是“路线候选集合”的 regret，适配本问题的“路线生成式 repair”。\n
 */
public class RegretRouteGenerationRepair implements RepairOperator {
    private final ALNSConfig alnsConfig;
    private final HeuristicSPPRCConfig spprcConfig;

    public RegretRouteGenerationRepair(ALNSConfig alnsConfig, HeuristicSPPRCConfig spprcConfig) {
        this.alnsConfig = alnsConfig;
        this.spprcConfig = spprcConfig;
    }

    @Override
    public String name() {
        return "RegretRouteGenerationRepair";
    }

    @Override
    public void repair(ALNSSolution solution, ExtendGraph extendGraph, Random random) {
        HeuristicSPPRCConfig cfg = copyConfigWithSeed(spprcConfig, random.nextLong());
        cfg.topK = alnsConfig.routeCandidateTopK;
        HeuristicSPPRC spprc = new HeuristicSPPRC(extendGraph, cfg);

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
            Route chosen = chooseByRegret(candidates);
            if (chosen == null || chosen.throughOrder.isEmpty()) {
                break;
            }
            solution.addRoute(chosen);
        }
    }

    private Route chooseByRegret(List<Route> candidates) {
        if (candidates == null || candidates.isEmpty()) {
            return null;
        }
        ArrayList<Route> valid = new ArrayList<>();
        for (Route r : candidates) {
            if (r == null || r.throughOrder == null || r.throughOrder.isEmpty()) {
                continue;
            }
            valid.add(r);
        }
        if (valid.isEmpty()) {
            return null;
        }

        valid.sort((a, b) -> {
            int ca = a.throughOrder.size();
            int cb = b.throughOrder.size();
            if (ca != cb) {
                return Integer.compare(cb, ca);
            }
            return Double.compare(unitCost(a), unitCost(b));
        });

        Route best = valid.get(0);
        if (valid.size() == 1) {
            return best;
        }
        Route second = valid.get(1);

        return best;
    }

    private double unitCost(Route r) {
        int covered = r.throughOrder.size();
        return r.distance / Math.max(1, covered);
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

