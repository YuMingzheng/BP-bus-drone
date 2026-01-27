package HeuristicAlgorithm.alns.operators.repair;

import HeuristicAlgorithm.alns.ALNSConfig;
import HeuristicAlgorithm.alns.RepairOperator;
import HeuristicAlgorithm.model.ALNSSolution;
import HeuristicAlgorithm.routing.HeuristicSPPRC;
import HeuristicAlgorithm.routing.HeuristicSPPRCConfig;
import Parameters.ExtendGraph;
import Problem.Route;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * 经典贪心修复：不断生成一条“覆盖更多未覆盖订单”的路线加入解中，直到全覆盖或达到无人机数量上限。\n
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
            Route chosen = chooseBestRoute(candidates);
            if (chosen == null || chosen.throughOrder.isEmpty()) {
                break;
            }

            solution.addRoute(chosen);
        }
    }

    private Route chooseBestRoute(List<Route> candidates) {
        if (candidates == null || candidates.isEmpty()) {
            return null;
        }
        Route best = null;
        for (Route r : candidates) {
            if (r == null || r.throughOrder == null) {
                continue;
            }
            if (best == null) {
                best = r;
                continue;
            }
            int a = r.throughOrder.size();
            int b = best.throughOrder.size();
            if (a > b) {
                best = r;
            } else if (a == b && r.distance < best.distance) {
                best = r;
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

