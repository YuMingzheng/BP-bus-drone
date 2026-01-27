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
 * 带噪声的贪心修复：对 prize 加入扰动，增加多样性（对大规模实例更有利）。\n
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

        while (!solution.isFullyCovered() && solution.routes().size() < solution.droneNum) {
            boolean[] available = new boolean[solution.orderNum];
            double[] prize = new double[solution.orderNum];

            double base = Math.max(1e-6, extendGraph.average_distance) * alnsConfig.prizeScale;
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

