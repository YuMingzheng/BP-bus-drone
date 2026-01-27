package HeuristicAlgorithm.alns;

import HeuristicAlgorithm.model.ALNSSolution;
import Parameters.ExtendGraph;

import java.util.Locale;
import java.util.Random;

/**
 * ALNS 主求解器。\n
 *
 * 运行流程：\n
 * - 构造初始解（只做 repair，不做 destroy）；\n
 * - 循环：destroy + repair + SA 接受 + 自适应权重更新。\n
 */
public class ALNSSolver {
    private final ExtendGraph extendGraph;
    private final ALNSConfig config;
    private final Random random;

    private final WeightedOperatorSelector<DestroyOperator> destroySelector;
    private final WeightedOperatorSelector<RepairOperator> repairSelector;

    public ALNSSolver(ExtendGraph extendGraph,
                      ALNSConfig config,
                      long randomSeed,
                      WeightedOperatorSelector<DestroyOperator> destroySelector,
                      WeightedOperatorSelector<RepairOperator> repairSelector) {
        this.extendGraph = extendGraph;
        this.config = config == null ? new ALNSConfig() : config;
        this.random = new Random(randomSeed);
        this.destroySelector = destroySelector;
        this.repairSelector = repairSelector;
    }

    public ALNSSolution solve() {
        ALNSSolution current = new ALNSSolution(extendGraph.orderNum, extendGraph.droneNum);
        ALNSSolution best = new ALNSSolution(extendGraph.orderNum, extendGraph.droneNum);

        RepairOperator initRepair = repairSelector.select(random).op;
        initRepair.repair(current, extendGraph, random);
        current.recomputeObjectiveAndCoverage(extendGraph);
        best = current.clone();

        double temperature = config.initialTemperature;
        if (config.logEnabled) {
            logLine(0, temperature, 0.0, "INIT", initRepair.getClass().getSimpleName(), true, 0.0, current, best);
        }

        for (int it = 1; it <= config.iterations; it++) {
            double removeFraction = config.removeFractionMin +
                    (config.removeFractionMax - config.removeFractionMin) * random.nextDouble();

            ALNSSolution candidate = current.clone();

            WeightedOperatorSelector.Entry<DestroyOperator> dEntry = destroySelector.select(random);
            WeightedOperatorSelector.Entry<RepairOperator> rEntry = repairSelector.select(random);

            dEntry.op.destroy(candidate, removeFraction, random);
            rEntry.op.repair(candidate, extendGraph, random);

            candidate.recomputeObjectiveAndCoverage(extendGraph);

            double score = 0.0;
            boolean accepted = accept(current, candidate, temperature);
            if (accepted) {
                boolean improved = candidate.objectiveDistance() + 1e-9 < current.objectiveDistance();
                current = candidate;

                boolean candFeasible = candidate.isFullyCovered() && candidate.isRouteLimitRespected();
                boolean bestFeasible = best.isFullyCovered() && best.isRouteLimitRespected();
                if (candFeasible && (!bestFeasible || candidate.objectiveDistance() + 1e-9 < best.objectiveDistance())) {
                    best = candidate.clone();
                    score = config.scoreNewBest;
                } else if (improved) {
                    score = config.scoreAcceptedImprove;
                } else {
                    score = config.scoreAccepted;
                }
            }

            destroySelector.addScore(dEntry, score);
            repairSelector.addScore(rEntry, score);

            if (it % 100 == 0) {
                destroySelector.updateWeights(config.weightReaction);
                repairSelector.updateWeights(config.weightReaction);
            }

            if (config.logEnabled && score == config.scoreNewBest) {
                logLine(it, temperature, removeFraction, dEntry.name, rEntry.name, accepted, score, current, best);
            }

            if (config.logEnabled && config.logInterval > 0) {
                boolean doLog = (it % config.logInterval == 0);
                boolean doLogWeights = config.logOperatorWeights
                        && config.logWeightsInterval > 0
                        && (it % config.logWeightsInterval == 0);
                if (doLog || doLogWeights) {
                    logLine(it, temperature, removeFraction, dEntry.name, rEntry.name, accepted, score, current, best);
                    if (doLogWeights) {
                        System.out.println("  destroyWeights=" + formatWeights(destroySelector));
                        System.out.println("  repairWeights=" + formatWeights(repairSelector));
                    }
                }
            }

            temperature *= config.coolingRate;
            if (temperature < 1e-6) {
                temperature = 1e-6;
            }
        }

        return best;
    }

    private boolean accept(ALNSSolution current, ALNSSolution candidate, double temperature) {
        double currObj = current.objectiveDistance();
        double candObj = candidate.objectiveDistance();

        boolean currFeasible = current.isFullyCovered() && current.isRouteLimitRespected();
        boolean candFeasible = candidate.isFullyCovered() && candidate.isRouteLimitRespected();

        if (!currFeasible && candFeasible) {
            return true;
        }
        if (currFeasible && !candFeasible) {
            return false;
        }

        double delta = candObj - currObj;
        if (delta <= 0) {
            return true;
        }

        double prob = Math.exp(-delta / Math.max(1e-9, temperature));
        return random.nextDouble() < prob;
    }

    private void logLine(int it,
                         double temperature,
                         double removeFraction,
                         String destroyName,
                         String repairName,
                         boolean accepted,
                         double score,
                         ALNSSolution current,
                         ALNSSolution best) {
        int covered = extendGraph.orderNum - current.uncoveredCount();
        int bestCovered = extendGraph.orderNum - best.uncoveredCount();
        System.out.println(String.format(
                Locale.US,
                "it=%d T=%.4f rem=%.2f d=%s r=%s acc=%s s=%.1f curr=%.3f(%d/%d,%d) best=%.3f(%d/%d,%d)",
                it,
                temperature,
                removeFraction,
                destroyName,
                repairName,
                accepted ? "Y" : "N",
                score,
                current.objectiveDistance(),
                covered,
                extendGraph.orderNum,
                current.routes().size(),
                best.objectiveDistance(),
                bestCovered,
                extendGraph.orderNum,
                best.routes().size()
        ));
    }

    private String formatWeights(WeightedOperatorSelector<?> selector) {
        StringBuilder sb = new StringBuilder();
        sb.append("{");
        for (int i = 0; i < selector.entries().size(); i++) {
            WeightedOperatorSelector.Entry<?> e = selector.entries().get(i);
            if (i > 0) {
                sb.append(", ");
            }
            sb.append(e.name).append(":").append(String.format(Locale.US, "%.3f", e.weight));
        }
        sb.append("}");
        return sb.toString();
    }
}

