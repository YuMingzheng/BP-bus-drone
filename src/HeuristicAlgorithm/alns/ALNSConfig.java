package HeuristicAlgorithm.alns;

/**
 * ALNS 求解器配置参数。
 */
public class ALNSConfig {
    public int iterations = 5_000;

    public double removeFractionMin = 0.10;
    public double removeFractionMax = 0.35;

    public double initialTemperature = 100.0;
    public double coolingRate = 0.999;

    /**
     * 算子权重更新的学习率（越大更新越快）。
     */
    public double weightReaction = 0.2;

    /**
     * 算子评分参数（参考 ALNS 常用设置）。
     */
    public double scoreNewBest = 6.0;
    public double scoreAcceptedImprove = 3.0;
    public double scoreAccepted = 1.0;

    /**
     * Repair 时给“未覆盖订单”的覆盖奖励系数（越大越倾向覆盖更多订单）。
     * 实际奖励 = prizeBase * prizeScale。
     */
    public double prizeScale = 1.0;

    /**
     * 每次 repair 调用启发式 SPPRC 的 Top-K 返回条数。
     */
    public int routeCandidateTopK = 20;

    public boolean logEnabled = true;
    public int logInterval = 200;
    public boolean logOperatorWeights = true;
    public int logWeightsInterval = 1000;
}

