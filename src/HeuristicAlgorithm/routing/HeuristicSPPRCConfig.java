package HeuristicAlgorithm.routing;

/**
 * 启发式 SPPRC 的配置参数。
 *
 * 说明：
 * - 该类只包含“算法控制参数”，不包含问题数据。
 * - 所有参数都有默认值，方便在大规模算例上直接跑通。
 */
public class HeuristicSPPRCConfig {
    /**
     * 终点(depot2)处最多保留的候选标签数量（Top-K）。
     * - 数值越大：更容易找到覆盖更多订单/更短距离的路线，但会更慢。
     */
    public int topK = 20;

    /**
     * 全局最大标签扩展次数上限（用于硬截断防止爆炸）。
     * - 数值越小：更快但更可能错过较优路线。
     */
    public int maxExtensions = 200_000;

    /**
     * 每个顶点（扩展节点）最多保留的非支配标签数量。
     * - 这是最重要的加速参数之一。
     */
    public int maxLabelsPerVertex = 120;

    /**
     * 允许的最大未处理标签数（PriorityQueue size 上限），超出将停止继续扩展。
     */
    public int maxUnprocessedLabels = 50_000;

    /**
     * 当已经找到足够多的终点标签后，允许提前停止（节约时间）。
     * - true：达到 topK 后提前停止扩展（更快，解质量略可能下降）。
     * - false：继续扩展直到队列空或触发 maxExtensions 等上限（更稳）。
     */
    public boolean earlyStopWhenTopKFound = true;

    /**
     * 在扩展一个标签时，最多尝试的 nextVertex 候选数（随机截断）。
     * - <=0 表示不截断。
     * - 截断会牺牲最优性但显著加速大规模实例。
     */
    public int maxNextCandidatesPerLabel = 0;

    /**
     * 若启用 maxNextCandidatesPerLabel，则按该随机种子对候选打乱采样。
     */
    public long randomSeed = 1L;
}

