package HeuristicAlgorithm.alns;

import HeuristicAlgorithm.model.ALNSSolution;

import java.util.Random;

public interface DestroyOperator {
    String name();

    /**
     * @param solution 当前解（允许被原地修改）
     * @param removeFraction 0~1，表示扰动强度
     * @param random 随机源
     */
    void destroy(ALNSSolution solution, double removeFraction, Random random);
}

