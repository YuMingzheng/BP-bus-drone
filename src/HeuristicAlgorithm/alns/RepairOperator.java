package HeuristicAlgorithm.alns;

import HeuristicAlgorithm.model.ALNSSolution;
import Parameters.ExtendGraph;

import java.util.Random;

public interface RepairOperator {
    String name();

    /**
     * 修复解：将未覆盖订单重新插入，尽可能使解变为“全覆盖且路线数<=droneNum”。\n
     *
     * @param solution 当前解（允许被原地修改）
     * @param extendGraph 扩展图
     * @param random 随机源
     */
    void repair(ALNSSolution solution, ExtendGraph extendGraph, Random random);
}

