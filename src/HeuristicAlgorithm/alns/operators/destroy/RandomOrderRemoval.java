package HeuristicAlgorithm.alns.operators.destroy;

import HeuristicAlgorithm.alns.DestroyOperator;
import HeuristicAlgorithm.model.ALNSSolution;
import Problem.Route;

import java.util.*;

/**
 * 随机移除若干订单：实现上通过“移除包含该订单的整条路线”来保持解结构简单。\n
 */
public class RandomOrderRemoval implements DestroyOperator {
    @Override
    public String name() {
        return "RandomOrderRemoval";
    }

    @Override
    public void destroy(ALNSSolution solution, double removeFraction, Random random) {
        Set<Integer> covered = solution.getCoveredOrderSet();
        if (covered.isEmpty()) {
            return;
        }
        int removeOrders = Math.max(1, (int) Math.round(covered.size() * removeFraction));
        ArrayList<Integer> list = new ArrayList<>(covered);
        Collections.shuffle(list, random);
        list = new ArrayList<>(list.subList(0, Math.min(removeOrders, list.size())));

        HashSet<Integer> toRemove = new HashSet<>(list);
        solution.removeAllRoutesContainingOrders(toRemove);
    }
}

