package HeuristicAlgorithm.alns.operators.destroy;

import HeuristicAlgorithm.alns.DestroyOperator;
import HeuristicAlgorithm.model.ALNSSolution;
import Problem.Route;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

/**
 * 随机移除若干条整路线（强扰动且实现简单，适合大规模实例）。\n
 */
public class RandomRouteRemoval implements DestroyOperator {
    @Override
    public String name() {
        return "RandomRouteRemoval";
    }

    @Override
    public void destroy(ALNSSolution solution, double removeFraction, Random random) {
        List<Route> routes = solution.routes();
        if (routes.isEmpty()) {
            return;
        }
        int removeCount = Math.max(1, (int) Math.round(routes.size() * removeFraction));
        removeCount = Math.min(removeCount, routes.size());

        ArrayList<Integer> idx = new ArrayList<>();
        for (int i = 0; i < routes.size(); i++) {
            idx.add(i);
        }
        for (int i = idx.size() - 1; i > 0; i--) {
            int j = random.nextInt(i + 1);
            int tmp = idx.get(i);
            idx.set(i, idx.get(j));
            idx.set(j, tmp);
        }
        idx = new ArrayList<>(idx.subList(0, removeCount));
        idx.sort((a, b) -> Integer.compare(b, a));
        for (int i : idx) {
            solution.removeRouteAt(i);
        }
    }
}

