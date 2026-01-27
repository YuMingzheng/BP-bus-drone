package HeuristicAlgorithm.alns.operators.destroy;

import HeuristicAlgorithm.alns.DestroyOperator;
import HeuristicAlgorithm.model.ALNSSolution;
import Problem.Route;

import java.util.List;
import java.util.Random;

/**
 * 移除“单位覆盖成本”最差的路线：distance / servedOrders。\n
 */
public class WorstRouteRemoval implements DestroyOperator {
    @Override
    public String name() {
        return "WorstRouteRemoval";
    }

    @Override
    public void destroy(ALNSSolution solution, double removeFraction, Random random) {
        List<Route> routes = solution.routes();
        if (routes.isEmpty()) {
            return;
        }

        int removeCount = Math.max(1, (int) Math.round(routes.size() * removeFraction));
        removeCount = Math.min(removeCount, routes.size());

        for (int k = 0; k < removeCount; k++) {
            int worstIdx = -1;
            double worstScore = -1.0;
            for (int i = 0; i < routes.size(); i++) {
                Route r = routes.get(i);
                int served = r.throughOrder == null ? 0 : r.throughOrder.size();
                if (served <= 0) {
                    continue;
                }
                double score = r.distance / served;
                if (score > worstScore) {
                    worstScore = score;
                    worstIdx = i;
                }
            }
            if (worstIdx < 0) {
                worstIdx = random.nextInt(routes.size());
            }
            solution.removeRouteAt(worstIdx);
            if (routes.isEmpty()) {
                break;
            }
        }
    }
}

