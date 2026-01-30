package HeuristicAlgorithm.routing;

import Parameters.Parameters;
import Parameters.ExtendGraph;
import Problem.Route;

import java.util.*;

/**
 * 启发式 SPPRC（Shortest Path Problem with Resource Constraints）。
 *
 * 目标：
 * - 在 ExtendGraph 的扩展网络上生成“可行无人机路线”（从 depot 到 depot2）。
 * - 保留原 SPPRC 的所有可行性逻辑（时间窗/等待、取送配对、容量=1、续航消耗、乘公交立即补满续航）。\n
 *
 * 与原 SPPRC 的主要差异：
 * 1) 不要求 reduced cost < 0；而是返回 Top-K 条“距离较短且覆盖奖励较高”的可行路线。\n
 * 2) 支持两类约束：\n
 *    - availableOrders：哪些订单允许被本次路线服务（避免与当前解中已覆盖订单冲突）\n
 *    - requiredOrders：哪些订单必须被本次路线服务（用于重建某条已有路线）\n
 * 3) 支持覆盖奖励 prize（引导路线尽可能覆盖未覆盖订单）。\n
 */
public class HeuristicSPPRC {
    private final ExtendGraph extendGraph;
    private final int vertexNum;
    private final int depot2VertexId;
    private final HeuristicSPPRCConfig config;
    private final Random random;

    private PriorityQueue<HeuristicLabel> unprocessed;
    private ArrayList<ArrayList<HeuristicLabel>> labelList;
    private ArrayList<HeuristicLabel> bestEndLabels;

    public HeuristicSPPRC(ExtendGraph extendGraph, HeuristicSPPRCConfig config) {
        this.extendGraph = extendGraph;
        this.vertexNum = extendGraph.nodeNumExtend;
        this.depot2VertexId = this.vertexNum - 1;
        this.config = config == null ? new HeuristicSPPRCConfig() : config;
        this.random = new Random(this.config.randomSeed);
        initContainers();
    }

    private void initContainers() {
        this.unprocessed = new PriorityQueue<>(Comparator.comparingDouble(l -> l.cost));
        this.labelList = new ArrayList<>();
        for (int i = 0; i < vertexNum; i++) {
            this.labelList.add(new ArrayList<>());
        }
        this.bestEndLabels = new ArrayList<>();
    }

    private void reset() {
        unprocessed.clear();
        for (ArrayList<HeuristicLabel> list : labelList) {
            list.clear();
        }
        bestEndLabels.clear();
    }

    /**
     * 生成候选路线集合（Top-K）。
     *
     * @param availableOrders 允许服务的订单（长度=orderNum），true 表示可以服务。\n
     * @param requiredOrders  必须服务的订单（长度=orderNum），true 表示必须完成取送。\n
     * @param prizePerOrder   覆盖奖励（长度=orderNum），越大越倾向于覆盖该订单。\n
     */
    public ArrayList<Route> generateRoutes(boolean[] availableOrders,
                                          boolean[] requiredOrders,
                                          double[] prizePerOrder) {
        reset();

        boolean[] open0 = new boolean[extendGraph.orderNum];
        boolean[] served0 = new boolean[extendGraph.orderNum];
        HeuristicLabel start = new HeuristicLabel(
                0,
                0.0,
                0,
                extendGraph.R,
                0.0,
                0.0,
                open0,
                served0,
                0,
                null
        );
        addLabelWithDominance(start);

        int extensions = 0;
        while (!unprocessed.isEmpty()) {
            if (extensions >= config.maxExtensions) {
                break;
            }
            if (unprocessed.size() > config.maxUnprocessedLabels) {
                break;
            }
            if (config.earlyStopWhenTopKFound && bestEndLabels.size() >= config.topK) {
                break;
            }

            HeuristicLabel curr = unprocessed.poll();
            if (curr == null) {
                break;
            }
            extensions++;

            List<Integer> nextCandidates = buildNextCandidates(curr.vertexId);
            for (int next : nextCandidates) {
                labelExtension(curr, next, availableOrders, requiredOrders, prizePerOrder);
            }
        }

        bestEndLabels.sort(Comparator.comparingDouble(l -> l.cost));
        if (bestEndLabels.size() > config.topK) {
            bestEndLabels = new ArrayList<>(bestEndLabels.subList(0, config.topK));
        }

        ArrayList<Route> routes = new ArrayList<>();
        for (HeuristicLabel end : bestEndLabels) {
            Route r = buildRouteFromEndLabel(end);
            routes.add(r);
        }
        return routes;
    }

    private List<Integer> buildNextCandidates(int fromVertexId) {
        ArrayList<Integer> candidates = new ArrayList<>(vertexNum);
        for (int j = 0; j < vertexNum; j++) {
            if (extendGraph.distanceMatExtend[fromVertexId][j] > Parameters.bigM - Parameters.EPS) {
                continue;
            }
            candidates.add(j);
        }

        if (config.maxNextCandidatesPerLabel > 0 && candidates.size() > config.maxNextCandidatesPerLabel) {
            Collections.shuffle(candidates, random);
            return candidates.subList(0, config.maxNextCandidatesPerLabel);
        }
        return candidates;
    }

    private boolean isPickupVertex(int v) {
        return 1 <= v && v <= extendGraph.orderNum;
    }

    private boolean isDeliveryVertex(int v) {
        return (1 + extendGraph.orderNum) <= v && v <= (2 * extendGraph.orderNum);
    }

    private boolean isBusVertex(int v) {
        return (1 + extendGraph.orderNum * 2) <= v && v <= (extendGraph.nodeNumExtend - 2);
    }

    private Route buildRouteFromEndLabel(HeuristicLabel endLabel) {
        Route route = new Route();
        route.path = endLabel.getVisitVertexes();

        for (int i = 0; i < extendGraph.orderNum; i++) {
            if (endLabel.servedReq[i]) {
                route.throughOrder.add(i + 1);
            }
        }

        route.distance = computePathDistance(route.path);
        return route;
    }

    private double computePathDistance(ArrayList<Integer> path) {
        double dist = 0.0;
        for (int i = 1; i < path.size(); i++) {
            int u = path.get(i - 1);
            int v = path.get(i);
            dist += extendGraph.distanceMatExtend[u][v];
        }
        return dist;
    }

    /**
     * 复制原 SPPRC 的状态转移逻辑，并加入：\n
     * - 可服务订单过滤（availableOrders）\n
     * - 必须服务订单校验（requiredOrders，仅在到达终点时检查）\n
     * - 覆盖奖励（prizePerOrder，对 pickup 首次访问时给予负成本奖励）\n
     */
    private void labelExtension(HeuristicLabel currLabel,
                                int nextVertexId,
                                boolean[] availableOrders,
                                boolean[] requiredOrders,
                                double[] prizePerOrder) {
        if (nextVertexId == currLabel.vertexId || currLabel.visitedNode(nextVertexId)) {
            return;
        }

        if (extendGraph.distanceMatExtendChange[currLabel.vertexId][nextVertexId] > Parameters.bigM - Parameters.EPS) {
            return;
        }

        int isLoad;
        double cost;
        double duration;
        double arrivalTime;
        double serviceTime;
        boolean[] openReq;
        boolean[] servedReq;
        int servedCount;

        double baseCost = extendGraph.distanceMatExtend[currLabel.vertexId][nextVertexId];
        cost = currLabel.cost + baseCost;

        HeuristicLabel newLabel = null;

        if (isPickupVertex(nextVertexId)) {
            int orderIdx = nextVertexId - 1;
            if (!availableOrders[orderIdx]) {
                return;
            }

            if (currLabel.vertexId == 0 || isBusVertex(currLabel.vertexId)) {
                isLoad = currLabel.isLoad + 1;
                if (isLoad > 1) {
                    return;
                }
                duration = currLabel.duration - baseCost;
                if (duration < 0) {
                    return;
                }
                arrivalTime = currLabel.serviceTime + baseCost / extendGraph.velD;
                if (arrivalTime > extendGraph.timeWindowExtend.get(nextVertexId)[1]) {
                    return;
                }
                serviceTime = Math.max(arrivalTime, extendGraph.timeWindowExtend.get(nextVertexId)[0]);

                openReq = currLabel.openReq.clone();
                servedReq = currLabel.servedReq.clone();
                servedCount = currLabel.servedCount;

                if (!openReq[orderIdx] && !servedReq[orderIdx]) {
                    double prize = safePrize(prizePerOrder, orderIdx);
                    cost -= prize;
                }

                openReq[orderIdx] = true;
                newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
            } else if (isDeliveryVertex(currLabel.vertexId)) {
                isLoad = currLabel.isLoad + 1;
                if (isLoad > 1) {
                    return;
                }
                duration = currLabel.duration - baseCost;
                if (duration < 0) {
                    return;
                }
                arrivalTime = currLabel.serviceTime + baseCost / extendGraph.velD + extendGraph.serviceTime;
                if (arrivalTime > extendGraph.timeWindowExtend.get(nextVertexId)[1]) {
                    return;
                }
                serviceTime = Math.max(arrivalTime, extendGraph.timeWindowExtend.get(nextVertexId)[0]);

                openReq = currLabel.openReq.clone();
                servedReq = currLabel.servedReq.clone();
                servedCount = currLabel.servedCount;

                if (!openReq[orderIdx] && !servedReq[orderIdx]) {
                    double prize = safePrize(prizePerOrder, orderIdx);
                    cost -= prize;
                }

                openReq[orderIdx] = true;
                newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
            } else {
                return;
            }
        } else if (isDeliveryVertex(nextVertexId)) {
            int orderIdx = nextVertexId - extendGraph.orderNum - 1;
            if (!availableOrders[orderIdx]) {
                return;
            }
            if (!currLabel.openReq[orderIdx]) {
                return;
            }

            if (currLabel.vertexId == 0 || isBusVertex(currLabel.vertexId)) {
                isLoad = currLabel.isLoad - 1;
                if (isLoad < 0) {
                    return;
                }
                duration = currLabel.duration - baseCost;
                if (duration < 0) {
                    return;
                }
                arrivalTime = currLabel.serviceTime + baseCost / extendGraph.velD;
                if (arrivalTime > extendGraph.timeWindowExtend.get(nextVertexId)[1]) {
                    return;
                }
                serviceTime = Math.max(arrivalTime, extendGraph.timeWindowExtend.get(nextVertexId)[0]);

                openReq = currLabel.openReq.clone();
                openReq[orderIdx] = false;
                servedReq = currLabel.servedReq.clone();
                servedReq[orderIdx] = true;
                servedCount = currLabel.servedCount + 1;

                newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
            } else if (isPickupVertex(currLabel.vertexId)) {
                if (currLabel.vertexId != nextVertexId - extendGraph.orderNum) {
                    return;
                }
                isLoad = currLabel.isLoad - 1;
                if (isLoad < 0) {
                    return;
                }
                duration = currLabel.duration - baseCost;
                if (duration < 0) {
                    return;
                }
                arrivalTime = currLabel.serviceTime + baseCost / extendGraph.velD + extendGraph.serviceTime;
                if (arrivalTime > extendGraph.timeWindowExtend.get(nextVertexId)[1]) {
                    return;
                }
                serviceTime = Math.max(arrivalTime, extendGraph.timeWindowExtend.get(nextVertexId)[0]);

                openReq = currLabel.openReq.clone();
                openReq[orderIdx] = false;
                servedReq = currLabel.servedReq.clone();
                servedReq[orderIdx] = true;
                servedCount = currLabel.servedCount + 1;

                newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
            } else {
                return;
            }
        } else if (isBusVertex(nextVertexId)) {
            if (currLabel.vertexId == 0 || isBusVertex(currLabel.vertexId)) {
                if (extendGraph.c2[currLabel.vertexId][nextVertexId] == 1) {
                    isLoad = currLabel.isLoad;
                    duration = extendGraph.R;
                    arrivalTime = extendGraph.timeWindowExtend.get(nextVertexId)[0];
                    serviceTime = Math.max(arrivalTime, extendGraph.timeWindowExtend.get(nextVertexId)[0]);
                    openReq = currLabel.openReq.clone();
                    servedReq = currLabel.servedReq.clone();
                    servedCount = currLabel.servedCount;
                    newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
                } else if (extendGraph.c1[currLabel.vertexId][nextVertexId] == 1) {
                    isLoad = currLabel.isLoad;
                    duration = currLabel.duration - baseCost;
                    if (duration < 0) {
                        return;
                    }
                    arrivalTime = currLabel.serviceTime + baseCost / extendGraph.velD;
                    if (arrivalTime > extendGraph.timeWindowExtend.get(nextVertexId)[1]) {
                        return;
                    }
                    serviceTime = Math.max(arrivalTime, extendGraph.timeWindowExtend.get(nextVertexId)[0]);
                    openReq = currLabel.openReq.clone();
                    servedReq = currLabel.servedReq.clone();
                    servedCount = currLabel.servedCount;
                    newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
                }
            } else if (1 <= currLabel.vertexId && currLabel.vertexId <= extendGraph.orderNum * 2) {
                isLoad = currLabel.isLoad;
                duration = currLabel.duration - baseCost;
                if (duration < 0) {
                    return;
                }
                arrivalTime = currLabel.serviceTime + baseCost / extendGraph.velD + extendGraph.serviceTime;
                if (arrivalTime > extendGraph.timeWindowExtend.get(nextVertexId)[1]) {
                    return;
                }
                serviceTime = Math.max(arrivalTime, extendGraph.timeWindowExtend.get(nextVertexId)[0]);
                openReq = currLabel.openReq.clone();
                servedReq = currLabel.servedReq.clone();
                servedCount = currLabel.servedCount;
                newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
            } else {
                return;
            }
        } else if (nextVertexId == depot2VertexId) {
            isLoad = currLabel.isLoad;
            if (isLoad != 0) {
                return;
            }
            duration = currLabel.duration - baseCost;
            if (duration < 0) {
                return;
            }
            arrivalTime = currLabel.serviceTime + baseCost / extendGraph.velD;
            if (arrivalTime > extendGraph.timeWindowExtend.get(nextVertexId)[1]) {
                return;
            }
            serviceTime = Math.max(arrivalTime, extendGraph.timeWindowExtend.get(nextVertexId)[0]);
            openReq = currLabel.openReq.clone();
            servedReq = currLabel.servedReq.clone();
            servedCount = currLabel.servedCount;

            for (boolean b : openReq) {
                if (b) {
                    return;
                }
            }
            if (servedCount <= 0) {
                return;
            }
            if (requiredOrders != null) {
                for (int i = 0; i < requiredOrders.length; i++) {
                    if (requiredOrders[i] && !servedReq[i]) {
                        return;
                    }
                }
            }

            newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
        } else if (nextVertexId == 0) {
            return;
        } else {
            return;
        }

        if (newLabel != null) {
            if (newLabel.vertexId == depot2VertexId) {
                addEndLabel(newLabel);
            }
            addLabelWithDominance(newLabel);
        }
    }

    private double safePrize(double[] prizePerOrder, int orderIdx) {
        if (prizePerOrder == null) {
            return 0.0;
        }
        if (orderIdx < 0 || orderIdx >= prizePerOrder.length) {
            return 0.0;
        }
        return prizePerOrder[orderIdx];
    }

    private void addEndLabel(HeuristicLabel endLabel) {
        bestEndLabels.add(endLabel);
        if (bestEndLabels.size() <= config.topK) {
            return;
        }
        HeuristicLabel worst = null;
        for (HeuristicLabel l : bestEndLabels) {
            if (worst == null || l.cost > worst.cost) {
                worst = l;
            }
        }
        if (worst != null) {
            bestEndLabels.remove(worst);
        }
    }

    private void addLabelWithDominance(HeuristicLabel labelToCompare) {
        int currVertexId = labelToCompare.vertexId;
        ArrayList<HeuristicLabel> processed = labelList.get(currVertexId);

        boolean isDominated = false;
        Iterator<HeuristicLabel> iterator = processed.iterator();
        while (iterator.hasNext()) {
            HeuristicLabel other = iterator.next();
            if (labelToCompare.dominate(other, depot2VertexId)) {
                if (labelToCompare.equals(other)) {
                    return;
                }
                unprocessed.remove(other);
                iterator.remove();
            }
            if (other.dominate(labelToCompare, depot2VertexId)) {
                isDominated = true;
                break;
            }
        }

        if (isDominated) {
            return;
        }

        processed.add(labelToCompare);
        if (currVertexId != depot2VertexId) {
            unprocessed.offer(labelToCompare);
        }

        if (config.maxLabelsPerVertex > 0 && processed.size() > config.maxLabelsPerVertex) {
            HeuristicLabel worst = null;
            for (HeuristicLabel l : processed) {
                if (worst == null || l.cost > worst.cost) {
                    worst = l;
                }
            }
            if (worst != null && worst != labelToCompare) {
                processed.remove(worst);
                unprocessed.remove(worst);
            }
        }
    }
}

