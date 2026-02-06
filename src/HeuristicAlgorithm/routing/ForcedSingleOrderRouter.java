package HeuristicAlgorithm.routing;

import Parameters.Parameters;
import Parameters.ExtendGraph;
import Problem.Route;

import java.util.*;

/**
 * 强制单订单路线生成器。
 *
 * 功能：为指定的单个订单强制生成一条可行路线。
 * 用于确保ALNS算法能够达到"全订单覆盖"的目标。
 *
 * 原理：
 * 1. 使用标号算法进行穷举搜索
 * 2. 只关心是否能生成覆盖该订单的路线，不关心成本最优
 * 3. 允许使用公交车作为中转，以解决续航不足的问题
 */
public class ForcedSingleOrderRouter {
    private final ExtendGraph extendGraph;
    private final int vertexNum;
    private final int depot2VertexId;
    
    /** 搜索上限参数 */
    private final int maxExtensions;
    private final int maxLabelsPerVertex;
    
    private PriorityQueue<HeuristicLabel> unprocessed;
    private ArrayList<ArrayList<HeuristicLabel>> labelList;
    private HeuristicLabel foundEndLabel;
    
    public ForcedSingleOrderRouter(ExtendGraph extendGraph) {
        this(extendGraph, 500_000, 200);
    }
    
    public ForcedSingleOrderRouter(ExtendGraph extendGraph, int maxExtensions, int maxLabelsPerVertex) {
        this.extendGraph = extendGraph;
        this.vertexNum = extendGraph.nodeNumExtend;
        this.depot2VertexId = this.vertexNum - 1;
        this.maxExtensions = maxExtensions;
        this.maxLabelsPerVertex = maxLabelsPerVertex;
        initContainers();
    }
    
    private void initContainers() {
        this.unprocessed = new PriorityQueue<>(Comparator.comparingDouble(l -> l.cost));
        this.labelList = new ArrayList<>();
        for (int i = 0; i < vertexNum; i++) {
            this.labelList.add(new ArrayList<>());
        }
        this.foundEndLabel = null;
    }
    
    private void reset() {
        unprocessed.clear();
        for (ArrayList<HeuristicLabel> list : labelList) {
            list.clear();
        }
        foundEndLabel = null;
    }
    
    /**
     * 为指定订单生成一条可行路线。
     *
     * @param orderId 要服务的订单ID（1-based）
     * @param forbiddenOrders 禁止服务的订单集合（已被其他路线覆盖）
     * @return 成功返回Route，失败返回null
     */
    public Route generateRouteForOrder(int orderId, Set<Integer> forbiddenOrders) {
        reset();
        
        int orderIdx = orderId - 1;
        if (orderIdx < 0 || orderIdx >= extendGraph.orderNum) {
            return null;
        }
        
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
        while (!unprocessed.isEmpty() && foundEndLabel == null) {
            if (extensions >= maxExtensions) {
                break;
            }
            
            HeuristicLabel curr = unprocessed.poll();
            if (curr == null) {
                break;
            }
            extensions++;
            
            for (int next = 0; next < vertexNum; next++) {
                if (extendGraph.distanceMatExtend[curr.vertexId][next] > Parameters.bigM - Parameters.EPS) {
                    continue;
                }
                labelExtension(curr, next, orderIdx, forbiddenOrders);
                if (foundEndLabel != null) {
                    break;
                }
            }
        }
        
        if (foundEndLabel == null) {
            return null;
        }
        
        Route route = new Route();
        route.path = foundEndLabel.getVisitVertexes();
        for (int i = 0; i < extendGraph.orderNum; i++) {
            if (foundEndLabel.servedReq[i]) {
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
    
    private boolean isPickupVertex(int v) {
        return 1 <= v && v <= extendGraph.orderNum;
    }
    
    private boolean isDeliveryVertex(int v) {
        return (1 + extendGraph.orderNum) <= v && v <= (2 * extendGraph.orderNum);
    }
    
    private boolean isBusVertex(int v) {
        return (1 + extendGraph.orderNum * 2) <= v && v <= (extendGraph.nodeNumExtend - 2);
    }
    
    /**
     * 复制原SPPRC的状态转移逻辑，但只关注目标订单。
     */
    private void labelExtension(HeuristicLabel currLabel,
                                int nextVertexId,
                                int targetOrderIdx,
                                Set<Integer> forbiddenOrders) {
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
            
            // 只允许服务目标订单，禁止其他已覆盖订单
            if (orderIdx != targetOrderIdx) {
                if (forbiddenOrders != null && forbiddenOrders.contains(orderIdx + 1)) {
                    return;
                }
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
                openReq[orderIdx] = true;
                
                newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
            } else {
                return;
            }
        } else if (isDeliveryVertex(nextVertexId)) {
            int orderIdx = nextVertexId - extendGraph.orderNum - 1;
            
            // 只允许服务目标订单，禁止其他已覆盖订单
            if (orderIdx != targetOrderIdx) {
                if (forbiddenOrders != null && forbiddenOrders.contains(orderIdx + 1)) {
                    return;
                }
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
            
            // 必须服务了目标订单
            if (!servedReq[targetOrderIdx]) {
                return;
            }
            
            newLabel = new HeuristicLabel(nextVertexId, cost, isLoad, duration, arrivalTime, serviceTime, openReq, servedReq, servedCount, currLabel);
        } else if (nextVertexId == 0) {
            return;
        } else {
            return;
        }
        
        if (newLabel != null) {
            if (newLabel.vertexId == depot2VertexId) {
                foundEndLabel = newLabel;
                return;
            }
            addLabelWithDominance(newLabel);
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
        
        if (maxLabelsPerVertex > 0 && processed.size() > maxLabelsPerVertex) {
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
