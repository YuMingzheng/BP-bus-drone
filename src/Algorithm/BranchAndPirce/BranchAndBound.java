package Algorithm.BranchAndPirce;

import Algorithm.CW.CWAlgo;
import Algorithm.Labeling.SPPRC;
import HeuristicAlgorithm.output.ALNSResultExporter;
import Parameters.ExtendGraph;
import Parameters.Parameters;
import Problem.Route;
import ilog.concert.*;
import ilog.cplex.IloCplex;
import IO.IO;
import IO.AlgoSolutionExporter;

import java.io.*;
import java.text.DecimalFormat;
import java.util.*;

/**
 * @author Yu Mingzheng
 * @date 2024/10/30 16:47
 * @description 分支定价算法（Branch and Price）
 * 
 * 算法说明：
 * 分支定价是分支定界与列生成的结合。在每个分支节点：
 * 1. 使用列生成求解该节点的LP松弛问题
 * 2. 如果得到整数解，更新全局最优解
 * 3. 如果得到分数解，选择分支策略进行分支
 * 
 * 分支策略：
 * 1. 订单分支：选择服务覆盖最分数化的订单进行分支
 * 2. 边分支：选择使用量最分数化的边进行分支
 */
public class BranchAndBound {
    
    // ==================== 常量定义 ====================
    /** 数值容差 */
    private static final double EPS = 1e-6;
    /** 整数判断容差 */
    private static final double INT_TOL = 1e-4;
    /** 最大迭代次数 */
    private static final int MAX_ITERATIONS = 10000;
    /** 最大分支节点数 */
    private static final int MAX_NODES = 1000;
    
    // ==================== 成员变量 ====================
    /** 扩展图 */
    private ExtendGraph extendGraph;
    /** 全局最优解值（上界） */
    private double globalUpperBound;
    /** 全局最优路径集合 */
    private ArrayList<Route> bestSolution;
    /** 列池：存储所有生成的路径 */
    private ArrayList<Route> columnPool;
    /** 分支节点队列 */
    private PriorityQueue<BranchNode> nodeQueue;
    /** 已探索节点数 */
    private int exploredNodes;
    /** 是否输出详细日志 */
    private boolean verbose;
    
    // ==================== 内部类定义 ====================
    
    /**
     * 分支约束类型枚举
     */
    enum BranchType {
        /** 边分支：强制使用某条边 */
        EDGE_MUST_USE,
        /** 边分支：禁止使用某条边 */
        EDGE_FORBIDDEN,
        /** 订单分支：某条路径必须服务该订单 */
        ORDER_IN_ROUTE,
        /** 订单分支：某条路径不能服务该订单 */
        ORDER_NOT_IN_ROUTE
    }
    
    /**
     * 分支约束类
     * 用于记录在分支过程中添加的约束
     */
    static class BranchConstraint implements Cloneable {
        BranchType type;
        int param1;  // 对于边分支：起点；对于订单分支：订单编号
        int param2;  // 对于边分支：终点；对于订单分支：路径索引（可选）
        
        public BranchConstraint(BranchType type, int param1, int param2) {
            this.type = type;
            this.param1 = param1;
            this.param2 = param2;
        }
        
        @Override
        public BranchConstraint clone() {
            return new BranchConstraint(type, param1, param2);
        }
        
        @Override
        public String toString() {
            switch (type) {
                case EDGE_MUST_USE:
                    return "EDGE_MUST[" + param1 + "->" + param2 + "]";
                case EDGE_FORBIDDEN:
                    return "EDGE_FORBID[" + param1 + "->" + param2 + "]";
                case ORDER_IN_ROUTE:
                    return "ORDER_IN[order=" + param1 + "]";
                case ORDER_NOT_IN_ROUTE:
                    return "ORDER_NOT_IN[order=" + param1 + "]";
                default:
                    return "UNKNOWN";
            }
        }
    }
    
    /**
     * 分支节点类
     * 表示分支定界树中的一个节点
     */
    static class BranchNode implements Comparable<BranchNode> {
        /** 节点ID */
        int id;
        /** 父节点ID */
        int parentId;
        /** 节点深度 */
        int depth;
        /** 该节点的LP松弛下界 */
        double lowerBound;
        /** 分支约束列表 */
        ArrayList<BranchConstraint> constraints;
        /** 该节点可用的列（路径）索引 */
        ArrayList<Integer> availableColumnIndices;
        /** 是否已被剪枝 */
        boolean pruned;
        
        public BranchNode(int id, int parentId, int depth) {
            this.id = id;
            this.parentId = parentId;
            this.depth = depth;
            this.lowerBound = Double.NEGATIVE_INFINITY;
            this.constraints = new ArrayList<>();
            this.availableColumnIndices = new ArrayList<>();
            this.pruned = false;
        }
        
        /**
         * 复制构造函数
         */
        public BranchNode copy(int newId) {
            BranchNode newNode = new BranchNode(newId, this.id, this.depth + 1);
            for (BranchConstraint c : this.constraints) {
                newNode.constraints.add(c.clone());
            }
            newNode.availableColumnIndices = new ArrayList<>(this.availableColumnIndices);
            return newNode;
        }
        
        /**
         * 按照下界排序（最佳优先搜索）
         */
        @Override
        public int compareTo(BranchNode other) {
            // 首先按下界排序（小的优先）
            if (Math.abs(this.lowerBound - other.lowerBound) > EPS) {
                return Double.compare(this.lowerBound, other.lowerBound);
            }
            // 下界相同时，深度大的优先（深度优先有助于更快找到整数解）
            return Integer.compare(other.depth, this.depth);
        }
        
        @Override
        public String toString() {
            return "Node[id=" + id + ", depth=" + depth + ", LB=" + 
                   String.format("%.4f", lowerBound) + ", constraints=" + constraints.size() + "]";
        }
    }
    
    /**
     * 分支决策类
     * 存储分支决策的相关信息
     */
    static class BranchDecision {
        BranchType type;
        int param1;
        int param2;
        double fractionality;  // 分数程度，越接近0.5越分数化
        
        public BranchDecision(BranchType type, int param1, int param2, double fractionality) {
            this.type = type;
            this.param1 = param1;
            this.param2 = param2;
            this.fractionality = fractionality;
        }
    }
    
    // ==================== 构造函数 ====================
    
    public BranchAndBound() {
        this.globalUpperBound = Double.MAX_VALUE;
        this.bestSolution = new ArrayList<>();
        this.columnPool = new ArrayList<>();
        this.nodeQueue = new PriorityQueue<>();
        this.exploredNodes = 0;
        this.verbose = true;
    }
    
    // ==================== 主要算法方法 ====================
    
    /**
     * 分支定价算法主入口
     * 
     * @param extendGraph 扩展图
     * @param initialRoutes 初始路径（可为空）
     * @param verbose 是否输出求解过程信息
     * @return 最优目标值
     */
    public double solve(ExtendGraph extendGraph, ArrayList<Route> initialRoutes, boolean verbose, boolean debugOn) 
            throws IloException, IOException {
        
        this.extendGraph = extendGraph;
        this.verbose = verbose;
        
        log("========== 分支定价算法开始 ==========");
        log("订单数: " + extendGraph.orderNum);
        log("无人机数: " + extendGraph.droneNum);
        log("扩展图节点数: " + extendGraph.nodeNumExtend);
        
        // Step 1: 初始化列池
        initializeColumnPool(initialRoutes);
        log("初始列池大小: " + columnPool.size());
        
        // Step 2: 创建根节点
        BranchNode rootNode = createRootNode();
        nodeQueue.add(rootNode);
        
        // Step 3: 分支定界主循环
        int nodeCounter = 1;
        
        while (!nodeQueue.isEmpty() && exploredNodes < MAX_NODES) {
            // 取出下界最小的节点
            BranchNode currentNode = nodeQueue.poll();
            
            // 剪枝检查
            if (currentNode.lowerBound >= globalUpperBound - EPS) {
                log("节点 " + currentNode.id + " 被剪枝 (LB=" + 
                    String.format("%.4f", currentNode.lowerBound) + " >= UB=" + 
                    String.format("%.4f", globalUpperBound) + ")");
                continue;
            }
            
            exploredNodes++;
            log("\n--- 处理节点 " + currentNode.id + " (深度=" + currentNode.depth + 
                ", 约束数=" + currentNode.constraints.size() + ") ---");
            
            // 求解该节点的列生成问题
            NodeSolveResult result = solveNode(currentNode, debugOn);
            
            if (result.infeasible) {
                log("节点 " + currentNode.id + " 不可行，剪枝");
                continue;
            }
            
            currentNode.lowerBound = result.objective;
            log("节点 " + currentNode.id + " LP松弛值: " + String.format("%.4f", result.objective));
            
            // 再次剪枝检查
            if (currentNode.lowerBound >= globalUpperBound - EPS) {
                log("节点 " + currentNode.id + " 被剪枝 (更新后LB >= UB)");
                continue;
            }
            
            // 检查是否为整数解
            if (result.isInteger) {
                log("*** 找到整数解! 目标值: " + String.format("%.4f", result.objective) + " ***");
                if (result.objective < globalUpperBound - EPS) {
                    globalUpperBound = result.objective;
                    bestSolution = new ArrayList<>(result.selectedRoutes);
                    log("*** 更新全局最优解! ***");
                    
                    // 剪枝队列中不再需要的节点
                    pruneQueue();
                }
                continue;
            }
            
            // 需要分支
            BranchDecision decision = selectBranchingVariable(result, currentNode.constraints);
            if (decision == null) {
                log("无法找到分支变量，跳过");
                continue;
            }
            
            log("分支决策: " + decision.type + " param1=" + decision.param1 + 
                " param2=" + decision.param2 + " frac=" + String.format("%.4f", decision.fractionality));
            
            // 创建两个子节点
            BranchNode leftChild = currentNode.copy(nodeCounter++);
            BranchNode rightChild = currentNode.copy(nodeCounter++);
            
            // 根据分支类型添加约束
            addBranchConstraints(leftChild, rightChild, decision);
            
            // 设置子节点的初始下界
            leftChild.lowerBound = currentNode.lowerBound;
            rightChild.lowerBound = currentNode.lowerBound;
            
            // 过滤子节点可用的列
            filterColumnsForNode(leftChild);
            filterColumnsForNode(rightChild);
            
            nodeQueue.add(leftChild);
            nodeQueue.add(rightChild);
            
            log("创建子节点: " + leftChild.id + " 和 " + rightChild.id);
        }
        
        log("\n========== 分支定价算法结束 ==========");
        log("探索节点数: " + exploredNodes);
        log("最终最优值: " + String.format("%.4f", globalUpperBound));
        log("最优路径数: " + bestSolution.size());
        
        // 将最优解复制到initialRoutes
        initialRoutes.clear();
        initialRoutes.addAll(bestSolution);
        
        return globalUpperBound;
    }
    
    /**
     * 节点求解结果类
     */
    private static class NodeSolveResult {
        double objective;
        boolean infeasible;
        boolean isInteger;
        ArrayList<Route> selectedRoutes;
        double[] routeValues;  // 每条路径的取值
        
        NodeSolveResult() {
            selectedRoutes = new ArrayList<>();
        }
    }
    
    /**
     * 求解单个分支节点
     * 使用列生成方法求解带有分支约束的LP松弛问题
     */
    private NodeSolveResult solveNode(BranchNode node, boolean debugOn) throws IloException, IOException {
        NodeSolveResult result = new NodeSolveResult();
        
        // 应用分支约束到扩展图
        applyBranchConstraints(node);
        
        try {
            // 使用列生成求解
            ArrayList<Route> nodeRoutes = new ArrayList<>();
            
            node.availableColumnIndices = new ArrayList<>();
            for (int idx = 0; idx < columnPool.size(); idx++) {
                Route r = columnPool.get(idx);
                if (isRouteValidForNode(r, node)) {
                    try {
                        nodeRoutes.add(r.clone());
                    } catch (CloneNotSupportedException e) {
                        nodeRoutes.add(r);
                    }
                    node.availableColumnIndices.add(idx);
                }
            }
            
            // 如果没有足够的初始路径，使用CW算法生成
            if (nodeRoutes.size() < extendGraph.orderNum) {
                CWAlgo cwAlgo = new CWAlgo(extendGraph);
                Route[] cwRoutes = cwAlgo.cw_algo();
                for (Route r : cwRoutes) {
                    if (isRouteValidForNode(r, node)) {
                        nodeRoutes.add(r);
                    }
                }
            }
            
            // 执行列生成
            double obj = solveColumnGeneration(nodeRoutes, node, debugOn);
            
            if (obj >= 1E9) {
                result.infeasible = true;
                return result;
            }
            
            result.objective = obj;
            result.routeValues = new double[nodeRoutes.size()];
            
            // 检查整数性并记录路径取值
            result.isInteger = true;
            for (int i = 0; i < nodeRoutes.size(); i++) {
                Route r = nodeRoutes.get(i);
                double val = r.getQ();
                result.routeValues[i] = val;
                
                if (val > EPS) {
                    result.selectedRoutes.add(r);
                }
                
                // 检查是否为整数
                double frac = val - Math.floor(val);
                if (frac > INT_TOL && frac < 1 - INT_TOL) {
                    result.isInteger = false;
                }
            }
            
            // 将新生成的列添加到列池
            for (Route r : nodeRoutes) {
                if (!columnPoolContains(r)) {
                    columnPool.add(r);
                    node.availableColumnIndices.add(columnPool.size() - 1);
                }
            }
            
            return result;
            
        } finally {
            // 恢复扩展图的约束
            restoreBranchConstraints(node);
        }
    }
    
    /**
     * 列生成求解（带分支约束）
     */
    private double solveColumnGeneration(ArrayList<Route> routes, BranchNode node, boolean debugOn) 
            throws IloException {
        
        IloCplex cplex = new IloCplex();
        cplex.setOut(null);
        
        try {
            // 构建主问题
            IloObjective objFunc = cplex.addMinimize();
            
            // 订单覆盖约束
            IloRange[] coverConstraints = new IloRange[extendGraph.orderNum];
            for (int i = 0; i < extendGraph.orderNum; i++) {
                coverConstraints[i] = cplex.addEq(cplex.numExpr(), 1.0);
            }
            
//            double coverArtificialCost = 1e6;
            ArrayList<IloNumVar> coverArtificialVars = new ArrayList<>();
//            for (int i = 0; i < extendGraph.orderNum; i++) {
//                IloColumn col = cplex.column(objFunc, coverArtificialCost);
//                col = col.and(cplex.column(coverConstraints[i], 1.0));
//                IloNumVar s = cplex.numVar(col, 0.0, Double.MAX_VALUE);
//                coverArtificialVars.add(s);
//            }
            
            // 无人机数量约束
            IloRange droneConstraint = cplex.addLe(cplex.numExpr(), extendGraph.droneNum);
            
            ArrayList<BranchConstraint> edgeConstraintDefs = new ArrayList<>();
            for (BranchConstraint bc : node.constraints) {
                if (bc.type == BranchType.EDGE_MUST_USE || bc.type == BranchType.EDGE_FORBIDDEN) {
                    edgeConstraintDefs.add(bc);
                }
            }
            
            ArrayList<IloRange> edgeConstraints = new ArrayList<>();
            for (BranchConstraint bc : edgeConstraintDefs) {
                if (bc.type == BranchType.EDGE_MUST_USE) {
                    edgeConstraints.add(cplex.addGe(cplex.numExpr(), 1.0));
                } else if (bc.type == BranchType.EDGE_FORBIDDEN) {
                    edgeConstraints.add(cplex.addLe(cplex.numExpr(), 0.0));
                }
            }
            
            double artificialCost = 1e6;
            Map<String, IloNumVar> artificialVars = new HashMap<>();
            for (int i = 0; i < edgeConstraintDefs.size(); i++) {
                BranchConstraint bc = edgeConstraintDefs.get(i);
                if (bc.type == BranchType.EDGE_MUST_USE) {
                    IloColumn col = cplex.column(objFunc, artificialCost);
                    col = col.and(cplex.column(edgeConstraints.get(i), 1.0));
                    IloNumVar s = cplex.numVar(col, 0.0, Double.MAX_VALUE);
                    artificialVars.put(bc.param1 + "-" + bc.param2, s);
                }
            }
            
            // 添加变量
            ArrayList<IloNumVar> yVars = new ArrayList<>();
            
            for (Route r : routes) {
                double cost = calculateRouteCost(r);
                
                // 设置目标函数系数
                IloColumn column = cplex.column(objFunc, cost);
                
                // 设置订单覆盖约束系数
                for (int order : r.throughOrder) {
                    column = column.and(cplex.column(coverConstraints[order - 1], 1.0));
                }
                
                // 设置无人机数量约束系数
                column = column.and(cplex.column(droneConstraint, 1.0));
                
                // 设置分支约束系数
                for (int i = 0; i < edgeConstraintDefs.size(); i++) {
                    BranchConstraint bc = edgeConstraintDefs.get(i);
                    if (routeUsesEdge(r, bc.param1, bc.param2)) {
                        column = column.and(cplex.column(edgeConstraints.get(i), 1.0));
                    }
                }
                
                // 使用Double.MAX_VALUE作为上界，与ColumnGen保持一致，确保LP松弛产生相同的对偶值
                IloNumVar y = cplex.numVar(column, 0.0, Double.MAX_VALUE);
                yVars.add(y);
            }
            
            // 列生成迭代
            boolean continueIteration = true;
            int iteration = 0;
            
            while (continueIteration && (!debugOn || iteration < MAX_ITERATIONS)) {
                continueIteration = false;
                iteration++;
                
                // 求解当前RMP
                if (!cplex.solve()) {
                    return 1E10;  // 不可行
                }
                
                // 获取对偶值
                double[] piCover = cplex.getDuals(coverConstraints);
                double[] piDroneArr = cplex.getDuals(new IloRange[]{droneConstraint});
                double piDrone = piDroneArr[0];
                
                // 更新cost矩阵
                Map<Integer, Double> lambda = new HashMap<>();
                for (int k = 1; k <= extendGraph.orderNum; k++) {
                    lambda.put(k, piCover[k - 1]);
                }
                
                Map<String, Double> edgeDuals = new HashMap<>();
                if (!edgeConstraints.isEmpty()) {
                    IloRange[] edgeConsArr = edgeConstraints.toArray(new IloRange[0]);
                    double[] piEdge = cplex.getDuals(edgeConsArr);
                    for (int i = 0; i < edgeConstraintDefs.size(); i++) {
                        BranchConstraint bc = edgeConstraintDefs.get(i);
                        if (bc.type == BranchType.EDGE_MUST_USE) {
                            edgeDuals.put(bc.param1 + "-" + bc.param2, piEdge[i]);
                        }
                    }
                }
                
                Map<String, Double> forcedEdges = new HashMap<>();
                if (!artificialVars.isEmpty()) {
                    for (Map.Entry<String, IloNumVar> entry : artificialVars.entrySet()) {
                        double val = cplex.getValue(entry.getValue());
                        if (val > EPS) {
                            forcedEdges.put(entry.getKey(), artificialCost);
                        }
                    }
                }
                
                if (!forcedEdges.isEmpty()) {
                    for (Map.Entry<String, Double> entry : forcedEdges.entrySet()) {
                        edgeDuals.merge(entry.getKey(), entry.getValue(), Double::sum);
                    }
                }
                
                SPPRC spprc = new SPPRC(extendGraph);
                ArrayList<Route> newRoutes = new ArrayList<>();
                try {
                    spprc.solve(lambda, newRoutes, piDrone, edgeDuals);
                } catch (NullPointerException e) {
                    // 记录异常信息，避免吞掉异常导致调试困难
                    if (verbose) {
                        System.err.println("[B&P] SPPRC抛出NullPointerException: " + e.getMessage());
                        e.printStackTrace();
                    }
                }

                if (newRoutes.isEmpty() && !forcedEdges.isEmpty()) {
                    return 1E10;
                }
                
                HashSet<String> existingRouteKeys = new HashSet<>();
                for (Route existing : routes) {
                    existingRouteKeys.add(buildRouteKey(existing));
                }
                
                for (Route r : newRoutes) {
                    // 检查路径是否满足分支约束
                    if (!isRouteValidForNode(r, node)) {
                        continue;
                    }
                    String key = buildRouteKey(r);
                    if (existingRouteKeys.contains(key)) {
                        continue;
                    }
                    
                    double cost = calculateRouteCost(r);
                    
                    IloColumn column = cplex.column(objFunc, cost);
                    for (int order : r.throughOrder) {
                        column = column.and(cplex.column(coverConstraints[order - 1], 1.0));
                    }
                    column = column.and(cplex.column(droneConstraint, 1.0));
                    
                    // 设置分支约束系数
                    for (int i = 0; i < edgeConstraintDefs.size(); i++) {
                        BranchConstraint bc = edgeConstraintDefs.get(i);
                        if (routeUsesEdge(r, bc.param1, bc.param2)) {
                            column = column.and(cplex.column(edgeConstraints.get(i), 1.0));
                        }
                    }
                    
                    // 使用Double.MAX_VALUE作为上界，与ColumnGen保持一致
                    IloNumVar y = cplex.numVar(column, 0.0, Double.MAX_VALUE);
                    yVars.add(y);
                    routes.add(r);
                    existingRouteKeys.add(key);
                    
                    continueIteration = true;
                }
            }
            
            // 最终求解
            if (!cplex.solve()) {
                return 1E10;
            }
            
//            if (!coverArtificialVars.isEmpty()) {
//                for (IloNumVar s : coverArtificialVars) {
//                    if (cplex.getValue(s) > EPS) {
//                        return 1E10;
//                    }
//                }
//            }
            
            if (!artificialVars.isEmpty()) {
                for (IloNumVar s : artificialVars.values()) {
                    if (cplex.getValue(s) > EPS) {
                        return 1E10;
                    }
                }
            }
            
            // 记录路径取值
            for (int i = 0; i < yVars.size(); i++) {
                routes.get(i).setQ(cplex.getValue(yVars.get(i)));
            }
            
            return cplex.getObjValue();
            
        } finally {
            cplex.end();
        }
    }
    
    /**
     * 选择分支变量
     * 策略：选择最分数化的变量进行分支
     * @param result 节点求解结果
     * @param existingConstraints 当前节点已有的分支约束列表
     * @return 分支决策
     */
    private BranchDecision selectBranchingVariable(NodeSolveResult result, 
                                                    ArrayList<BranchConstraint> existingConstraints) {
        BranchDecision bestDecision = null;
        double bestFractionality = 0.0;
        
        // 构建已被约束的边集合，用于跳过已分支的边
        Set<String> constrainedEdges = new HashSet<>();
        for (BranchConstraint bc : existingConstraints) {
            if (bc.type == BranchType.EDGE_MUST_USE || bc.type == BranchType.EDGE_FORBIDDEN) {
                constrainedEdges.add(bc.param1 + "-" + bc.param2);
            }
        }
        
        // 策略1：基于边的分支
        // 统计每条边的使用量
        Map<String, Double> edgeUsage = new HashMap<>();
        for (Route r : result.selectedRoutes) {
            double q = r.getQ();
            if (q < EPS) continue;
            
            for (int i = 0; i < r.path.size() - 1; i++) {
                int u = r.path.get(i);
                int v = r.path.get(i + 1);
                String key = u + "-" + v;
                edgeUsage.merge(key, q, Double::sum);
            }
        }
        
        // 找最分数化的边（跳过已被约束的边）
        for (Map.Entry<String, Double> entry : edgeUsage.entrySet()) {
            String edgeKey = entry.getKey();
            
            // 跳过已经被约束的边，避免重复分支导致死循环
            if (constrainedEdges.contains(edgeKey)) {
                continue;
            }
            
            double usage = entry.getValue();
            double frac = Math.abs(usage - Math.round(usage));
            
            // 分数化程度：越接近0.5越分数化
            double fractionality = 0.5 - Math.abs(frac - 0.5);
            
            if (fractionality > bestFractionality + EPS) {
                String[] parts = edgeKey.split("-");
                int u = Integer.parseInt(parts[0]);
                int v = Integer.parseInt(parts[1]);
                
                bestFractionality = fractionality;
                bestDecision = new BranchDecision(
                    usage < 0.5 ? BranchType.EDGE_FORBIDDEN : BranchType.EDGE_MUST_USE,
                    u, v, fractionality
                );
            }
        }
        
        // 策略2：如果没有好的边分支，尝试基于路径的分支
        if (bestFractionality < 0.1) {
            for (int i = 0; i < result.selectedRoutes.size(); i++) {
                Route r = result.selectedRoutes.get(i);
                double q = r.getQ();
                double frac = q - Math.floor(q);
                double fractionality = 0.5 - Math.abs(frac - 0.5);
                
                if (fractionality > bestFractionality + EPS && frac > INT_TOL && frac < 1 - INT_TOL) {
                    // 寻找路径中第一条未被约束的边作为分支依据
                    for (int j = 0; j < r.path.size() - 1; j++) {
                        int u = r.path.get(j);
                        int v = r.path.get(j + 1);
                        String edgeKey = u + "-" + v;
                        
                        if (!constrainedEdges.contains(edgeKey)) {
                            bestFractionality = fractionality;
                            bestDecision = new BranchDecision(
                                BranchType.EDGE_MUST_USE, u, v, fractionality
                            );
                            break;
                        }
                    }
                }
            }
        }
        
        return bestDecision;
    }
    
    /**
     * 添加分支约束到子节点
     */
    private void addBranchConstraints(BranchNode leftChild, BranchNode rightChild, 
                                       BranchDecision decision) {
        switch (decision.type) {
            case EDGE_MUST_USE:
            case EDGE_FORBIDDEN:
                // 左子节点：禁止使用该边
                leftChild.constraints.add(new BranchConstraint(
                    BranchType.EDGE_FORBIDDEN, decision.param1, decision.param2));
                // 右子节点：必须使用该边
                rightChild.constraints.add(new BranchConstraint(
                    BranchType.EDGE_MUST_USE, decision.param1, decision.param2));
                break;
                
            case ORDER_IN_ROUTE:
            case ORDER_NOT_IN_ROUTE:
                // 左子节点：订单不在某路径
                leftChild.constraints.add(new BranchConstraint(
                    BranchType.ORDER_NOT_IN_ROUTE, decision.param1, decision.param2));
                // 右子节点：订单在某路径
                rightChild.constraints.add(new BranchConstraint(
                    BranchType.ORDER_IN_ROUTE, decision.param1, decision.param2));
                break;
        }
    }
    
    // ==================== 辅助方法 ====================
    
    /**
     * 初始化列池
     */
    private void initializeColumnPool(ArrayList<Route> initialRoutes) throws IOException {
        columnPool.clear();
        
        // 添加初始路径
        if (initialRoutes != null && !initialRoutes.isEmpty()) {
            columnPool.addAll(initialRoutes);
        }
        
        // 使用CW算法生成额外的初始路径
        CWAlgo cwAlgo = new CWAlgo(extendGraph);
        Route[] cwRoutes = cwAlgo.cw_algo();
        for (Route r : cwRoutes) {
            if (!columnPoolContains(r)) {
                columnPool.add(r);
            }
        }
        
        // 为每条路径计算距离
        for (Route r : columnPool) {
            if (r.getDistance() == 0) {
                r.setDistance(calculateRouteCost(r));
            }
        }
    }
    
    /**
     * 创建根节点
     */
    private BranchNode createRootNode() {
        BranchNode root = new BranchNode(0, -1, 0);
        
        // 根节点可以使用所有列
        for (int i = 0; i < columnPool.size(); i++) {
            root.availableColumnIndices.add(i);
        }
        
        return root;
    }
    
    /**
     * 计算路径成本
     */
    private double calculateRouteCost(Route route) {
        double cost = 0.0;
        ArrayList<Integer> path = route.getPath();
        
        for (int i = 0; i < path.size() - 1; i++) {
            int u = path.get(i);
            int v = path.get(i + 1);
            cost += extendGraph.distanceMatExtend[u][v];
        }
        
        route.setDistance(cost);
        return cost;
    }
    
    /**
     * 检查路径是否使用了指定的边
     */
    private boolean routeUsesEdge(Route route, int from, int to) {
        ArrayList<Integer> path = route.getPath();
        for (int i = 0; i < path.size() - 1; i++) {
            if (path.get(i) == from && path.get(i + 1) == to) {
                return true;
            }
        }
        return false;
    }
    
    /**
     * 检查路径是否满足节点的所有分支约束
     */
    private boolean isRouteValidForNode(Route route, BranchNode node) {
        for (BranchConstraint bc : node.constraints) {
            switch (bc.type) {
                case EDGE_FORBIDDEN:
                    if (routeUsesEdge(route, bc.param1, bc.param2)) {
                        return false;
                    }
                    break;
                case ORDER_NOT_IN_ROUTE:
                    if (route.throughOrder.contains(bc.param1)) {
                        return false;
                    }
                    break;
                // EDGE_MUST_USE 和 ORDER_IN_ROUTE 在主问题约束中处理
            }
        }
        return true;
    }
    
    /**
     * 应用分支约束到扩展图
     * 通过修改距离矩阵来禁止某些边
     */
    private void applyBranchConstraints(BranchNode node) {
        for (BranchConstraint bc : node.constraints) {
            if (bc.type == BranchType.EDGE_FORBIDDEN) {
                // 将禁止的边的距离设为无穷大
                extendGraph.distanceMatExtendChange[bc.param1][bc.param2] = Parameters.bigM;
            }
        }
    }
    
    /**
     * 恢复扩展图的约束
     */
    private void restoreBranchConstraints(BranchNode node) {
        for (BranchConstraint bc : node.constraints) {
            if (bc.type == BranchType.EDGE_FORBIDDEN) {
                // 恢复原始距离
                extendGraph.distanceMatExtendChange[bc.param1][bc.param2] = 
                    extendGraph.distanceMatExtend[bc.param1][bc.param2];
            }
        }
    }
    
    /**
     * 过滤节点可用的列
     */
    private void filterColumnsForNode(BranchNode node) {
        ArrayList<Integer> validIndices = new ArrayList<>();
        for (int idx : node.availableColumnIndices) {
            if (idx < columnPool.size()) {
                Route r = columnPool.get(idx);
                if (isRouteValidForNode(r, node)) {
                    validIndices.add(idx);
                }
            }
        }
        node.availableColumnIndices = validIndices;
    }
    
    /**
     * 检查列池是否已包含该路径
     */
    private boolean columnPoolContains(Route route) {
        for (Route r : columnPool) {
            if (r.path.equals(route.path)) {
                return true;
            }
        }
        return false;
    }
    
    private String buildRouteKey(Route r) {
        StringBuilder sb = new StringBuilder();
        sb.append("P:");
        for (int v : r.path) {
            sb.append(v).append("-");
        }
        sb.append("|O:");
        for (int o : r.throughOrder) {
            sb.append(o).append("-");
        }
        return sb.toString();
    }
    
    /**
     * 剪枝队列中的节点
     */
    private void pruneQueue() {
        ArrayList<BranchNode> nodesToKeep = new ArrayList<>();
        while (!nodeQueue.isEmpty()) {
            BranchNode n = nodeQueue.poll();
            if (n.lowerBound < globalUpperBound - EPS) {
                nodesToKeep.add(n);
            }
        }
        nodeQueue.addAll(nodesToKeep);
        log("剪枝后队列大小: " + nodeQueue.size());
    }
    
    /**
     * 日志输出
     */
    private void log(String message) {
        if (verbose) {
            System.out.println("[B&P] " + message);
        }
    }
    
    /**
     * 设置是否输出详细日志
     */
    public void setVerbose(boolean verbose) {
        this.verbose = verbose;
    }
    
    /**
     * 获取探索的节点数
     */
    public int getExploredNodes() {
        return exploredNodes;
    }
    
    /**
     * 获取最优解
     */
    public ArrayList<Route> getBestSolution() {
        return bestSolution;
    }
    
    // ==================== 测试主函数 ====================
    
    public static void main(String[] args) throws Exception {
        // 测试单个算例
//        String instanceName = "70_2_4_2_67837";
//        String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances\\" + instanceName + ".json";
//        System.out.println("算例: " + instanceName);
//        long startTime = System.currentTimeMillis();
//        ExtendGraph extendGraph = new ExtendGraph(path, -1, "lgb");
//        BranchAndBound bap = new BranchAndBound();
//        ArrayList<Route> routes = new ArrayList<>();
//        double obj = bap.solve(extendGraph, routes, true, false);
//        long endTime = System.currentTimeMillis();
//        System.out.println("\n========== 结果 ==========");
//        System.out.println("最优目标值: " + String.format("%.4f", obj));
//        System.out.println("探索节点数: " + bap.getExploredNodes());
//        System.out.println("计算时间: " + ((endTime - startTime) / 1000.0) + " 秒");
//        System.out.println("路径数量: " + routes.size());
//        DecimalFormat df = new DecimalFormat("0.00");
//        int routeIdx = 1;
//        for (Route r : routes) {
//            if (r.getQ() > 0.001) {
//                System.out.println("路径 " + routeIdx++ + ": Q=" + df.format(r.getQ()) +
//                    ", 距离=" + df.format(r.getDistance()) +
//                    ", 订单=" + r.throughOrder +
//                    ", 路径=" + r.path);
//            }
//        }
//
//        ALNSResultExporter.printDetailedOutput(instanceName + "_bp", (endTime - startTime), extendGraph, routes, obj);


        // 测试多个算例
        int count = 0;
        int total = IO.getFilesInDirectory("D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances").size();
        for (File file : IO.getFilesInDirectory("D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances")) {
            System.out.println("---------" + file.getName() + " --- " + (count + 1) + "/" + total);
            double start = System.currentTimeMillis();
            String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances\\" + file.getName();
            ExtendGraph extendGraph = new ExtendGraph(path, -1, "lgb");
            BranchAndBound bap = new BranchAndBound();
            ArrayList<Route> routes = new ArrayList<>();

            double obj = bap.solve(extendGraph, routes, true, false);
            long endTime = System.currentTimeMillis();

            System.out.println("\n========== 结果 ==========");
            System.out.println("最优目标值: " + String.format("%.4f", obj));
            System.out.println("探索节点数: " + bap.getExploredNodes());

            System.out.println("计算时间: " + ((endTime - start) / 1000.0) + " 秒");

            // 导出结果到CSV
            AlgoSolutionExporter.exportToCSV(
                    "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\algo_solution_record.csv",
                    "BranchAndBound",
                    file.getName().replace(".json", ""),
                    obj,
                    (endTime - start) / 1000.0
            );
            count++;
        }



    }
}
