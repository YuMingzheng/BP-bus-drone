package Algorithm.BranchAndPirce;

import Algorithm.CW.CWAlgo;
import Algorithm.Labeling.SPPRC;
import Parameters.ExtendGraph;
import Problem.Route;
import ilog.concert.*;
import ilog.cplex.IloCplex;

import javax.script.ScriptException;
import java.io.*;
import java.lang.reflect.Array;
import java.text.DecimalFormat;
import java.util.*;
import Problem.Node.*;

import IO.IO;
import IO.AlgoSolutionExporter;

/**
 * @author Yu Mingzheng
 * @date 2024/9/26 20:11
 * @description
 */

public class ColumnGen {

    static class IloNumVarArray{
        int num = 0;
        IloNumVar[] array = new IloNumVar[32];

        void addVar(IloNumVar var){
            if(num >= array.length){
                IloNumVar[] newArray = new IloNumVar[2*array.length];
                System.arraycopy(array , 0 , newArray , 0,num);
                array = newArray;
            }
            array[num++] = var;
        }
        IloNumVar getElement(int index){return array[index];}

        int getSize(){ return num; }
    }

    /**
     * @description: 列生成算法
     * @param extendGraph: 扩展图
     * @param routes: 初始路由
     * @param useCGHeuristic: 是否使用列生成启发式，如果为true，那么在列生成迭代结束后强制求解一次整数规划的主问题，得到整数解；
     *                      如果为false，那么返回松弛主问题的解
     * @return: double 列生成算法的obj值
     */
    public double computeColGen(ExtendGraph extendGraph , ArrayList<Route> routes, boolean useCGHeuristic) throws IloException, IOException {
        int i, prevCity , city;
        double cost , obj;
        double[] pi , pi1 ;
        double pi2;
        boolean onceMore;

        // ---------------------------------------------------------
        // 构建RMP的模型
        // ---------------------------------------------------------
        IloCplex cplex = new IloCplex();
        IloObjective objFunc = cplex.addMinimize();

        // Set-partitioning模型中的约束，每个约束i对应一个lpMatrix[i]
        IloRange[] lpMatrix = new IloRange[extendGraph.orderNum + 1];
        for (i = 0; i < extendGraph.orderNum; i++) {
//            lpMatrix[i] = cplex.addRange(1.0 , Double.MAX_VALUE);
//            lpMatrix[i] = cplex.addRange(1.0 , 1.0);
            lpMatrix[i] = cplex.addEq(cplex.numExpr() , 1.0);
        }

        lpMatrix[i] = cplex.addLe(cplex.numExpr() , extendGraph.droneNum); // 添加车数量约束
//        lpMatrix[i] = cplex.addEq(cplex.numExpr() , extendGraph.droneNum); // 添加车数量约束

        IloNumVarArray y = new IloNumVarArray();

        for(Route r : routes){
            int v;
            cost = 0.0;
            prevCity = 0;
            for(i = 1; i < r.getPath().size(); i++){
                city = r.getPath().get(i);
                cost += extendGraph.distanceMatExtend[prevCity][city];
                prevCity = city;
            }
            r.setDistance(cost);

            // 对于每一列column，从“上”到“下”，依次设置系数【从obj的变量系数，到每一个约束中的变量系数】
            IloColumn column = cplex.column(objFunc , r.getDistance());       // 先设置obj的系数
            for(i = 0; i < r.throughOrder.size(); i++){
                v = r.throughOrder.get(i)-1;
                column = column.and(cplex.column(lpMatrix[v] , 1.0));  // 再设置约束中的系数。1.0表示主问题中的a_{ir}的取值
            }
            y.addVar(cplex.numVar(column , 0.0 , Double.MAX_VALUE));   // 两种relaxation的方式都可以
//            y.addVar(cplex.numVar(column , 0.0 , 1.0));
        }

        // 生成初始路径
        if(routes.size() < extendGraph.orderNum){
            CWAlgo cwAlgo = new CWAlgo(extendGraph);
            Route[] ini = cwAlgo.cw_algo();
            routes.addAll(Arrays.asList(ini));
                System.out.println("Ini: CW find " + ini.length + " routes");
//            System.out.println(Arrays.toString(ini));

            for(Route r : routes){
                cost = 0.0;
                for (int j = 0; j < r.path.size() - 1 ; j++) {
//                    if(extendGraph.c2[r.path.get(j)][r.path.get(j + 1)] == 1)
//                        continue;
                    cost += extendGraph.distanceMatExtend[r.path.get(j)][r.path.get(j + 1)];
                }
                IloColumn column = cplex.column(objFunc , cost);
                for (int j = 0; j < r.throughOrder.size(); j++) {
                    column = column.and(cplex.column(lpMatrix[r.throughOrder.get(j)-1] , 1.0));
                }

                column = column.and(cplex.column(lpMatrix[extendGraph.orderNum ] , 1.0));
                y.addVar(cplex.numVar(column , 0.0 , Double.MAX_VALUE));
                r.setDistance(cost);
            }
        }

        // 只输出初始解
//        if (true) {
//            for(Route r : routes){
//                //计算每一条路径的成本
//                cost = 0.0;
//                for (int j = 0; j < r.path.size() - 1 ; j++) {
////                    if(extendGraph.c2[r.path.get(j)][r.path.get(j + 1)] == 1)
////                        continue;
//                    cost += extendGraph.distanceMatExtend[r.path.get(j)][r.path.get(j + 1)];
//                }
//                r.setDistance(cost);
//
//                r.setQ(1);
//            }
//            return 0;
//        }
        

        cplex.setOut(null);
        // ---------------------------------------------------------
        // 列生成，不断迭代，往RMP的Ω中添加新的列
        // ---------------------------------------------------------
        DecimalFormat df = new DecimalFormat("#0000.00");
        onceMore = true;
        double[] prevObj = new double[100]; // 记录每一次迭代的obj值
        int prevI = -1;
        int count = 0;
        while(onceMore){
            onceMore = false;

            // ---------------------------------------------------------
            // 求解当前RMP
            // ---------------------------------------------------------
            if(!cplex.solve()){
                System.out.println("CG: relaxation infeasible");
                return 1E10;
            }
            prevObj[(++prevI) % 100] = cplex.getObjValue();

            // ---------------------------------------------------------
            // 求解子问题，找到新的columns
            // ---------------------------------------------------------

            pi = cplex.getDuals(lpMatrix);
//            System.out.println(Arrays.toString(pi));
            // 订单约束对应的对偶变量
            pi1 = Arrays.copyOfRange(pi , 0 , pi.length-1);
            // 无人机数量约束对应的对偶变量
            pi2 = pi[pi.length-1];
            Map<Integer,Double> lambda = new HashMap<>(extendGraph.orderNum+1);
            for (int k = 1; k <= extendGraph.orderNum; k++) {
                lambda.put(k, pi1[k-1]);
            }
            SPPRC spprc = new SPPRC(extendGraph);
            ArrayList<Route> routesSPPRC = new ArrayList<>();
            spprc.solve(lambda , routesSPPRC , pi2);

            if(!routesSPPRC.isEmpty()){
//                System.out.println("CG: SPPRC find " + routesSPPRC.size() + " routes");
                for (Route r : routesSPPRC) {
                    ArrayList<Integer> route = r.getPath();
                    prevCity = route.get(1);
                    cost = extendGraph.distanceMatExtend[0][prevCity];
                    IloColumn column = null;
                    boolean ini = false;
                    if (1 <= prevCity && prevCity <= extendGraph.orderNum) {
                        column = cplex.column(lpMatrix[route.get(1) - 1] , 1.0);
                        ini = true;
                    }
                    for(i = 2 ; i < route.size() -1 ; i++){
                        city = route.get(i);
                        cost += extendGraph.distanceMatExtend[prevCity][city];
                        prevCity = city;
                        if (1 <= prevCity && prevCity <= 1 + extendGraph.orderNum) {
                            if(ini) {
                                column = column.and(cplex.column(lpMatrix[route.get(i) - 1], 1.0));
                            }else{
                                column = cplex.column(lpMatrix[route.get(i) - 1] , 1.0);
                                ini = true;
                            }
                        }
                    }


                    cost += extendGraph.distanceMatExtend[prevCity][extendGraph.nodeNumExtend - 1];
                    column = column.and(cplex.column(objFunc , cost));

                    column = column.and(cplex.column(lpMatrix[lpMatrix.length-1] , 1.0));


                    y.addVar(cplex.numVar(column , 0.0 ,Double.MAX_VALUE, "P"+count++));
                    r.setDistance(cost);
                    routes.add(r);
                    onceMore = true;
                }
//                System.out.print("\nCG Iter " + prevI + " Current cost: " + df.format(prevObj[prevI % 100]) + " " + routes.size()+ " routes   ");
//                System.out.flush();
            }else if (useCGHeuristic){
                cplex = new IloCplex();
                objFunc = cplex.addMinimize();

                // Set-partitioning模型中的约束，每个约束i对应一个lpMatrix[i]
                lpMatrix = new IloRange[extendGraph.orderNum + 1];
                for (i = 0; i < extendGraph.orderNum; i++) {
                    lpMatrix[i] = cplex.addEq(cplex.numExpr() , 1.0);
                }

                lpMatrix[i] = cplex.addLe(cplex.numExpr() , extendGraph.droneNum); // 添加车数量约束

                y = new IloNumVarArray();

                for (Route r : routes) {
                    ArrayList<Integer> route = r.getPath();
                    prevCity = route.get(1);
                    cost = extendGraph.distanceMatExtend[0][prevCity];
                    IloColumn column = null;
                    boolean ini = false;
                    if (1 <= prevCity && prevCity <= extendGraph.orderNum) {
                        column = cplex.column(lpMatrix[route.get(1) - 1] , 1.0);
                        ini = true;
                    }
                    for(i = 2 ; i < route.size() -1 ; i++){
                        city = route.get(i);
                        cost += extendGraph.distanceMatExtend[prevCity][city];
                        prevCity = city;
                        if (1 <= prevCity && prevCity <= 1 + extendGraph.orderNum) {
                            if(ini) {
                                column = column.and(cplex.column(lpMatrix[route.get(i) - 1], 1.0));
                            }else{
                                column = cplex.column(lpMatrix[route.get(i) - 1] , 1.0);
                                ini = true;
                            }
                        }
                    }


                    cost += extendGraph.distanceMatExtend[prevCity][extendGraph.nodeNumExtend - 1];
                    column = column.and(cplex.column(objFunc , cost));

                    column = column.and(cplex.column(lpMatrix[lpMatrix.length-1] , 1.0));


                    y.addVar(cplex.intVar(column ,0,1, "P"+count++));
                    r.setDistance(cost);
                }
//                System.out.print("\nCG IP Model " + " Current cost: " + df.format(prevObj[prevI % 100]) + " " + routes.size()+ " routes 【END】\n");
//                System.out.flush();

                cplex.setOut(null);
//                cplex.exportModel("./ExportModel/temp"+prevI+".lp");

                if(!cplex.solve()){
                    System.out.println("CG IP 无解");
                    return 1E10;
                }
            }
//            cplex.exportModel("./ExportModel/temp"+prevI+".lp");
        }


        for(i = 0; i < y.getSize() ; i++)
            routes.get(i).setQ(cplex.getValue(y.getElement(i)));
        obj = cplex.getObjValue();
        cplex.end();
        return obj;
    }

    private static String edgeType(ExtendGraph extendGraph, int u, int v) {
        boolean fly = extendGraph.c1[u][v] == 1;
        boolean bus = extendGraph.c2[u][v] == 1;
        if (u == 0) {
            if (bus) return "Start(Bus)";
            if (fly) return "Start(Fly)";
            return "Start";
        }
        if (v == extendGraph.nodeNumExtend - 1) {
            if (bus) return "End(Bus)";
            if (fly) return "End(Fly)";
            return "End";
        }
        if (fly) return "Fly";
        if (bus) return "Bus";
        return "Wait";
    }

    private static double edgeTime(ExtendGraph extendGraph, int u, int v) {
        double dist = extendGraph.distanceMatExtend[u][v];
        boolean fly = extendGraph.c1[u][v] == 1;
        boolean bus = extendGraph.c2[u][v] == 1;
        if (bus) return dist / extendGraph.velB;
        return dist / extendGraph.velD;
    }

    private static ArrayList<String> printRouteDetails(ExtendGraph extendGraph, Route r, int idx) {
        ArrayList<String> allOutput = new ArrayList<>();
        DecimalFormat df2 = new DecimalFormat("0.00");
        System.out.println("  路线 " + idx + " | Q: " + df2.format(r.getQ()) + " | 距离: " + df2.format(r.getDistance()) + " | served_order: " + r.throughOrder);
        System.out.printf("    %-6s %-8s %-12s %-8s %-12s %-18s %-12s %-12s %-20s %-20s%n", "序", "起点", "起点坐标", "终点", "终点坐标", "类型", "距离", "时间", "起点时间窗", "终点时间窗");
        allOutput.add("路线 " + idx + " | Q: " + df2.format(r.getQ()) + " | 距离: " + df2.format(r.getDistance()) + " | served_order: " + r.throughOrder + "\r\n");
        allOutput.add("%-6s %-8s %-12s %-8s %-12s %-18s %-12s %-12s %-20s %-20s%n".formatted("序", "起点", "起点坐标", "终点", "终点坐标", "类型", "距离", "时间", "起点时间窗", "终点时间窗"));
        double flyDist = 0.0;
        double busDist = 0.0;
        for (int i = 0; i < r.path.size() - 1; i++) {
            int u = r.path.get(i);
            int v = r.path.get(i + 1);
            String type = edgeType(extendGraph, u, v);
            double dist = extendGraph.distanceMatExtend[u][v];
            double t = edgeTime(extendGraph, u, v);
            if ("Fly".equals(type) || "Start(Fly)".equals(type) || "End(Fly)".equals(type)) flyDist += dist;
            if ("Bus".equals(type)) busDist += dist;
            TimeNode nodeU = extendGraph.allNodeExtend.get(u);
            TimeNode nodeV = extendGraph.allNodeExtend.get(v);
            double[] twU = nodeU.getTimeWindow();
            double[] twV = nodeV.getTimeWindow();
            String twUStr = "[" + df2.format(twU[0]) + "," + df2.format(twU[1]) + "]";
            String twVStr = "[" + df2.format(twV[0]) + "," + df2.format(twV[1]) + "]";
            String coordU = "(" + df2.format(nodeU.getX()) + "," + df2.format(nodeU.getY()) + ")";
            String coordV = "(" + df2.format(nodeV.getX()) + "," + df2.format(nodeV.getY()) + ")";
            System.out.printf("    %-6d %-8d %-20s %-8d %-20s %-18s %-12s %-12s %-20s %-20s%n",
                    i + 1, u, coordU, v, coordV, type, df2.format(dist), df2.format(t), twUStr, twVStr);
            allOutput.add("%-6d %-8d %-20s %-8d %-20s %-18s %-12s %-12s %-20s %-20s%n".formatted(
                    i + 1, u, coordU, v, coordV, type, df2.format(dist), df2.format(t), twUStr, twVStr));
        }
        System.out.println("    细分距离 | 飞行: " + df2.format(flyDist) + " | 公交: " + df2.format(busDist));
        System.out.println("    路径: " + r.path);
        allOutput.add("细分距离 | 飞行: " + df2.format(flyDist) + " | 公交: " + df2.format(busDist) + "\r\n");
        allOutput.add("路径: " + r.path + "\r\n");

        return allOutput;
    }

    private static void printDetailedOutput(String instanceName, long elapsedMs, ExtendGraph extendGraph, ArrayList<Route> routes, double obj) {
        DecimalFormat df2 = new DecimalFormat("0.000000");
        ArrayList<String> allOutput = new ArrayList<>();
        System.out.println("--------- " + instanceName + " --- ");
        System.out.println("  Obj: " + df2.format(obj));
        System.out.println("  耗时: " + (elapsedMs / 1000.0));
        allOutput.add("Obj: " + df2.format(obj) + "\r\n");
        allOutput.add("耗时: " + (elapsedMs / 1000.0) + "\r\n");
        int selected = 0;
        double totalSelectedDist = 0.0;
        for (Route r : routes) {
            if (r.getQ() > 1e-6) {
                selected++;
                totalSelectedDist += r.getDistance();
            }
        }
        System.out.println("  选中路线数: " + selected + " / " + routes.size());
        System.out.println("  选中路线总距离: " + new DecimalFormat("0.00").format(totalSelectedDist));
        int idx = 1;

        for (Route r : routes) {
            if (r.getQ() > 1e-6) {
                allOutput.addAll(printRouteDetails(extendGraph, r, idx++));
            }
        }
        System.out.println("  路径数: " + routes.size());

        String allOutputStr = String.join("", allOutput);

        // 将allOutputStr写到文件
        try (BufferedWriter writer = new BufferedWriter(new FileWriter( "instances_result/"+ instanceName + ".cg.result"))) {
            writer.write(allOutputStr);
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    private static String buildBusLinesJson(ExtendGraph extendGraph) {
        StringBuilder busLinesJson = new StringBuilder("[");
        if (extendGraph.V_S_l != null) {
            int idx = 1;
            for (List<double[]> line : extendGraph.V_S_l) {
                busLinesJson.append("{coords:[");
                for (int i = 0; i < line.size(); i++) {
                    double[] p = line.get(i);
                    busLinesJson.append("[").append(p[0]).append(",").append(p[1]).append("]");
                    if (i < line.size() - 1) busLinesJson.append(",");
                }
                busLinesJson.append("], name:'Bus Line ").append(idx++).append("'},");
            }
        }
        if (busLinesJson.length() > 1 && busLinesJson.charAt(busLinesJson.length() - 1) == ',') {
            busLinesJson.setLength(busLinesJson.length() - 1);
        }
        busLinesJson.append("]");
        return busLinesJson.toString();
    }

    private static String buildNodesJson(ExtendGraph extendGraph) {
        StringBuilder nodesJson = new StringBuilder("[");
        if (extendGraph.allNode != null && !extendGraph.allNode.isEmpty()) {
            nodesJson.append(String.format("{name:'Depot',value:[%.2f,%.2f],category:'Depot',symbol:'circle',symbolSize:18,itemStyle:{color:'#1f77b4'}},",
                    extendGraph.allNode.get(0).getX(), extendGraph.allNode.get(0).getY()));
        }
        if (extendGraph.allNodeExtend != null && !extendGraph.allNodeExtend.isEmpty()) {
            TimeNode depot2 = extendGraph.allNodeExtend.get(extendGraph.nodeNumExtend - 1);
            nodesJson.append(String.format("{name:'Depot2',value:[%.2f,%.2f],category:'Depot2',symbol:'circle',symbolSize:18,itemStyle:{color:'#d62728'}},",
                    depot2.getX(), depot2.getY()));
        }
        for (int k = 0; k < extendGraph.V_P.size(); k++) {
            nodesJson.append(String.format("{name:'Pickup %d',value:[%.2f,%.2f],category:'Pickup',symbol:'diamond',symbolSize:14,itemStyle:{color:'#2ca02c'}},",
                    k, extendGraph.V_P.get(k).getX(), extendGraph.V_P.get(k).getY()));
        }
        for (int k = 0; k < extendGraph.V_D.size(); k++) {
            nodesJson.append(String.format("{name:'Delivery %d',value:[%.2f,%.2f],category:'Delivery',symbol:'triangle',symbolSize:15,symbolRotate:180,itemStyle:{color:'#ff7f0e'}},",
                    k, extendGraph.V_D.get(k).getX(), extendGraph.V_D.get(k).getY()));
        }
        if (nodesJson.length() > 1 && nodesJson.charAt(nodesJson.length() - 1) == ',') {
            nodesJson.setLength(nodesJson.length() - 1);
        }
        nodesJson.append("]");
        return nodesJson.toString();
    }

    private static String buildDroneSeriesJson(ExtendGraph extendGraph, ArrayList<Route> routes) {
        StringBuilder droneSeriesJson = new StringBuilder();
        String[] colors = {"#2ca02c", "#9467bd", "#8c564b", "#e377c2", "#7f7f7f", "#bcbd22", "#17becf"};
        Map<String, Integer> edgeUsageCounts = new HashMap<>();
        int routeIdx = 0;
        for (Route r : routes) {
            if (r.getQ() <= 1e-6) continue;
            String color = colors[routeIdx % colors.length];
            droneSeriesJson.append("{");
            droneSeriesJson.append("name:'Route ").append(routeIdx + 1).append("',");
            droneSeriesJson.append("type:'lines',");
            droneSeriesJson.append("coordinateSystem:'cartesian2d',");
            droneSeriesJson.append("symbol:['none','arrow'],");
            droneSeriesJson.append("symbolSize:10,");
            droneSeriesJson.append("effect:{show:false},");
            droneSeriesJson.append("lineStyle:{color:'").append(color).append("',width:3,opacity:0.8},");
            droneSeriesJson.append("emphasis:{focus:'series'},");
            droneSeriesJson.append("data:[");
            for (int k = 0; k < r.path.size() - 1; k++) {
                int u = r.path.get(k);
                int v = r.path.get(k + 1);
                TimeNode n1 = extendGraph.allNodeExtend.get(u);
                TimeNode n2 = extendGraph.allNodeExtend.get(v);
                double x1 = n1.getX();
                double y1 = n1.getY();
                double x2 = n2.getX();
                double y2 = n2.getY();
                boolean swap = false;
                if (x1 > x2 || (Math.abs(x1 - x2) < 0.0001 && y1 > y2)) {
                    swap = true;
                }
                double px1 = swap ? x2 : x1;
                double py1 = swap ? y2 : y1;
                double px2 = swap ? x1 : x2;
                double py2 = swap ? y1 : y2;
                String edgeKey = String.format("%.2f,%.2f-%.2f,%.2f", px1, py1, px2, py2);
                int count = edgeUsageCounts.getOrDefault(edgeKey, 0);
                edgeUsageCounts.put(edgeKey, count + 1);
                double curveness = 0.0;
                if (count > 0) {
                    int direction = (count % 2 == 1) ? 1 : -1;
                    int magnitude = (count + 1) / 2;
                    curveness = magnitude * 0.2 * direction;
                }
                droneSeriesJson.append("{coords:[[")
                        .append(x1).append(",").append(y1).append("],[")
                        .append(x2).append(",").append(y2).append("]],")
                        .append("lineStyle:{curveness:").append(curveness).append("},")
                        .append("label:{show:true,formatter:'").append(k + 1).append("',position:'middle',color:'#fff',backgroundColor:'").append(color).append("',padding:[2,4],borderRadius:4,fontSize:10}}");
                if (k < r.path.size() - 2) droneSeriesJson.append(",");
            }
            droneSeriesJson.append("]");
            droneSeriesJson.append("},");
            routeIdx++;
        }
        if (droneSeriesJson.length() > 0 && droneSeriesJson.charAt(droneSeriesJson.length() - 1) == ',') {
            droneSeriesJson.setLength(droneSeriesJson.length() - 1);
        }
        return droneSeriesJson.toString();
    }

    private static String buildMermaidGraph(ExtendGraph extendGraph, ArrayList<Route> routes) {
        StringBuilder mermaidGraph = new StringBuilder();
        mermaidGraph.append("graph LR\n");
        mermaidGraph.append("    classDef fly stroke:#f00,stroke-width:2px;\n");
        mermaidGraph.append("    classDef bus stroke:#0f0,stroke-width:2px,stroke-dasharray: 5 5;\n");
        mermaidGraph.append("    classDef node fill:#fff,stroke:#333,stroke-width:1px;\n");
        int globalEdgeCount = 0;
        StringBuilder linkStyles = new StringBuilder();
        int ridx = 1;
        DecimalFormat df = new DecimalFormat("0.00");
        for (Route r : routes) {
            if (r.getQ() <= 1e-6) continue;
            mermaidGraph.append("    subgraph Route").append(ridx).append("\n");
            mermaidGraph.append("    direction LR\n");
            for (int k = 0; k < r.path.size() - 1; k++) {
                int u = r.path.get(k);
                int v = r.path.get(k + 1);
                TimeNode n1 = extendGraph.allNodeExtend.get(u);
                TimeNode n2 = extendGraph.allNodeExtend.get(v);
                String nodeInfo1 = "Node " + u + "<br/>(" + df.format(n1.getX()) + ", " + df.format(n1.getY()) + ")<br/>TW:[" + df.format(n1.arrivalTime) + "," + df.format(n1.departTime) + "]";
                String nodeInfo2 = "Node " + v + "<br/>(" + df.format(n2.getX()) + ", " + df.format(n2.getY()) + ")<br/>TW:[" + df.format(n2.arrivalTime) + "," + df.format(n2.departTime) + "]";
                String type = edgeType(extendGraph, u, v);
                double dist = extendGraph.distanceMatExtend[u][v];
                double t = edgeTime(extendGraph, u, v);
                mermaidGraph.append("    R").append(ridx).append("_").append(u)
                        .append("[\"").append(nodeInfo1).append("\"]:::node\n");
                if (type.contains("Bus")) {
                    mermaidGraph.append("    R").append(ridx).append("_").append(u)
                            .append(" -. \"").append(type).append(" (D:").append(df.format(dist)).append(", T:").append(df.format(t)).append(")\" .-> ")
                            .append("R").append(ridx).append("_").append(v)
                            .append("[\"").append(nodeInfo2).append("\"]:::node\n");
                    linkStyles.append("    linkStyle ").append(globalEdgeCount).append(" stroke:#0f0,stroke-width:2px,stroke-dasharray: 5 5;\n");
                } else {
                    mermaidGraph.append("    R").append(ridx).append("_").append(u)
                            .append(" -- \"").append(type).append(" (D:").append(df.format(dist)).append(", T:").append(df.format(t)).append(")\" --> ")
                            .append("R").append(ridx).append("_").append(v)
                            .append("[\"").append(nodeInfo2).append("\"]:::node\n");
                    linkStyles.append("    linkStyle ").append(globalEdgeCount).append(" stroke:#f00,stroke-width:2px;\n");
                }
                globalEdgeCount++;
            }
            mermaidGraph.append("    end\n");
            ridx++;
        }
        mermaidGraph.append(linkStyles);
        return mermaidGraph.toString();
    }

    private static void exportVisualizationHtml(String fileName, ExtendGraph extendGraph, ArrayList<Route> routes) {
        String busLines = buildBusLinesJson(extendGraph);
        String nodes = buildNodesJson(extendGraph);
        String droneSeries = buildDroneSeriesJson(extendGraph, routes);
        String mermaid = buildMermaidGraph(extendGraph, routes);

        double minX = Double.POSITIVE_INFINITY;
        double maxX = Double.NEGATIVE_INFINITY;
        double minY = Double.POSITIVE_INFINITY;
        double maxY = Double.NEGATIVE_INFINITY;

        for (TimeNode n : extendGraph.allNodeExtend) {
            double x = n.getX();
            double y = n.getY();
            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
            if (y < minY) minY = y;
            if (y > maxY) maxY = y;
        }

        if (extendGraph.V_S_l != null) {
            for (List<double[]> line : extendGraph.V_S_l) {
                for (double[] p : line) {
                    if (p == null || p.length < 2) continue;
                    double x = p[0];
                    double y = p[1];
                    if (x < minX) minX = x;
                    if (x > maxX) maxX = x;
                    if (y < minY) minY = y;
                    if (y > maxY) maxY = y;
                }
            }
        }

        if (!Double.isFinite(minX) || !Double.isFinite(maxX) || !Double.isFinite(minY) || !Double.isFinite(maxY)) {
            minX = 0;
            maxX = 1;
            minY = 0;
            maxY = 1;
        }

        double spanX = maxX - minX;
        double spanY = maxY - minY;
        double padX = spanX > 0 ? spanX * 0.05 : 1.0;
        double padY = spanY > 0 ? spanY * 0.05 : 1.0;
        double xAxisMin = minX - padX;
        double xAxisMax = maxX + padX;
        double yAxisMin = minY - padY;
        double yAxisMax = maxY + padY;

        String htmlContent =
                "<!DOCTYPE html>\n" +
                        "<html>\n" +
                        "<head>\n" +
                        "  <meta charset=\"UTF-8\">\n" +
                        "  <title>Column Generation Route Visualization</title>\n" +
                        "  <script type=\"module\">\n" +
                        "    import mermaid from 'https://cdn.jsdelivr.net/npm/mermaid@10/dist/mermaid.esm.min.mjs';\n" +
                        "    mermaid.initialize({ startOnLoad: true });\n" +
                        "  </script>\n" +
                        "  <script src=\"https://cdn.jsdelivr.net/npm/echarts@5.4.3/dist/echarts.min.js\"></script>\n" +
                        "  <style>\n" +
                        "    body { font-family: sans-serif; padding: 20px; }\n" +
                        "    .mermaid { display: flex; justify-content: center; margin-bottom: 24px; }\n" +
                        "    #chart-container { width: 100%; height: 720px; border: 1px solid #ddd; margin-bottom: 20px; }\n" +
                        "    table { border-collapse: collapse; width: 100%; margin-bottom: 24px; }\n" +
                        "    th, td { border: 1px solid #ccc; padding: 6px 8px; text-align: left; }\n" +
                        "    h3 { margin-top: 12px; }\n" +
                        "  </style>\n" +
                        "</head>\n" +
                        "<body>\n" +
                        "  <h2>Drone Route Graph</h2>\n" +
                        "  <div class=\"mermaid\">\n" +
                        mermaid +
                        "  </div>\n" +
                        "  <h2>2D Instance & Route Map</h2>\n" +
                        "  <div id=\"chart-container\"></div>\n" +
                        "  <script>\n" +
                        "    var dom = document.getElementById('chart-container');\n" +
                        "    var myChart = echarts.init(dom);\n" +
                        "    var busLines = " + busLines + ";\n" +
                        "    var nodes = " + nodes + ";\n" +
                        "    var option = {\n" +
                        "      tooltip: { trigger: 'item', formatter: function (p) { if (p.seriesType === 'lines') return p.seriesName; return p.name + '<br/>(' + p.value[0].toFixed(1) + ', ' + p.value[1].toFixed(1) + ')'; } },\n" +
                        "      legend: { type: 'scroll', orient: 'vertical', right: 10, top: 40, bottom: 20 },\n" +
                        "      grid: { left: '3%', right: 140, bottom: '10%', containLabel: true },\n" +
                        "      xAxis: { type: 'value', scale: true, min: " + String.format("%.6f", xAxisMin) + ", max: " + String.format("%.6f", xAxisMax) + ", name: 'X' },\n" +
                        "      yAxis: { type: 'value', scale: true, min: " + String.format("%.6f", yAxisMin) + ", max: " + String.format("%.6f", yAxisMax) + ", name: 'Y' },\n" +
                        "      dataZoom: [ { type: 'inside' }, { type: 'slider' } ],\n" +
                        "      series: [\n" +
                        "        { name: 'Bus Lines', type: 'lines', coordinateSystem: 'cartesian2d', polyline: true, lineStyle: { color: '#cccccc', width: 2, type: 'dashed' }, data: busLines },\n" +
                        "        { name: 'Nodes', type: 'scatter', data: nodes },\n" +
                        "        " + droneSeries + "\n" +
                        "      ]\n" +
                        "    };\n" +
                        "    myChart.setOption(option);\n" +
                        "    window.addEventListener('resize', myChart.resize);\n" +
                        "  </script>\n";
        StringBuilder routeTables = new StringBuilder();
        int ridx = 1;
        DecimalFormat df = new DecimalFormat("0.00");
        for (Route r : routes) {
            if (r.getQ() <= 1e-6) continue;
            routeTables.append("<h3>Route ").append(ridx).append(" | Q: ").append(df.format(r.getQ())).append(" | 距离: ").append(df.format(r.getDistance())).append("</h3>\n");
            routeTables.append("<table>\n");
            routeTables.append("<tr><th>序</th><th>起点</th><th>终点</th><th>类型</th><th>距离</th><th>时间</th><th>起点时间窗</th><th>终点时间窗</th></tr>\n");
            double flyDist = 0.0;
            double busDist = 0.0;
            for (int k = 0; k < r.path.size() - 1; k++) {
                int u = r.path.get(k);
                int v = r.path.get(k + 1);
                String type = edgeType(extendGraph, u, v);
                double dist = extendGraph.distanceMatExtend[u][v];
                double t = edgeTime(extendGraph, u, v);
                if ("Fly".equals(type) || "Start(Fly)".equals(type) || "End(Fly)".equals(type)) flyDist += dist;
                if ("Bus".equals(type) || "Start(Bus)".equals(type) || "End(Bus)".equals(type)) busDist += dist;
                double[] twU = extendGraph.allNodeExtend.get(u).getTimeWindow();
                double[] twV = extendGraph.allNodeExtend.get(v).getTimeWindow();
                routeTables.append("<tr>")
                        .append("<td>").append(k + 1).append("</td>")
                        .append("<td>").append(u).append("</td>")
                        .append("<td>").append(v).append("</td>")
                        .append("<td>").append(type).append("</td>")
                        .append("<td>").append(df.format(dist)).append("</td>")
                        .append("<td>").append(df.format(t)).append("</td>")
                        .append("<td>").append("[").append(df.format(twU[0])).append(",").append(df.format(twU[1])).append("]").append("</td>")
                        .append("<td>").append("[").append(df.format(twV[0])).append(",").append(df.format(twV[1])).append("]").append("</td>")
                        .append("</tr>\n");
            }
            routeTables.append("</table>\n");
            routeTables.append("<div>细分距离 | 飞行: ").append(df.format(flyDist)).append(" | 公交: ").append(df.format(busDist)).append("</div>\n");
            ridx++;
        }
        htmlContent += routeTables.toString();
        htmlContent += "</body>\n</html>";
        try {
            File htmlFile = new File(fileName);
            java.io.FileWriter fw = new java.io.FileWriter(htmlFile);
            fw.write(htmlContent);
            fw.close();
            System.out.println("Visualization saved to: " + htmlFile.getAbsolutePath());
        } catch (IOException e) {
            System.out.println("Error saving visualization: " + e.getMessage());
        }
    }





    public static void main(String[] args) throws IloException, ScriptException, IOException {

         double start = System.currentTimeMillis();
         String instanceName = "70_2_4_1_10426";
         String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances\\" + instanceName + ".json";
         ExtendGraph extendGraph = new ExtendGraph(path , -1 , "lgb");
         ArrayList<Route> bestRoutes = new ArrayList<>();
         ColumnGen cg = new ColumnGen();
         double obj = cg.computeColGen(extendGraph , bestRoutes, true );
         System.out.println("Obj : " + obj + "  Time consumption : " + (System.currentTimeMillis() - start) / 1000.0);
         for (Route bestRoute : bestRoutes)
             if (bestRoute.getQ() != 0)
                 System.out.println(" Q : " + bestRoute.getQ() + " " + bestRoute);
         System.out.println("  Path size: " + bestRoutes.size());
         printDetailedOutput(instanceName + ".json", (long) (System.currentTimeMillis() - start), extendGraph, bestRoutes, obj);
         exportVisualizationHtml("column_gen_visualization.html", extendGraph, bestRoutes);


//      for (File file : IO.getFilesInDirectory("D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances")) {
//          System.out.println("---------" + file.getName() + " --- ");
//          double start = System.currentTimeMillis();
//          String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances\\" + file.getName();
//          ExtendGraph extendGraph = new ExtendGraph(path, -1, "lgb");
//          ArrayList<Route> bestRoutes = new ArrayList<>();
//          ColumnGen cg = new ColumnGen();
//          double obj = -1.0;
//          try{
//               obj = cg.computeColGen(extendGraph, bestRoutes, true);
//          }
//          catch (Exception e){
//               System.out.println("Error: " + e.getMessage());
//                AlgoSolutionExporter.exportToCSV(
//                  "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\algo_solution_record.csv",
//                  "CG-with-heuristic",
//                  file.getName().replace(".json", ""),
//                  obj,
//                  -1.0
//          );
//               continue;
//          }
//          System.out.print("Obj :     " + obj);
//          long endTime = System.currentTimeMillis();
//          System.out.println("      Time consumption:     " + (endTime - start) / 1000.0);
//
//          AlgoSolutionExporter.exportToCSV(
//                  "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\algo_solution_record.csv",
//                  "CG-with-heuristic",
//                  file.getName().replace(".json", ""),
//                  obj,
//                  (endTime - start) / 1000.0
//          );
//      }

    }
}
