package HeuristicAlgorithm;

import HeuristicAlgorithm.alns.*;
import HeuristicAlgorithm.alns.operators.destroy.RandomOrderRemoval;
import HeuristicAlgorithm.alns.operators.destroy.RandomRouteRemoval;
import HeuristicAlgorithm.alns.operators.destroy.RelatedRouteRemoval;
import HeuristicAlgorithm.alns.operators.destroy.WorstRouteRemoval;
import HeuristicAlgorithm.alns.operators.repair.GreedyRouteGenerationRepair;
import HeuristicAlgorithm.alns.operators.repair.NoisyRouteGenerationRepair;
import HeuristicAlgorithm.alns.operators.repair.RegretRouteGenerationRepair;
import HeuristicAlgorithm.model.ALNSSolution;
import HeuristicAlgorithm.model.OrderInfo;
import HeuristicAlgorithm.output.ALNSResultExporter;
import HeuristicAlgorithm.routing.HeuristicSPPRCConfig;
import HeuristicAlgorithm.validate.HeuristicValidator;
import Parameters.ExtendGraph;
import Problem.Route;

import javax.script.ScriptException;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.List;
import IO.AlgoSolutionExporter;
import IO.IO;

/**
 * 启发式算法入口（ALNS）。\n
 *
 * 使用方式（示例）：\n
 * - args[0] = instance json 的路径，或实例名（默认从 ./instances/\u003cname\u003e.json 读取）\n
 * - args[1] = iterations（可选）\n
 * - args[2] = randomSeed（可选）\n
 *
 * 注意：仓库里 instances/instances_result 通常被 .gitignore 忽略；若你本地有这两个目录，本入口会自动识别并输出验证信息。\n
 */
public class HeuristicMain {
    public static void main(String[] args) throws ScriptException, IOException {
         long start = System.currentTimeMillis();
         String instanceArg = "instances/70_2_4_1_12243.json";
         int iterations = args.length >= 2 ? Integer.parseInt(args[1]) : 5_000;
         long seed = args.length >= 3 ? Long.parseLong(args[2]) : 1L;

         Path instancePath = resolveInstancePath(instanceArg);
         if (instancePath == null) {
             System.out.println("Instance path not found. Provide a json path or instance name.");
             return;
         }

         ExtendGraph extendGraph = new ExtendGraph(instancePath.toString(), -1, "none");

         ALNSConfig alnsConfig = new ALNSConfig();
         alnsConfig.iterations = iterations;
         alnsConfig.logEnabled = true;
         alnsConfig.logInterval = 200;
         alnsConfig.logOperatorWeights = true;
         alnsConfig.logWeightsInterval = 1000;

         HeuristicSPPRCConfig spprcConfig = new HeuristicSPPRCConfig();
         spprcConfig.topK = 20;
         spprcConfig.maxLabelsPerVertex = 120;
         spprcConfig.maxExtensions = 200_000;
         spprcConfig.maxUnprocessedLabels = 50_000;
         spprcConfig.maxNextCandidatesPerLabel = 0;

         OrderInfo[] orderInfos = OrderInfo.fromExtendGraph(extendGraph);

         WeightedOperatorSelector<DestroyOperator> destroySelector = new WeightedOperatorSelector<>();
         destroySelector.add(new RandomRouteRemoval(), "RandomRouteRemoval", 1.0);
         destroySelector.add(new WorstRouteRemoval(), "WorstRouteRemoval", 1.0);
         destroySelector.add(new RandomOrderRemoval(), "RandomOrderRemoval", 1.0);
         destroySelector.add(new RelatedRouteRemoval(orderInfos), "RelatedRouteRemoval", 1.0);

         WeightedOperatorSelector<RepairOperator> repairSelector = new WeightedOperatorSelector<>();
         repairSelector.add(new GreedyRouteGenerationRepair(alnsConfig, spprcConfig), "GreedyRouteGenerationRepair", 1.0);
         repairSelector.add(new RegretRouteGenerationRepair(alnsConfig, spprcConfig), "RegretRouteGenerationRepair", 1.0);
         repairSelector.add(new NoisyRouteGenerationRepair(alnsConfig, spprcConfig, 0.15), "NoisyRouteGenerationRepair", 1.0);

         ALNSSolver solver = new ALNSSolver(extendGraph, alnsConfig, seed, destroySelector, repairSelector);
         ALNSSolution best = solver.solve();
         long elapsedMs = System.currentTimeMillis() - start;

         System.out.println("==== ALNS Result ====");
         System.out.println("instance=" + instancePath);
         System.out.println("orderNum=" + extendGraph.orderNum + ", droneNum=" + extendGraph.droneNum + ", nodeNumExtend=" + extendGraph.nodeNumExtend);
         System.out.println("covered=" + (extendGraph.orderNum - best.uncoveredCount()) + "/" + extendGraph.orderNum);
         System.out.println("routes=" + best.routes().size() + ", totalDistance=" + best.objectiveDistance());

         for (int i = 0; i < best.routes().size(); i++) {
             Route r = best.routes().get(i);
             System.out.println("Route#" + (i + 1) + " servedOrders=" + r.throughOrder + " distance=" + r.distance);
             System.out.println("  path=" + r.path);
         }

         HeuristicValidator.ValidationSummary vs = HeuristicValidator.validateSolution(extendGraph, best.routes());
         System.out.println("feasible=" + vs.feasible + ", msg=" + vs.message);

        // String instanceNameForOutput = instancePath.getFileName().toString();
        // double obj = best.objectiveDistance();
        // ALNSResultExporter.printDetailedOutput(instanceNameForOutput, elapsedMs, extendGraph, best.routes(), obj);
        // String htmlName = "alns_visualization.html";
        // ALNSResultExporter.exportVisualizationHtml(htmlName, extendGraph, best.routes());
        // AlgoSolutionExporter.exportToCSV(
        //         "alns_result.csv",
        //         "ALNS",
        //         instanceNameForOutput,
        //         obj,
        //         elapsedMs / 1000.0
        // );


        // 批量求解
//        for (File file : IO.getFilesInDirectory("D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances")) {
//            long start = System.currentTimeMillis();
//            String instanceArg = file.getPath();
//            int iterations = args.length >= 2 ? Integer.parseInt(args[1]) : 3000;
//            long seed = args.length >= 3 ? Long.parseLong(args[2]) : 1L;
//
//            Path instancePath = resolveInstancePath(instanceArg);
//            if (instancePath == null) {
//                System.out.println("Instance path not found. Provide a json path or instance name.");
//                return;
//            }
//
//            ExtendGraph extendGraph = new ExtendGraph(instancePath.toString(), -1, "none");
//
//            ALNSConfig alnsConfig = new ALNSConfig();
//            alnsConfig.iterations = iterations;
//            alnsConfig.logEnabled = false;
//            alnsConfig.logInterval = 100;
//            alnsConfig.logOperatorWeights = true;
//            alnsConfig.logWeightsInterval = 1000;
//
//            HeuristicSPPRCConfig spprcConfig = new HeuristicSPPRCConfig();
//            spprcConfig.topK = 20;
//            spprcConfig.maxLabelsPerVertex = 120;
//            spprcConfig.maxExtensions = 200_000;
//            spprcConfig.maxUnprocessedLabels = 50_000;
//            spprcConfig.maxNextCandidatesPerLabel = 0;
//
//            OrderInfo[] orderInfos = OrderInfo.fromExtendGraph(extendGraph);
//
//            WeightedOperatorSelector<DestroyOperator> destroySelector = new WeightedOperatorSelector<>();
//            destroySelector.add(new RandomRouteRemoval(), "RandomRouteRemoval", 1.0);
//            destroySelector.add(new WorstRouteRemoval(), "WorstRouteRemoval", 1.0);
//            destroySelector.add(new RandomOrderRemoval(), "RandomOrderRemoval", 1.0);
//            destroySelector.add(new RelatedRouteRemoval(orderInfos), "RelatedRouteRemoval", 1.0);
//
//            WeightedOperatorSelector<RepairOperator> repairSelector = new WeightedOperatorSelector<>();
//            repairSelector.add(new GreedyRouteGenerationRepair(alnsConfig, spprcConfig), "GreedyRouteGenerationRepair", 1.0);
//            repairSelector.add(new RegretRouteGenerationRepair(alnsConfig, spprcConfig), "RegretRouteGenerationRepair", 1.0);
//            repairSelector.add(new NoisyRouteGenerationRepair(alnsConfig, spprcConfig, 0.15), "NoisyRouteGenerationRepair", 1.0);
//
//            ALNSSolver solver = new ALNSSolver(extendGraph, alnsConfig, seed, destroySelector, repairSelector);
//            ALNSSolution best = solver.solve();
//            long elapsedMs = System.currentTimeMillis() - start;
//
//            System.out.println("==== ALNS Result ====");
//            System.out.println("instance=" + instancePath);
//            System.out.println("orderNum=" + extendGraph.orderNum + ", droneNum=" + extendGraph.droneNum + ", nodeNumExtend=" + extendGraph.nodeNumExtend);
//            System.out.println("covered=" + (extendGraph.orderNum - best.uncoveredCount()) + "/" + extendGraph.orderNum);
//            System.out.println("routes=" + best.routes().size() + ", totalDistance=" + best.objectiveDistance());
//
//            for (int i = 0; i < best.routes().size(); i++) {
//                Route r = best.routes().get(i);
//                System.out.println("Route#" + (i + 1) + " servedOrders=" + r.throughOrder + " distance=" + r.distance);
//                System.out.println("  path=" + r.path);
//            }
//
//            HeuristicValidator.ValidationSummary vs = HeuristicValidator.validateSolution(extendGraph, best.routes());
//            System.out.println("feasible=" + vs.feasible + ", msg=" + vs.message);
//
//            String instanceNameForOutput = instancePath.getFileName().toString();
//            double obj = best.objectiveDistance();
//            AlgoSolutionExporter.exportToCSV(
//                    "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\algo_solution_record.csv",
//                    "ALNS",
//                    instanceNameForOutput,
//                    obj,
//                    elapsedMs / 1000.0
//            );
//        }


    }

    private static Path resolveInstancePath(String instanceArg) {
        if (instanceArg == null || instanceArg.trim().isEmpty()) {
            return null;
        }

        Path p = Paths.get(instanceArg);
        if (Files.exists(p) && Files.isRegularFile(p) && instanceArg.toLowerCase().endsWith(".json")) {
            return p;
        }

        String name = instanceArg;
        if (!name.toLowerCase().endsWith(".json")) {
            name = name + ".json";
        }
        Path p2 = Paths.get("instances").resolve(name);
        if (Files.exists(p2) && Files.isRegularFile(p2)) {
            return p2.toAbsolutePath();
        }
        return null;
    }

    private static Path resolveBaselinePath(String instanceFileName) {
        String base = instanceFileName;
        if (base.toLowerCase().endsWith(".json")) {
            base = base.substring(0, base.length() - 5);
        }

        Path dir = Paths.get("instances_result");
        if (!Files.exists(dir) || !Files.isDirectory(dir)) {
            return null;
        }

        Path txt = dir.resolve(base + ".txt");
        if (Files.exists(txt) && Files.isRegularFile(txt)) {
            return txt.toAbsolutePath();
        }
        Path sol = dir.resolve(base + ".sol");
        if (Files.exists(sol) && Files.isRegularFile(sol)) {
            return sol.toAbsolutePath();
        }
        Path res = dir.resolve(base + ".result");
        if (Files.exists(res) && Files.isRegularFile(res)) {
            return res.toAbsolutePath();
        }
        return null;
    }

}

