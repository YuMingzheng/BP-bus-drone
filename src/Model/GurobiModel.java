package Model;

import Parameters.ExtendGraph;
import Problem.Node.TimeNode;
import com.gurobi.gurobi.*;

import javax.script.ScriptException;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import IO.IO;
import IO.AlgoSolutionExporter;

/**
 * @author Yu Mingzheng
 * @date 2025/1/27 15:58
 * @description
 */
public class GurobiModel {

    public static void main(String[] args) throws ScriptException, IOException {

        GRBEnv env;
        for (File file : IO.getFilesInDirectory("D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances")) {
            System.out.print("---------" + file.getName() + " --- ");
           String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances\\" + file.getName();
            if (file.getName().contains("50_")) {
                continue;
            }
            // String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\instances\\50_1_2_1_89838.json";
            ExtendGraph extendGraph = new ExtendGraph(path, -1, "lgb");
            try {
                // 创建Gurobi环境
//                GRBEnv env = new GRBEnv();
                env = new GRBEnv();
                GRBModel model = new GRBModel(env);

                // 定义常量
                int M = 99999;
                int drone_num = extendGraph.droneNum; // 无人机数量
                int node_num_extend = extendGraph.nodeNumExtend; // 节点数量
                int order_num = extendGraph.orderNum; // 订单数量
                double R = extendGraph.R; // 最大续航里程
                double T = extendGraph.T; // 最大时间
                double velD = extendGraph.velD; // 无人机速度
                double velB = extendGraph.velB; // 公交车速度
                int[][] c1 = extendGraph.c1; // 飞行通过边的矩阵
                int[][] c2 = extendGraph.c2; // 乘车通过边的矩阵
                double[][] distance_mat_extend = extendGraph.distanceMatExtend; // 距离矩阵
                List<TimeNode> all_node_extend = extendGraph.allNodeExtend;
                double[] alpha_i = new double[node_num_extend]; // 服务时间
                for (int i = 1; i < 1 + order_num * 2; i++) {
                    alpha_i[i] = 1;
                }
                ArrayList<double[]> time_window = extendGraph.timeWindowExtend; // 时间窗
                double[] q_i = new double[node_num_extend]; // 负载
                for (int i = 1; i <= order_num * 2; i++) {
                    if ((i - 1) / order_num == 0) {
                        q_i[i] = 1;
                    }
                    if ((i - 1) / order_num == 1) {
                        q_i[i] = -1;
                    }
                }

                // 定义变量
                GRBVar[][][] x_ij_u = new GRBVar[node_num_extend][node_num_extend][drone_num]; // 是否飞行通过边
                GRBVar[][][] y_ij_u = new GRBVar[node_num_extend][node_num_extend][drone_num]; // 是否乘车通过边
                GRBVar[][] a_i_u = new GRBVar[node_num_extend][drone_num]; // 到达点i的时间
                GRBVar[][] s_i_u = new GRBVar[node_num_extend][drone_num]; // 在点i的服务开始时间（抽象化的服务）
                GRBVar[][] p_i_u = new GRBVar[node_num_extend][drone_num]; // 到点i处是否载客
                GRBVar[][] g_i_u = new GRBVar[node_num_extend][drone_num]; // 到点i的剩余续航

                // 添加变量
                for (int u = 0; u < drone_num; u++) {
                    for (int i = 0; i < node_num_extend; i++) {
                        for (int j = 0; j < node_num_extend; j++) {
                            if (c1[i][j] == 1) {
                                x_ij_u[i][j][u] = model.addVar(0, 1, 0, GRB.BINARY, "x_" + i + "_" + j + "_" + u);
                            }
                            if (c2[i][j] == 1) {
                                y_ij_u[i][j][u] = model.addVar(0, 1, 0, GRB.BINARY, "y_" + i + "_" + j + "_" + u);
                            }
                        }
                        a_i_u[i][u] = model.addVar(0, T, 0, GRB.CONTINUOUS, "a_" + i + "_" + u);
                        s_i_u[i][u] = model.addVar(0, T, 0, GRB.CONTINUOUS, "s_" + i + "_" + u);
                        p_i_u[i][u] = model.addVar(0, 1, 0, GRB.BINARY, "p_" + i + "_" + u);
                        g_i_u[i][u] = model.addVar(0, R, 0, GRB.CONTINUOUS, "g_" + i + "_" + u);
                    }
                }

                // 设置目标函数
                GRBLinExpr obj = new GRBLinExpr();
                for (int u = 0; u < drone_num; u++) {
                    for (int i = 0; i < node_num_extend - 1; i++) {
                        for (int j = 1; j < node_num_extend; j++) {
                            if (c1[i][j] == 1) {
                                obj.addTerm(distance_mat_extend[i][j], x_ij_u[i][j][u]);
                            }
                            if (c2[i][j] == 1) {
                                obj.addTerm(distance_mat_extend[i][j], y_ij_u[i][j][u]);
                            }
                        }
                    }
                }
                model.setObjective(obj, GRB.MINIMIZE);

                // 添加约束
                // 1. 流量平衡约束
                for (int u = 0; u < drone_num; u++) {
                    for (int i = 1; i < node_num_extend - 1; i++) {
                        GRBLinExpr expr1 = new GRBLinExpr();
                        GRBLinExpr expr2 = new GRBLinExpr();
                        for (int j = 1; j < node_num_extend; j++) {
                            if (c1[i][j] == 1) {
                                expr1.addTerm(1, x_ij_u[i][j][u]);
                            }
                            if (c2[i][j] == 1) {
                                expr1.addTerm(1, y_ij_u[i][j][u]);
                            }
                        }
                        for (int j = 0; j < node_num_extend - 1; j++) {
                            if (c1[j][i] == 1) {
                                expr2.addTerm(1, x_ij_u[j][i][u]);
                            }
                            if (c2[j][i] == 1) {
                                expr2.addTerm(1, y_ij_u[j][i][u]);
                            }
                        }
                        model.addConstr(expr1, GRB.EQUAL, expr2, "flow_balance_" + i + "_" + u);
                    }
                }

                // 2. 客户点必访问
                for (int j = 1; j < order_num * 2 + 1; j++) {
                    GRBLinExpr expr = new GRBLinExpr();
                    for (int u = 0; u < drone_num; u++) {
                        for (int i = 0; i < node_num_extend - 1; i++) {
                            if (c1[i][j] == 1) {
                                expr.addTerm(1, x_ij_u[i][j][u]);
                            }
                        }
                    }
                    model.addConstr(expr, GRB.EQUAL, 1, "visit_" + j);
                }

                // 3. P D 由同一个无人机服务
                for (int u = 0; u < drone_num; u++) {
                    for (int j = 1; j < order_num + 1; j++) {
                        GRBLinExpr expr1 = new GRBLinExpr();
                        GRBLinExpr expr2 = new GRBLinExpr();
                        for (int i = 0; i < node_num_extend - 1; i++) {
                            if (c1[i][j] == 1) {
                                expr1.addTerm(1, x_ij_u[i][j][u]);
                            }
                        }
                        for (int i = 0; i < node_num_extend - 1; i++) {
                            if (c1[i][j + order_num] == 1) {
                                expr2.addTerm(1, x_ij_u[i][j + order_num][u]);
                            }
                        }
                        model.addConstr(expr1, GRB.EQUAL, expr2, "same_drone_" + j + "_" + u);
                    }
                }

                // 4. 点访问次数的约束
                for (int u = 0; u < drone_num; u++) {
                    for (int j = 0; j < node_num_extend - 1; j++) {
                        GRBLinExpr expr = new GRBLinExpr();
                        for (int i = 0; i < node_num_extend - 1; i++) {
                            if (c1[i][j] == 1) {
                                expr.addTerm(1, x_ij_u[i][j][u]);
                            }
                            if (c2[i][j] == 1) {
                                expr.addTerm(1, y_ij_u[i][j][u]);
                            }
                        }
                        model.addConstr(expr, GRB.LESS_EQUAL, 1, "visit_once_" + j + "_" + u);
                    }
                }

                // 5. 起点是0，终点是n+1
                for (int u = 0; u < drone_num; u++) {
                    GRBLinExpr expr1 = new GRBLinExpr();
                    GRBLinExpr expr2 = new GRBLinExpr();
                    for (int j = 1; j < node_num_extend - 1; j++) {
                        if (c1[0][j] == 1) {
                            expr1.addTerm(1, x_ij_u[0][j][u]);
                        }
                    }
                    for (int i = 1; i < node_num_extend - 1; i++) {
                        if (c1[i][node_num_extend - 1] == 1) {
                            expr2.addTerm(1, x_ij_u[i][node_num_extend - 1][u]);
                        }
                    }
                    model.addConstr(expr1, GRB.EQUAL, expr2, "start_end_" + u);
                    model.addConstr(expr1, GRB.LESS_EQUAL, 1, "start_end_limit_" + u);
                }

                // 时间约束
                // 1. 当前点的到达时间与prev点的服务时间之间的关系
                for (int u = 0; u < drone_num; u++) {
                    for (int i = 0; i < node_num_extend - 1; i++) {
                        for (int j = 1; j < node_num_extend; j++) {
                            if (c1[i][j] == 1) {
                                GRBLinExpr expr1 = new GRBLinExpr();
                                expr1.addTerm(1.0, s_i_u[i][u]);
                                expr1.addConstant(distance_mat_extend[i][j] / extendGraph.velD);
                                expr1.addConstant(-M);
                                expr1.addTerm(M, x_ij_u[i][j][u]);
                                expr1.addConstant(alpha_i[i] * extendGraph.serviceTime);
                                model.addConstr(a_i_u[j][u], GRB.GREATER_EQUAL, expr1, "arrival_time_1_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr2 = new GRBLinExpr();
                                expr2.addTerm(1.0, s_i_u[i][u]);
                                expr2.addConstant(distance_mat_extend[i][j] / extendGraph.velD);
                                expr2.addConstant(M);
                                expr2.addTerm(-M, x_ij_u[i][j][u]);
                                expr2.addConstant(alpha_i[i] * extendGraph.serviceTime);
                                model.addConstr(a_i_u[j][u], GRB.LESS_EQUAL, expr2, "arrival_time_2_" + i + "_" + j + "_" + u);
                            }
//                            if (c2[i][j] == 1) {
//                                GRBLinExpr expr3 = new GRBLinExpr();
//                                expr3.addTerm(1.0, s_i_u[i][u]);
//                                expr3.addConstant(-M);
//                                expr3.addTerm(M, y_ij_u[i][j][u]);
//                                model.addConstr(a_i_u[j][u], GRB.GREATER_EQUAL, expr3, "arrival_time_3_" + i + "_" + j + "_" + u);
//
//                                GRBLinExpr expr4 = new GRBLinExpr();
//                                expr4.addTerm(1.0, s_i_u[i][u]);
//                                expr4.addConstant(M);
//                                expr4.addTerm(-M, y_ij_u[i][j][u]);
//                                model.addConstr(a_i_u[j][u], GRB.LESS_EQUAL, expr4, "arrival_time_4_" + i + "_" + j + "_" + u);
//                            }
                        }
                    }
                }

                // 2. max 早到需要等待
                for (int u = 0; u < drone_num; u++) {
                    for (int i = 1; i < node_num_extend; i++) {
                        GRBVar[] vars = {a_i_u[i][u]};
                        model.addGenConstrMax(s_i_u[i][u], vars, all_node_extend.get(i).arrivalTime, "max_time_" + i + "_" + u);
                    }
                }

                // 3. 点上的时间 （就是【1.】里面的第二部分，确定达成公交车到一个站点的arrival time 和service time）
                for (int u = 0; u < drone_num; u++) {
                    for (int i = 0; i < node_num_extend - 1; i++) {
                        for (int j = 1; j < node_num_extend; j++) {
                            if (c2[i][j] == 1) {
                                GRBLinExpr expr1 = new GRBLinExpr();
                                expr1.addConstant(all_node_extend.get(j).arrivalTime);
                                expr1.addConstant(-M);
                                expr1.addTerm(M, y_ij_u[i][j][u]);
                                model.addConstr(s_i_u[j][u], GRB.GREATER_EQUAL, expr1, "node_time_1_" + i + "_" + j + "_" + u);
                                model.addConstr(a_i_u[j][u], GRB.GREATER_EQUAL, expr1, "node_time_1_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr2 = new GRBLinExpr();
                                expr2.addConstant(all_node_extend.get(j).arrivalTime);
                                expr2.addConstant(M);
                                expr2.addTerm(-M, y_ij_u[i][j][u]);
                                model.addConstr(s_i_u[j][u], GRB.LESS_EQUAL, expr2, "node_time_2_" + i + "_" + j + "_" + u);
                                model.addConstr(a_i_u[j][u], GRB.LESS_EQUAL, expr2, "node_time_2_" + i + "_" + j + "_" + u);
                            }
                        }
                    }
                }

                // 4 每一个点的时间窗
                for (int u = 0; u < drone_num; u++) {
                    for (int j = 1; j < node_num_extend; j++) {
                        GRBLinExpr expr1 = new GRBLinExpr();
                        expr1.addConstant(time_window.get(j)[0]);
                        expr1.addConstant(-M);
                        for (int i = 0; i < node_num_extend - 1; i++) {
                            if (c1[i][j] == 1) {
                                expr1.addTerm(M, x_ij_u[i][j][u]);
                            }
                            if (c2[i][j] == 1) {
                                expr1.addTerm(M, y_ij_u[i][j][u]);
                            }
                        }
                        model.addConstr(s_i_u[j][u], GRB.GREATER_EQUAL, expr1, "time_window_1_" + j + "_" + u);

                        GRBLinExpr expr2 = new GRBLinExpr();
                        expr2.addConstant(time_window.get(j)[1]);
                        expr2.addConstant(M);
                        for (int i = 0; i < node_num_extend - 1; i++) {
                            if (c1[i][j] == 1) {
                                expr2.addTerm(-M, x_ij_u[i][j][u]);
                            }
                            if (c2[i][j] == 1) {
                                expr2.addTerm(-M, y_ij_u[i][j][u]);
                            }
                        }
                        model.addConstr(s_i_u[j][u], GRB.LESS_EQUAL, expr2, "time_window_2_" + j + "_" + u);
                    }
                }


                // 5. 初始点
                for (int u = 0; u < drone_num; u++) {
                    model.addConstr(a_i_u[0][u], GRB.EQUAL, 0, "initial_arrival_" + u);
                    model.addConstr(s_i_u[0][u], GRB.EQUAL, 0, "initial_service_" + u);
                }

                // 6. 同一个订单的pickup的时间小于delivery的时间
                for (int u = 0; u < drone_num; u++) {
                    for (int o = 1; o < order_num + 1; o++) {
                        model.addConstr(s_i_u[o][u], GRB.LESS_EQUAL, s_i_u[o + order_num][u], "pickup_before_delivery_" + o + "_" + u);
                    }
                }

                // 续航约束
                // 1. 初始续航
                for (int u = 0; u < drone_num; u++) {
                    model.addConstr(g_i_u[0][u], GRB.EQUAL, R, "initial_range_" + u);
                }

                // 2. 飞行通过边
                for (int u = 0; u < drone_num; u++) {
                    for (int i = 0; i < node_num_extend - 1; i++) {
                        for (int j = 1; j < node_num_extend; j++) {
                            if (c1[i][j] == 1) {
                                // model.addConstr(g_i_u[j][u], GRB.GREATER_EQUAL, g_i_u[i][u] - distance_mat_extend[i][j] - M * (1 - x_ij_u[i][j][u]), "range_1_" + i + "_" + j + "_" + u);
                                // model.addConstr(g_i_u[j][u], GRB.LESS_EQUAL, g_i_u[i][u] - distance_mat_extend[i][j] + M * (1 - x_ij_u[i][j][u]), "range_2_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr1 = new GRBLinExpr();
                                expr1.addTerm(1.0, g_i_u[i][u]);
                                expr1.addConstant(-distance_mat_extend[i][j]);
                                expr1.addConstant(-M);
                                expr1.addTerm(M, x_ij_u[i][j][u]);
                                model.addConstr(g_i_u[j][u], GRB.GREATER_EQUAL, expr1, "range_1_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr2 = new GRBLinExpr();
                                expr2.addTerm(1.0, g_i_u[i][u]);
                                expr2.addConstant(-distance_mat_extend[i][j]);
                                expr2.addConstant(M);
                                expr2.addTerm(-M, x_ij_u[i][j][u]);
                                model.addConstr(g_i_u[j][u], GRB.LESS_EQUAL, expr2, "range_2_" + i + "_" + j + "_" + u);
                            }
                            if (c2[i][j] == 1) {
                                // model.addConstr(g_i_u[j][u], GRB.GREATER_EQUAL, R - M * (1 - y_ij_u[i][j][u]), "range_3_" + i + "_" + j + "_" + u);
                                // model.addConstr(g_i_u[j][u], GRB.LESS_EQUAL, R + M * (1 - y_ij_u[i][j][u]), "range_4_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr3 = new GRBLinExpr();
                                expr3.addConstant(R);
                                expr3.addConstant(-M);
                                expr3.addTerm(M, y_ij_u[i][j][u]);
                                model.addConstr(g_i_u[j][u], GRB.GREATER_EQUAL, expr3, "range_3_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr4 = new GRBLinExpr();
                                expr4.addConstant(R);
                                expr4.addConstant(M);
                                expr4.addTerm(-M, y_ij_u[i][j][u]);
                                model.addConstr(g_i_u[j][u], GRB.LESS_EQUAL, expr4, "range_4_" + i + "_" + j + "_" + u);
                            }
                        }
                    }
                }
                //
                // Payload约束
                // 1. 初始
                for (int u = 0; u < drone_num; u++) {
                    model.addConstr(p_i_u[0][u], GRB.EQUAL, 0, "initial_payload_" + u);
                }

                // 2. 通过边
                for (int u = 0; u < drone_num; u++) {
                    for (int i = 0; i < node_num_extend - 1; i++) {
                        for (int j = 1; j < node_num_extend; j++) {
                            if (c1[i][j] == 1) {
                                // model.addConstr(p_i_u[j][u], GRB.GREATER_EQUAL, p_i_u[i][u] + q_i[j] - M * (1 - x_ij_u[i][j][u]), "payload_1_" + i + "_" + j + "_" + u);
                                // model.addConstr(p_i_u[j][u], GRB.LESS_EQUAL, p_i_u[i][u] + q_i[j] + M * (1 - x_ij_u[i][j][u]), "payload_2_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr1 = new GRBLinExpr();
                                expr1.addTerm(1.0, p_i_u[i][u]);
                                expr1.addConstant(q_i[j]);
                                expr1.addConstant(-M);
                                expr1.addTerm(M, x_ij_u[i][j][u]);
                                model.addConstr(p_i_u[j][u], GRB.GREATER_EQUAL, expr1, "payload_1_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr2 = new GRBLinExpr();
                                expr2.addTerm(1.0, p_i_u[i][u]);
                                expr2.addConstant(q_i[j]);
                                expr2.addConstant(M);
                                expr2.addTerm(-M, x_ij_u[i][j][u]);
                                model.addConstr(p_i_u[j][u], GRB.LESS_EQUAL, expr2, "payload_2_" + i + "_" + j + "_" + u);
                            }
                            if (c2[i][j] == 1) {
                                // model.addConstr(p_i_u[j][u], GRB.GREATER_EQUAL, p_i_u[i][u] + q_i[j] - M * (1 - y_ij_u[i][j][u]), "payload_3_" + i + "_" + j + "_" + u);
                                // model.addConstr(p_i_u[j][u], GRB.LESS_EQUAL, p_i_u[i][u] + q_i[j] + M * (1 - y_ij_u[i][j][u]), "payload_4_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr3 = new GRBLinExpr();
                                expr3.addTerm(1.0, p_i_u[i][u]);
                                expr3.addConstant(q_i[j]);
                                expr3.addConstant(-M);
                                expr3.addTerm(M, y_ij_u[i][j][u]);
                                model.addConstr(p_i_u[j][u], GRB.GREATER_EQUAL, expr3, "payload_3_" + i + "_" + j + "_" + u);

                                GRBLinExpr expr4 = new GRBLinExpr();
                                expr4.addTerm(1.0, p_i_u[i][u]);
                                expr4.addConstant(q_i[j]);
                                expr4.addConstant(M);
                                expr4.addTerm(-M, y_ij_u[i][j][u]);
                                model.addConstr(p_i_u[j][u], GRB.LESS_EQUAL, expr4, "payload_4_" + i + "_" + j + "_" + u);
                            }
                        }
                    }
                }



                // 测试一个解是否可行
//                int[] test_route = new int[]{0, 41, 44, 2, 14, 18, 22, 4, 32, 38, 42, 1, 15, 19, 23, 3, 34, 39, 50};
//                int curr_u = 0;
//                for (int i = 0; i < 8; i++) {
//                    int from = test_route[i];
//                    int to = test_route[i + 1];
//                    if (c1[from][to] == 1) {
//                        model.addConstr(x_ij_u[from][to][curr_u], GRB.EQUAL, 1, "test_x_" + from + "_" + to + "_" + curr_u);
//                    } else if (c2[from][to] == 1) {
//                        model.addConstr(y_ij_u[from][to][curr_u], GRB.EQUAL, 1, "test_y_" + from + "_" + to + "_" + curr_u);
//                    }
//                }





                // 禁用求解过程输出
//                model.set(GRB.IntParam.OutputFlag, 0);
                // 设置求解时间限制为 300 秒
               model.set(GRB.DoubleParam.TimeLimit, 3600);


                double start = System.currentTimeMillis();
                // 优化模型
                model.optimize();
                double endTime = System.currentTimeMillis();
                System.out.print("Time: " + (endTime - start) / 1000.0);
                double objValue = -1;

                // 输出结果
                if (model.get(GRB.IntAttr.Status) == GRB.Status.OPTIMAL) {
                    objValue = model.get(GRB.DoubleAttr.ObjVal);
                    System.out.println("Obj: " + objValue);



                    System.out.println("\n--- Detailed Solution ---");
                    StringBuilder mermaidGraph = new StringBuilder();
                    mermaidGraph.append("graph LR\n");
                    mermaidGraph.append("    classDef fly stroke:#f00,stroke-width:2px;\n");
                    mermaidGraph.append("    classDef bus stroke:#0f0,stroke-width:2px,stroke-dasharray: 5 5;\n");
                    mermaidGraph.append("    classDef node fill:#fff,stroke:#333,stroke-width:1px;\n");

                    int globalEdgeCount = 0;
                    StringBuilder linkStyles = new StringBuilder();
                    List<String> dronePathJsons = new ArrayList<>();
                    List<List<TimeNode>> allDronePaths = new ArrayList<>();

                    for (int u = 0; u < drone_num; u++) {
                        List<TimeNode> currentDronePath = new ArrayList<>();
                        currentDronePath.add(all_node_extend.get(0)); // Add start node

                        System.out.println("Drone " + u + ":");
                        System.out.printf("%-10s %-15s %-15s %-10s %-15s %-15s %-10s%n",
                                "Node", "Arrival Time", "Service Time", "Payload", "Remaining Bat", "Dist to Next", "Mode to Next");

                        double routeCost = 0;
                        int currentNode = 0;
                        StringBuilder routeStr = new StringBuilder();
                        routeStr.append(currentNode);

                        // Mermaid subgraph for each drone
                        mermaidGraph.append("    subgraph Drone").append(u).append("\n");
                        mermaidGraph.append("    direction LR\n");

                        int maxSteps = node_num_extend * 2;
                        int steps = 0;

                        // Get info for start node
                        double arrTime = a_i_u[currentNode][u].get(GRB.DoubleAttr.X);
                        double srvTime = s_i_u[currentNode][u].get(GRB.DoubleAttr.X);
                        double payload = p_i_u[currentNode][u].get(GRB.DoubleAttr.X);
                        double battery = g_i_u[currentNode][u].get(GRB.DoubleAttr.X);
                        TimeNode currentNodeObj = all_node_extend.get(currentNode);

                        String nodeInfo = String.format("Node %d<br/>(%.1f, %.1f)<br/>AT: %.2f<br/>DT: %.2f<br/>Arr: %.2f<br/>Srv: %.2f<br/>Load: %.0f<br/>Bat: %.2f",
                                currentNode, currentNodeObj.getX(), currentNodeObj.getY(), currentNodeObj.arrivalTime, currentNodeObj.departTime, arrTime, srvTime, payload, battery);
                        mermaidGraph.append("    D").append(u).append("_").append(currentNode)
                                .append("[\"").append(nodeInfo).append("\"]:::node\n");

                        while (currentNode != node_num_extend - 1 && steps < maxSteps) {
                            boolean foundNext = false;

                            // Print current node info before moving to next
                            // Note: Distance to next is determined in the loop

                            for (int j = 0; j < node_num_extend; j++) {
                                // Check flight
                                if (c1[currentNode][j] == 1 && x_ij_u[currentNode][j][u] != null && x_ij_u[currentNode][j][u].get(GRB.DoubleAttr.X) > 0.5) {
                                    double dist = distance_mat_extend[currentNode][j];
                                    double travelTime = dist / velD;
                                    System.out.printf("%-10d %-15.2f %-15.2f %-10.0f %-15.2f %-15.2f %-10s%n",
                                            currentNode, arrTime, srvTime, payload, battery, dist, "Fly");

                                    routeStr.append(" -> (Fly) ").append(j);
                                    routeCost += dist;

                                    // Add edge to Mermaid
                                    // Get info for next node to create it
                                    double nextArr = a_i_u[j][u].get(GRB.DoubleAttr.X);
                                    double nextSrv = s_i_u[j][u].get(GRB.DoubleAttr.X);
                                    double nextLoad = p_i_u[j][u].get(GRB.DoubleAttr.X);
                                    double nextBat = g_i_u[j][u].get(GRB.DoubleAttr.X);
                                    TimeNode nextNodeObj = all_node_extend.get(j);

                                    String nextNodeInfo = String.format("Node %d<br/>(%.1f, %.1f)<br/>AT: %.2f<br/>DT: %.2f<br/>Arr: %.2f<br/>Srv: %.2f<br/>Load: %.0f<br/>Bat: %.2f",
                                            j, nextNodeObj.getX(), nextNodeObj.getY(), nextNodeObj.arrivalTime, nextNodeObj.departTime, nextArr, nextSrv, nextLoad, nextBat);

                                    mermaidGraph.append("    D").append(u).append("_").append(currentNode)
                                            .append(" -- \"Fly (D:").append(String.format("%.2f", dist))
                                            .append(", T:").append(String.format("%.2f", travelTime))
                                            .append(")\" --> ")
                                            .append("D").append(u).append("_").append(j)
                                            .append("[\"").append(nextNodeInfo).append("\"]:::node\n");

                                    linkStyles.append("    linkStyle ").append(globalEdgeCount).append(" stroke:#f00,stroke-width:2px;\n");
                                    globalEdgeCount++;

                                    currentDronePath.add(all_node_extend.get(j));
                                    currentNode = j;
                                    // Update current node info for next iteration
                                    arrTime = nextArr;
                                    srvTime = nextSrv;
                                    payload = nextLoad;
                                    battery = nextBat;

                                    foundNext = true;
                                    break;
                                }
                                // Check bus ride
                                if (c2[currentNode][j] == 1 && y_ij_u[currentNode][j][u] != null && y_ij_u[currentNode][j][u].get(GRB.DoubleAttr.X) > 0.5) {
                                    double dist = distance_mat_extend[currentNode][j];
                                    double travelTime = dist / velB;
                                    System.out.printf("%-10d %-15.2f %-15.2f %-10.0f %-15.2f %-15.2f %-10s%n",
                                            currentNode, arrTime, srvTime, payload, battery, dist, "Bus");

                                    routeStr.append(" -> (Bus) ").append(j);
                                    routeCost += dist;

                                    // Add edge to Mermaid
                                    double nextArr = a_i_u[j][u].get(GRB.DoubleAttr.X);
                                    double nextSrv = s_i_u[j][u].get(GRB.DoubleAttr.X);
                                    double nextLoad = p_i_u[j][u].get(GRB.DoubleAttr.X);
                                    double nextBat = g_i_u[j][u].get(GRB.DoubleAttr.X);
                                    TimeNode nextNodeObj = all_node_extend.get(j);

                                    String nextNodeInfo = String.format("Node %d<br/>(%.1f, %.1f)<br/>AT: %.2f<br/>DT: %.2f<br/>Arr: %.2f<br/>Srv: %.2f<br/>Load: %.0f<br/>Bat: %.2f",
                                            j, nextNodeObj.getX(), nextNodeObj.getY(), nextNodeObj.arrivalTime, nextNodeObj.departTime, nextArr, nextSrv, nextLoad, nextBat);

                                    mermaidGraph.append("    D").append(u).append("_").append(currentNode)
                                            .append(" -. \"Bus (D:").append(String.format("%.2f", dist))
                                            .append(", T:").append(String.format("%.2f", travelTime))
                                            .append(")\" .-> ")
                                            .append("D").append(u).append("_").append(j)
                                            .append("[\"").append(nextNodeInfo).append("\"]:::node\n");

                                    linkStyles.append("    linkStyle ").append(globalEdgeCount).append(" stroke:#0f0,stroke-width:2px,stroke-dasharray: 5 5;\n");
                                    globalEdgeCount++;

                                    currentDronePath.add(all_node_extend.get(j));
                                    currentNode = j;
                                    arrTime = nextArr;
                                    srvTime = nextSrv;
                                    payload = nextLoad;
                                    battery = nextBat;

                                    foundNext = true;
                                    break;
                                }
                            }
                            if (!foundNext) {
                                System.out.printf("%-10d %-15.2f %-15.2f %-10.0f %-15.2f %-15s %-10s%n",
                                        currentNode, arrTime, srvTime, payload, battery, "-", "End");
                                routeStr.append(" -> End");
                                break;
                            }
                            steps++;
                        }
                        // Print last node info
                        if (currentNode == node_num_extend - 1) {
                            System.out.printf("%-10d %-15.2f %-15.2f %-10.0f %-15.2f %-15s %-10s%n",
                                    currentNode, arrTime, srvTime, payload, battery, "-", "End");
                        }

                        mermaidGraph.append("    end\n"); // End subgraph

                        // Build JSON for this drone path
                        StringBuilder dJson = new StringBuilder();
                        dJson.append("{x:[");
                        for(int k=0; k<currentDronePath.size(); k++) dJson.append(currentDronePath.get(k).getX()).append(k<currentDronePath.size()-1?",":"");
                        dJson.append("], y:[");
                        for(int k=0; k<currentDronePath.size(); k++) dJson.append(currentDronePath.get(k).getY()).append(k<currentDronePath.size()-1?",":"");
                        dJson.append("]}");
                        dronePathJsons.add(dJson.toString());
                        allDronePaths.add(currentDronePath);

                        System.out.println("  Route String: " + routeStr.toString());
                        System.out.println("  Total Route Cost: " + routeCost);
                        System.out.println();
                    }

                    // Append all linkStyles at the end of the graph definition
                    mermaidGraph.append(linkStyles);
                    System.out.println("-------------------------");

                    // Generate HTML file using ECharts for better visualization and overlap handling
                    // 1. Bus Lines
                    StringBuilder busLinesJson = new StringBuilder();
                    busLinesJson.append("[");
                    if (extendGraph.V_S_l != null) {
                        for (int i = 0; i < extendGraph.V_S_l.size(); i++) {
                            List<double[]> line = extendGraph.V_S_l.get(i);
                            busLinesJson.append("{coords:[");
                            for(int k=0; k<line.size(); k++) busLinesJson.append("[").append(line.get(k)[0]).append(",").append(line.get(k)[1]).append("]").append(k<line.size()-1?",":"");
                            busLinesJson.append("], name: 'Bus Line ").append(i+1).append("'},");
                        }
                    }
                    if (busLinesJson.length() > 1 && busLinesJson.charAt(busLinesJson.length()-1) == ',') {
                        busLinesJson.setLength(busLinesJson.length()-1);
                    }
                    busLinesJson.append("]");

                    // 2. Nodes (Depot, Pickup, Delivery)
                    StringBuilder nodesJson = new StringBuilder();
                    nodesJson.append("[");

                    // Depot
                    TimeNode depotNode = all_node_extend.get(0);
                    nodesJson.append(String.format("{name: 'Depot', value: [%.2f, %.2f], category: 'Depot', symbol: 'star', symbolSize: 20, itemStyle: {color: '#d62728'}},", depotNode.getX(), depotNode.getY()));

                    // Pickups
                    for(int k=0; k<extendGraph.V_P.size(); k++) {
                        nodesJson.append(String.format("{name: 'Pickup %d', value: [%.2f, %.2f], category: 'Pickup', symbol: 'triangle', symbolSize: 15, itemStyle: {color: '#1f77b4'}},", k, extendGraph.V_P.get(k).getX(), extendGraph.V_P.get(k).getY()));
                    }

                    // Deliveries
                    for(int k=0; k<extendGraph.V_D.size(); k++) {
                        nodesJson.append(String.format("{name: 'Delivery %d', value: [%.2f, %.2f], category: 'Delivery', symbol: 'triangle', symbolSize: 15, symbolRotate: 180, itemStyle: {color: '#ff7f0e'}},", k, extendGraph.V_D.get(k).getX(), extendGraph.V_D.get(k).getY()));
                    }

                    if (nodesJson.length() > 1 && nodesJson.charAt(nodesJson.length()-1) == ',') {
                        nodesJson.setLength(nodesJson.length()-1);
                    }
                    nodesJson.append("]");

                    double minX = Double.POSITIVE_INFINITY;
                    double maxX = Double.NEGATIVE_INFINITY;
                    double minY = Double.POSITIVE_INFINITY;
                    double maxY = Double.NEGATIVE_INFINITY;

                    for (TimeNode n : all_node_extend) {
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

                    // 3. Drone Paths & Sequence Labels (Refined with Curves and Checkboxes)
                    StringBuilder droneSeriesJson = new StringBuilder();
                    String[] colors = {"#2ca02c", "#9467bd", "#8c564b", "#e377c2", "#7f7f7f", "#bcbd22", "#17becf"};
                    Map<String, Integer> edgeUsageCounts = new HashMap<>();

                    for(int u=0; u<drone_num; u++) {
                        List<TimeNode> dronePath = allDronePaths.get(u);
                        String color = colors[u % colors.length];

                        // Series for Path Lines (using 'lines' type for curves)
                        droneSeriesJson.append("{\n");
                        droneSeriesJson.append("    name: 'Drone ").append(u).append("',\n");
                        droneSeriesJson.append("    type: 'lines',\n");
                        droneSeriesJson.append("    coordinateSystem: 'cartesian2d',\n");
                        droneSeriesJson.append("    symbol: ['none', 'arrow'],\n");
                        droneSeriesJson.append("    symbolSize: 10,\n");
                        droneSeriesJson.append("    effect: { show: false },\n");
                        droneSeriesJson.append("    lineStyle: { color: '").append(color).append("', width: 3, opacity: 0.8 },\n");
                        droneSeriesJson.append("    emphasis: { focus: 'series' },\n");
                        droneSeriesJson.append("    data: [\n");

                        for(int k=0; k<dronePath.size()-1; k++) {
                            TimeNode n1 = dronePath.get(k);
                            TimeNode n2 = dronePath.get(k+1);

                            // Robust Key based on Coordinates for Visual Overlap
                            double x1 = n1.getX();
                            double y1 = n1.getY();
                            double x2 = n2.getX();
                            double y2 = n2.getY();

                            // Canonicalize order to handle A->B and B->A as same edge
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

                            // Calculate curveness
                            double curveness = 0;
                            if (count > 0) {
                                int direction = (count % 2 == 1) ? 1 : -1;
                                int magnitude = (count + 1) / 2;
                                curveness = magnitude * 0.2 * direction;
                            }

                            droneSeriesJson.append("        {\n");
                            droneSeriesJson.append("            coords: [[").append(n1.getX()).append(",").append(n1.getY()).append("], [").append(n2.getX()).append(",").append(n2.getY()).append("]],\n");
                            droneSeriesJson.append("            lineStyle: { curveness: ").append(curveness).append(" },\n");
                            droneSeriesJson.append("            label: {\n");
                            droneSeriesJson.append("                show: true,\n");
                            droneSeriesJson.append("                formatter: '").append(k+1).append("',\n");
                            droneSeriesJson.append("                position: 'middle',\n");
                            droneSeriesJson.append("                color: '#fff',\n");
                            droneSeriesJson.append("                backgroundColor: '").append(color).append("',\n");
                            droneSeriesJson.append("                padding: [2, 4],\n");
                            droneSeriesJson.append("                borderRadius: 4,\n");
                            droneSeriesJson.append("                fontSize: 10\n");
                            droneSeriesJson.append("            }\n");
                            droneSeriesJson.append("        }").append(k < dronePath.size() - 2 ? ",\n" : "\n");
                        }

                        droneSeriesJson.append("    ]\n");
                        droneSeriesJson.append("},\n");
                    }

                    try {
                        String htmlContent = "<!DOCTYPE html>\n" +
                                "<html>\n" +
                                "<head>\n" +
                                "    <meta charset=\"UTF-8\">\n" +
                                "    <title>Drone Route Visualization (ECharts)</title>\n" +
                                "    <script type=\"module\">\n" +
                                "        import mermaid from 'https://cdn.jsdelivr.net/npm/mermaid@10/dist/mermaid.esm.min.mjs';\n" +
                                "        mermaid.initialize({ startOnLoad: true });\n" +
                                "    </script>\n" +
                                "    <!-- Import ECharts -->\n" +
                                "    <script src=\"https://cdn.jsdelivr.net/npm/echarts@5.4.3/dist/echarts.min.js\"></script>\n" +
                                "    <style>\n" +
                                "        body { font-family: sans-serif; padding: 20px; }\n" +
                                "        .mermaid { display: flex; justify-content: center; margin-bottom: 40px; }\n" +
                                "        #chart-container { width: 100%; height: 800px; border: 1px solid #ddd; }\n" +
                                "    </style>\n" +
                                "</head>\n" +
                                "<body>\n" +
                                "    <h2>Drone Route Graph</h2>\n" +
                                "    <div class=\"mermaid\">\n" +
                                mermaidGraph.toString() +
                                "    </div>\n" +
                                "    <h2>2D Instance & Route Map (Interactive)</h2>\n" +
                                "    <div id=\"chart-container\"></div>\n" +
                                "    <script>\n" +
                                "        var dom = document.getElementById('chart-container');\n" +
                                "        var myChart = echarts.init(dom, null, {\n" +
                                "            renderer: 'canvas',\n" +
                                "            useDirtyRect: false\n" +
                                "        });\n" +
                                "        \n" +
                                "        var busLines = " + busLinesJson.toString() + ";\n" +
                                "        var nodes = " + nodesJson.toString() + ";\n" +
                                "        \n" +
                                "        var option = {\n" +
                                "            title: {\n" +
                                "                text: 'Drone Routing Solution',\n" +
                                "                left: 'center'\n" +
                                "            },\n" +
                                "            tooltip: {\n" +
                                "                trigger: 'item',\n" +
                                "                formatter: function (params) {\n" +
                                "                    if (params.seriesType === 'lines') {\n" +
                                "                        return params.seriesName;\n" +
                                "                    }\n" +
                                "                    return params.name + '<br/>(' + params.value[0].toFixed(1) + ', ' + params.value[1].toFixed(1) + ')';\n" +
                                "                }\n" +
                                "            },\n" +
                                "            legend: {\n" +
                                "                type: 'scroll',\n" +
                                "                orient: 'vertical',\n" +
                                "                right: 10,\n" +
                                "                top: 40,\n" +
                                "                bottom: 20,\n" +
                                "                backgroundColor: 'rgba(255,255,255,0.8)',\n" +
                                "                borderColor: '#ccc',\n" +
                                "                borderWidth: 1,\n" +
                                "                padding: 10,\n" +
                                "                selectedMode: 'multiple'\n" +
                                "            },\n" +
                                "            grid: {\n" +
                                "                left: '3%',\n" +
                                "                right: 140,\n" +
                                "                bottom: '10%',\n" +
                                "                containLabel: true\n" +
                                "            },\n" +
                                "            xAxis: {\n" +
                                "                type: 'value',\n" +
                                "                scale: true,\n" +
                                "                min: " + String.format("%.6f", xAxisMin) + ",\n" +
                                "                max: " + String.format("%.6f", xAxisMax) + ",\n" +
                                "                name: 'X'\n" +
                                "            },\n" +
                                "            yAxis: {\n" +
                                "                type: 'value',\n" +
                                "                scale: true,\n" +
                                "                min: " + String.format("%.6f", yAxisMin) + ",\n" +
                                "                max: " + String.format("%.6f", yAxisMax) + ",\n" +
                                "                name: 'Y'\n" +
                                "            },\n" +
                                "            dataZoom: [\n" +
                                "                { type: 'inside' },\n" +
                                "                { type: 'slider' }\n" +
                                "            ],\n" +
                                "            series: [\n" +
                                "                // Bus Lines Layer\n" +
                                "                {\n" +
                                "                    name: 'Bus Lines',\n" +
                                "                    type: 'lines',\n" +
                                "                    coordinateSystem: 'cartesian2d',\n" +
                                "                    polyline: true,\n" +
                                "                    lineStyle: {\n" +
                                "                        color: '#cccccc',\n" +
                                "                        width: 2,\n" +
                                "                        type: 'dashed'\n" +
                                "                    },\n" +
                                "                    data: busLines\n" +
                                "                },\n" +
                                "                // Nodes Layer\n" +
                                "                {\n" +
                                "                    name: 'Nodes',\n" +
                                "                    type: 'scatter',\n" +
                                "                    data: nodes,\n" +
                                "                    encode: { tooltip: [0, 1] }\n" +
                                "                },\n" +
                                "                // Drone Paths & Labels\n" +
                                droneSeriesJson.toString() +
                                "            ]\n" +
                                "        };\n" +
                                "        \n" +
                                "        if (option && typeof option === 'object') {\n" +
                                "            myChart.setOption(option);\n" +
                                "        }\n" +
                                "        \n" +
                                "        window.addEventListener('resize', myChart.resize);\n" +
                                "    </script>\n" +
                                "</body>\n" +
                                "</html>";

                        File htmlFile = new File(file.getName().replace(".json", "") + "_drone_route_visualization.html");
                        FileWriter fw = new FileWriter(htmlFile);
                        fw.write(htmlContent);
                        fw.close();
                        System.out.println("Visualization saved to: " + htmlFile.getAbsolutePath());
                    } catch (IOException e) {
                        System.out.println("Error saving visualization: " + e.getMessage());
                    }

                } else {
                    System.out.println("Optimization was stopped with status " + model.get(GRB.IntAttr.Status));
                }

                // 释放资源
                model.dispose();
                env.dispose();

                // 导出结果到CSV
               AlgoSolutionExporter.exportToCSV(
                       "D:\\硕士毕设\\bus+drone\\bus-drone-code\\algorithm\\algo_solution_record.csv",
                       "Gurobi",
                       file.getName().replace(".json", ""),
                       objValue,
                       (endTime - start) / 1000.0
               );

            } catch (GRBException e) {
                System.out.println("Error code: " + e.getErrorCode() + ". " + e.getMessage());
            }

        // break;
        }
    }
}
