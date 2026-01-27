package HeuristicAlgorithm.model;

import Parameters.ExtendGraph;
import Problem.Node.TimeNode;

/**
 * 提供与订单相关的静态信息（坐标、时间窗），用于 destroy 的 relatedness 计算。
 */
public class OrderInfo {
    public final int orderId; // 1-based
    public final double[] pickupLoc;
    public final double[] deliveryLoc;
    public final double[] pickupTw;
    public final double[] deliveryTw;

    public OrderInfo(int orderId, double[] pickupLoc, double[] deliveryLoc, double[] pickupTw, double[] deliveryTw) {
        this.orderId = orderId;
        this.pickupLoc = pickupLoc;
        this.deliveryLoc = deliveryLoc;
        this.pickupTw = pickupTw;
        this.deliveryTw = deliveryTw;
    }

    public static OrderInfo[] fromExtendGraph(ExtendGraph g) {
        OrderInfo[] infos = new OrderInfo[g.orderNum];
        for (int i = 1; i <= g.orderNum; i++) {
            TimeNode p = g.allNodeExtend.get(i);
            TimeNode d = g.allNodeExtend.get(i + g.orderNum);
            infos[i - 1] = new OrderInfo(
                    i,
                    p.getLocation(),
                    d.getLocation(),
                    p.getTimeWindow(),
                    d.getTimeWindow()
            );
        }
        return infos;
    }
}

