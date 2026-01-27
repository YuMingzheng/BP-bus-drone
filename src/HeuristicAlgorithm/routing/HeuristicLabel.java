package HeuristicAlgorithm.routing;

import java.util.ArrayList;
import java.util.Collections;

/**
 * 启发式 SPPRC 的标签（label）定义。
 *
 * 注意：
 * - 原工程的 Algorithm.Labeling.Label 字段是包可见，跨包无法复用，因此在启发式模块中复制一份并增强少量字段。
 * - 该 label 的资源定义与原 SPPRC 一致：
 *   cost(目标值)、isLoad(容量)、duration(剩余续航)、arrival/service time(时间窗)、open/served 请求状态。
 */
public class HeuristicLabel {
    private static final double EPS = 1e-9;
    public int vertexId;
    public double cost;
    public int isLoad;
    public double duration;
    public double arrivalTime;
    public double serviceTime;
    public boolean[] openReq;
    public boolean[] servedReq;
    public int servedCount;
    public HeuristicLabel preLabel;

    public HeuristicLabel(int vertexId,
                          double cost,
                          int isLoad,
                          double duration,
                          double arrivalTime,
                          double serviceTime,
                          boolean[] openReq,
                          boolean[] servedReq,
                          int servedCount,
                          HeuristicLabel preLabel) {
        this.vertexId = vertexId;
        this.cost = cost;
        this.isLoad = isLoad;
        this.duration = duration;
        this.arrivalTime = arrivalTime;
        this.serviceTime = serviceTime;
        this.openReq = openReq;
        this.servedReq = servedReq;
        this.servedCount = servedCount;
        this.preLabel = preLabel;
    }

    public ArrayList<Integer> getVisitVertexes() {
        ArrayList<Integer> vertexIds = new ArrayList<>();
        vertexIds.add(vertexId);

        HeuristicLabel label = this;
        while ((label = label.preLabel) != null) {
            vertexIds.add(label.vertexId);
        }
        Collections.reverse(vertexIds);
        return vertexIds;
    }

    public boolean visitedNode(int v) {
        HeuristicLabel label = this;
        while (label != null) {
            if (label.vertexId == v) {
                return true;
            }
            label = label.preLabel;
        }
        return false;
    }

    public boolean dominate(HeuristicLabel that, int depot2VertexId) {
        if (that.vertexId == depot2VertexId) {
            return this.cost <= that.cost;
        }

        if (this.cost <= that.cost
                && this.duration >= that.duration
                && this.arrivalTime <= that.arrivalTime
                && isSubset(this.servedReq, that.servedReq)
                && areEqual(this.openReq, that.openReq)) {
            return true;
        }
        return false;
    }

    private static boolean isSubset(boolean[] A, boolean[] B) {
        for (int i = 0; i < A.length; i++) {
            if (A[i] && !B[i]) {
                return false;
            }
        }
        return true;
    }

    private static boolean areEqual(boolean[] A, boolean[] B) {
        if (A.length != B.length) {
            return false;
        }
        for (int i = 0; i < A.length; i++) {
            if (A[i] != B[i]) {
                return false;
            }
        }
        return true;
    }

    @Override
    public boolean equals(Object other) {
        if (other == this) {
            return true;
        }
        if (!(other instanceof HeuristicLabel)) {
            return false;
        }
        HeuristicLabel that = (HeuristicLabel) other;
        if (this.vertexId != that.vertexId) {
            return false;
        }
        if (Math.abs(this.cost - that.cost) > EPS) {
            return false;
        }
        if (this.isLoad != that.isLoad) {
            return false;
        }
        if (Math.abs(this.duration - that.duration) > EPS) {
            return false;
        }
        if (Math.abs(this.arrivalTime - that.arrivalTime) > EPS) {
            return false;
        }
        for (int i = 0; i < this.openReq.length; i++) {
            if (this.openReq[i] != that.openReq[i]) {
                return false;
            }
        }
        for (int i = 0; i < this.servedReq.length; i++) {
            if (this.servedReq[i] != that.servedReq[i]) {
                return false;
            }
        }
        return true;
    }
}

