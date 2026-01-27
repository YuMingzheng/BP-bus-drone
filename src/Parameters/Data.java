package Parameters;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.util.*;
import javax.script.ScriptException;

import Problem.Node.Node;


/**
 * @author Yu Mingzheng
 * @date 2024/9/13 09:57
 * @description
 */
public class Data {
    // 关键数据变量
    public double T;
    public int droneNum;
    public int orderNum;
    public int lineNum;
    public double busIntv;
    public double velB;
    public double velD;
    public double R;
    public double resversRunIntv;
    public Node depot;
    public Node depot2;
    public double[][][] a;
    public List<double[]> timeWindow;
    public List<List<double[]>> V_S_l;
    public double stopTime;

    public Data(String filePath) throws IOException, ScriptException {
        String content = new String(Files.readAllBytes(Paths.get(filePath)), StandardCharsets.UTF_8);
        Object parsed = SimpleJson.parse(content);
        if (!(parsed instanceof Map)) {
            throw new IllegalArgumentException("Instance json root is not an object");
        }
        Map<String, Object> jsonObj = (Map<String, Object>) parsed;

        T = parseDoubleValue(jsonObj.get("T"));
        droneNum = (int) parseDoubleValue(jsonObj.get("drone_num"));
        orderNum = (int) parseDoubleValue(jsonObj.get("order_num"));

        Object lineNumObj = jsonObj.get("line_num");
        String lineNumStr = String.valueOf(lineNumObj);
        this.lineNum = Integer.parseInt(lineNumStr.split(" ")[0]) * 2;

        busIntv = parseDoubleValue(jsonObj.get("bus_intv"));
        velB = parseDoubleValue(jsonObj.get("vel_b"));
        velD = parseDoubleValue(jsonObj.get("vel_d"));
        R = parseDoubleValue(jsonObj.get("R"));
        resversRunIntv = parseDoubleValue(jsonObj.get("resvers_runn_intv"));
        stopTime = parseDoubleValue(jsonObj.get("stop_time"));

        depot = new Node(String.valueOf(jsonObj.get("depot")));
        depot2 = new Node(String.valueOf(jsonObj.get("depot2")));

        a = parse3DArray(jsonObj.get("a"));

        timeWindow = parse2DArray(jsonObj.get("time_window"));

        V_S_l = parse3DList(jsonObj.get("V_S_l"));


    }


    private double[][][] parse3DArray(Object obj) {
        Object parsed = normalizeArrayValue(obj);
        if (!(parsed instanceof List)) {
            throw new IllegalArgumentException("Field 'a' is not an array");
        }
        List<?> outer = (List<?>) parsed;
        double[][][] result = new double[outer.size()][][];
        for (int i = 0; i < outer.size(); i++) {
            List<?> inner = (List<?>) outer.get(i);
            result[i] = new double[inner.size()][];
            for (int j = 0; j < inner.size(); j++) {
                List<?> innerInner = (List<?>) inner.get(j);
                double[] point = new double[innerInner.size()];
                for (int k = 0; k < innerInner.size(); k++) {
                    point[k] = parseDoubleValue(innerInner.get(k));
                }
                result[i][j] = point;
            }
        }
        return result;
    }

    private List<double[]> parse2DArray(Object obj) {
        Object parsed = normalizeArrayValue(obj);
        if (!(parsed instanceof List)) {
            throw new IllegalArgumentException("Field 'time_window' is not an array");
        }
        List<?> outer = (List<?>) parsed;
        List<double[]> result = new ArrayList<>();
        for (Object rowObj : outer) {
            List<?> row = (List<?>) rowObj;
            double[] arr = new double[row.size()];
            for (int i = 0; i < row.size(); i++) {
                arr[i] = parseDoubleValue(row.get(i));
            }
            result.add(arr);
        }
        return result;
    }

    private List<List<double[]>> parse3DList(Object obj) {
        Object parsed = normalizeArrayValue(obj);
        if (!(parsed instanceof List)) {
            throw new IllegalArgumentException("Field 'V_S_l' is not an array");
        }
        List<?> outer = (List<?>) parsed;
        List<List<double[]>> result = new ArrayList<>();
        for (Object lineObj : outer) {
            List<?> line = (List<?>) lineObj;
            List<double[]> points = new ArrayList<>();
            for (Object ptObj : line) {
                List<?> pt = (List<?>) ptObj;
                double[] xy = new double[pt.size()];
                for (int i = 0; i < pt.size(); i++) {
                    xy[i] = parseDoubleValue(pt.get(i));
                }
                points.add(xy);
            }
            result.add(points);
        }
        return result;
    }

    private Object normalizeArrayValue(Object obj) {
        if (obj == null) {
            return null;
        }
        if (obj instanceof List) {
            return obj;
        }
        if (obj instanceof String) {
            String str = ((String) obj).trim();
            if (str.startsWith("np.array(")) {
                str = str.replace("np.array(", "");
                if (str.endsWith(")")) {
                    str = str.substring(0, str.length() - 1);
                }
                str = str.trim();
            }
            return SimpleJson.parse(str);
        }
        return SimpleJson.parse(String.valueOf(obj));
    }

    private double parseDoubleValue(Object obj) {
        if (obj == null) {
            throw new IllegalArgumentException("null numeric value");
        }
        if (obj instanceof Number) {
            return ((Number) obj).doubleValue();
        }
        String s = String.valueOf(obj).trim();
        return Double.parseDouble(s);
    }

}

