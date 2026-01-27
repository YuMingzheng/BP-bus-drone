package IO;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.Arrays;

import Parameters.ExtendGraph;
import javax.script.ScriptException;

/**
 * @author Yu Mingzheng
 * @date 2024/12/27 15:51
 * @description
 */


public class CallModel {

    public static boolean[] predict(ModelInputData[] modelInputData , double threshold , String modelName) {
        try {
            String url = null;
            switch (modelName) {
                case "lgb":
                    url = "http://localhost:5000/predict-lgb";
                    break;
                case "lr":
                    url = "http://localhost:5000/predict-lr";
                    break;
                case "rf":
                    url = "http://localhost:5000/predict-rf";
                    break;
                case "xgb":
                    url = "http://localhost:5000/predict-xgb";
                    break;
            }

            // 发送POST请求
            HttpURLConnection conn = (HttpURLConnection) new URL(url).openConnection();
            conn.setRequestMethod("POST");
            conn.setRequestProperty("Content-Type", "application/json");
            conn.setDoOutput(true);


            // 请求体
            String jsonInputString = "{\"input\": [" + Arrays.toString(modelInputData) + "]}";
            try (OutputStream os = conn.getOutputStream()) {
                byte[] input = jsonInputString.getBytes("utf-8");
                os.write(input, 0, input.length);
            }

            // 读取响应
            try (BufferedReader br = new BufferedReader(new InputStreamReader(conn.getInputStream(), "utf-8"))) {
                StringBuilder response = new StringBuilder();
                String responseLine;
                while ((responseLine = br.readLine()) != null) {
                    response.append(responseLine.trim());
                }
                String predictionStr = extractJsonValue(response.toString(), "prediction");


                // 去掉字符串的中括号 "[]"
                predictionStr = predictionStr.substring(1, predictionStr.length() - 1);
                // 按逗号分割字符串，得到一个数组的字符串
                String[] strArray = predictionStr.split(", ");
                // 将每个字符串转换为 double 类型并存入 double 数组
                boolean[] result = new boolean[strArray.length];
                for (int i = 0; i < strArray.length; i++) {
                    result[i] = Double.parseDouble(strArray[i]) > threshold;
                }

                return result;
            }

        } catch (Exception e) {
            e.printStackTrace();
        }
        return new boolean[]{true};
    }

    public static boolean predict(ModelInputData modelInputData) {
        try {
            String url = "http://localhost:5000/predict2";

            // 发送POST请求
            HttpURLConnection conn = (HttpURLConnection) new URL(url).openConnection();
            conn.setRequestMethod("POST");
            conn.setRequestProperty("Content-Type", "application/json");
            conn.setDoOutput(true);


            // 请求体
            String jsonInputString = "{\"input\": [" + modelInputData + "]}";
            try (OutputStream os = conn.getOutputStream()) {
                byte[] input = jsonInputString.getBytes("utf-8");
                os.write(input, 0, input.length);
            }

            // 读取响应
            try (BufferedReader br = new BufferedReader(new InputStreamReader(conn.getInputStream(), "utf-8"))) {
                StringBuilder response = new StringBuilder();
                String responseLine;
                while ((responseLine = br.readLine()) != null) {
                    response.append(responseLine.trim());
                }
                String predictionStr = extractJsonValue(response.toString(), "prediction");
                double prediction = Double.parseDouble(predictionStr);


                // 根据预测值判断是否满足条件
                return prediction > 1e-5;
            }

        } catch (Exception e) {
            e.printStackTrace();
        }
        return true;
    }


    public static void main(String[] args) throws ScriptException, IOException {

//        double start = System.currentTimeMillis();
//        ModelInputData[] modelInputData = new ModelInputData[1000];
//        for (int i = 0; i < modelInputData.length; i++) {
//            modelInputData[i] = new ModelInputData();
//        }
//        CallModel.predict(modelInputData , -1 , "rf");
//        System.out.println("Method 1 : Time consumption: " + (System.currentTimeMillis() - start) / 1000.0);


//        start = System.currentTimeMillis();
//        for (int i = 0; i < modelInputData.length; i++) {
//            CallModel.predict(new ModelInputData());
//        }
//
//        System.out.println("Method 2 : Time consumption: " + (System.currentTimeMillis() - start) / 1000.0);

        double start = System.currentTimeMillis();
        String instanceName = "50_1_1_1_36323";
//            String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\data\\gurobi_algo_instance\\50_1_1_1_8545.json";
        String path = "D:\\硕士毕设\\bus+drone\\bus-drone-code\\data\\choose_model_instance\\" + instanceName + ".json";
//            ExtendGraph extendGraph = new ExtendGraph(path , true);
        ExtendGraph extendGraph = new ExtendGraph(path , 0.2, "rf");
        System.out.println("Method 1 : Time consumption: " + (System.currentTimeMillis() - start) / 1000.0);


    }

    /**
     * 从形如 {"prediction":"..."} 或 {"prediction":123} 的 JSON 文本中提取 prediction 值。\n
     * 这里实现的是“足够用于本项目”的轻量提取，避免依赖 org.json。\n
     */
    private static String extractJsonValue(String json, String key) {
        if (json == null) {
            throw new IllegalArgumentException("json is null");
        }
        String k = "\"" + key + "\"";
        int idx = json.indexOf(k);
        if (idx < 0) {
            throw new IllegalArgumentException("key not found: " + key);
        }
        int colon = json.indexOf(':', idx + k.length());
        if (colon < 0) {
            throw new IllegalArgumentException("bad json: no ':' after key " + key);
        }
        int p = colon + 1;
        while (p < json.length()) {
            char c = json.charAt(p);
            if (c == ' ' || c == '\n' || c == '\r' || c == '\t') {
                p++;
            } else {
                break;
            }
        }
        if (p >= json.length()) {
            throw new IllegalArgumentException("bad json: missing value for key " + key);
        }
        char first = json.charAt(p);
        if (first == '\"') {
            StringBuilder sb = new StringBuilder();
            p++;
            boolean escape = false;
            while (p < json.length()) {
                char c = json.charAt(p++);
                if (escape) {
                    sb.append(c);
                    escape = false;
                    continue;
                }
                if (c == '\\') {
                    escape = true;
                    continue;
                }
                if (c == '\"') {
                    return sb.toString();
                }
                sb.append(c);
            }
            throw new IllegalArgumentException("unterminated string for key " + key);
        } else {
            int end = p;
            while (end < json.length()) {
                char c = json.charAt(end);
                if (c == ',' || c == '}' || c == '\n' || c == '\r') {
                    break;
                }
                end++;
            }
            return json.substring(p, end).trim();
        }
    }
}
