package HeuristicAlgorithm.validate;

import Problem.Route;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * 容错型结果解析器：用于读取 instances_result 中的“节点序号路径”。\n
 *
 * 支持格式（自动检测）：\n
 * - 每行一个 route：用空格/逗号分隔整数\n
 * - 一行内含多个 route：用 ';' 分隔\n
 * - 带括号/中括号的整数序列（例如 [0, 12, 31, ...]）\n
 *
 * 备注：结果文件的真实格式需要你现有的 instances_result 来最终对齐；该解析器优先做到“尽量不崩”。\n
 */
public class InstanceResultParser {
    private static final Pattern INT_PATTERN = Pattern.compile("-?\\d+");

    public static List<Route> parseRoutes(Path resultFile) throws IOException {
        List<String> lines = Files.readAllLines(resultFile, StandardCharsets.UTF_8);
        ArrayList<Route> routes = new ArrayList<>();

        for (String line : lines) {
            if (line == null) {
                continue;
            }
            String trimmed = line.trim();
            if (trimmed.isEmpty()) {
                continue;
            }
            if (trimmed.startsWith("#") || trimmed.startsWith("//")) {
                continue;
            }

            String[] parts = trimmed.split(";");
            for (String part : parts) {
                ArrayList<Integer> path = extractIntegers(part);
                if (path.size() >= 2) {
                    Route r = new Route();
                    r.path = path;
                    routes.add(r);
                }
            }
        }

        return routes;
    }

    private static ArrayList<Integer> extractIntegers(String text) {
        ArrayList<Integer> ints = new ArrayList<>();
        Matcher m = INT_PATTERN.matcher(text);
        while (m.find()) {
            ints.add(Integer.parseInt(m.group()));
        }
        return ints;
    }
}

