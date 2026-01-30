package IO;

public class AlgoSolutionExporter {
    public static void exportToCSV(
            String filePath,
            String algoName,
            String instanceName,
            double objValue,
            double time
    ){
        try (java.io.BufferedWriter writer = new java.io.BufferedWriter(new java.io.FileWriter(filePath, true))) {
            // 如果文件不存在，FileWriter 会自动创建
            java.time.LocalDateTime now = java.time.LocalDateTime.now();
            String logTime = now.format(java.time.format.DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss"));
            // 拼接一行CSV：algoName,instanceName,objValue,time,logTime
            String line = algoName + "," + instanceName + "," + objValue + "," + time + "," + logTime;
            writer.write(line);
            writer.newLine();
        } catch (java.io.IOException e) {
            e.printStackTrace();
        }
    }

    public static void exportToCSV(
            String filePath,
            String[] algoName,
            String[] instanceName,
            double[] objValue,
            double[] time){
                try (java.io.BufferedWriter writer = new java.io.BufferedWriter(new java.io.FileWriter(filePath, true))) {
                    // 如果文件不存在，FileWriter 会自动创建
                    java.time.LocalDateTime now = java.time.LocalDateTime.now();
                    String logTime = now.format(java.time.format.DateTimeFormatter.ofPattern("yyyyMMdd-HHmmss"));
                    // 拼接一行CSV：algoName,instanceName,objValue,time,logTime
                    for (int i = 0; i < algoName.length; i++) {
                        String line = algoName[i] + "," + instanceName[i] + "," + objValue[i] + "," + time[i] + "," + logTime;
                        writer.write(line);
                        writer.newLine();
                    }
                } catch (java.io.IOException e) {
                    e.printStackTrace();
                }
            }
}
